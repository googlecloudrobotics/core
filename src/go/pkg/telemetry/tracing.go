// Copyright 2026 The Cloud Robotics Authors
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//      http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// Package telemetry provides shared OpenTelemetry propagators and helpers.
package telemetry

import (
	"context"
	"encoding/base64"
	"errors"
	"fmt"
	"log/slog"
	"net/http"
	"net/url"
	"strings"

	"go.opentelemetry.io/contrib/detectors/gcp"
	b3prop "go.opentelemetry.io/contrib/propagators/b3"
	ocprop "go.opentelemetry.io/contrib/propagators/opencensus"
	"go.opentelemetry.io/otel"
	"go.opentelemetry.io/otel/attribute"
	"go.opentelemetry.io/otel/exporters/otlp/otlptrace/otlptracegrpc"
	"go.opentelemetry.io/otel/propagation"
	"go.opentelemetry.io/otel/sdk/resource"
	sdktrace "go.opentelemetry.io/otel/sdk/trace"
	semconv "go.opentelemetry.io/otel/semconv/v1.41.0"
	"go.opentelemetry.io/otel/trace"
	"google.golang.org/grpc"
	"google.golang.org/grpc/credentials/oauth"
)

// GCP Telemetry API writes the spans to the project in gcp.project_id.
const gcpProjectKey = attribute.Key("gcp.project_id")

var (
	// HTTPPropagator is a composite propagator for HTTP services supporting
	// W3C traceparent (OTel) and B3 (OpenCensus HTTP). TraceContext is listed
	// last so traceparent takes precedence over legacy B3 headers on Extract.
	HTTPPropagator = propagation.NewCompositeTextMapPropagator(
		b3prop.New(b3prop.WithInjectEncoding(b3prop.B3MultipleHeader)),
		propagation.TraceContext{},
	)

	// GRPCPropagator is a composite propagator for gRPC services using
	// otelgrpc (operating on decoded metadata.MD) supporting W3C traceparent
	// (OTel) and grpc-trace-bin (OpenCensus gRPC). TraceContext is listed last
	// so traceparent takes precedence over grpc-trace-bin on Extract.
	GRPCPropagator = propagation.NewCompositeTextMapPropagator(
		ocprop.Binary{},
		propagation.TraceContext{},
	)

	// RelayPropagator is a propagator for HTTP/2 proxies (such as http-relay)
	// that forward both plain HTTP and raw gRPC-over-HTTP/2 traffic using
	// net/http headers directly below gRPC framing.
	//
	// On Extract, it supports B3, base64-encoded wire grpc-trace-bin, and W3C
	// traceparent, giving highest priority to traceparent, then grpc-trace-bin,
	// then B3.
	//
	// On Inject, it is a no-op when ctx has no valid SpanContext (avoiding
	// stray X-B3-Sampled: 0 headers when tracing is disabled). Otherwise it
	// injects W3C traceparent and multi-header B3 (clearing stale single-header
	// b3 / X-B3-ParentSpanId), and injects base64-encoded grpc-trace-bin only
	// when the request is gRPC or already carries grpc-trace-bin.
	RelayPropagator propagation.TextMapPropagator = relayPropagator{
		b3:           b3prop.New(b3prop.WithInjectEncoding(b3prop.B3MultipleHeader)),
		grpcBin:      ocprop.Binary{},
		traceContext: propagation.TraceContext{},
	}
)

// IsGRPCContentType reports whether contentType identifies a gRPC-over-HTTP/2
// request per the gRPC protocol specification ("application/grpc", optionally
// followed by "+<subtype>" or ";<params>").
func IsGRPCContentType(contentType string) bool {
	ct := strings.ToLower(strings.TrimSpace(contentType))
	if ct == "application/grpc" {
		return true
	}
	if strings.HasPrefix(ct, "application/grpc") {
		next := ct[len("application/grpc")]
		return next == '+' || next == ';'
	}
	return false
}

// grpcBinCarrier adapts an HTTP/2 wire TextMapCarrier so ocprop.Binary (which
// reads/writes raw binary bytes as in grpc-go metadata.MD) transparently
// base64-decodes on Get and base64-encodes (unpadded) on Set for "*-bin" keys,
// matching the gRPC-over-HTTP/2 wire specification.
type grpcBinCarrier struct {
	propagation.TextMapCarrier
}

func (c grpcBinCarrier) Get(key string) string {
	v := c.TextMapCarrier.Get(key)
	if v == "" || !strings.HasSuffix(strings.ToLower(key), "-bin") {
		return v
	}
	var (
		raw []byte
		err error
	)
	if len(v)%4 == 0 {
		raw, err = base64.StdEncoding.DecodeString(v)
	} else {
		raw, err = base64.RawStdEncoding.DecodeString(v)
	}
	if err != nil {
		return ""
	}
	return string(raw)
}

func (c grpcBinCarrier) Set(key, val string) {
	if strings.HasSuffix(strings.ToLower(key), "-bin") {
		val = base64.RawStdEncoding.EncodeToString([]byte(val))
	}
	c.TextMapCarrier.Set(key, val)
}

type relayPropagator struct {
	b3           propagation.TextMapPropagator
	grpcBin      ocprop.Binary
	traceContext propagation.TraceContext
}

func (p relayPropagator) Extract(ctx context.Context, carrier propagation.TextMapCarrier) context.Context {
	// Last valid extraction wins: traceparent > grpc-trace-bin > B3.
	ctx = p.b3.Extract(ctx, carrier)
	ctx = p.grpcBin.Extract(ctx, grpcBinCarrier{carrier})
	ctx = p.traceContext.Extract(ctx, carrier)
	return ctx
}

func (p relayPropagator) Inject(ctx context.Context, carrier propagation.TextMapCarrier) {
	if !trace.SpanContextFromContext(ctx).IsValid() {
		return
	}
	if hc, ok := carrier.(propagation.HeaderCarrier); ok {
		// Remove stale single-header B3 and parent span ID headers that
		// B3MultipleHeader injection does not overwrite; otherwise B3
		// extraction prefers the stale single "b3" header over X-B3-*.
		http.Header(hc).Del("b3")
		http.Header(hc).Del("X-B3-ParentSpanId")
	}
	p.b3.Inject(ctx, carrier)
	if IsGRPCContentType(carrier.Get("content-type")) || carrier.Get("grpc-trace-bin") != "" {
		p.grpcBin.Inject(ctx, grpcBinCarrier{carrier})
	}
	p.traceContext.Inject(ctx, carrier)
}

func (p relayPropagator) Fields() []string {
	var fields []string
	fields = append(fields, p.b3.Fields()...)
	fields = append(fields, p.grpcBin.Fields()...)
	fields = append(fields, p.traceContext.Fields()...)
	return fields
}

// IgnoreHealthAndMetrics filters out health/readiness check and metrics scraping paths
// so they do not pollute distributed trace backends.
func IgnoreHealthAndMetrics(r *http.Request) bool {
	switch r.URL.Path {
	case "/healthz", "/readyz", "/metrics":
		return false
	default:
		return true
	}
}

func initTracerProvider(ctx context.Context, exporter sdktrace.SpanExporter, serviceName string, traceProbability float64, detectors []resource.Detector, attrs ...attribute.KeyValue) *sdktrace.TracerProvider {
	var resOpts []resource.Option
	if len(detectors) > 0 {
		resOpts = append(resOpts, resource.WithDetectors(detectors...))
	}
	resOpts = append(resOpts,
		resource.WithTelemetrySDK(),
		resource.WithHost(),
		resource.WithFromEnv(),
	)
	resAttrs := append([]attribute.KeyValue{}, attrs...)
	if serviceName != "" {
		resAttrs = append(resAttrs, semconv.ServiceName(serviceName))
	}
	if len(resAttrs) > 0 {
		resOpts = append(resOpts, resource.WithAttributes(resAttrs...))
	}
	res, err := resource.New(ctx, resOpts...)
	if err != nil {
		// resource.New returns a partial resource on failure.
		level := slog.LevelWarn
		if errors.Is(err, resource.ErrSchemaURLConflict) && !errors.Is(err, resource.ErrPartialResource) {
			// Detectors use different semconv versions. The resource has all
			// attributes and only lacks the schema URL.
			level = slog.LevelDebug
		}
		slog.Log(ctx, level, "Failed to create telemetry resource", slog.String("error", err.Error()))
	}

	tp := sdktrace.NewTracerProvider(
		sdktrace.WithBatcher(exporter),
		sdktrace.WithResource(res),
		sdktrace.WithSampler(sdktrace.ParentBased(sdktrace.TraceIDRatioBased(traceProbability))),
	)
	otel.SetTracerProvider(tp)
	return tp
}

// SetupCloudTracing initializes OpenTelemetry tracing exporting over OTLP gRPC
// to the Google Cloud Telemetry API (telemetry.googleapis.com:443).
func SetupCloudTracing(ctx context.Context, projectID, serviceName string, traceProbability float64) (*sdktrace.TracerProvider, error) {
	if projectID == "" {
		return nil, fmt.Errorf("projectID must be specified")
	}
	creds, err := oauth.NewApplicationDefault(ctx, "https://www.googleapis.com/auth/trace.append")
	if err != nil {
		return nil, fmt.Errorf("load application default credentials: %w", err)
	}
	exporter, err := otlptracegrpc.New(ctx,
		otlptracegrpc.WithEndpoint("telemetry.googleapis.com:443"),
		otlptracegrpc.WithDialOption(grpc.WithPerRPCCredentials(creds)),
	)
	if err != nil {
		return nil, fmt.Errorf("create trace exporter: %w", err)
	}

	return initTracerProvider(ctx, exporter, serviceName, traceProbability,
		[]resource.Detector{gcp.NewDetector()},
		gcpProjectKey.String(projectID),
	), nil
}

// SetupOTLPTracing initializes OpenTelemetry tracing exporting over OTLP gRPC
// to a collector endpoint URL (e.g. "http://otel-collector:4317" for plaintext
// or "https://otel-collector.example.com:4317" for TLS).
func SetupOTLPTracing(ctx context.Context, endpoint, serviceName string, traceProbability float64) (*sdktrace.TracerProvider, error) {
	if endpoint == "" {
		return nil, fmt.Errorf("endpoint must be specified")
	}
	u, err := url.Parse(endpoint)
	if err != nil {
		return nil, fmt.Errorf("invalid endpoint URL %q: %w", endpoint, err)
	}
	if (u.Scheme != "http" && u.Scheme != "https") || u.Hostname() == "" {
		return nil, fmt.Errorf("invalid endpoint URL %q: must use http:// or https:// scheme with a non-empty host", endpoint)
	}
	exporter, err := otlptracegrpc.New(ctx,
		otlptracegrpc.WithEndpointURL(endpoint),
	)
	if err != nil {
		return nil, fmt.Errorf("create trace exporter: %w", err)
	}

	return initTracerProvider(ctx, exporter, serviceName, traceProbability, nil), nil
}
