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

package telemetry

import (
	"fmt"
	"net/http"
	"testing"

	"go.opentelemetry.io/otel"
	"go.opentelemetry.io/otel/attribute"
	"go.opentelemetry.io/otel/propagation"
	"go.opentelemetry.io/otel/sdk/trace/tracetest"
	"go.opentelemetry.io/otel/trace"
)

func TestHTTPPropagator_InjectAndExtract(t *testing.T) {
	traceID, err := trace.TraceIDFromHex("4bf92f3577b34da6a3ce929d0e0e4736")
	if err != nil {
		t.Fatalf("trace.TraceIDFromHex() failed: %v", err)
	}
	spanID, err := trace.SpanIDFromHex("00f067aa0ba902b7")
	if err != nil {
		t.Fatalf("trace.SpanIDFromHex() failed: %v", err)
	}
	sc := trace.NewSpanContext(trace.SpanContextConfig{
		TraceID:    traceID,
		SpanID:     spanID,
		TraceFlags: trace.FlagsSampled,
	})
	ctx := trace.ContextWithRemoteSpanContext(t.Context(), sc)

	header := http.Header{}
	HTTPPropagator.Inject(ctx, propagation.HeaderCarrier(header))

	wantTraceparent := fmt.Sprintf("00-%s-%s-01", traceID, spanID)
	if got := header.Get("traceparent"); got != wantTraceparent {
		t.Errorf("HTTPPropagator.Inject traceparent mismatch: got %q, want %q", got, wantTraceparent)
	}

	if got := header.Get("X-B3-TraceId"); got != traceID.String() {
		t.Errorf("HTTPPropagator.Inject X-B3-TraceId mismatch: got %q, want %q", got, traceID.String())
	}

	extractedCtx := HTTPPropagator.Extract(t.Context(), propagation.HeaderCarrier(header))
	extractedSC := trace.SpanContextFromContext(extractedCtx)

	if extractedSC.TraceID() != traceID {
		t.Errorf("HTTPPropagator.Extract TraceID mismatch: got %v, want %v", extractedSC.TraceID(), traceID)
	}
	if extractedSC.SpanID() != spanID {
		t.Errorf("HTTPPropagator.Extract SpanID mismatch: got %v, want %v", extractedSC.SpanID(), spanID)
	}
}

func TestGRPCPropagator_InjectAndExtract(t *testing.T) {
	traceID, err := trace.TraceIDFromHex("4bf92f3577b34da6a3ce929d0e0e4736")
	if err != nil {
		t.Fatalf("trace.TraceIDFromHex() failed: %v", err)
	}
	spanID, err := trace.SpanIDFromHex("00f067aa0ba902b7")
	if err != nil {
		t.Fatalf("trace.SpanIDFromHex() failed: %v", err)
	}
	sc := trace.NewSpanContext(trace.SpanContextConfig{
		TraceID:    traceID,
		SpanID:     spanID,
		TraceFlags: trace.FlagsSampled,
	})
	ctx := trace.ContextWithRemoteSpanContext(t.Context(), sc)

	header := http.Header{}
	GRPCPropagator.Inject(ctx, propagation.HeaderCarrier(header))

	wantTraceparent := fmt.Sprintf("00-%s-%s-01", traceID, spanID)
	if got := header.Get("traceparent"); got != wantTraceparent {
		t.Errorf("GRPCPropagator.Inject traceparent mismatch: got %q, want %q", got, wantTraceparent)
	}

	if header.Get("grpc-trace-bin") == "" {
		t.Errorf("GRPCPropagator.Inject grpc-trace-bin missing or empty")
	}

	extractedCtx := GRPCPropagator.Extract(t.Context(), propagation.HeaderCarrier(header))
	extractedSC := trace.SpanContextFromContext(extractedCtx)

	if extractedSC.TraceID() != traceID {
		t.Errorf("GRPCPropagator.Extract TraceID mismatch: got %v, want %v", extractedSC.TraceID(), traceID)
	}
	if extractedSC.SpanID() != spanID {
		t.Errorf("GRPCPropagator.Extract SpanID mismatch: got %v, want %v", extractedSC.SpanID(), spanID)
	}
}

func TestIgnoreHealthAndMetrics(t *testing.T) {
	tests := []struct {
		path string
		want bool
	}{
		{path: "/healthz", want: false},
		{path: "/readyz", want: false},
		{path: "/metrics", want: false},
		{path: "/server/request", want: true},
		{path: "/apis/core.token-vendor/v1/jwt.verify", want: true},
	}
	for _, tc := range tests {
		req, err := http.NewRequest(http.MethodGet, "http://example.com"+tc.path, nil)
		if err != nil {
			t.Fatalf("http.NewRequest(%q) failed: %v", tc.path, err)
		}
		if got := IgnoreHealthAndMetrics(req); got != tc.want {
			t.Errorf("IgnoreHealthAndMetrics(%q) = %v, want %v", tc.path, got, tc.want)
		}
	}
}

func TestSetupOTLPTracing_InvalidEndpoint(t *testing.T) {
	invalid := []string{
		"",
		"otel-collector:4317",
		"127.0.0.1:4317",
		"grpc://otel-collector:4317",
		"http://",
		"https://:4317",
		"http:otel-collector:4317",
	}
	for _, endpoint := range invalid {
		t.Run(fmt.Sprintf("%q", endpoint), func(t *testing.T) {
			if _, err := SetupOTLPTracing(t.Context(), endpoint, "test-service", 1.0); err == nil {
				t.Errorf("SetupOTLPTracing(%q) succeeded, want error", endpoint)
			}
		})
	}
}

func TestSetupOTLPTracing(t *testing.T) {
	endpoints := []string{
		"http://127.0.0.1:4317",
		"https://127.0.0.1:4317",
	}
	for _, endpoint := range endpoints {
		t.Run(endpoint, func(t *testing.T) {
			prev := otel.GetTracerProvider()
			t.Cleanup(func() { otel.SetTracerProvider(prev) })

			tp, err := SetupOTLPTracing(t.Context(), endpoint, "test-service", 0.0)
			if err != nil {
				t.Fatalf("SetupOTLPTracing(%q) failed: %v", endpoint, err)
			}
			if got := otel.GetTracerProvider(); got != tp {
				t.Errorf("otel.GetTracerProvider() = %v, want %v", got, tp)
			}
			_, span := tp.Tracer("test").Start(t.Context(), "unsampled")
			if span.SpanContext().IsSampled() {
				t.Errorf("span with probability 0.0 was sampled")
			}
			span.End()
			if err := tp.Shutdown(t.Context()); err != nil {
				t.Errorf("tp.Shutdown() failed: %v", err)
			}
		})
	}
}

func TestInitTracerProvider_ExplicitAttributesOverrideEnv(t *testing.T) {
	t.Setenv("OTEL_RESOURCE_ATTRIBUTES", "gcp.project_id=env-project,service.name=env-service,custom.key=env-value")

	prev := otel.GetTracerProvider()
	t.Cleanup(func() { otel.SetTracerProvider(prev) })

	exporter := tracetest.NewInMemoryExporter()
	tp := initTracerProvider(t.Context(), exporter, "flag-service", 1.0, nil, gcpProjectKey.String("flag-project"))
	t.Cleanup(func() {
		_ = tp.Shutdown(t.Context())
	})

	_, span := tp.Tracer("test").Start(t.Context(), "test-span")
	span.End()
	if err := tp.ForceFlush(t.Context()); err != nil {
		t.Fatalf("ForceFlush() failed: %v", err)
	}

	spans := exporter.GetSpans()
	if len(spans) != 1 {
		t.Fatalf("got %d spans, want 1", len(spans))
	}
	resSet := spans[0].Resource.Set()
	tests := []struct {
		key  attribute.Key
		want string
	}{
		{key: gcpProjectKey, want: "flag-project"},
		{key: attribute.Key("service.name"), want: "flag-service"},
		{key: attribute.Key("custom.key"), want: "env-value"},
	}
	for _, tc := range tests {
		val, ok := resSet.Value(tc.key)
		if !ok {
			t.Errorf("resource missing attribute %q", tc.key)
			continue
		}
		if got := val.AsString(); got != tc.want {
			t.Errorf("resource[%q] = %q, want %q", tc.key, got, tc.want)
		}
	}
}
