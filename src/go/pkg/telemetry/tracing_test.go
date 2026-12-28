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
	"bytes"
	"context"
	"encoding/base64"
	"fmt"
	"log/slog"
	"net/http"
	"strings"
	"testing"

	"go.opentelemetry.io/otel"
	"go.opentelemetry.io/otel/attribute"
	"go.opentelemetry.io/otel/propagation"
	"go.opentelemetry.io/otel/sdk/resource"
	"go.opentelemetry.io/otel/sdk/trace/tracetest"
	"go.opentelemetry.io/otel/trace"
)

func mustSpanContext(t *testing.T, traceIDHex, spanIDHex string, sampled bool) trace.SpanContext {
	t.Helper()
	traceID, err := trace.TraceIDFromHex(traceIDHex)
	if err != nil {
		t.Fatalf("trace.TraceIDFromHex(%q) failed: %v", traceIDHex, err)
	}
	spanID, err := trace.SpanIDFromHex(spanIDHex)
	if err != nil {
		t.Fatalf("trace.SpanIDFromHex(%q) failed: %v", spanIDHex, err)
	}
	var flags trace.TraceFlags
	if sampled {
		flags = trace.FlagsSampled
	}
	return trace.NewSpanContext(trace.SpanContextConfig{
		TraceID:    traceID,
		SpanID:     spanID,
		TraceFlags: flags,
	})
}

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
	sc := mustSpanContext(t, "4bf92f3577b34da6a3ce929d0e0e4736", "00f067aa0ba902b7", true)
	ctx := trace.ContextWithRemoteSpanContext(t.Context(), sc)

	// GRPCPropagator is used by otelgrpc on decoded gRPC metadata.MD (where
	// grpc-go base64-encodes/decodes *-bin keys at the transport boundary).
	md := propagation.MapCarrier{}
	GRPCPropagator.Inject(ctx, md)

	wantTraceparent := fmt.Sprintf("00-%s-%s-01", sc.TraceID(), sc.SpanID())
	if got := md.Get("traceparent"); got != wantTraceparent {
		t.Errorf("GRPCPropagator.Inject traceparent mismatch: got %q, want %q", got, wantTraceparent)
	}

	if md.Get("grpc-trace-bin") == "" {
		t.Errorf("GRPCPropagator.Inject grpc-trace-bin missing or empty")
	}

	extractedCtx := GRPCPropagator.Extract(t.Context(), md)
	extractedSC := trace.SpanContextFromContext(extractedCtx)

	if extractedSC.TraceID() != sc.TraceID() {
		t.Errorf("GRPCPropagator.Extract TraceID mismatch: got %v, want %v", extractedSC.TraceID(), sc.TraceID())
	}
	if extractedSC.SpanID() != sc.SpanID() {
		t.Errorf("GRPCPropagator.Extract SpanID mismatch: got %v, want %v", extractedSC.SpanID(), sc.SpanID())
	}
}

func TestPropagators_TraceparentTakesPrecedence(t *testing.T) {
	w3cSC := mustSpanContext(t, "11111111111111111111111111111111", "1111111111111111", true)
	legacySC := mustSpanContext(t, "22222222222222222222222222222222", "2222222222222222", true)

	t.Run("HTTPPropagator prefers traceparent over B3", func(t *testing.T) {
		header := http.Header{}
		HTTPPropagator.Inject(trace.ContextWithRemoteSpanContext(t.Context(), legacySC), propagation.HeaderCarrier(header))
		propagation.TraceContext{}.Inject(trace.ContextWithRemoteSpanContext(t.Context(), w3cSC), propagation.HeaderCarrier(header))

		got := trace.SpanContextFromContext(HTTPPropagator.Extract(t.Context(), propagation.HeaderCarrier(header)))
		if got.TraceID() != w3cSC.TraceID() || got.SpanID() != w3cSC.SpanID() {
			t.Errorf("HTTPPropagator.Extract = (%v, %v), want (%v, %v)", got.TraceID(), got.SpanID(), w3cSC.TraceID(), w3cSC.SpanID())
		}
	})

	t.Run("GRPCPropagator prefers traceparent over grpc-trace-bin", func(t *testing.T) {
		md := propagation.MapCarrier{}
		GRPCPropagator.Inject(trace.ContextWithRemoteSpanContext(t.Context(), legacySC), md)
		propagation.TraceContext{}.Inject(trace.ContextWithRemoteSpanContext(t.Context(), w3cSC), md)

		got := trace.SpanContextFromContext(GRPCPropagator.Extract(t.Context(), md))
		if got.TraceID() != w3cSC.TraceID() || got.SpanID() != w3cSC.SpanID() {
			t.Errorf("GRPCPropagator.Extract = (%v, %v), want (%v, %v)", got.TraceID(), got.SpanID(), w3cSC.TraceID(), w3cSC.SpanID())
		}
	})
}

func TestIsGRPCContentType(t *testing.T) {
	tests := []struct {
		ct   string
		want bool
	}{
		{"application/grpc", true},
		{"application/grpc+proto", true},
		{"application/grpc; charset=utf-8", true},
		{" APPLICATION/GRPC+JSON ", true},
		{"application/grpc-web", false},
		{"application/json", false},
		{"text/plain", false},
		{"", false},
	}
	for _, tc := range tests {
		if got := IsGRPCContentType(tc.ct); got != tc.want {
			t.Errorf("IsGRPCContentType(%q) = %v, want %v", tc.ct, got, tc.want)
		}
	}
}

func TestRelayPropagator_GRPCTraceBinBase64RoundTrip(t *testing.T) {
	sc := mustSpanContext(t, "4bf92f3577b34da6a3ce929d0e0e4736", "00f067aa0ba902b7", true)
	ctx := trace.ContextWithRemoteSpanContext(t.Context(), sc)

	header := http.Header{"Content-Type": []string{"application/grpc+proto"}}
	RelayPropagator.Inject(ctx, propagation.HeaderCarrier(header))

	rawB64 := header.Get("grpc-trace-bin")
	if rawB64 == "" {
		t.Fatal("RelayPropagator.Inject did not set grpc-trace-bin for gRPC request")
	}
	decoded, err := base64.RawStdEncoding.DecodeString(rawB64)
	if err != nil {
		t.Fatalf("grpc-trace-bin %q is not valid unpadded base64: %v", rawB64, err)
	}
	if len(decoded) != 29 || decoded[0] != 0 || decoded[1] != 0 {
		t.Fatalf("decoded grpc-trace-bin has unexpected format (len=%d, prefix=%x)", len(decoded), decoded[:min(2, len(decoded))])
	}

	// Extract from unpadded base64 grpc-trace-bin alone.
	unpaddedOnly := http.Header{"Grpc-Trace-Bin": []string{rawB64}}
	got := trace.SpanContextFromContext(RelayPropagator.Extract(t.Context(), propagation.HeaderCarrier(unpaddedOnly)))
	if got.TraceID() != sc.TraceID() || got.SpanID() != sc.SpanID() || !got.IsSampled() || !got.IsRemote() {
		t.Errorf("unpadded Extract = %+v, want TraceID=%v SpanID=%v Sampled=true Remote=true", got, sc.TraceID(), sc.SpanID())
	}

	// Extract from padded base64 grpc-trace-bin alone.
	paddedOnly := http.Header{"Grpc-Trace-Bin": []string{base64.StdEncoding.EncodeToString(decoded)}}
	got = trace.SpanContextFromContext(RelayPropagator.Extract(t.Context(), propagation.HeaderCarrier(paddedOnly)))
	if got.TraceID() != sc.TraceID() || got.SpanID() != sc.SpanID() || !got.IsSampled() {
		t.Errorf("padded Extract = %+v, want TraceID=%v SpanID=%v Sampled=true", got, sc.TraceID(), sc.SpanID())
	}

	// Invalid base64 is safely ignored without failing extraction.
	invalidOnly := http.Header{"Grpc-Trace-Bin": []string{"!!!not-base64!!!"}}
	if got := trace.SpanContextFromContext(RelayPropagator.Extract(t.Context(), propagation.HeaderCarrier(invalidOnly))); got.IsValid() {
		t.Errorf("invalid base64 unexpectedly extracted valid SpanContext: %+v", got)
	}
}

func TestRelayPropagator_Precedence(t *testing.T) {
	ts, err := trace.ParseTraceState("vendor=abc")
	if err != nil {
		t.Fatalf("ParseTraceState() failed: %v", err)
	}
	w3cSC := mustSpanContext(t, "11111111111111111111111111111111", "1111111111111111", true).WithTraceState(ts)
	binSC := mustSpanContext(t, "22222222222222222222222222222222", "2222222222222222", true)
	b3SC := mustSpanContext(t, "33333333333333333333333333333333", "3333333333333333", true)

	// Build a carrier containing all three formats with distinct IDs.
	binHeader := http.Header{"Content-Type": []string{"application/grpc"}}
	RelayPropagator.Inject(trace.ContextWithRemoteSpanContext(t.Context(), binSC), propagation.HeaderCarrier(binHeader))

	header := http.Header{}
	HTTPPropagator.Inject(trace.ContextWithRemoteSpanContext(t.Context(), b3SC), propagation.HeaderCarrier(header))
	header.Set("Grpc-Trace-Bin", binHeader.Get("Grpc-Trace-Bin"))
	propagation.TraceContext{}.Inject(trace.ContextWithRemoteSpanContext(t.Context(), w3cSC), propagation.HeaderCarrier(header))

	// traceparent > grpc-trace-bin > B3 (and preserves tracestate).
	got := trace.SpanContextFromContext(RelayPropagator.Extract(t.Context(), propagation.HeaderCarrier(header)))
	if got.TraceID() != w3cSC.TraceID() || got.SpanID() != w3cSC.SpanID() || got.TraceState().String() != "vendor=abc" {
		t.Errorf("all-three Extract = (%v, %v, %q), want (%v, %v, %q)",
			got.TraceID(), got.SpanID(), got.TraceState().String(), w3cSC.TraceID(), w3cSC.SpanID(), "vendor=abc")
	}

	// Without traceparent, grpc-trace-bin > B3.
	header.Del("Traceparent")
	got = trace.SpanContextFromContext(RelayPropagator.Extract(t.Context(), propagation.HeaderCarrier(header)))
	if got.TraceID() != binSC.TraceID() || got.SpanID() != binSC.SpanID() {
		t.Errorf("bin-vs-b3 Extract = (%v, %v), want (%v, %v)", got.TraceID(), got.SpanID(), binSC.TraceID(), binSC.SpanID())
	}
}

func TestRelayPropagator_ConditionalGRPCBinAndNoopGuard(t *testing.T) {
	sc := mustSpanContext(t, "4bf92f3577b34da6a3ce929d0e0e4736", "00f067aa0ba902b7", true)
	ctx := trace.ContextWithRemoteSpanContext(t.Context(), sc)

	t.Run("plain HTTP does not inject grpc-trace-bin", func(t *testing.T) {
		header := http.Header{"Content-Type": []string{"application/json"}}
		RelayPropagator.Inject(ctx, propagation.HeaderCarrier(header))
		if header.Get("traceparent") == "" {
			t.Error("expected traceparent to be set")
		}
		if got := header.Get("grpc-trace-bin"); got != "" {
			t.Errorf("plain HTTP request unexpectedly got grpc-trace-bin=%q", got)
		}
	})

	t.Run("existing grpc-trace-bin is rewritten even without gRPC content-type", func(t *testing.T) {
		header := http.Header{"Grpc-Trace-Bin": []string{"stale"}}
		RelayPropagator.Inject(ctx, propagation.HeaderCarrier(header))
		got := trace.SpanContextFromContext(RelayPropagator.Extract(t.Context(), propagation.HeaderCarrier(http.Header{
			"Grpc-Trace-Bin": []string{header.Get("Grpc-Trace-Bin")},
		})))
		if got.TraceID() != sc.TraceID() || got.SpanID() != sc.SpanID() {
			t.Errorf("rewritten grpc-trace-bin decoded to (%v, %v), want (%v, %v)", got.TraceID(), got.SpanID(), sc.TraceID(), sc.SpanID())
		}
	})

	t.Run("invalid SpanContext is a complete no-op", func(t *testing.T) {
		header := http.Header{"Content-Type": []string{"application/grpc"}}
		RelayPropagator.Inject(t.Context(), propagation.HeaderCarrier(header))
		if len(header) != 1 || header.Get("X-B3-Sampled") != "" || header.Get("traceparent") != "" || header.Get("grpc-trace-bin") != "" {
			t.Errorf("Inject with invalid SpanContext mutated headers: %v", header)
		}
	})

	t.Run("stale single-header b3 is cleared on inject", func(t *testing.T) {
		header := http.Header{
			"B3":                []string{"aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa-bbbbbbbbbbbbbbbb-1"},
			"X-B3-Parentspanid": []string{"cccccccccccccccc"},
		}
		RelayPropagator.Inject(ctx, propagation.HeaderCarrier(header))
		if got := header.Get("b3"); got != "" {
			t.Errorf("stale single-header b3 was not deleted: %q", got)
		}
		if got := header.Get("X-B3-ParentSpanId"); got != "" {
			t.Errorf("stale X-B3-ParentSpanId was not deleted: %q", got)
		}
		// Even stripping traceparent, B3 extraction must see the updated SpanID.
		header.Del("Traceparent")
		got := trace.SpanContextFromContext(RelayPropagator.Extract(t.Context(), propagation.HeaderCarrier(header)))
		if got.TraceID() != sc.TraceID() || got.SpanID() != sc.SpanID() {
			t.Errorf("B3 after Inject extracted (%v, %v), want (%v, %v)", got.TraceID(), got.SpanID(), sc.TraceID(), sc.SpanID())
		}
	})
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

type fakeDetector struct {
	res *resource.Resource
	err error
}

func (d fakeDetector) Detect(context.Context) (*resource.Resource, error) {
	return d.res, d.err
}

func TestInitTracerProvider_ResourceErrorLogLevel(t *testing.T) {
	const otherSchemaURL = "https://opentelemetry.io/schemas/0.0.1"
	attr := attribute.String("cloud.provider", "gcp")

	tests := []struct {
		name     string
		detector fakeDetector
		want     string
	}{
		{
			name:     "schema_conflict",
			detector: fakeDetector{res: resource.NewWithAttributes(otherSchemaURL, attr)},
			want:     "level=DEBUG",
		},
		{
			name:     "partial_resource",
			detector: fakeDetector{res: resource.NewSchemaless(attr), err: resource.ErrPartialResource},
			want:     "level=WARN",
		},
		{
			name:     "schema_conflict_and_partial_resource",
			detector: fakeDetector{res: resource.NewWithAttributes(otherSchemaURL, attr), err: resource.ErrPartialResource},
			want:     "level=WARN",
		},
	}
	for _, tc := range tests {
		t.Run(tc.name, func(t *testing.T) {
			prevTP := otel.GetTracerProvider()
			prevLogger := slog.Default()
			t.Cleanup(func() {
				otel.SetTracerProvider(prevTP)
				slog.SetDefault(prevLogger)
			})
			var logs bytes.Buffer
			slog.SetDefault(slog.New(slog.NewTextHandler(&logs, &slog.HandlerOptions{Level: slog.LevelDebug})))

			exporter := tracetest.NewInMemoryExporter()
			tp := initTracerProvider(t.Context(), exporter, "test-service", 1.0, []resource.Detector{tc.detector})
			_, span := tp.Tracer("test").Start(t.Context(), "test-span")
			span.End()
			if err := tp.ForceFlush(t.Context()); err != nil {
				t.Fatalf("ForceFlush() failed: %v", err)
			}

			if got := logs.String(); !strings.Contains(got, tc.want) {
				t.Errorf("logs = %q, want substring %q", got, tc.want)
			}
			if got, ok := exporter.GetSpans()[0].Resource.Set().Value(attr.Key); !ok || got != attr.Value {
				t.Errorf("resource[%q] = %v, want %v", attr.Key, got, attr.Value)
			}
		})
	}
}
