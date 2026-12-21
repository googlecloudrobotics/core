package main

import (
	"context"
	"errors"
	"fmt"
	"io"
	"net"
	"net/http"
	"net/http/httptest"
	"net/http/httputil"
	"net/url"
	"strconv"
	"strings"
	"sync"
	"sync/atomic"
	"testing"
	"time"

	"github.com/googlecloudrobotics/core/src/go/cmd/http-relay-client/client"
	"github.com/googlecloudrobotics/core/src/go/cmd/http-relay-server/server"
	"github.com/googlecloudrobotics/core/src/go/pkg/httprelay"
	"github.com/googlecloudrobotics/core/src/go/pkg/telemetry"
	rt "github.com/googlecloudrobotics/core/src/go/tests/relay"
	"go.opentelemetry.io/contrib/instrumentation/google.golang.org/grpc/otelgrpc"
	ocprop "go.opentelemetry.io/contrib/propagators/opencensus"
	"go.opentelemetry.io/otel/attribute"
	otelcodes "go.opentelemetry.io/otel/codes"
	"go.opentelemetry.io/otel/propagation"
	sdktrace "go.opentelemetry.io/otel/sdk/trace"
	"go.opentelemetry.io/otel/sdk/trace/tracetest"
	"go.opentelemetry.io/otel/trace"
	"go.opentelemetry.io/otel/trace/noop"
	"google.golang.org/grpc"
	grpccodes "google.golang.org/grpc/codes"
	"google.golang.org/grpc/credentials/insecure"
	"google.golang.org/grpc/metadata"
	"google.golang.org/grpc/status"
	"k8s.io/apimachinery/pkg/util/wait"
)

const (
	numServerStreamedMessages = 5
)

type testServer struct {
	rt.UnimplementedTestServiceServer
	unaryErr error
}

func (s *testServer) Unary(ctx context.Context, req *rt.StringMessage) (*rt.StringMessage, error) {
	if s.unaryErr != nil {
		return nil, s.unaryErr
	}
	return &rt.StringMessage{Value: "Echo: " + req.Value}, nil
}

func (s *testServer) ClientStream(stream rt.TestService_ClientStreamServer) error {
	var received []string
	for {
		in, err := stream.Recv()
		if err == io.EOF {
			break
		}
		if err != nil {
			return err
		}
		received = append(received, in.Value)
	}
	respVal := fmt.Sprintf("Echo: %v", received)
	return stream.SendAndClose(&rt.StringMessage{Value: respVal})
}

func (s *testServer) ServerStream(req *rt.StringMessage, stream rt.TestService_ServerStreamServer) error {
	for i := 0; i < numServerStreamedMessages; i++ {
		respVal := fmt.Sprintf("Echo %d: %s", i, req.Value)
		if err := stream.Send(&rt.StringMessage{Value: respVal}); err != nil {
			return err
		}
	}
	return nil
}

func (s *testServer) BiDiStream(stream rt.TestService_BiDiStreamServer) error {
	for {
		in, err := stream.Recv()
		if err == io.EOF {
			return nil
		}
		if err != nil {
			return err
		}
		respVal := fmt.Sprintf("Echo: %s", in.Value)
		if err = stream.Send(&rt.StringMessage{Value: respVal}); err != nil {
			return err
		}
	}
}

func mustInitRelay(t *testing.T) (*rt.RelayEnv, net.Listener) {
	t.Helper()

	config := client.DefaultClientConfig()
	config.RelayScheme = "http"
	config.BackendScheme = "http"
	config.DisableAuthForRemote = true
	config.ForceHttp2 = true // Enable HTTP/2 for gRPC
	config.NumPendingRequests = 5

	env, lis, cleanup := rt.SetupRelay(t, config)
	t.Cleanup(cleanup)

	return env, lis
}

func TestUnaryOverRelay(t *testing.T) {
	relayEnv, lis := mustInitRelay(t)
	defer lis.Close()

	grpcServer := grpc.NewServer()
	rt.RegisterTestServiceServer(grpcServer, &testServer{})
	go func() {
		grpcServer.Serve(lis)
	}()
	defer grpcServer.Stop()

	rt.WaitForClient(t, relayEnv.RelayPort, "server_name")

	conn, err := grpc.Dial(fmt.Sprintf("127.0.0.1:%d", relayEnv.RelayPort), grpc.WithInsecure())
	if err != nil {
		t.Fatalf("Failed to create client connection: %v", err)
	}
	defer conn.Close()

	grpcClient := rt.NewTestServiceClient(conn)
	ctx := metadata.AppendToOutgoingContext(t.Context(), "x-server-name", "server_name")
	ctx, cancel := context.WithTimeout(ctx, 10*time.Second)
	defer cancel()

	reqVal := "hello"
	t.Logf("Calling Unary with %q", reqVal)
	resp, err := grpcClient.Unary(ctx, &rt.StringMessage{Value: reqVal})
	if err != nil {
		t.Fatalf("failed to call Unary: %v", err)
	}

	t.Logf("Received: %q", resp.Value)
	if want := "Echo: " + reqVal; resp.Value != want {
		t.Errorf("got %q, want %q", resp.Value, want)
	}
}

func TestServerStreamingOverRelay(t *testing.T) {
	relayEnv, lis := mustInitRelay(t)
	defer lis.Close()

	grpcServer := grpc.NewServer()
	rt.RegisterTestServiceServer(grpcServer, &testServer{})
	go func() {
		grpcServer.Serve(lis)
	}()
	defer grpcServer.Stop()

	rt.WaitForClient(t, relayEnv.RelayPort, "server_name")

	relayAddr := fmt.Sprintf("127.0.0.1:%d", relayEnv.RelayPort)
	conn, err := grpc.Dial(relayAddr, grpc.WithInsecure())
	if err != nil {
		t.Fatalf("Failed to create client connection: %v", err)
	}
	defer conn.Close()

	grpcClient := rt.NewTestServiceClient(conn)
	ctx := metadata.AppendToOutgoingContext(t.Context(), "x-server-name", "server_name")
	ctx, cancel := context.WithTimeout(ctx, 10*time.Second)
	defer cancel()

	reqVal := "hello"
	t.Logf("Calling ServerStream with %q", reqVal)
	stream, err := grpcClient.ServerStream(ctx, &rt.StringMessage{Value: reqVal})
	if err != nil {
		t.Fatalf("failed to call ServerStream: %v", err)
	}

	for i := 0; i < numServerStreamedMessages; i++ {
		resp, err := stream.Recv()
		if err != nil {
			t.Fatalf("failed to recv: %v", err)
		}
		t.Logf("Received: %q", resp.Value)
		if want := fmt.Sprintf("Echo %d: %s", i, reqVal); resp.Value != want {
			t.Errorf("got %q, want %q", resp.Value, want)
		}
	}
	if _, err = stream.Recv(); err != io.EOF {
		t.Errorf("expected EOF, got %v", err)
	}
}

func TestClientStreamingOverRelay(t *testing.T) {
	relayEnv, lis := mustInitRelay(t)
	defer lis.Close()

	grpcServer := grpc.NewServer()
	rt.RegisterTestServiceServer(grpcServer, &testServer{})
	go func() {
		grpcServer.Serve(lis)
	}()
	defer grpcServer.Stop()

	rt.WaitForClient(t, relayEnv.RelayPort, "server_name")

	relayAddr := fmt.Sprintf("127.0.0.1:%d", relayEnv.RelayPort)
	conn, err := grpc.Dial(relayAddr, grpc.WithInsecure())
	if err != nil {
		t.Fatalf("Failed to create client connection: %v", err)
	}
	defer conn.Close()

	grpcClient := rt.NewTestServiceClient(conn)
	ctx := metadata.AppendToOutgoingContext(t.Context(), "x-server-name", "server_name")
	ctx, cancel := context.WithTimeout(ctx, 10*time.Second)
	defer cancel()

	stream, err := grpcClient.ClientStream(ctx)
	if err != nil {
		t.Fatalf("failed to call ClientStream: %v", err)
	}

	messages := []string{"hello", "world", "client", "streaming"}
	for _, msg := range messages {
		t.Logf("Sending: %q", msg)
		if err := stream.Send(&rt.StringMessage{Value: msg}); err != nil {
			t.Fatalf("failed to send: %v", err)
		}
	}

	resp, err := stream.CloseAndRecv()
	if err != nil {
		t.Fatalf("failed to CloseAndRecv: %v", err)
	}

	t.Logf("Received: %q", resp.Value)
	if want := fmt.Sprintf("Echo: %v", messages); resp.Value != want {
		t.Errorf("got %q, want %q", resp.Value, want)
	}
}

func TestBiDiStreamingOverRelay(t *testing.T) {
	relayEnv, lis := mustInitRelay(t)
	defer lis.Close()

	grpcServer := grpc.NewServer()
	rt.RegisterTestServiceServer(grpcServer, &testServer{})
	go func() {
		grpcServer.Serve(lis)
	}()
	defer grpcServer.Stop()

	rt.WaitForClient(t, relayEnv.RelayPort, "server_name")

	relayAddr := fmt.Sprint("127.0.0.1:", relayEnv.RelayPort)
	conn, err := grpc.Dial(relayAddr, grpc.WithInsecure())
	if err != nil {
		t.Fatalf("Failed to create client connection: %v", err)
	}
	defer conn.Close()

	grpcClient := rt.NewTestServiceClient(conn)

	ctx := metadata.AppendToOutgoingContext(t.Context(), "x-server-name", "server_name")
	ctx, cancel := context.WithTimeout(ctx, 10*time.Second)
	defer cancel()

	stream, err := grpcClient.BiDiStream(ctx)
	if err != nil {
		t.Fatalf("failed to call BiDiStream: %v", err)
	}

	messages := []string{"hello", "world", "bidi", "streaming", "test"}

	var wg sync.WaitGroup
	wg.Go(func() {
		for _, msg := range messages {
			t.Logf("Sending: %q", msg)
			if err := stream.Send(&rt.StringMessage{Value: msg}); err != nil {
				t.Errorf("failed to send: %v", err)
				return
			}
		}
		if err := stream.CloseSend(); err != nil {
			t.Errorf("failed to CloseSend: %v", err)
		}
	})
	wg.Go(func() {
		for i, wantMsg := range messages {
			resp, err := stream.Recv()
			if err != nil {
				t.Errorf("failed to recv: %v", err)
				return
			}
			t.Logf("Received: %q", resp.Value)
			if want := fmt.Sprintf("Echo: %s", wantMsg); resp.Value != want {
				t.Errorf("got %q, want %q at index %d", resp.Value, want, i)
			}
		}
		if _, err := stream.Recv(); err != io.EOF {
			t.Errorf("expected EOF, got %v", err)
		}
	})
	wg.Wait()
}

const (
	unaryMethodPath        = "/googlecloudrobotics.http_relay.tests.relay.TestService/Unary"
	serverStreamMethodPath = "/googlecloudrobotics.http_relay.tests.relay.TestService/ServerStream"
)

func newTestTracerProvider(t *testing.T, sampler sdktrace.Sampler) (*sdktrace.TracerProvider, *tracetest.InMemoryExporter) {
	t.Helper()
	exp := tracetest.NewInMemoryExporter()
	tp := sdktrace.NewTracerProvider(
		sdktrace.WithSyncer(exp),
		sdktrace.WithSampler(sampler),
	)
	t.Cleanup(func() { _ = tp.Shutdown(context.Background()) })
	return tp, exp
}

func waitForSpan(t *testing.T, tp *sdktrace.TracerProvider, exp *tracetest.InMemoryExporter, match func(tracetest.SpanStub) bool, desc string) tracetest.SpanStub {
	t.Helper()
	deadline := time.Now().Add(5 * time.Second)
	for {
		_ = tp.ForceFlush(t.Context())
		for _, sp := range exp.GetSpans() {
			if match(sp) {
				return sp
			}
		}
		if time.Now().After(deadline) {
			t.Fatalf("timed out waiting for span (%s); recorded: %v", desc, spanNames(exp.GetSpans()))
		}
		time.Sleep(10 * time.Millisecond)
	}
}

func spanNames(spans tracetest.SpanStubs) []string {
	out := make([]string, 0, len(spans))
	for _, s := range spans {
		out = append(out, fmt.Sprintf("%s[trace=%s span=%s parent=%s]",
			s.Name, s.SpanContext.TraceID(), s.SpanContext.SpanID(), s.Parent.SpanID()))
	}
	return out
}

func setupTracedGRPCRelay(
	t *testing.T,
	relayServerTP trace.TracerProvider,
	relayClientTP trace.TracerProvider,
	backendTP trace.TracerProvider,
	backendProp propagation.TextMapPropagator,
	srv *testServer,
) *rt.RelayEnv {
	t.Helper()

	cfg := client.DefaultClientConfig()
	cfg.RelayScheme = "http"
	cfg.BackendScheme = "http"
	cfg.DisableAuthForRemote = true
	cfg.ForceHttp2 = true
	cfg.NumPendingRequests = 5
	cfg.TracerProvider = relayClientTP

	srvCfg := server.Config{
		BlockSize:      10 * 1024,
		TracerProvider: relayServerTP,
	}

	env, lis, cleanup := rt.SetupRelayWithServerConfig(t, srvCfg, cfg)
	t.Cleanup(cleanup)

	grpcServer := grpc.NewServer(
		grpc.StatsHandler(otelgrpc.NewServerHandler(
			otelgrpc.WithTracerProvider(backendTP),
			otelgrpc.WithPropagators(backendProp),
		)),
	)
	rt.RegisterTestServiceServer(grpcServer, srv)
	go grpcServer.Serve(lis)
	t.Cleanup(grpcServer.Stop)

	rt.WaitForClient(t, env.RelayPort, "server_name")
	return env
}

// TestGRPCTracingPropagationModes verifies end-to-end 4-hop span nesting
// across user gRPC client -> http-relay-server -> http-relay-client -> backend
// gRPC server for W3C traceparent, OpenCensus grpc-trace-bin (base64 on the
// HTTP/2 wire), and dual propagation.
func TestGRPCTracingPropagationModes(t *testing.T) {
	tests := []struct {
		name string
		prop propagation.TextMapPropagator
	}{
		{name: "W3C traceparent only", prop: propagation.TraceContext{}},
		{name: "OpenCensus grpc-trace-bin only", prop: ocprop.Binary{}},
		{name: "Dual GRPCPropagator", prop: telemetry.GRPCPropagator},
	}

	for _, tc := range tests {
		t.Run(tc.name, func(t *testing.T) {
			clientTP, clientExp := newTestTracerProvider(t, sdktrace.AlwaysSample())
			relayServerTP, relayServerExp := newTestTracerProvider(t, sdktrace.ParentBased(sdktrace.NeverSample()))
			relayClientTP, relayClientExp := newTestTracerProvider(t, sdktrace.ParentBased(sdktrace.NeverSample()))
			backendTP, backendExp := newTestTracerProvider(t, sdktrace.ParentBased(sdktrace.NeverSample()))

			env := setupTracedGRPCRelay(t, relayServerTP, relayClientTP, backendTP, tc.prop, &testServer{})

			conn, err := grpc.Dial(
				fmt.Sprintf("127.0.0.1:%d", env.RelayPort),
				grpc.WithInsecure(),
				grpc.WithStatsHandler(otelgrpc.NewClientHandler(
					otelgrpc.WithTracerProvider(clientTP),
					otelgrpc.WithPropagators(tc.prop),
				)),
			)
			if err != nil {
				t.Fatalf("grpc.Dial() failed: %v", err)
			}
			defer conn.Close()

			grpcClient := rt.NewTestServiceClient(conn)
			ctx := metadata.AppendToOutgoingContext(t.Context(), "x-server-name", "server_name")
			ctx, cancel := context.WithTimeout(ctx, 10*time.Second)
			defer cancel()

			if _, err := grpcClient.Unary(ctx, &rt.StringMessage{Value: "ping"}); err != nil {
				t.Fatalf("Unary() failed: %v", err)
			}

			callerSpan := waitForSpan(t, clientTP, clientExp, func(sp tracetest.SpanStub) bool {
				return sp.SpanKind == trace.SpanKindClient
			}, "client gRPC span")
			traceID := callerSpan.SpanContext.TraceID()

			rsOtelSpan := waitForSpan(t, relayServerTP, relayServerExp, func(sp tracetest.SpanStub) bool {
				return sp.Name == unaryMethodPath && sp.SpanKind == trace.SpanKindServer
			}, "http-relay-server otelhttp span")
			rsUserSpan := waitForSpan(t, relayServerTP, relayServerExp, func(sp tracetest.SpanStub) bool {
				return sp.Name == "Received user client request "+unaryMethodPath
			}, "http-relay-server userClientRequest span")

			rcRecvSpan := waitForSpan(t, relayClientTP, relayClientExp, func(sp tracetest.SpanStub) bool {
				return sp.Name == "Recv."+unaryMethodPath
			}, "http-relay-client Recv span")
			rcClientSpan := waitForSpan(t, relayClientTP, relayClientExp, func(sp tracetest.SpanStub) bool {
				return sp.Name == unaryMethodPath && sp.SpanKind == trace.SpanKindClient
			}, "http-relay-client otelhttp client span")

			backendSpan := waitForSpan(t, backendTP, backendExp, func(sp tracetest.SpanStub) bool {
				return sp.SpanKind == trace.SpanKindServer
			}, "backend gRPC server span")

			// Verify full 4-hop TraceID and ParentSpanID chain.
			if rsOtelSpan.SpanContext.TraceID() != traceID || rsOtelSpan.Parent.SpanID() != callerSpan.SpanContext.SpanID() {
				t.Errorf("relay-server otelhttp span (%s, parent=%s), want trace=%s parent=%s",
					rsOtelSpan.SpanContext.TraceID(), rsOtelSpan.Parent.SpanID(), traceID, callerSpan.SpanContext.SpanID())
			}
			if rsUserSpan.SpanContext.TraceID() != traceID || rsUserSpan.Parent.SpanID() != rsOtelSpan.SpanContext.SpanID() {
				t.Errorf("relay-server user span (%s, parent=%s), want trace=%s parent=%s",
					rsUserSpan.SpanContext.TraceID(), rsUserSpan.Parent.SpanID(), traceID, rsOtelSpan.SpanContext.SpanID())
			}
			if rcRecvSpan.SpanContext.TraceID() != traceID || rcRecvSpan.Parent.SpanID() != rsUserSpan.SpanContext.SpanID() {
				t.Errorf("relay-client Recv span (%s, parent=%s), want trace=%s parent=%s",
					rcRecvSpan.SpanContext.TraceID(), rcRecvSpan.Parent.SpanID(), traceID, rsUserSpan.SpanContext.SpanID())
			}
			if rcClientSpan.SpanContext.TraceID() != traceID || rcClientSpan.Parent.SpanID() != rcRecvSpan.SpanContext.SpanID() {
				t.Errorf("relay-client otelhttp span (%s, parent=%s), want trace=%s parent=%s",
					rcClientSpan.SpanContext.TraceID(), rcClientSpan.Parent.SpanID(), traceID, rcRecvSpan.SpanContext.SpanID())
			}
			// Crucial for dual propagation: backend must parent under http-relay-client's
			// client span, not the original caller's stale grpc-trace-bin SpanID.
			if backendSpan.SpanContext.TraceID() != traceID || backendSpan.Parent.SpanID() != rcClientSpan.SpanContext.SpanID() {
				t.Errorf("backend gRPC span (%s, parent=%s), want trace=%s parent=%s (relay-client span)",
					backendSpan.SpanContext.TraceID(), backendSpan.Parent.SpanID(), traceID, rcClientSpan.SpanContext.SpanID())
			}
		})
	}
}

// TestGRPCTracingMultiplexedConnectionIsolation verifies that multiple gRPC
// RPCs over a single HTTP/2 connection keep independent trace IDs and sampling
// decisions, and that neither HTTP/2 PRI * preface spans nor /server/* polling
// spans are recorded.
func TestGRPCTracingMultiplexedConnectionIsolation(t *testing.T) {
	clientTP, clientExp := newTestTracerProvider(t, sdktrace.ParentBased(sdktrace.NeverSample()))
	relayServerTP, relayServerExp := newTestTracerProvider(t, sdktrace.ParentBased(sdktrace.NeverSample()))
	relayClientTP, relayClientExp := newTestTracerProvider(t, sdktrace.ParentBased(sdktrace.NeverSample()))
	backendTP, backendExp := newTestTracerProvider(t, sdktrace.ParentBased(sdktrace.NeverSample()))

	env := setupTracedGRPCRelay(t, relayServerTP, relayClientTP, backendTP, telemetry.GRPCPropagator, &testServer{})

	conn, err := grpc.Dial(
		fmt.Sprintf("127.0.0.1:%d", env.RelayPort),
		grpc.WithInsecure(),
		grpc.WithStatsHandler(otelgrpc.NewClientHandler(
			otelgrpc.WithTracerProvider(clientTP),
			otelgrpc.WithPropagators(telemetry.GRPCPropagator),
		)),
	)
	if err != nil {
		t.Fatalf("grpc.Dial() failed: %v", err)
	}
	defer conn.Close()

	grpcClient := rt.NewTestServiceClient(conn)

	mustRemoteCtx := func(tidHex, sidHex string, sampled bool) context.Context {
		t.Helper()
		tid, err := trace.TraceIDFromHex(tidHex)
		if err != nil {
			t.Fatal(err)
		}
		sid, err := trace.SpanIDFromHex(sidHex)
		if err != nil {
			t.Fatal(err)
		}
		var flags trace.TraceFlags
		if sampled {
			flags = trace.FlagsSampled
		}
		sc := trace.NewSpanContext(trace.SpanContextConfig{
			TraceID:    tid,
			SpanID:     sid,
			TraceFlags: flags,
			Remote:     true,
		})
		ctx := trace.ContextWithRemoteSpanContext(t.Context(), sc)
		return metadata.AppendToOutgoingContext(ctx, "x-server-name", "server_name")
	}

	const (
		t1 = "11111111111111111111111111111111"
		t2 = "22222222222222222222222222222222"
		t3 = "33333333333333333333333333333333"
	)

	calls := []struct {
		tid     string
		sid     string
		sampled bool
	}{
		{t1, "aaaaaaaaaaaaaaaa", true},
		{t2, "bbbbbbbbbbbbbbbb", true},
		{t3, "cccccccccccccccc", false},
	}
	for _, call := range calls {
		ctx, cancel := context.WithTimeout(mustRemoteCtx(call.tid, call.sid, call.sampled), 10*time.Second)
		if _, err := grpcClient.Unary(ctx, &rt.StringMessage{Value: call.tid}); err != nil {
			cancel()
			t.Fatalf("Unary(%s) failed: %v", call.tid, err)
		}
		cancel()
	}

	// Wait for both sampled traces to flush through all hops.
	for _, tid := range []string{t1, t2} {
		waitForSpan(t, clientTP, clientExp, func(sp tracetest.SpanStub) bool {
			return sp.SpanContext.TraceID().String() == tid
		}, "client span "+tid)
		waitForSpan(t, relayServerTP, relayServerExp, func(sp tracetest.SpanStub) bool {
			return sp.Name == unaryMethodPath && sp.SpanContext.TraceID().String() == tid
		}, "relay-server span "+tid)
		waitForSpan(t, relayClientTP, relayClientExp, func(sp tracetest.SpanStub) bool {
			return sp.Name == "Recv."+unaryMethodPath && sp.SpanContext.TraceID().String() == tid
		}, "relay-client span "+tid)
		waitForSpan(t, backendTP, backendExp, func(sp tracetest.SpanStub) bool {
			return sp.SpanContext.TraceID().String() == tid
		}, "backend span "+tid)
	}

	// Verify no "*" preface span, no /server/* control spans, and no unsampled t3 spans.
	for hop, exp := range map[string]*tracetest.InMemoryExporter{
		"relay-server": relayServerExp,
		"relay-client": relayClientExp,
		"backend":      backendExp,
	} {
		for _, sp := range exp.GetSpans() {
			if sp.Name == "*" || sp.Name == "/server/request" || sp.Name == "/server/response" || sp.Name == "/server/requeststream" {
				t.Errorf("%s recorded unexpected span %q", hop, sp.Name)
			}
			if sp.SpanContext.TraceID().String() == t3 {
				t.Errorf("%s unexpectedly recorded unsampled trace %s (span %q)", hop, t3, sp.Name)
			}
		}
	}
}

// TestGRPCTracingRelayServerDisabledSkew verifies that when http-relay-server
// has tracing disabled (noop TracerProvider), incoming W3C traceparent,
// OpenCensus grpc-trace-bin, and B3 sampled headers still reach
// http-relay-client and the backend gRPC server intact.
func TestGRPCTracingRelayServerDisabledSkew(t *testing.T) {
	const (
		traceIDHex = "4bf92f3577b34da6a3ce929d0e0e4736"
		spanIDHex  = "00f067aa0ba902b7"
	)

	tests := []struct {
		name        string
		backendProp propagation.TextMapPropagator
		clientOpts  func(clientTP trace.TracerProvider) []grpc.DialOption
		extraMD     func(t *testing.T) []string
		wantTraceID string
	}{
		{
			name:        "W3C traceparent",
			backendProp: propagation.TraceContext{},
			extraMD: func(t *testing.T) []string {
				return []string{"traceparent", fmt.Sprintf("00-%s-%s-01", traceIDHex, spanIDHex)}
			},
			wantTraceID: traceIDHex,
		},
		{
			name:        "OpenCensus grpc-trace-bin",
			backendProp: ocprop.Binary{},
			clientOpts: func(clientTP trace.TracerProvider) []grpc.DialOption {
				return []grpc.DialOption{
					grpc.WithStatsHandler(otelgrpc.NewClientHandler(
						otelgrpc.WithTracerProvider(clientTP),
						otelgrpc.WithPropagators(ocprop.Binary{}),
					)),
				}
			},
		},
		{
			name:        "B3 sampled headers",
			backendProp: telemetry.GRPCPropagator,
			extraMD: func(t *testing.T) []string {
				return []string{
					"x-b3-traceid", traceIDHex,
					"x-b3-spanid", spanIDHex,
					"x-b3-sampled", "1",
				}
			},
			wantTraceID: traceIDHex,
		},
	}

	for _, tc := range tests {
		t.Run(tc.name, func(t *testing.T) {
			clientTP, clientExp := newTestTracerProvider(t, sdktrace.AlwaysSample())
			relayClientTP, relayClientExp := newTestTracerProvider(t, sdktrace.ParentBased(sdktrace.NeverSample()))
			backendTP, backendExp := newTestTracerProvider(t, sdktrace.ParentBased(sdktrace.NeverSample()))

			env := setupTracedGRPCRelay(t, noop.NewTracerProvider(), relayClientTP, backendTP, tc.backendProp, &testServer{})

			dialOpts := []grpc.DialOption{grpc.WithInsecure()}
			if tc.clientOpts != nil {
				dialOpts = append(dialOpts, tc.clientOpts(clientTP)...)
			}
			conn, err := grpc.Dial(fmt.Sprintf("127.0.0.1:%d", env.RelayPort), dialOpts...)
			if err != nil {
				t.Fatalf("grpc.Dial() failed: %v", err)
			}
			defer conn.Close()

			kv := []string{"x-server-name", "server_name"}
			if tc.extraMD != nil {
				kv = append(kv, tc.extraMD(t)...)
			}
			ctx, cancel := context.WithTimeout(metadata.AppendToOutgoingContext(t.Context(), kv...), 10*time.Second)
			defer cancel()

			if _, err := rt.NewTestServiceClient(conn).Unary(ctx, &rt.StringMessage{Value: "skew"}); err != nil {
				t.Fatalf("Unary() failed: %v", err)
			}

			wantTraceID := tc.wantTraceID
			if wantTraceID == "" {
				callerSpan := waitForSpan(t, clientTP, clientExp, func(sp tracetest.SpanStub) bool {
					return sp.SpanKind == trace.SpanKindClient
				}, "client span")
				wantTraceID = callerSpan.SpanContext.TraceID().String()
			}

			rcRecvSpan := waitForSpan(t, relayClientTP, relayClientExp, func(sp tracetest.SpanStub) bool {
				return sp.Name == "Recv."+unaryMethodPath
			}, "relay-client Recv span")
			rcClientSpan := waitForSpan(t, relayClientTP, relayClientExp, func(sp tracetest.SpanStub) bool {
				return sp.Name == unaryMethodPath && sp.SpanKind == trace.SpanKindClient
			}, "relay-client otelhttp client span")
			backendSpan := waitForSpan(t, backendTP, backendExp, func(sp tracetest.SpanStub) bool {
				return sp.SpanKind == trace.SpanKindServer
			}, "backend gRPC server span")

			if rcRecvSpan.SpanContext.TraceID().String() != wantTraceID {
				t.Errorf("relay-client Recv traceID = %s, want %s", rcRecvSpan.SpanContext.TraceID(), wantTraceID)
			}
			if backendSpan.SpanContext.TraceID().String() != wantTraceID || backendSpan.Parent.SpanID() != rcClientSpan.SpanContext.SpanID() {
				t.Errorf("backend span = (trace=%s, parent=%s), want (trace=%s, parent=%s)",
					backendSpan.SpanContext.TraceID(), backendSpan.Parent.SpanID(), wantTraceID, rcClientSpan.SpanContext.SpanID())
			}
		})
	}
}

// TestGRPCTracingServerStreamingAndErrorStatus verifies trace propagation and
// span lifecycle on server-streaming RPCs, and verifies non-zero gRPC error
// statuses are recorded on http-relay-server spans.
func TestGRPCTracingServerStreamingAndErrorStatus(t *testing.T) {
	t.Run("server streaming", func(t *testing.T) {
		clientTP, clientExp := newTestTracerProvider(t, sdktrace.AlwaysSample())
		relayServerTP, relayServerExp := newTestTracerProvider(t, sdktrace.ParentBased(sdktrace.NeverSample()))
		relayClientTP, relayClientExp := newTestTracerProvider(t, sdktrace.ParentBased(sdktrace.NeverSample()))
		backendTP, backendExp := newTestTracerProvider(t, sdktrace.ParentBased(sdktrace.NeverSample()))

		env := setupTracedGRPCRelay(t, relayServerTP, relayClientTP, backendTP, telemetry.GRPCPropagator, &testServer{})

		conn, err := grpc.Dial(
			fmt.Sprintf("127.0.0.1:%d", env.RelayPort),
			grpc.WithInsecure(),
			grpc.WithStatsHandler(otelgrpc.NewClientHandler(
				otelgrpc.WithTracerProvider(clientTP),
				otelgrpc.WithPropagators(telemetry.GRPCPropagator),
			)),
		)
		if err != nil {
			t.Fatalf("grpc.Dial() failed: %v", err)
		}
		defer conn.Close()

		ctx, cancel := context.WithTimeout(metadata.AppendToOutgoingContext(t.Context(), "x-server-name", "server_name"), 10*time.Second)
		defer cancel()

		stream, err := rt.NewTestServiceClient(conn).ServerStream(ctx, &rt.StringMessage{Value: "stream"})
		if err != nil {
			t.Fatalf("ServerStream() failed: %v", err)
		}
		for range numServerStreamedMessages {
			if _, err := stream.Recv(); err != nil {
				t.Fatalf("stream.Recv() failed: %v", err)
			}
		}
		if _, err := stream.Recv(); err != io.EOF {
			t.Fatalf("expected io.EOF, got %v", err)
		}

		callerSpan := waitForSpan(t, clientTP, clientExp, func(sp tracetest.SpanStub) bool {
			return sp.SpanKind == trace.SpanKindClient
		}, "client ServerStream span")
		traceID := callerSpan.SpanContext.TraceID()

		rcRecvSpan := waitForSpan(t, relayClientTP, relayClientExp, func(sp tracetest.SpanStub) bool {
			return sp.Name == "Recv."+serverStreamMethodPath
		}, "relay-client Recv span")
		rcFwdSpan := waitForSpan(t, relayClientTP, relayClientExp, func(sp tracetest.SpanStub) bool {
			return sp.Name == "Forwarding response to relay"
		}, "relay-client Forwarding span")
		rcClientSpan := waitForSpan(t, relayClientTP, relayClientExp, func(sp tracetest.SpanStub) bool {
			return sp.Name == serverStreamMethodPath && sp.SpanKind == trace.SpanKindClient
		}, "relay-client otelhttp client span")
		backendSpan := waitForSpan(t, backendTP, backendExp, func(sp tracetest.SpanStub) bool {
			return sp.SpanKind == trace.SpanKindServer
		}, "backend ServerStream span")
		waitForSpan(t, relayServerTP, relayServerExp, func(sp tracetest.SpanStub) bool {
			return sp.Name == serverStreamMethodPath && sp.SpanContext.TraceID() == traceID
		}, "relay-server ServerStream span")

		if rcFwdSpan.Parent.SpanID() != rcRecvSpan.SpanContext.SpanID() {
			t.Errorf("Forwarding span parent = %s, want Recv span %s", rcFwdSpan.Parent.SpanID(), rcRecvSpan.SpanContext.SpanID())
		}
		if rcClientSpan.Parent.SpanID() != rcRecvSpan.SpanContext.SpanID() {
			t.Errorf("relay-client otelhttp span parent = %s, want Recv span %s", rcClientSpan.Parent.SpanID(), rcRecvSpan.SpanContext.SpanID())
		}
		if backendSpan.SpanContext.TraceID() != traceID || backendSpan.Parent.SpanID() != rcClientSpan.SpanContext.SpanID() {
			t.Errorf("backend span = (trace=%s, parent=%s), want (trace=%s, parent=%s)",
				backendSpan.SpanContext.TraceID(), backendSpan.Parent.SpanID(), traceID, rcClientSpan.SpanContext.SpanID())
		}
	})

	t.Run("gRPC error status recorded on relay-server spans", func(t *testing.T) {
		clientTP, _ := newTestTracerProvider(t, sdktrace.AlwaysSample())
		relayServerTP, relayServerExp := newTestTracerProvider(t, sdktrace.ParentBased(sdktrace.NeverSample()))
		relayClientTP, _ := newTestTracerProvider(t, sdktrace.ParentBased(sdktrace.NeverSample()))
		backendTP, _ := newTestTracerProvider(t, sdktrace.ParentBased(sdktrace.NeverSample()))

		env := setupTracedGRPCRelay(t, relayServerTP, relayClientTP, backendTP, telemetry.GRPCPropagator, &testServer{
			unaryErr: status.Error(grpccodes.PermissionDenied, "access denied"),
		})

		conn, err := grpc.Dial(
			fmt.Sprintf("127.0.0.1:%d", env.RelayPort),
			grpc.WithInsecure(),
			grpc.WithStatsHandler(otelgrpc.NewClientHandler(
				otelgrpc.WithTracerProvider(clientTP),
				otelgrpc.WithPropagators(telemetry.GRPCPropagator),
			)),
		)
		if err != nil {
			t.Fatalf("grpc.Dial() failed: %v", err)
		}
		defer conn.Close()

		ctx, cancel := context.WithTimeout(metadata.AppendToOutgoingContext(t.Context(), "x-server-name", "server_name"), 10*time.Second)
		defer cancel()

		_, err = rt.NewTestServiceClient(conn).Unary(ctx, &rt.StringMessage{Value: "denied"})
		if status.Code(err) != grpccodes.PermissionDenied {
			t.Fatalf("Unary() error = %v, want PermissionDenied", err)
		}

		for _, spanName := range []string{unaryMethodPath, "Received user client request " + unaryMethodPath} {
			sp := waitForSpan(t, relayServerTP, relayServerExp, func(s tracetest.SpanStub) bool {
				return s.Name == spanName
			}, spanName)
			if sp.Status.Code != otelcodes.Error || sp.Status.Description != "access denied" {
				t.Errorf("span %q status = (%v, %q), want (Error, %q)", spanName, sp.Status.Code, sp.Status.Description, "access denied")
			}
			var gotCode int64 = -1
			for _, a := range sp.Attributes {
				if a.Key == attribute.Key("rpc.grpc.status_code") {
					gotCode = a.Value.AsInt64()
				}
			}
			if gotCode != int64(grpccodes.PermissionDenied) {
				t.Errorf("span %q rpc.grpc.status_code = %d, want %d", spanName, gotCode, grpccodes.PermissionDenied)
			}
		}
	})
}

const tunnelTestServerName = "server_name"

// newHTTPClient returns an isolated HTTP client that bypasses environment proxy
// settings and closes idle connections when the test ends.
func newHTTPClient(t *testing.T) *http.Client {
	t.Helper()
	c := &http.Client{Transport: &http.Transport{}}
	t.Cleanup(c.CloseIdleConnections)
	return c
}

// startRelayServer runs a relay server on a loopback port until ctx is
// cancelled and waits for it to stop during cleanup.
func startRelayServer(ctx context.Context, t *testing.T, cfg server.Config) (*server.Server, string, <-chan struct{}) {
	t.Helper()
	ln, err := net.Listen("tcp", "127.0.0.1:0")
	if err != nil {
		t.Fatalf("net.Listen() failed: %v", err)
	}
	srv := server.NewServer(cfg)
	srvCtx, cancel := context.WithCancel(ctx)
	stopped := make(chan struct{})
	go func() {
		defer close(stopped)
		srv.StartOnListener(srvCtx, ln)
	}()
	t.Cleanup(func() {
		cancel()
		<-stopped
	})
	return srv, ln.Addr().String(), stopped
}

// startRelayClient runs a relay client until the test ends and waits for it to
// exit during cleanup.
func startRelayClient(t *testing.T, cfg client.ClientConfig) {
	t.Helper()
	ctx, cancel := context.WithCancel(t.Context())
	var wg sync.WaitGroup
	wg.Go(func() {
		client.NewClient(cfg).Start(ctx)
	})
	t.Cleanup(func() {
		cancel()
		wg.Wait()
	})
}

func waitForTunnel(t *testing.T, srv *server.Server, serverName string) {
	t.Helper()
	if err := wait.PollUntilContextTimeout(t.Context(), 10*time.Millisecond, 5*time.Second, true, func(context.Context) (bool, error) {
		return srv.HasTunnel(serverName), nil
	}); err != nil {
		t.Fatalf("waiting for relay server tunnel %q: %v", serverName, err)
	}
}

// startTunnelRelay starts a relay server and a non-polling relay client
// connected over the WebSocket tunnel, returning the relay address and backend
// listener.
func startTunnelRelay(t *testing.T) (string, net.Listener) {
	t.Helper()
	relayServer, relayAddr, _ := startRelayServer(t.Context(), t, server.Config{EnableTunnel: true})
	backendLn, err := net.Listen("tcp", "127.0.0.1:0")
	if err != nil {
		t.Fatalf("net.Listen() for backend failed: %v", err)
	}
	t.Cleanup(func() {
		_ = backendLn.Close() // best-effort teardown; backend server may already close it
	})

	cfg := client.DefaultClientConfig()
	cfg.RelayScheme = "http"
	cfg.RelayAddress = relayAddr
	cfg.BackendScheme = "http"
	cfg.BackendAddress = backendLn.Addr().String()
	cfg.DisableAuthForRemote = true
	cfg.ForceHttp2 = true
	cfg.EnableTunnel = true
	// Disable polling so requests can only succeed over the tunnel.
	cfg.NumPendingRequests = 0
	startRelayClient(t, cfg)

	waitForTunnel(t, relayServer, tunnelTestServerName)
	return relayAddr, backendLn
}

func startGRPCBackend(t *testing.T, lis net.Listener, impl rt.TestServiceServer) {
	t.Helper()
	grpcServer := grpc.NewServer()
	rt.RegisterTestServiceServer(grpcServer, impl)
	var wg sync.WaitGroup
	wg.Go(func() {
		_ = grpcServer.Serve(lis) // exits when grpcServer.Stop runs
	})
	t.Cleanup(func() {
		grpcServer.Stop()
		wg.Wait()
	})
}

func dialRelayGRPC(t *testing.T, relayAddr string) rt.TestServiceClient {
	t.Helper()
	conn, err := grpc.NewClient("passthrough:///"+relayAddr, grpc.WithTransportCredentials(insecure.NewCredentials()), grpc.WithNoProxy())
	if err != nil {
		t.Fatalf("grpc.NewClient(%q) failed: %v", relayAddr, err)
	}
	t.Cleanup(func() {
		_ = conn.Close() // best-effort teardown
	})
	return rt.NewTestServiceClient(conn)
}

func relayCallContext(t *testing.T) context.Context {
	t.Helper()
	ctx := metadata.AppendToOutgoingContext(t.Context(), "x-server-name", tunnelTestServerName)
	ctx, cancel := context.WithTimeout(ctx, 10*time.Second)
	t.Cleanup(cancel)
	return ctx
}

func TestGRPCCallsOverWebSocketTunnel(t *testing.T) {
	relayAddr, lis := startTunnelRelay(t)
	startGRPCBackend(t, lis, &testServer{})
	grpcClient := dialRelayGRPC(t, relayAddr)

	t.Run("unary", func(t *testing.T) {
		resp, err := grpcClient.Unary(relayCallContext(t), &rt.StringMessage{Value: "hello"})
		if err != nil {
			t.Fatalf("Unary(%q) failed: %v", "hello", err)
		}
		if got, want := resp.GetValue(), "Echo: hello"; got != want {
			t.Errorf("Unary(%q) = %q, want %q", "hello", got, want)
		}
	})

	t.Run("server_streaming", func(t *testing.T) {
		stream, err := grpcClient.ServerStream(relayCallContext(t), &rt.StringMessage{Value: "hello"})
		if err != nil {
			t.Fatalf("ServerStream(%q) failed: %v", "hello", err)
		}
		for i := range numServerStreamedMessages {
			resp, err := stream.Recv()
			if err != nil {
				t.Fatalf("ServerStream(%q) Recv() message %d failed: %v", "hello", i, err)
			}
			if got, want := resp.GetValue(), fmt.Sprintf("Echo %d: hello", i); got != want {
				t.Errorf("ServerStream(%q) message %d = %q, want %q", "hello", i, got, want)
			}
		}
		if _, err := stream.Recv(); !errors.Is(err, io.EOF) {
			t.Errorf("ServerStream(%q) final Recv() = %v, want %v", "hello", err, io.EOF)
		}
	})

	t.Run("client_streaming", func(t *testing.T) {
		stream, err := grpcClient.ClientStream(relayCallContext(t))
		if err != nil {
			t.Fatalf("ClientStream() failed: %v", err)
		}
		messages := []string{"hello", "world"}
		for _, msg := range messages {
			if err := stream.Send(&rt.StringMessage{Value: msg}); err != nil {
				t.Fatalf("ClientStream() Send(%q) failed: %v", msg, err)
			}
		}
		resp, err := stream.CloseAndRecv()
		if err != nil {
			t.Fatalf("ClientStream() CloseAndRecv() failed: %v", err)
		}
		if got, want := resp.GetValue(), fmt.Sprintf("Echo: %v", messages); got != want {
			t.Errorf("ClientStream(%v) = %q, want %q", messages, got, want)
		}
	})

	t.Run("bidi_streaming", func(t *testing.T) {
		stream, err := grpcClient.BiDiStream(relayCallContext(t))
		if err != nil {
			t.Fatalf("BiDiStream() failed: %v", err)
		}
		for _, msg := range []string{"hello", "world", "interactive"} {
			if err := stream.Send(&rt.StringMessage{Value: msg}); err != nil {
				t.Fatalf("BiDiStream() Send(%q) failed: %v", msg, err)
			}
			resp, err := stream.Recv()
			if err != nil {
				t.Fatalf("BiDiStream() Recv() after Send(%q) failed: %v", msg, err)
			}
			if got, want := resp.GetValue(), "Echo: "+msg; got != want {
				t.Errorf("BiDiStream(%q) = %q, want %q", msg, got, want)
			}
		}
		if err := stream.CloseSend(); err != nil {
			t.Errorf("BiDiStream() CloseSend() failed: %v", err)
		}
		if _, err := stream.Recv(); !errors.Is(err, io.EOF) {
			t.Errorf("BiDiStream() Recv() after CloseSend = %v, want %v", err, io.EOF)
		}
	})
}

func TestGRPCErrorStatusOverWebSocketTunnel(t *testing.T) {
	relayAddr, lis := startTunnelRelay(t)
	// Returning an error without a response body produces a gRPC Trailers-Only response.
	startGRPCBackend(t, lis, &testServer{
		unaryErr: status.Error(grpccodes.PermissionDenied, "access denied"),
	})
	grpcClient := dialRelayGRPC(t, relayAddr)

	_, err := grpcClient.Unary(relayCallContext(t), &rt.StringMessage{Value: "hello"})
	st := status.Convert(err)
	if got, want := st.Code(), grpccodes.PermissionDenied; got != want {
		t.Errorf("Unary(%q) status code = %v (err=%v), want %v", "hello", got, err, want)
	}
	if got, want := st.Message(), "access denied"; got != want {
		t.Errorf("Unary(%q) status message = %q, want %q", "hello", got, want)
	}
}

// abortingServer ends a bidirectional stream with an error after the first
// message.
type abortingServer struct {
	rt.UnimplementedTestServiceServer
}

func (*abortingServer) BiDiStream(stream rt.TestService_BiDiStreamServer) error {
	req, err := stream.Recv()
	if err != nil {
		return err
	}
	if err := stream.Send(&rt.StringMessage{Value: "Echo: " + req.GetValue()}); err != nil {
		return err
	}
	return status.Error(grpccodes.Aborted, "aborted by the backend")
}

// TestBackendEndsStreamOverWebSocketTunnel verifies that the user client gets
// the backend's error status when the backend ends a stream while the client
// keeps its send side open.
func TestBackendEndsStreamOverWebSocketTunnel(t *testing.T) {
	tests := []struct {
		name     string
		backend  rt.TestServiceServer
		messages int
		want     grpccodes.Code
	}{
		{name: "without_a_message", backend: &rt.UnimplementedTestServiceServer{}, messages: 0, want: grpccodes.Unimplemented},
		{name: "after_a_message", backend: &abortingServer{}, messages: 1, want: grpccodes.Aborted},
	}
	for _, tc := range tests {
		t.Run(tc.name, func(t *testing.T) {
			relayAddr, lis := startTunnelRelay(t)
			startGRPCBackend(t, lis, tc.backend)
			grpcClient := dialRelayGRPC(t, relayAddr)

			stream, err := grpcClient.BiDiStream(relayCallContext(t))
			if err != nil {
				t.Fatalf("BiDiStream() failed: %v", err)
			}
			for range tc.messages {
				if err := stream.Send(&rt.StringMessage{Value: "hello"}); err != nil {
					t.Fatalf("BiDiStream() Send(%q) failed: %v", "hello", err)
				}
				resp, err := stream.Recv()
				if err != nil {
					t.Fatalf("BiDiStream() Recv() failed: %v", err)
				}
				if got, want := resp.GetValue(), "Echo: hello"; got != want {
					t.Errorf("BiDiStream() Recv() = %q, want %q", got, want)
				}
			}
			// Leave the client's send side open (no CloseSend).
			_, err = stream.Recv()
			if got := status.Code(err); got != tc.want {
				t.Errorf("BiDiStream() after %d messages: final Recv() status code = %v (err=%v), want %v", tc.messages, got, err, tc.want)
			}
		})
	}
}

func TestUserClientCancelOverWebSocketTunnel(t *testing.T) {
	relayAddr, lis := startTunnelRelay(t)

	backendDone := make(chan struct{})
	protocols := new(http.Protocols)
	protocols.SetUnencryptedHTTP2(true)
	backend := &http.Server{
		Protocols: protocols,
		Handler: http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
			if r.URL.Path != "/wait" {
				http.NotFound(w, r)
				return
			}
			w.WriteHeader(http.StatusOK)
			if err := http.NewResponseController(w).Flush(); err != nil {
				return
			}
			<-r.Context().Done()
			close(backendDone)
		}),
	}
	var backendWG sync.WaitGroup
	backendWG.Go(func() {
		_ = backend.Serve(lis) // exits when backend.Close runs
	})
	t.Cleanup(func() {
		_ = backend.Close() // best-effort teardown
		backendWG.Wait()
	})

	ctx, cancel := context.WithCancel(t.Context())
	defer cancel()
	targetURL := fmt.Sprintf("http://%s/client/%s/wait", relayAddr, tunnelTestServerName)
	req, err := http.NewRequestWithContext(ctx, http.MethodGet, targetURL, nil)
	if err != nil {
		t.Fatalf("http.NewRequestWithContext(%q) failed: %v", targetURL, err)
	}
	resp, err := newHTTPClient(t).Do(req)
	if err != nil {
		t.Fatalf("GET %q failed: %v", targetURL, err)
	}
	defer resp.Body.Close() // read-only response body
	if resp.StatusCode != http.StatusOK {
		t.Fatalf("GET %q status = %d, want %d", targetURL, resp.StatusCode, http.StatusOK)
	}

	cancel()
	select {
	case <-backendDone:
	case <-time.After(2 * time.Second):
		t.Errorf("backend context still open 2s after cancelling GET %q", targetURL)
	}
}

func TestFallbackToPollingWhenTunnelBlocked(t *testing.T) {
	relayServer, relayAddr, _ := startRelayServer(t.Context(), t, server.Config{EnableTunnel: true})
	_, portStr, err := net.SplitHostPort(relayAddr)
	if err != nil {
		t.Fatalf("net.SplitHostPort(%q) failed: %v", relayAddr, err)
	}
	relayPort, err := strconv.Atoi(portStr)
	if err != nil {
		t.Fatalf("strconv.Atoi(%q) failed: %v", portStr, err)
	}

	backendLn, err := net.Listen("tcp", "127.0.0.1:0")
	if err != nil {
		t.Fatalf("net.Listen() for backend failed: %v", err)
	}
	t.Cleanup(func() {
		_ = backendLn.Close() // best-effort teardown; grpcServer.Stop may already close it
	})
	startGRPCBackend(t, backendLn, &testServer{})

	// Simulate a gateway that rejects /server/ws while allowing HTTP polling.
	relayTarget := &url.URL{Scheme: "http", Host: relayAddr}
	gwTransport := &http.Transport{}
	proxy := httputil.NewSingleHostReverseProxy(relayTarget)
	proxy.Transport = gwTransport
	tunnelRejected := make(chan struct{})
	var tunnelRejectedOnce sync.Once
	gateway := httptest.NewServer(http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
		if r.URL.Path == httprelay.TunnelPath {
			http.Error(w, "WebSocket tunnel disabled", http.StatusNotFound)
			tunnelRejectedOnce.Do(func() { close(tunnelRejected) })
			return
		}
		proxy.ServeHTTP(w, r)
	}))
	t.Cleanup(func() {
		gateway.CloseClientConnections()
		gateway.Close()
		gwTransport.CloseIdleConnections()
	})

	cfg := client.DefaultClientConfig()
	cfg.RelayScheme = "http"
	cfg.RelayAddress = strings.TrimPrefix(gateway.URL, "http://")
	cfg.BackendScheme = "http"
	cfg.BackendAddress = backendLn.Addr().String()
	cfg.DisableAuthForRemote = true
	cfg.ForceHttp2 = true
	cfg.EnableTunnel = true
	cfg.NumPendingRequests = 2
	startRelayClient(t, cfg)

	select {
	case <-tunnelRejected:
	case <-time.After(5 * time.Second):
		t.Fatal("relay client did not attempt WebSocket tunnel within 5s")
	}
	rt.WaitForClient(t, relayPort, tunnelTestServerName)

	grpcClient := dialRelayGRPC(t, relayAddr)
	resp, err := grpcClient.Unary(relayCallContext(t), &rt.StringMessage{Value: "fallback"})
	if err != nil {
		t.Fatalf("Unary(%q) over polling fallback failed: %v", "fallback", err)
	}
	if got, want := resp.GetValue(), "Echo: fallback"; got != want {
		t.Errorf("Unary(%q) = %q, want %q", "fallback", got, want)
	}
	if relayServer.HasTunnel(tunnelTestServerName) {
		t.Errorf("HasTunnel(%q) = true, want false when gateway rejects tunnel", tunnelTestServerName)
	}
}

func TestPeriodicRotationOverWebSocketTunnel(t *testing.T) {
	const tunnelMaxAge = 4 * time.Second
	relayServer, relayAddr, _ := startRelayServer(t.Context(), t, server.Config{
		EnableTunnel: true,
		TunnelMaxAge: tunnelMaxAge,
	})

	backendLn, err := net.Listen("tcp", "127.0.0.1:0")
	if err != nil {
		t.Fatalf("net.Listen() for backend failed: %v", err)
	}
	t.Cleanup(func() {
		_ = backendLn.Close() // best-effort teardown; grpcServer.Stop may already close it
	})
	startGRPCBackend(t, backendLn, &testServer{})

	// Proxy /server/ws through a local gateway to observe each tunnel's
	// 101 upgrade and close without polling internal server state.
	type tunnelIDKey struct{}
	var nextTunnelID atomic.Int32
	var eventsMu sync.Mutex
	var openedIDs, closedIDs []int32
	eventNotify := make(chan struct{}, 1)
	recordEvent := func(dst *[]int32, id int32) {
		eventsMu.Lock()
		*dst = append(*dst, id)
		eventsMu.Unlock()
		select {
		case eventNotify <- struct{}{}:
		default:
		}
	}
	waitEvent := func(src *[]int32, want int32, timeout time.Duration, desc string) {
		t.Helper()
		deadline := time.NewTimer(timeout)
		defer deadline.Stop()
		for {
			eventsMu.Lock()
			if len(*src) > 0 {
				got := (*src)[0]
				*src = (*src)[1:]
				eventsMu.Unlock()
				if got != want {
					t.Fatalf("%s id = %d, want %d", desc, got, want)
				}
				return
			}
			eventsMu.Unlock()
			select {
			case <-eventNotify:
			case <-deadline.C:
				t.Fatalf("timed out waiting for %s %d after %v", desc, want, timeout)
			}
		}
	}

	gwTransport := &http.Transport{}
	proxy := httputil.NewSingleHostReverseProxy(&url.URL{Scheme: "http", Host: relayAddr})
	proxy.Transport = gwTransport
	proxy.ModifyResponse = func(resp *http.Response) error {
		if id, ok := resp.Request.Context().Value(tunnelIDKey{}).(int32); ok && resp.StatusCode == http.StatusSwitchingProtocols {
			recordEvent(&openedIDs, id)
		}
		return nil
	}
	gateway := httptest.NewServer(http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
		if r.URL.Path == httprelay.TunnelPath {
			id := nextTunnelID.Add(1)
			r = r.WithContext(context.WithValue(r.Context(), tunnelIDKey{}, id))
			defer func() { recordEvent(&closedIDs, id) }()
		}
		proxy.ServeHTTP(w, r)
	}))
	t.Cleanup(func() {
		gateway.CloseClientConnections()
		gateway.Close()
		gwTransport.CloseIdleConnections()
	})

	cfg := client.DefaultClientConfig()
	cfg.RelayScheme = "http"
	cfg.RelayAddress = strings.TrimPrefix(gateway.URL, "http://")
	cfg.BackendScheme = "http"
	cfg.BackendAddress = backendLn.Addr().String()
	cfg.DisableAuthForRemote = true
	cfg.ForceHttp2 = true
	cfg.EnableTunnel = true
	cfg.NumPendingRequests = 0
	startRelayClient(t, cfg)

	waitEvent(&openedIDs, 1, 5*time.Second, "initial tunnel open")
	waitForTunnel(t, relayServer, tunnelTestServerName)

	grpcClient := dialRelayGRPC(t, relayAddr)
	stream, err := grpcClient.BiDiStream(relayCallContext(t))
	if err != nil {
		t.Fatalf("BiDiStream() failed: %v", err)
	}
	if err := stream.Send(&rt.StringMessage{Value: "before"}); err != nil {
		t.Fatalf("BiDiStream.Send(%q) failed: %v", "before", err)
	}
	gotBefore, err := stream.Recv()
	if err != nil {
		t.Fatalf("BiDiStream.Recv() before rotation failed: %v", err)
	}
	if want := "Echo: before"; gotBefore.GetValue() != want {
		t.Errorf("BiDiStream.Recv() before rotation = %q, want %q", gotBefore.GetValue(), want)
	}

	// Wait for the client to proactively open a replacement tunnel before TunnelMaxAge.
	waitEvent(&openedIDs, 2, 5*time.Second, "replacement tunnel open")

	// Wait past the 10% rotate grace (400ms) while keeping BiDiStream open to
	// verify tunnel 1 stays alive for in-flight streams after GoAway.
	time.Sleep(450 * time.Millisecond)
	eventsMu.Lock()
	earlyClosed := append([]int32(nil), closedIDs...)
	eventsMu.Unlock()
	if len(earlyClosed) > 0 {
		t.Fatalf("tunnel %v closed while BiDiStream was still active before max age", earlyClosed)
	}

	duringResp, err := grpcClient.Unary(relayCallContext(t), &rt.StringMessage{Value: "during"})
	if err != nil {
		t.Fatalf("Unary(%q) during rotation failed: %v", "during", err)
	}
	if want := "Echo: during"; duringResp.GetValue() != want {
		t.Errorf("Unary(%q) during rotation = %q, want %q", "during", duringResp.GetValue(), want)
	}

	// Finish the in-flight stream on tunnel 1 and confirm tunnel 1 closes at max age.
	if err := stream.Send(&rt.StringMessage{Value: "after"}); err != nil {
		t.Fatalf("BiDiStream.Send(%q) across rotation failed: %v", "after", err)
	}
	gotAfter, err := stream.Recv()
	if err != nil {
		t.Fatalf("BiDiStream.Recv() across rotation failed: %v", err)
	}
	if want := "Echo: after"; gotAfter.GetValue() != want {
		t.Errorf("BiDiStream.Recv() across rotation = %q, want %q", gotAfter.GetValue(), want)
	}
	if err := stream.CloseSend(); err != nil {
		t.Fatalf("BiDiStream.CloseSend() failed: %v", err)
	}
	if _, err := stream.Recv(); !errors.Is(err, io.EOF) {
		t.Errorf("BiDiStream.Recv() after CloseSend = %v, want io.EOF", err)
	}

	waitEvent(&closedIDs, 1, 5*time.Second, "replaced tunnel close")

	// Verify the replacement tunnel continues serving after tunnel 1 is gone.
	afterResp, err := grpcClient.Unary(relayCallContext(t), &rt.StringMessage{Value: "after-drain"})
	if err != nil {
		t.Fatalf("Unary(%q) after tunnel 1 closed failed: %v", "after-drain", err)
	}
	if want := "Echo: after-drain"; afterResp.GetValue() != want {
		t.Errorf("Unary(%q) after tunnel 1 closed = %q, want %q", "after-drain", afterResp.GetValue(), want)
	}
}
