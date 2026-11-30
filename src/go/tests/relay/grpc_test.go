package main

import (
	"context"
	"fmt"
	"io"
	"net"
	"net/http"
	"net/http/httptest"
	"net/http/httputil"
	"net/url"
	"strings"
	"sync"
	"testing"
	"time"

	"github.com/googlecloudrobotics/core/src/go/cmd/http-relay-client/client"
	"github.com/googlecloudrobotics/core/src/go/cmd/http-relay-server/server"
	rt "github.com/googlecloudrobotics/core/src/go/tests/relay"
	"google.golang.org/grpc"
	"google.golang.org/grpc/codes"
	"google.golang.org/grpc/metadata"
	"google.golang.org/grpc/status"
)

const (
	numServerStreamedMessages = 5
)

type testServer struct {
	rt.UnimplementedTestServiceServer
}

func (s *testServer) Unary(ctx context.Context, req *rt.StringMessage) (*rt.StringMessage, error) {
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

// mustInitWSRelay starts a relay server and a relay client that are connected
// over the WebSocket tunnel. It returns the relay port and the listener for
// the backend.
func mustInitWSRelay(t *testing.T) (int, net.Listener) {
	t.Helper()

	relayLn, err := net.Listen("tcp", "127.0.0.1:0")
	if err != nil {
		t.Fatalf("net.Listen(relay) failed: %v", err)
	}
	relayPort := relayLn.Addr().(*net.TCPAddr).Port

	backendLn, err := net.Listen("tcp", "127.0.0.1:0")
	if err != nil {
		relayLn.Close()
		t.Fatalf("net.Listen(backend) failed: %v", err)
	}

	ctx, cancel := context.WithCancel(t.Context())
	var wg sync.WaitGroup
	t.Cleanup(func() {
		cancel()
		backendLn.Close()
		wg.Wait()
	})

	relayServer := server.NewServer(server.Config{BlockSize: 10 * 1024, WSWire: true})
	wg.Go(func() {
		relayServer.StartOnListener(ctx, relayLn)
	})

	cfg := client.DefaultClientConfig()
	cfg.RelayScheme = "http"
	cfg.RelayAddress = fmt.Sprintf("127.0.0.1:%d", relayPort)
	cfg.BackendScheme = "http"
	cfg.BackendAddress = backendLn.Addr().String()
	cfg.DisableAuthForRemote = true
	cfg.ForceHttp2 = true
	// No polling, so that a request can only use the tunnel.
	cfg.NumPendingRequests = 0

	relayClient := client.NewClient(cfg)
	wg.Go(func() {
		relayClient.Start(ctx)
	})

	deadline := time.Now().Add(5 * time.Second)
	for !relayServer.HasWSSession("server_name") {
		if time.Now().After(deadline) {
			t.Fatal("timed out waiting for WebSocket relay session")
		}
		time.Sleep(5 * time.Millisecond)
	}

	return relayPort, backendLn
}

// mustDialRelay returns a gRPC client for the relay and a context that selects
// the backend "server_name".
func mustDialRelay(t *testing.T, relayPort int) (rt.TestServiceClient, context.Context) {
	t.Helper()

	relayAddr := fmt.Sprintf("127.0.0.1:%d", relayPort)
	conn, err := grpc.Dial(relayAddr, grpc.WithInsecure())
	if err != nil {
		t.Fatalf("Failed to create client connection: %v", err)
	}
	t.Cleanup(func() { conn.Close() })

	ctx := metadata.AppendToOutgoingContext(t.Context(), "x-server-name", "server_name")
	ctx, cancel := context.WithTimeout(ctx, 10*time.Second)
	t.Cleanup(cancel)
	return rt.NewTestServiceClient(conn), ctx
}

func TestGRPCCallsOverWebSocketTunnel(t *testing.T) {
	relayPort, lis := mustInitWSRelay(t)

	grpcServer := grpc.NewServer()
	rt.RegisterTestServiceServer(grpcServer, &testServer{})
	go func() {
		_ = grpcServer.Serve(lis)
	}()
	defer grpcServer.Stop()

	grpcClient, ctx := mustDialRelay(t, relayPort)

	t.Run("unary", func(t *testing.T) {
		resp, err := grpcClient.Unary(ctx, &rt.StringMessage{Value: "hello"})
		if err != nil {
			t.Fatalf("Unary(\"hello\") failed: %v", err)
		}
		if got, want := resp.Value, "Echo: hello"; got != want {
			t.Errorf("Unary(\"hello\") = %q, want %q", got, want)
		}
	})

	t.Run("server_streaming", func(t *testing.T) {
		stream, err := grpcClient.ServerStream(ctx, &rt.StringMessage{Value: "hello"})
		if err != nil {
			t.Fatalf("ServerStream(\"hello\") failed: %v", err)
		}
		for i := 0; i < numServerStreamedMessages; i++ {
			resp, err := stream.Recv()
			if err != nil {
				t.Fatalf("stream.Recv() of message %d failed: %v", i, err)
			}
			if got, want := resp.Value, fmt.Sprintf("Echo %d: hello", i); got != want {
				t.Errorf("message %d = %q, want %q", i, got, want)
			}
		}
		if _, err := stream.Recv(); err != io.EOF {
			t.Errorf("stream.Recv() after the last message = %v, want %v", err, io.EOF)
		}
	})

	t.Run("client_streaming", func(t *testing.T) {
		stream, err := grpcClient.ClientStream(ctx)
		if err != nil {
			t.Fatalf("ClientStream() failed: %v", err)
		}
		messages := []string{"hello", "world"}
		for _, msg := range messages {
			if err := stream.Send(&rt.StringMessage{Value: msg}); err != nil {
				t.Fatalf("stream.Send(%q) failed: %v", msg, err)
			}
		}
		resp, err := stream.CloseAndRecv()
		if err != nil {
			t.Fatalf("stream.CloseAndRecv() failed: %v", err)
		}
		if got, want := resp.Value, fmt.Sprintf("Echo: %v", messages); got != want {
			t.Errorf("ClientStream() = %q, want %q", got, want)
		}
	})
}

func TestGRPCErrorStatusOverWebSocketTunnel(t *testing.T) {
	relayPort, lis := mustInitWSRelay(t)

	// The backend answers every call with Unimplemented and no messages, which
	// gRPC sends as a Trailers-Only response.
	grpcServer := grpc.NewServer()
	rt.RegisterTestServiceServer(grpcServer, &rt.UnimplementedTestServiceServer{})
	go func() {
		_ = grpcServer.Serve(lis)
	}()
	defer grpcServer.Stop()

	grpcClient, ctx := mustDialRelay(t, relayPort)

	_, err := grpcClient.Unary(ctx, &rt.StringMessage{Value: "hello"})
	if got, want := status.Code(err), codes.Unimplemented; got != want {
		t.Errorf("Unary(\"hello\") returned code %v (%v), want %v", got, err, want)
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
	if err := stream.Send(&rt.StringMessage{Value: "Echo: " + req.Value}); err != nil {
		return err
	}
	return status.Error(codes.Aborted, "aborted by the backend")
}

// TestBackendEndsStreamOverWebSocketTunnel tests that the user client gets the
// status of a call that the backend ends while the user client still has its
// side of the stream open.
func TestBackendEndsStreamOverWebSocketTunnel(t *testing.T) {
	tests := []struct {
		name    string
		backend rt.TestServiceServer
		// messages is how many messages are exchanged before the call ends.
		messages int
		want     codes.Code
	}{
		{name: "without_a_message", backend: &rt.UnimplementedTestServiceServer{}, messages: 0, want: codes.Unimplemented},
		{name: "after_a_message", backend: &abortingServer{}, messages: 1, want: codes.Aborted},
	}
	for _, tc := range tests {
		t.Run(tc.name, func(t *testing.T) {
			relayPort, lis := mustInitWSRelay(t)
			grpcServer := grpc.NewServer()
			rt.RegisterTestServiceServer(grpcServer, tc.backend)
			go func() {
				_ = grpcServer.Serve(lis)
			}()
			defer grpcServer.Stop()

			grpcClient, ctx := mustDialRelay(t, relayPort)
			stream, err := grpcClient.BiDiStream(ctx)
			if err != nil {
				t.Fatalf("BiDiStream() failed: %v", err)
			}
			for range tc.messages {
				if err := stream.Send(&rt.StringMessage{Value: "hello"}); err != nil {
					t.Fatalf("stream.Send() failed: %v", err)
				}
				if _, err := stream.Recv(); err != nil {
					t.Fatalf("stream.Recv() failed: %v", err)
				}
			}
			// The user client does not call CloseSend.
			_, err = stream.Recv()
			if got := status.Code(err); got != tc.want {
				t.Errorf("stream.Recv() at the end of the call returned code %v (%v), want %v", got, err, tc.want)
			}
		})
	}
}

func TestInteractiveBiDiStreamingOverRelay(t *testing.T) {
	relayPort, lis := mustInitWSRelay(t)

	grpcServer := grpc.NewServer()
	rt.RegisterTestServiceServer(grpcServer, &testServer{})
	go func() {
		_ = grpcServer.Serve(lis)
	}()
	defer grpcServer.Stop()

	grpcClient, ctx := mustDialRelay(t, relayPort)

	stream, err := grpcClient.BiDiStream(ctx)
	if err != nil {
		t.Fatalf("BiDiStream() failed: %v", err)
	}

	for _, msg := range []string{"hello", "world", "interactive"} {
		if err := stream.Send(&rt.StringMessage{Value: msg}); err != nil {
			t.Fatalf("stream.Send(%q) failed: %v", msg, err)
		}
		resp, err := stream.Recv()
		if err != nil {
			t.Fatalf("stream.Recv() after Send(%q) failed: %v", msg, err)
		}
		if got, want := resp.Value, "Echo: "+msg; got != want {
			t.Errorf("BiDiStream(%q) = %q, want %q", msg, got, want)
		}
	}
	if err := stream.CloseSend(); err != nil {
		t.Errorf("stream.CloseSend() failed: %v", err)
	}
	if _, err := stream.Recv(); err != io.EOF {
		t.Errorf("stream.Recv() after CloseSend = %v, want %v", err, io.EOF)
	}
}

func TestUserClientCancelReachesBackend(t *testing.T) {
	relayPort, lis := mustInitWSRelay(t)

	backendDone := make(chan struct{})
	backend := &http.Server{
		Handler: http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
			if r.URL.Path != "/wait" {
				return
			}
			w.WriteHeader(http.StatusOK)
			w.(http.Flusher).Flush()
			<-r.Context().Done()
			close(backendDone)
		}),
		Protocols: new(http.Protocols),
	}
	backend.Protocols.SetUnencryptedHTTP2(true)
	go func() {
		_ = backend.Serve(lis)
	}()
	defer backend.Close()

	ctx, cancel := context.WithCancel(t.Context())
	defer cancel()
	targetURL := fmt.Sprintf("http://127.0.0.1:%d/client/server_name/wait", relayPort)
	req, err := http.NewRequestWithContext(ctx, http.MethodGet, targetURL, nil)
	if err != nil {
		t.Fatalf("http.NewRequestWithContext(%q) failed: %v", targetURL, err)
	}
	resp, err := http.DefaultClient.Do(req)
	if err != nil {
		t.Fatalf("http.DefaultClient.Do(%q) failed: %v", targetURL, err)
	}
	defer resp.Body.Close()

	cancel()
	select {
	case <-backendDone:
	case <-time.After(2 * time.Second):
		t.Error("backend request context remained open 2s after user-client canceled")
	}
}

func TestFallbackToHTTPWhenWebSocketBlocked(t *testing.T) {
	relayLn, err := net.Listen("tcp", "127.0.0.1:0")
	if err != nil {
		t.Fatalf("net.Listen(relay) failed: %v", err)
	}
	relayPort := relayLn.Addr().(*net.TCPAddr).Port
	relayServer := server.NewServer(server.Config{BlockSize: 10 * 1024, WSWire: true})
	go relayServer.StartOnListener(t.Context(), relayLn)

	// Simulate a gateway that rejects /server/ws while allowing HTTP polling.
	relayTarget, err := url.Parse(fmt.Sprintf("http://127.0.0.1:%d", relayPort))
	if err != nil {
		t.Fatalf("url.Parse() failed: %v", err)
	}
	proxy := httputil.NewSingleHostReverseProxy(relayTarget)
	wsRejected := make(chan struct{})
	var wsRejectedOnce sync.Once
	gateway := httptest.NewServer(http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
		if r.URL.Path == "/server/ws" {
			http.Error(w, "websocket relay disabled", http.StatusNotFound)
			wsRejectedOnce.Do(func() { close(wsRejected) })
			return
		}
		proxy.ServeHTTP(w, r)
	}))
	defer func() {
		gateway.CloseClientConnections()
		gateway.Close()
	}()

	backendLn, err := net.Listen("tcp", "127.0.0.1:0")
	if err != nil {
		t.Fatalf("net.Listen(backend) failed: %v", err)
	}
	defer backendLn.Close()

	grpcServer := grpc.NewServer()
	rt.RegisterTestServiceServer(grpcServer, &testServer{})
	go func() {
		_ = grpcServer.Serve(backendLn)
	}()
	defer grpcServer.Stop()

	cfg := client.DefaultClientConfig()
	cfg.RelayScheme = "http"
	cfg.RelayAddress = strings.TrimPrefix(gateway.URL, "http://")
	cfg.BackendScheme = "http"
	cfg.BackendAddress = backendLn.Addr().String()
	cfg.DisableAuthForRemote = true
	cfg.ForceHttp2 = true
	cfg.NumPendingRequests = 2

	clientCtx, stopClient := context.WithCancel(t.Context())
	defer stopClient()
	relayClient := client.NewClient(cfg)
	go relayClient.Start(clientCtx)

	select {
	case <-wsRejected:
	case <-time.After(5 * time.Second):
		t.Fatal("relay client did not try to open a WebSocket tunnel within 5s")
	}
	rt.WaitForClient(t, relayPort, "server_name")

	grpcClient, ctx := mustDialRelay(t, relayPort)
	resp, err := grpcClient.Unary(ctx, &rt.StringMessage{Value: "fallback"})
	if err != nil {
		t.Fatalf("Unary(\"fallback\") over HTTP fallback failed: %v", err)
	}
	if got, want := resp.Value, "Echo: fallback"; got != want {
		t.Errorf("Unary(\"fallback\") = %q, want %q", got, want)
	}
	if relayServer.HasWSSession("server_name") {
		t.Error("HasWSSession(\"server_name\") = true although the gateway rejects WebSocket tunnels")
	}
}
