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

package server

import (
	"context"
	"errors"
	"fmt"
	"io"
	"net"
	"net/http"
	"net/http/httptest"
	"net/http/httptrace"
	"runtime"
	"strings"
	"sync"
	"testing"
	"testing/synctest"
	"time"

	"github.com/coder/websocket"
	"github.com/googlecloudrobotics/core/src/go/pkg/httprelay"
	relaypb "github.com/googlecloudrobotics/core/src/proto/http-relay"
	"github.com/hashicorp/yamux"
	"go.opentelemetry.io/otel/attribute"
	otelcodes "go.opentelemetry.io/otel/codes"
	sdktrace "go.opentelemetry.io/otel/sdk/trace"
	"go.opentelemetry.io/otel/sdk/trace/tracetest"
	"google.golang.org/grpc"
	"google.golang.org/grpc/codes"
	"google.golang.org/grpc/credentials/insecure"
	"google.golang.org/grpc/metadata"
	"google.golang.org/grpc/status"
	"google.golang.org/grpc/test/bufconn"
	"google.golang.org/protobuf/proto"
	"k8s.io/apimachinery/pkg/util/wait"
)

type httpResult struct {
	status int
	body   string
	err    error
}

// newHTTPClient returns an isolated HTTP client that bypasses environment proxy
// settings and closes idle connections when the test ends.
func newHTTPClient(t *testing.T) *http.Client {
	t.Helper()
	c := &http.Client{Transport: &http.Transport{}}
	t.Cleanup(c.CloseIdleConnections)
	return c
}

// doGET sends a GET request with optional headers and returns the status,
// trimmed response body, or any transport/read error.
func doGET(ctx context.Context, hc *http.Client, rawURL string, header http.Header) httpResult {
	req, err := http.NewRequestWithContext(ctx, http.MethodGet, rawURL, nil)
	if err != nil {
		return httpResult{err: err}
	}
	if header != nil {
		req.Header = header.Clone()
	}
	resp, err := hc.Do(req)
	if err != nil {
		return httpResult{err: err}
	}
	defer resp.Body.Close()
	body, err := io.ReadAll(resp.Body)
	if err != nil {
		return httpResult{err: err}
	}
	return httpResult{status: resp.StatusCode, body: strings.TrimSpace(string(body))}
}

// startWaitingGET sends a GET request and waits until it has been written on
// the wire and remains blocked briefly, confirming it is waiting rather than
// failing fast.
func startWaitingGET(t *testing.T, hc *http.Client, rawURL string) <-chan httpResult {
	t.Helper()
	ctx, cancel := context.WithCancel(t.Context())
	wrote := make(chan struct{})
	var wroteOnce sync.Once
	traceCtx := httptrace.WithClientTrace(ctx, &httptrace.ClientTrace{
		WroteRequest: func(httptrace.WroteRequestInfo) {
			wroteOnce.Do(func() { close(wrote) })
		},
	})
	ch := make(chan httpResult, 1)
	var wg sync.WaitGroup
	wg.Go(func() {
		ch <- doGET(traceCtx, hc, rawURL, nil)
	})
	t.Cleanup(func() {
		cancel()
		wg.Wait()
	})

	select {
	case <-wrote:
	case got := <-ch:
		t.Fatalf("GET %q ended with %+v before request was written", rawURL, got)
	case <-time.After(2 * time.Second):
		t.Fatalf("GET %q did not write request within 2s", rawURL)
	}
	select {
	case got := <-ch:
		t.Fatalf("GET %q returned %+v instead of waiting for tunnel", rawURL, got)
	case <-time.After(50 * time.Millisecond):
	}
	return ch
}

// newPipeSession creates an open yamux client session over an in-memory pipe
// and returns it with the peer end. The peer end stays open until cleanup so
// yamux's read loop does not hit EOF and close the session early.
func newPipeSession(t *testing.T, cfg *yamux.Config) (*yamux.Session, net.Conn) {
	t.Helper()
	if cfg == nil {
		cfg = httprelay.YamuxConfig()
	}
	c1, c2 := net.Pipe()
	t.Cleanup(func() {
		_ = c2.Close() // may already be closed by test
	})
	sess, err := yamux.Client(c1, cfg)
	if err != nil {
		_ = c1.Close() // setup error fails test below
		t.Fatalf("yamux.Client() failed: %v", err)
	}
	t.Cleanup(func() {
		_ = sess.Close() // may already be closed by test
	})
	return sess, c2
}

// startTunnelServer starts a relay server with the WebSocket tunnel enabled. It
// returns the server, its address and a channel that is closed when the server
// has stopped. The test waits for that before it ends.
func startTunnelServer(ctx context.Context, t *testing.T) (*Server, string, <-chan struct{}) {
	t.Helper()
	return startTunnelServerWithConfig(ctx, t, Config{EnableTunnel: true})
}

func startTunnelServerWithConfig(ctx context.Context, t *testing.T, conf Config) (*Server, string, <-chan struct{}) {
	t.Helper()
	ln, err := net.Listen("tcp", "127.0.0.1:0")
	if err != nil {
		t.Fatalf("net.Listen() failed: %v", err)
	}
	s := NewServer(conf)
	stopped := make(chan struct{})
	go func() {
		defer close(stopped)
		s.StartOnListener(ctx, ln)
	}()
	t.Cleanup(func() { <-stopped })
	return s, ln.Addr().String(), stopped
}

// connectRelayClient opens a tunnel for the server name "bot" the way
// http-relay-client does, serves handler on it, and waits until the relay
// server registers it.
func connectRelayClient(t *testing.T, s *Server, addr string, handler http.Handler) *yamux.Session {
	t.Helper()
	origServerSess := s.tunnel.session("bot")
	wsURL := fmt.Sprintf("ws://%s%s", addr, httprelay.TunnelPath)
	ws, _, err := websocket.Dial(t.Context(), wsURL, &websocket.DialOptions{
		HTTPClient: newHTTPClient(t),
		HTTPHeader: http.Header{serverNameHeader: {"bot"}},
	})
	if err != nil {
		t.Fatalf("websocket.Dial(%q) failed: %v", wsURL, err)
	}
	sess, err := yamux.Server(websocket.NetConn(t.Context(), ws, websocket.MessageBinary), httprelay.YamuxConfig())
	if err != nil {
		_ = ws.CloseNow() // setup error fails test below
		t.Fatalf("yamux.Server() failed: %v", err)
	}
	t.Cleanup(func() {
		_ = sess.Close() // may already be closed by test
	})

	// Serve HTTP/1.1 and HTTP/2 (h2c) on the yamux session acting as a net.Listener.
	protocols := new(http.Protocols)
	protocols.SetHTTP1(true)
	protocols.SetUnencryptedHTTP2(true)
	backend := &http.Server{Handler: handler, Protocols: protocols}
	var backendWG sync.WaitGroup
	backendWG.Go(func() {
		_ = backend.Serve(sess) // returns close error on teardown
	})
	t.Cleanup(func() {
		_ = backend.Close() // may already be closed by test
		backendWG.Wait()
	})

	if err := wait.PollUntilContextTimeout(t.Context(), 10*time.Millisecond, 2*time.Second, true, func(context.Context) (bool, error) {
		serverSess := s.tunnel.session("bot")
		return serverSess != nil && serverSess != origServerSess, nil
	}); err != nil {
		t.Fatalf("waiting for the relay server to register the WebSocket session: %v", err)
	}

	return sess
}

func TestTunnelRejected(t *testing.T) {
	tests := []struct {
		name         string
		enableTunnel bool
		serverName   string
		wantStatus   int
	}{
		{name: "missing_server_name", enableTunnel: true, wantStatus: http.StatusBadRequest},
		{name: "tunnel_disabled", enableTunnel: false, serverName: "bot", wantStatus: http.StatusNotFound},
	}
	for _, tc := range tests {
		t.Run(tc.name, func(t *testing.T) {
			s := NewServer(Config{EnableTunnel: tc.enableTunnel})
			req := httptest.NewRequestWithContext(t.Context(), http.MethodGet, httprelay.TunnelPath, nil)
			if tc.serverName != "" {
				req.Header.Set(serverNameHeader, tc.serverName)
			}
			rw := httptest.NewRecorder()
			s.Handler().ServeHTTP(rw, req)
			if rw.Code != tc.wantStatus {
				t.Errorf("GET %s (enableTunnel=%v, server=%q) status = %d, want %d", httprelay.TunnelPath, tc.enableTunnel, tc.serverName, rw.Code, tc.wantStatus)
			}
		})
	}
}

func TestTunnelConnectAndDisconnect(t *testing.T) {
	s, addr, _ := startTunnelServer(t.Context(), t)
	wsURL := fmt.Sprintf("ws://%s%s", addr, httprelay.TunnelPath)
	ws, _, err := websocket.Dial(t.Context(), wsURL, &websocket.DialOptions{
		HTTPClient: newHTTPClient(t),
		HTTPHeader: http.Header{serverNameHeader: {"bot"}},
	})
	if err != nil {
		t.Fatalf("websocket.Dial(%q) failed: %v", wsURL, err)
	}
	defer ws.CloseNow()

	if err := wait.PollUntilContextTimeout(t.Context(), 10*time.Millisecond, 2*time.Second, true, func(context.Context) (bool, error) {
		return s.HasTunnel("bot"), nil
	}); err != nil {
		t.Fatalf("HasTunnel(%q) did not become true after dial: %v", "bot", err)
	}

	if err := ws.CloseNow(); err != nil {
		t.Fatalf("ws.CloseNow() failed: %v", err)
	}
	if err := wait.PollUntilContextTimeout(t.Context(), 10*time.Millisecond, 2*time.Second, true, func(context.Context) (bool, error) {
		return !s.HasTunnel("bot"), nil
	}); err != nil {
		t.Errorf("HasTunnel(%q) did not become false after disconnect: %v", "bot", err)
	}
}

func TestTunnelProxiesHTTPRequests(t *testing.T) {
	s, addr, _ := startTunnelServer(t.Context(), t)
	if s.HasTunnel("bot") {
		t.Fatalf("HasTunnel(%q) = true before connect, want false", "bot")
	}
	connectRelayClient(t, s, addr, http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
		body, err := io.ReadAll(r.Body)
		if err != nil {
			http.Error(w, err.Error(), http.StatusInternalServerError)
			return
		}
		w.Header().Set("X-Backend-Uri", r.RequestURI)
		w.Header().Set("X-Backend-Forwarded-For", r.Header.Get("X-Forwarded-For"))
		w.WriteHeader(http.StatusAccepted)
		_, _ = fmt.Fprintf(w, "echo:%s", body) // client checks response body
	}))

	const clientIP = "8.8.8.8"
	targetURL := fmt.Sprintf("http://%s/client/bot/hello/world?a=1;b=2", addr)
	req, err := http.NewRequestWithContext(t.Context(), http.MethodPost, targetURL, strings.NewReader("payload"))
	if err != nil {
		t.Fatalf("http.NewRequestWithContext(%q) failed: %v", targetURL, err)
	}
	req.Header.Set("X-Forwarded-For", clientIP)

	resp, err := newHTTPClient(t).Do(req)
	if err != nil {
		t.Fatalf("POST %q failed: %v", targetURL, err)
	}
	defer resp.Body.Close()

	gotBody, err := io.ReadAll(resp.Body)
	if err != nil {
		t.Fatalf("io.ReadAll(POST %q) failed: %v", targetURL, err)
	}
	if resp.StatusCode != http.StatusAccepted {
		t.Errorf("POST %q status = %d, want %d", targetURL, resp.StatusCode, http.StatusAccepted)
	}
	if got, want := resp.Header.Get("X-Backend-Uri"), "/hello/world?a=1;b=2"; got != want {
		t.Errorf("POST %q backend request URI = %q, want %q", targetURL, got, want)
	}
	if got := resp.Header.Get("X-Backend-Forwarded-For"); got != clientIP {
		t.Errorf("POST %q backend X-Forwarded-For = %q, want %q", targetURL, got, clientIP)
	}
	if got, want := string(gotBody), "echo:payload"; got != want {
		t.Errorf("POST %q body = %q, want %q", targetURL, got, want)
	}
}

func TestTunnelPreservesGRPCTrailersOnlyHeaders(t *testing.T) {
	s, addr, _ := startTunnelServer(t.Context(), t)
	// A gRPC Trailers-Only response: the status is in the headers, no body.
	connectRelayClient(t, s, addr, http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
		if _, err := io.Copy(io.Discard, r.Body); err != nil {
			http.Error(w, err.Error(), http.StatusInternalServerError)
			return
		}
		w.Header().Set("Content-Type", "application/grpc")
		w.Header().Set("Grpc-Status", "12")
		w.Header().Set("Grpc-Message", "unimplemented")
	}))

	conn, err := grpc.NewClient("passthrough:///"+addr, grpc.WithTransportCredentials(insecure.NewCredentials()), grpc.WithNoProxy())
	if err != nil {
		t.Fatalf("grpc.NewClient(%q) failed: %v", addr, err)
	}
	defer conn.Close()

	// If the relay server flushes HEADERS without END_STREAM (for example, when
	// httputil.ReverseProxy.FlushInterval is -1) and follows with an empty DATA
	// frame, grpc-go fails with codes.Internal instead of reading the
	// Trailers-Only status from the initial HEADERS frame.
	const method = "/pkg.Service/Method"
	ctx := metadata.AppendToOutgoingContext(t.Context(), "x-server-name", "bot")
	err = conn.Invoke(ctx, method, new(relaypb.HttpRequest), new(relaypb.HttpRequest))
	st, ok := status.FromError(err)
	if !ok {
		t.Fatalf("Invoke(%q) error = %v, want gRPC status error", method, err)
	}
	if st.Code() != codes.Unimplemented {
		t.Errorf("Invoke(%q) status code = %v, want %v (message: %q)", method, st.Code(), codes.Unimplemented, st.Message())
	}
	if st.Message() != "unimplemented" {
		t.Errorf("Invoke(%q) status message = %q, want %q", method, st.Message(), "unimplemented")
	}
}

func TestTunnelRecordsGRPCErrorOnSpan(t *testing.T) {
	exporter := tracetest.NewInMemoryExporter()
	tp := sdktrace.NewTracerProvider(
		sdktrace.WithSyncer(exporter),
		sdktrace.WithSampler(sdktrace.AlwaysSample()),
	)
	t.Cleanup(func() {
		if err := tp.Shutdown(context.Background()); err != nil {
			t.Errorf("tp.Shutdown() failed: %v", err)
		}
	})

	ctx, shutdown := context.WithCancel(t.Context())
	defer shutdown()
	s, addr, stopped := startTunnelServerWithConfig(ctx, t, Config{EnableTunnel: true, TracerProvider: tp})
	connectRelayClient(t, s, addr, http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
		if _, err := io.Copy(io.Discard, r.Body); err != nil {
			http.Error(w, err.Error(), http.StatusInternalServerError)
			return
		}
		w.Header().Set("Content-Type", "application/grpc")
		w.Header().Set("Grpc-Status", "12")
		w.Header().Set("Grpc-Message", "method%20unimplemented")
	}))

	conn, err := grpc.NewClient("passthrough:///"+addr, grpc.WithTransportCredentials(insecure.NewCredentials()), grpc.WithNoProxy())
	if err != nil {
		t.Fatalf("grpc.NewClient(%q) failed: %v", addr, err)
	}
	const method = "/pkg.Service/Fail"
	callCtx := metadata.AppendToOutgoingContext(t.Context(), "x-server-name", "bot")
	err = conn.Invoke(callCtx, method, new(relaypb.HttpRequest), new(relaypb.HttpRequest))
	if closeErr := conn.Close(); closeErr != nil {
		t.Errorf("conn.Close() failed: %v", closeErr)
	}
	if got := status.Code(err); got != codes.Unimplemented {
		t.Fatalf("Invoke(%q) status code = %v (err=%v), want %v", method, got, err, codes.Unimplemented)
	}

	// Stop the server so the outer otelhttp middleware finishes ending its span.
	shutdown()
	<-stopped
	if err := tp.ForceFlush(t.Context()); err != nil {
		t.Fatalf("tp.ForceFlush() failed: %v", err)
	}

	wantSpans := map[string]bool{
		method:                                   false,
		"Received user client request " + method: false,
	}
	for _, sp := range exporter.GetSpans() {
		if _, tracked := wantSpans[sp.Name]; !tracked {
			continue
		}
		wantSpans[sp.Name] = true
		if sp.Status.Code != otelcodes.Error || sp.Status.Description != "method unimplemented" {
			t.Errorf("span %q status = (%v, %q), want (Error, %q)", sp.Name, sp.Status.Code, sp.Status.Description, "method unimplemented")
		}
		gotCode := int64(-1)
		for _, a := range sp.Attributes {
			if a.Key == attribute.Key("rpc.grpc.status_code") {
				gotCode = a.Value.AsInt64()
			}
		}
		if gotCode != int64(codes.Unimplemented) {
			t.Errorf("span %q rpc.grpc.status_code = %d, want %d", sp.Name, gotCode, codes.Unimplemented)
		}
	}
	for name, seen := range wantSpans {
		if !seen {
			t.Errorf("span %q was not recorded", name)
		}
	}
}

func TestTunnelShutdownDelay(t *testing.T) {
	ctx, shutdown := context.WithCancel(t.Context())
	defer shutdown()
	s, addr, _ := startTunnelServerWithConfig(ctx, t, Config{EnableTunnel: true, ShutdownDelay: 2 * time.Second})
	backendGotRequest := make(chan struct{})
	finish := make(chan struct{})
	connectRelayClient(t, s, addr, http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
		if r.URL.Path == "/open" {
			close(backendGotRequest)
			select {
			case <-finish:
			case <-r.Context().Done():
				return
			}
		}
		_, _ = io.WriteString(w, "done") // client checks response body
	}))

	hc := newHTTPClient(t)
	openURL := fmt.Sprintf("http://%s/client/bot/open", addr)
	reqCtx, cancelReq := context.WithCancel(t.Context())
	open := make(chan httpResult, 1)
	var reqWG sync.WaitGroup
	reqWG.Go(func() { open <- doGET(reqCtx, hc, openURL, nil) })
	t.Cleanup(func() {
		cancelReq()
		reqWG.Wait()
	})

	select {
	case <-backendGotRequest:
	case got := <-open:
		t.Fatalf("GET %q ended with %+v before reaching the backend", openURL, got)
	}
	shutdown()
	<-s.tunnel.draining

	// During the delay the tunnel still serves, and no new tunnel is accepted.
	newURL := fmt.Sprintf("http://%s/client/bot/new", addr)
	if got := doGET(t.Context(), hc, newURL, nil); got.err != nil || got.status != http.StatusOK || got.body != "done" {
		t.Errorf("GET %q during shutdown delay = %+v, want status %d body %q", newURL, got, http.StatusOK, "done")
	}
	tunnelURL := fmt.Sprintf("http://%s%s", addr, httprelay.TunnelPath)
	if got := doGET(t.Context(), hc, tunnelURL, http.Header{serverNameHeader: {"late"}}); got.err != nil || got.status != http.StatusServiceUnavailable {
		t.Errorf("GET %q during shutdown delay = %+v, want status %d", tunnelURL, got, http.StatusServiceUnavailable)
	}
	close(finish)
	if got := <-open; got.err != nil || got.status != http.StatusOK || got.body != "done" {
		t.Errorf("GET %q open at shutdown = %+v, want status %d body %q", openURL, got, http.StatusOK, "done")
	}
}

func TestTunnelShutdownCutsOpenRequests(t *testing.T) {
	ctx, shutdown := context.WithCancel(t.Context())
	defer shutdown()
	s, addr, stopped := startTunnelServer(ctx, t)
	backendGotRequest := make(chan struct{})
	sess := connectRelayClient(t, s, addr, http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
		close(backendGotRequest)
		<-r.Context().Done()
	}))

	hc := newHTTPClient(t)
	targetURL := fmt.Sprintf("http://%s/client/bot/never", addr)
	reqCtx, cancelReq := context.WithCancel(t.Context())
	resCh := make(chan httpResult, 1)
	var reqWG sync.WaitGroup
	reqWG.Go(func() { resCh <- doGET(reqCtx, hc, targetURL, nil) })
	t.Cleanup(func() {
		cancelReq()
		reqWG.Wait()
	})

	select {
	case <-backendGotRequest:
	case got := <-resCh:
		t.Fatalf("GET %q ended with %+v before reaching the backend", targetURL, got)
	}
	shutdown()

	if got := <-resCh; got.err != nil || got.status != http.StatusBadGateway {
		t.Errorf("GET %q at shutdown = %+v, want status %d", targetURL, got, http.StatusBadGateway)
	}
	waitCtx, cancelWait := context.WithTimeout(t.Context(), 5*time.Second)
	defer cancelWait()
	checks := []struct {
		name string
		ch   <-chan struct{}
	}{
		{name: "relay server", ch: stopped},
		{name: "relay client session", ch: sess.CloseChan()},
	}
	for _, c := range checks {
		select {
		case <-c.ch:
		case <-waitCtx.Done():
			t.Errorf("%s still running 5s after shutdown", c.name)
		}
	}
}

func TestTunnelShutdownClosesTunnels(t *testing.T) {
	ctx, shutdown := context.WithCancel(t.Context())
	defer shutdown()
	s, addr, stopped := startTunnelServer(ctx, t)
	connectRelayClient(t, s, addr, http.NotFoundHandler())
	sess := s.tunnel.session("bot")

	shutdown()
	<-stopped
	if !sess.IsClosed() {
		t.Error("sess.IsClosed() = false after server stopped, want true")
	}
}

func TestTunnelRefusesSessionWhileDraining(t *testing.T) {
	sess, _ := newPipeSession(t, nil)

	s := newTunnelServer(Config{})
	s.startDrain()
	if s.registerSession("bot", sess) {
		t.Errorf("registerSession(%q) = true while draining, want false", "bot")
	}
	if got := s.session("bot"); got != nil {
		t.Errorf("session(%q) while draining = %p, want nil", "bot", got)
	}
}

func TestTunnelKeepsNewestSessionWhenPreviousOneCloses(t *testing.T) {
	previous, _ := newPipeSession(t, nil)
	newest, _ := newPipeSession(t, nil)

	s := newTunnelServer(Config{})
	if !s.registerSession("bot", previous) {
		t.Fatalf("registerSession(%q, previous) = false, want true", "bot")
	}
	if !s.registerSession("bot", newest) {
		t.Fatalf("registerSession(%q, newest) = false, want true", "bot")
	}
	if previous.IsClosed() {
		t.Error("previous.IsClosed() = true after replacement, want false")
	}
	s.unregisterSession("bot", previous)
	if got := s.session("bot"); got != newest {
		t.Errorf("session(%q) after unregistering previous = %p, want %p", "bot", got, newest)
	}
	s.unregisterSession("bot", newest)
	if got := s.session("bot"); got != nil {
		t.Errorf("session(%q) after unregistering newest = %p, want nil", "bot", got)
	}

	if !s.registerSession("bot", newest) {
		t.Fatalf("second registerSession(%q, newest) = false, want true", "bot")
	}
	if err := newest.Close(); err != nil {
		t.Fatalf("newest.Close() failed: %v", err)
	}
	if got := s.session("bot"); got != nil {
		t.Errorf("session(%q) after closing session = %p, want nil", "bot", got)
	}
}

func TestTunnelClosesSessionWhenStreamCannotBeOpened(t *testing.T) {
	// net.Pipe blocks writes until the peer reads, so yamux.Open times out
	// with ErrConnectionWriteTimeout while leaving the session open.
	cfg := httprelay.YamuxConfig()
	cfg.EnableKeepAlive = false
	cfg.ConnectionWriteTimeout = 20 * time.Millisecond
	sess, _ := newPipeSession(t, cfg)

	s := newTunnelServer(Config{})
	ctx := context.WithValue(t.Context(), proxyTargetContextKey{}, proxyTarget{
		server:  "bot",
		path:    "/",
		session: sess,
	})
	if _, err := s.dialStream(ctx, "", ""); !errors.Is(err, yamux.ErrConnectionWriteTimeout) {
		t.Fatalf("dialStream() error = %v, want %v", err, yamux.ErrConnectionWriteTimeout)
	}
	if !sess.IsClosed() {
		t.Error("sess.IsClosed() = false after dialStream() failed, want true")
	}
}

func TestTunnelRequestCancelledWhileStreamOpens(t *testing.T) {
	// net.Pipe blocks writes until the peer reads, so yamux.Open times out
	// when the peer does not read all of its first frame.
	cfg := httprelay.YamuxConfig()
	cfg.EnableKeepAlive = false
	cfg.ConnectionWriteTimeout = time.Second
	sess, peer := newPipeSession(t, cfg)

	// The user client gives up as soon as the stream is being opened.
	ctx, cancel := context.WithCancel(t.Context())
	defer cancel()
	var wg sync.WaitGroup
	wg.Go(func() {
		if _, err := peer.Read(make([]byte, 1)); err == nil {
			cancel()
		}
	})
	t.Cleanup(func() {
		_ = peer.Close() // unblock peer.Read on teardown
		wg.Wait()
	})

	s := newTunnelServer(Config{})
	rw := httptest.NewRecorder()
	req := httptest.NewRequestWithContext(ctx, http.MethodGet, "/client/bot/slow", nil)
	s.proxyRequest(ctx, rw, req, backendContext{ServerName: "bot", Path: "/slow"}, sess)
	if rw.Code != http.StatusBadGateway {
		t.Errorf("proxyRequest(%q) status = %d, want %d", "/client/bot/slow", rw.Code, http.StatusBadGateway)
	}
	// A request that ignores the cancellation ends only when the stream
	// cannot be opened, which closes the session first.
	if sess.IsClosed() {
		t.Error("sess.IsClosed() = true when proxyRequest() returned, want false")
	}

	// The transport still waits for the stream after the request has ended,
	// and closes the session when the stream cannot be opened.
	select {
	case <-sess.CloseChan():
	case <-time.After(5 * time.Second):
		t.Error("relay client session still open 5s after the stream could not be opened")
	}
}

func TestTunnelGoAwayKeepsOpenRequests(t *testing.T) {
	s, addr, _ := startTunnelServer(t.Context(), t)
	backendGotRequest := make(chan struct{})
	finish := make(chan struct{})
	sess := connectRelayClient(t, s, addr, http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
		if r.URL.Path == "/open" {
			close(backendGotRequest)
			select {
			case <-finish:
			case <-r.Context().Done():
				return
			}
		}
		_, _ = io.WriteString(w, "done") // client checks response body
	}))

	hc := newHTTPClient(t)
	openURL := fmt.Sprintf("http://%s/client/bot/open", addr)
	reqCtx, cancelReq := context.WithCancel(t.Context())
	result := make(chan httpResult, 1)
	var reqWG sync.WaitGroup
	reqWG.Go(func() { result <- doGET(reqCtx, hc, openURL, nil) })
	t.Cleanup(func() {
		cancelReq()
		reqWG.Wait()
	})

	select {
	case <-backendGotRequest:
	case got := <-result:
		t.Fatalf("GET %q ended with %+v before reaching the backend", openURL, got)
	}

	// A relay client that shuts down takes no new requests and lets the open
	// ones finish. The relay server has seen the GoAway when it answers the
	// ping, as it reads the tunnel in order.
	if err := sess.GoAway(); err != nil {
		t.Fatalf("GoAway() failed: %v", err)
	}
	if _, err := sess.Ping(); err != nil {
		t.Fatalf("Ping() failed: %v", err)
	}

	newURL := fmt.Sprintf("http://%s/client/bot/new", addr)
	if got := doGET(t.Context(), hc, newURL, nil); got.err != nil || got.status != http.StatusBadGateway {
		t.Errorf("GET %q after GoAway = %+v, want status %d", newURL, got, http.StatusBadGateway)
	}
	if s.HasTunnel("bot") {
		t.Errorf("HasTunnel(%q) = true after a request failed with GoAway, want false", "bot")
	}

	close(finish)
	if got := <-result; got.err != nil || got.status != http.StatusOK || got.body != "done" {
		t.Errorf("GET %q open at GoAway = %+v, want status %d body %q", openURL, got, http.StatusOK, "done")
	}
}

func TestTunnelUsesHTTP2ForNormalRequestsAndHTTP1ForUpgrade(t *testing.T) {
	s, addr, _ := startTunnelServer(t.Context(), t)
	connectRelayClient(t, s, addr, http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
		_, _ = fmt.Fprintf(w, "HTTP/%d", r.ProtoMajor) // client checks response body
	}))

	hc := newHTTPClient(t)
	normalURL := fmt.Sprintf("http://%s/client/bot/normal", addr)
	if got := doGET(t.Context(), hc, normalURL, nil); got.err != nil || got.status != http.StatusOK || got.body != "HTTP/2" {
		t.Errorf("GET %q = %+v, want status %d body %q", normalURL, got, http.StatusOK, "HTTP/2")
	}
	upgradeURL := fmt.Sprintf("http://%s/client/bot/upgrade", addr)
	upgradeHdr := http.Header{"Connection": {"Upgrade"}, "Upgrade": {"websocket"}}
	if got := doGET(t.Context(), hc, upgradeURL, upgradeHdr); got.err != nil || got.status != http.StatusOK || got.body != "HTTP/1" {
		t.Errorf("GET %q (Upgrade) = %+v, want status %d body %q", upgradeURL, got, http.StatusOK, "HTTP/1")
	}
}

func TestTunnelWaitDuringStartupWindow(t *testing.T) {
	s, addr, _ := startTunnelServerWithConfig(t.Context(), t, Config{
		EnableTunnel:            true,
		TunnelWaitTimeout:       2 * time.Second,
		TunnelStartupWaitWindow: 5 * time.Second,
	})
	targetURL := fmt.Sprintf("http://%s/client/bot/hello", addr)
	resCh := startWaitingGET(t, newHTTPClient(t), targetURL)

	connectRelayClient(t, s, addr, http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
		_, _ = io.WriteString(w, "arrived") // client checks response body
	}))

	if got := <-resCh; got.err != nil || got.status != http.StatusOK || got.body != "arrived" {
		t.Errorf("GET %q during startup wait = %+v, want status %d body %q", targetURL, got, http.StatusOK, "arrived")
	}
}

func TestTunnelUnknownClientFailsFastAfterStartupWindow(t *testing.T) {
	_, addr, _ := startTunnelServerWithConfig(t.Context(), t, Config{
		EnableTunnel:            true,
		TunnelWaitTimeout:       5 * time.Second,
		TunnelStartupWaitWindow: time.Nanosecond,
	})

	reqCtx, cancel := context.WithTimeout(t.Context(), 2*time.Second)
	defer cancel()
	targetURL := fmt.Sprintf("http://%s/client/unknown/hello", addr)
	if got := doGET(reqCtx, newHTTPClient(t), targetURL, nil); got.err != nil || got.status != http.StatusServiceUnavailable {
		t.Errorf("GET %q after startup window = %+v, want status %d", targetURL, got, http.StatusServiceUnavailable)
	}
}

func TestTunnelDisabledSkipsStartupWait(t *testing.T) {
	_, addr, _ := startTunnelServerWithConfig(t.Context(), t, Config{
		EnableTunnel:            false,
		TunnelWaitTimeout:       5 * time.Second,
		TunnelStartupWaitWindow: 5 * time.Second,
	})

	reqCtx, cancel := context.WithTimeout(t.Context(), 2*time.Second)
	defer cancel()
	targetURL := fmt.Sprintf("http://%s/client/unknown/hello", addr)
	if got := doGET(reqCtx, newHTTPClient(t), targetURL, nil); got.err != nil || got.status != http.StatusServiceUnavailable {
		t.Errorf("GET %q with tunnel disabled = %+v, want status %d", targetURL, got, http.StatusServiceUnavailable)
	}
}

func TestTunnelWaitForPreviouslySeenClient(t *testing.T) {
	s, addr, _ := startTunnelServerWithConfig(t.Context(), t, Config{
		EnableTunnel:      true,
		TunnelWaitTimeout: 2 * time.Second,
	})
	first := connectRelayClient(t, s, addr, http.NotFoundHandler())
	if err := first.Close(); err != nil {
		t.Fatalf("first.Close() failed: %v", err)
	}
	if err := wait.PollUntilContextTimeout(t.Context(), 10*time.Millisecond, 2*time.Second, true, func(context.Context) (bool, error) {
		return !s.HasTunnel("bot"), nil
	}); err != nil {
		t.Fatalf("HasTunnel(%q) did not become false after closing first session: %v", "bot", err)
	}

	targetURL := fmt.Sprintf("http://%s/client/bot/again", addr)
	resCh := startWaitingGET(t, newHTTPClient(t), targetURL)
	connectRelayClient(t, s, addr, http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
		_, _ = io.WriteString(w, "reconnected") // client checks response body
	}))

	if got := <-resCh; got.err != nil || got.status != http.StatusOK || got.body != "reconnected" {
		t.Errorf("GET %q during reconnect wait = %+v, want status %d body %q", targetURL, got, http.StatusOK, "reconnected")
	}
}

func TestTunnelWaitAbortedReturns503AndDoesNotFallThrough(t *testing.T) {
	tests := []struct {
		name  string
		abort func(s *Server, cancel context.CancelFunc)
	}{
		{
			name: "context_cancelled",
			abort: func(_ *Server, cancel context.CancelFunc) {
				cancel()
			},
		},
		{
			name: "server_draining",
			abort: func(s *Server, _ context.CancelFunc) {
				s.tunnel.startDrain()
			},
		},
	}
	for _, tc := range tests {
		t.Run(tc.name, func(t *testing.T) {
			s := NewServer(Config{
				EnableTunnel:            true,
				TunnelWaitTimeout:       5 * time.Second,
				TunnelStartupWaitWindow: 5 * time.Second,
			})
			pollCh := make(chan *relaypb.HttpRequest, 1)
			s.b.m.Lock()
			s.b.req["bot"] = &backendState{reqChan: pollCh, lastActivity: time.Now()}
			s.b.m.Unlock()

			reqCtx, cancel := context.WithCancel(t.Context())
			defer cancel()
			rw := httptest.NewRecorder()
			req := httptest.NewRequestWithContext(reqCtx, http.MethodGet, "/client/bot/hello", nil)
			done := make(chan struct{})
			var wg sync.WaitGroup
			wg.Go(func() {
				defer close(done)
				s.userClientRequest(rw, req)
			})
			t.Cleanup(func() {
				cancel()
				s.tunnel.startDrain()
				cutoff := time.Now().Add(time.Hour)
				s.b.ReapInactiveBackends(cutoff)
				s.b.ReapInactiveRequests(cutoff)
				wg.Wait()
			})

			select {
			case <-done:
				t.Fatalf("userClientRequest() returned status %d before abort", rw.Code)
			case <-time.After(50 * time.Millisecond):
			}
			tc.abort(s, cancel)
			select {
			case <-done:
			case <-time.After(2 * time.Second):
				t.Fatal("userClientRequest() did not return within 2s after abort")
			}

			if rw.Code != http.StatusServiceUnavailable {
				t.Errorf("userClientRequest() status after %s = %d, want %d", tc.name, rw.Code, http.StatusServiceUnavailable)
			}
			if got := len(pollCh); got != 0 {
				t.Errorf("queued polling requests after %s = %d, want 0", tc.name, got)
			}
		})
	}
}

func TestTunnelWaitTimeoutFallsThroughToPolling(t *testing.T) {
	s := NewServer(Config{
		EnableTunnel:            true,
		TunnelWaitTimeout:       50 * time.Millisecond,
		TunnelStartupWaitWindow: 5 * time.Second,
	})
	pollCh := make(chan *relaypb.HttpRequest, 1)
	s.b.m.Lock()
	s.b.req["bot"] = &backendState{reqChan: pollCh, lastActivity: time.Now()}
	s.b.m.Unlock()

	rw := httptest.NewRecorder()
	req := httptest.NewRequestWithContext(t.Context(), http.MethodGet, "/client/bot/hello", nil)
	done := make(chan struct{})
	var wg sync.WaitGroup
	wg.Go(func() {
		defer close(done)
		s.userClientRequest(rw, req)
	})
	t.Cleanup(func() {
		s.tunnel.startDrain()
		cutoff := time.Now().Add(time.Hour)
		s.b.ReapInactiveBackends(cutoff)
		s.b.ReapInactiveRequests(cutoff)
		wg.Wait()
	})

	var gotReq *relaypb.HttpRequest
	select {
	case gotReq = <-pollCh:
	case <-done:
		t.Fatalf("userClientRequest() ended with status %d before falling through to polling", rw.Code)
	case <-time.After(2 * time.Second):
		t.Fatal("request did not fall through to polling within 2s after TunnelWaitTimeout")
	}
	if err := s.b.SendResponse(&relaypb.HttpResponse{
		Id:         gotReq.Id,
		StatusCode: proto.Int32(http.StatusOK),
		Body:       []byte("polled"),
		Eof:        proto.Bool(true),
	}); err != nil {
		t.Fatalf("SendResponse() failed: %v", err)
	}
	select {
	case <-done:
	case <-time.After(2 * time.Second):
		t.Fatal("userClientRequest() did not finish within 2s after polling response")
	}
	if rw.Code != http.StatusOK || rw.Body.String() != "polled" {
		t.Errorf("userClientRequest() after wait timeout = (%d, %q), want (%d, %q)", rw.Code, rw.Body.String(), http.StatusOK, "polled")
	}
}

func TestTunnelReapSeen(t *testing.T) {
	s := newTunnelServer(Config{TunnelWaitTimeout: 5 * time.Second})
	activeSess, _ := newPipeSession(t, nil)
	disconnectedSess, _ := newPipeSession(t, nil)
	if !s.registerSession("active", activeSess) {
		t.Fatalf("registerSession(%q) = false, want true", "active")
	}
	if !s.registerSession("disconnected", disconnectedSess) {
		t.Fatalf("registerSession(%q) = false, want true", "disconnected")
	}
	s.unregisterSession("disconnected", disconnectedSess)

	assertWaits := func(server, when string) {
		t.Helper()
		ctx, cancel := context.WithTimeout(t.Context(), 50*time.Millisecond)
		defer cancel()
		if got, err := s.acquireOrWaitSession(ctx, server); got != nil || !errors.Is(err, context.DeadlineExceeded) {
			t.Errorf("acquireOrWaitSession(%q) %s = (%p, %v), want (nil, %v)", server, when, got, err, context.DeadlineExceeded)
		}
	}

	// Cutoff before last activity keeps the disconnected client eligible to wait.
	s.reapSeen(time.Now().Add(-time.Minute))
	assertWaits("disconnected", "after past cutoff")

	// Cutoff after last activity reaps the disconnected client, but keeps the active one.
	s.reapSeen(time.Now().Add(time.Minute))
	ctx, cancel := context.WithTimeout(t.Context(), 2*time.Second)
	defer cancel()
	if got, err := s.acquireOrWaitSession(ctx, "disconnected"); got != nil || err != nil || ctx.Err() != nil {
		t.Errorf("acquireOrWaitSession(%q) after future cutoff = (%p, %v, ctx=%v), want immediate (nil, nil)", "disconnected", got, err, ctx.Err())
	}

	// If the active session closes before unregisterSession runs, it still waits.
	if err := activeSess.Close(); err != nil {
		t.Fatalf("activeSess.Close() failed: %v", err)
	}
	assertWaits("active", "after reapSeen while active")
}

func TestTunnelPollingClientStillWorksDuringDrain(t *testing.T) {
	s := NewServer(Config{
		EnableTunnel:            true,
		TunnelWaitTimeout:       5 * time.Second,
		TunnelStartupWaitWindow: 0,
	})
	pollCh := make(chan *relaypb.HttpRequest, 1)
	s.b.m.Lock()
	s.b.req["polling-only"] = &backendState{reqChan: pollCh, lastActivity: time.Now()}
	s.b.m.Unlock()

	s.tunnel.startDrain()

	rw := httptest.NewRecorder()
	req := httptest.NewRequestWithContext(t.Context(), http.MethodGet, "/client/polling-only/hello", nil)
	done := make(chan struct{})
	var wg sync.WaitGroup
	wg.Go(func() {
		defer close(done)
		s.userClientRequest(rw, req)
	})
	t.Cleanup(func() {
		cutoff := time.Now().Add(time.Hour)
		s.b.ReapInactiveBackends(cutoff)
		s.b.ReapInactiveRequests(cutoff)
		wg.Wait()
	})

	var gotReq *relaypb.HttpRequest
	select {
	case gotReq = <-pollCh:
	case <-done:
		t.Fatalf("userClientRequest() ended with status %d instead of falling through to polling", rw.Code)
	case <-time.After(2 * time.Second):
		t.Fatal("polling-only request did not reach polling channel within 2s during drain")
	}
	if err := s.b.SendResponse(&relaypb.HttpResponse{
		Id:         gotReq.Id,
		StatusCode: proto.Int32(http.StatusOK),
		Body:       []byte("polled"),
		Eof:        proto.Bool(true),
	}); err != nil {
		t.Fatalf("SendResponse() failed: %v", err)
	}
	select {
	case <-done:
	case <-time.After(2 * time.Second):
		t.Fatal("userClientRequest() did not finish within 2s after polling response")
	}
	if rw.Code != http.StatusOK || rw.Body.String() != "polled" {
		t.Errorf("userClientRequest() for polling-only client during drain = (%d, %q), want (%d, %q)", rw.Code, rw.Body.String(), http.StatusOK, "polled")
	}
}

func TestTunnelHandshakeMaxAgeHeader(t *testing.T) {
	tests := []struct {
		name       string
		maxAge     time.Duration
		wantHeader string
		wantSet    bool
	}{
		{
			name:       "enabled",
			maxAge:     45 * time.Minute,
			wantHeader: "45m0s",
			wantSet:    true,
		},
		{
			name:    "disabled",
			maxAge:  0,
			wantSet: false,
		},
		{
			name:    "negative",
			maxAge:  -time.Second,
			wantSet: false,
		},
	}
	for _, tc := range tests {
		t.Run(tc.name, func(t *testing.T) {
			ctx, cancel := context.WithCancel(t.Context())
			defer cancel()
			_, addr, _ := startTunnelServerWithConfig(ctx, t, Config{
				EnableTunnel: true,
				TunnelMaxAge: tc.maxAge,
			})

			wsURL := fmt.Sprintf("ws://%s%s", addr, httprelay.TunnelPath)
			ws, resp, err := websocket.Dial(t.Context(), wsURL, &websocket.DialOptions{
				HTTPClient: newHTTPClient(t),
				HTTPHeader: http.Header{serverNameHeader: {"bot"}},
			})
			if err != nil {
				t.Fatalf("websocket.Dial(%q) failed: %v", wsURL, err)
			}
			defer ws.CloseNow()

			vals := resp.Header.Values(httprelay.TunnelMaxAgeHeader)
			if !tc.wantSet {
				if len(vals) != 0 {
					t.Errorf("handshake header %s = %v, want absent", httprelay.TunnelMaxAgeHeader, vals)
				}
				return
			}
			if got := resp.Header.Get(httprelay.TunnelMaxAgeHeader); got != tc.wantHeader {
				t.Errorf("handshake header %s = %q, want %q", httprelay.TunnelMaxAgeHeader, got, tc.wantHeader)
			}
		})
	}
}

// tunnelSyncTest runs f inside a synctest bubble and clears yamux's global
// timerPool before and after so bubble-scoped timers do not leak across tests.
// Two runtime.GC calls are needed because the first moves sync.Pool entries to
// the victim cache and the second drops them. Callers must not use t.Parallel().
func tunnelSyncTest(t *testing.T, f func(t *testing.T)) {
	t.Helper()
	clearPool := func() {
		runtime.GC()
		runtime.GC()
	}
	clearPool()
	defer clearPool()
	synctest.Test(t, f)
}

func TestTunnelMaxAgeHardClosesSession(t *testing.T) {
	tunnelSyncTest(t, func(t *testing.T) {
		const maxAge = time.Minute
		ln := bufconn.Listen(64 << 10)
		srvCtx, stopServer := context.WithCancel(t.Context())
		s := NewServer(Config{
			EnableTunnel: true,
			TunnelMaxAge: maxAge,
		})
		stopped := make(chan struct{})
		go func() {
			defer close(stopped)
			s.StartOnListener(srvCtx, ln)
		}()
		defer func() {
			stopServer()
			<-stopped
		}()

		hc := &http.Client{Transport: &http.Transport{
			DialContext: func(ctx context.Context, _, _ string) (net.Conn, error) {
				return ln.DialContext(ctx)
			},
			DisableKeepAlives: true,
		}}
		wsURL := "ws://relay" + httprelay.TunnelPath
		ws, _, err := websocket.Dial(t.Context(), wsURL, &websocket.DialOptions{
			HTTPClient: hc,
			HTTPHeader: http.Header{serverNameHeader: {"bot"}},
		})
		if err != nil {
			t.Fatalf("websocket.Dial(%q) failed: %v", wsURL, err)
		}
		sess, err := yamux.Server(websocket.NetConn(context.WithoutCancel(t.Context()), ws, websocket.MessageBinary), httprelay.YamuxConfig())
		if err != nil {
			_ = ws.CloseNow() // setup error fails test below
			t.Fatalf("yamux.Server() failed: %v", err)
		}

		inFlight := make(chan struct{})
		backendCtx, cancelBackend := context.WithCancel(t.Context())
		protocols := new(http.Protocols)
		protocols.SetHTTP1(true)
		protocols.SetUnencryptedHTTP2(true)
		backend := &http.Server{
			Handler: http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
				close(inFlight)
				<-r.Context().Done()
			}),
			Protocols:   protocols,
			BaseContext: func(net.Listener) context.Context { return backendCtx },
		}
		var backendWG sync.WaitGroup
		backendWG.Go(func() {
			_ = backend.Serve(sess) // returns close error on teardown
		})
		defer func() {
			cancelBackend()
			_ = backend.Close() // may already be closed
			_ = sess.Close()    // may already be closed
			backendWG.Wait()
		}()

		synctest.Wait()
		if !s.HasTunnel("bot") {
			t.Fatalf("HasTunnel(%q) = false after websocket.Dial, want true", "bot")
		}

		reqCtx, cancelReq := context.WithCancel(t.Context())
		reqCh := make(chan httpResult, 1)
		var reqWG sync.WaitGroup
		const targetURL = "http://relay/client/bot/slow"
		reqWG.Go(func() {
			reqCh <- doGET(reqCtx, hc, targetURL, nil)
		})
		defer func() {
			cancelReq()
			reqWG.Wait()
		}()

		<-inFlight
		synctest.Wait()

		// Tunnel stays open with the request in flight right up to TunnelMaxAge.
		time.Sleep(maxAge - time.Millisecond)
		synctest.Wait()
		select {
		case <-sess.CloseChan():
			t.Fatal("tunnel closed before TunnelMaxAge elapsed")
		default:
		}

		// Crossing TunnelMaxAge hard-closes the session, unregisters it, and aborts the request.
		time.Sleep(2 * time.Millisecond)
		synctest.Wait()
		select {
		case <-sess.CloseChan():
		default:
			t.Fatal("tunnel stayed open past TunnelMaxAge")
		}
		select {
		case got := <-reqCh:
			if got.err == nil && got.status != http.StatusBadGateway {
				t.Errorf("GET %q after TunnelMaxAge close = %+v, want error or status %d", targetURL, got, http.StatusBadGateway)
			}
		default:
			t.Fatalf("GET %q stayed open after TunnelMaxAge close", targetURL)
		}
		if s.HasTunnel("bot") {
			t.Errorf("HasTunnel(%q) = true after TunnelMaxAge close, want false", "bot")
		}
	})
}
