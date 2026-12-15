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
	"strings"
	"testing"
	"time"

	"github.com/coder/websocket"
	"github.com/googlecloudrobotics/core/src/go/pkg/httprelay"
	pb "github.com/googlecloudrobotics/core/src/proto/http-relay"
	"github.com/hashicorp/yamux"
	"google.golang.org/grpc"
	"google.golang.org/grpc/codes"
	"google.golang.org/grpc/credentials/insecure"
	"google.golang.org/grpc/metadata"
	"google.golang.org/grpc/status"
	"k8s.io/apimachinery/pkg/util/wait"
)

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
		HTTPHeader: http.Header{"X-Server-Name": {"bot"}},
	})
	if err != nil {
		t.Fatalf("websocket.Dial(%q) failed: %v", wsURL, err)
	}
	sess, err := yamux.Server(websocket.NetConn(t.Context(), ws, websocket.MessageBinary), httprelay.YamuxConfig())
	if err != nil {
		t.Fatalf("yamux.Server() failed: %v", err)
	}
	t.Cleanup(func() { sess.Close() })

	// Serve HTTP directly on the yamux session acting as a net.Listener.
	backend := &http.Server{Handler: handler}
	backendDone := make(chan struct{})
	go func() {
		defer close(backendDone)
		backend.Serve(sess)
	}()
	t.Cleanup(func() {
		backend.Close()
		<-backendDone
	})

	if err := wait.PollUntilContextTimeout(t.Context(), 10*time.Millisecond, 2*time.Second, true, func(ctx context.Context) (bool, error) {
		serverSess := s.tunnel.session("bot")
		return serverSess != nil && serverSess != origServerSess, nil
	}); err != nil {
		t.Fatalf("waiting for the relay server to register the WebSocket session: %v", err)
	}

	return sess
}

func TestTunnelRejectedWithoutServerNameHeader(t *testing.T) {
	s := NewServer(Config{EnableTunnel: true})
	req := httptest.NewRequest(http.MethodGet, httprelay.TunnelPath, nil)
	rw := httptest.NewRecorder()
	s.Handler().ServeHTTP(rw, req)
	if rw.Code != http.StatusBadRequest {
		t.Errorf("GET %s without X-Server-Name header: status = %d, want %d", httprelay.TunnelPath, rw.Code, http.StatusBadRequest)
	}
}

func TestTunnelConnectsWithServerNameHeader(t *testing.T) {
	s, addr, _ := startTunnelServer(t.Context(), t)
	wsURL := fmt.Sprintf("ws://%s%s", addr, httprelay.TunnelPath)
	ws, _, err := websocket.Dial(t.Context(), wsURL, &websocket.DialOptions{
		HTTPHeader: http.Header{"X-Server-Name": {"header-bot"}},
	})
	if err != nil {
		t.Fatalf("websocket.Dial(%q) with X-Server-Name failed: %v", wsURL, err)
	}
	defer ws.CloseNow()

	if err := wait.PollUntilContextTimeout(t.Context(), time.Millisecond, 2*time.Second, true, func(ctx context.Context) (bool, error) {
		return s.HasTunnel("header-bot"), nil
	}); err != nil {
		t.Errorf("waiting for tunnel registered via X-Server-Name header: %v", err)
	}
}

func TestTunnelDisabledReturnsNotFound(t *testing.T) {
	s := NewServer(Config{})
	req := httptest.NewRequest(http.MethodGet, httprelay.TunnelPath, nil)
	req.Header.Set("X-Server-Name", "bot")
	rw := httptest.NewRecorder()
	s.Handler().ServeHTTP(rw, req)
	if rw.Code != http.StatusNotFound {
		t.Errorf("GET %s with EnableTunnel=false: status = %d, want %d", httprelay.TunnelPath, rw.Code, http.StatusNotFound)
	}
}

func TestTunnelProxiesHTTPRequests(t *testing.T) {
	s, addr, _ := startTunnelServer(t.Context(), t)
	if s.HasTunnel("bot") {
		t.Fatal("HasTunnel(\"bot\") = true before connect, want false")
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
		fmt.Fprintf(w, "echo:%s", body)
	}))

	targetURL := fmt.Sprintf("http://%s/client/bot/hello/world?a=b", addr)
	req, err := http.NewRequestWithContext(t.Context(), http.MethodPost, targetURL, strings.NewReader("payload"))
	if err != nil {
		t.Fatalf("http.NewRequestWithContext(%q) failed: %v", targetURL, err)
	}
	req.Header.Set("X-Forwarded-For", "192.0.2.1")
	resp, err := http.DefaultClient.Do(req)
	if err != nil {
		t.Fatalf("POST %q failed: %v", targetURL, err)
	}
	defer resp.Body.Close()
	gotBody, err := io.ReadAll(resp.Body)
	if err != nil {
		t.Fatalf("io.ReadAll(resp.Body) failed: %v", err)
	}
	if resp.StatusCode != http.StatusAccepted {
		t.Errorf("POST %q status = %d, want %d", targetURL, resp.StatusCode, http.StatusAccepted)
	}
	if got, want := resp.Header.Get("X-Backend-Uri"), "/hello/world?a=b"; got != want {
		t.Errorf("backend request URI = %q, want %q", got, want)
	}
	if got, want := resp.Header.Get("X-Backend-Forwarded-For"), "192.0.2.1"; got != want {
		t.Errorf("backend X-Forwarded-For = %q, want %q", got, want)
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

	conn, err := grpc.NewClient("passthrough:///"+addr, grpc.WithTransportCredentials(insecure.NewCredentials()))
	if err != nil {
		t.Fatalf("grpc.NewClient(%q) failed: %v", addr, err)
	}
	defer conn.Close()

	// If the relay server flushes HEADERS without END_STREAM (for example, when
	// httputil.ReverseProxy.FlushInterval is -1) and follows with an empty DATA
	// frame, grpc-go fails with codes.Internal instead of reading the
	// Trailers-Only status from the initial HEADERS frame.
	ctx := metadata.AppendToOutgoingContext(t.Context(), "x-server-name", "bot")
	err = conn.Invoke(ctx, "/pkg.Service/Method", new(pb.HttpRequest), new(pb.HttpRequest))
	st, ok := status.FromError(err)
	if !ok {
		t.Fatalf("Invoke() error = %v, want gRPC status error", err)
	}
	if st.Code() != codes.Unimplemented {
		t.Errorf("Invoke() status code = %v, want %v (message: %q)", st.Code(), codes.Unimplemented, st.Message())
	}
	if st.Message() != "unimplemented" {
		t.Errorf("Invoke() status message = %q, want %q", st.Message(), "unimplemented")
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
			case <-t.Context().Done():
				return
			}
		}
		w.Write([]byte("done"))
	}))
	get := func(path string, header http.Header) string {
		req, err := http.NewRequestWithContext(t.Context(), http.MethodGet, fmt.Sprintf("http://%s%s", addr, path), nil)
		if err != nil {
			return err.Error()
		}
		req.Header = header
		resp, err := http.DefaultClient.Do(req)
		if err != nil {
			return err.Error()
		}
		defer resp.Body.Close()
		body, err := io.ReadAll(resp.Body)
		if err != nil {
			return err.Error()
		}
		return fmt.Sprintf("%d %s", resp.StatusCode, strings.TrimSpace(string(body)))
	}

	open := make(chan string, 1)
	go func() { open <- get("/client/bot/open", nil) }()
	select {
	case <-backendGotRequest:
	case got := <-open:
		t.Fatalf("GET of the open request ended with %q before it reached the backend", got)
	}
	shutdown()
	<-s.tunnel.draining

	// During the delay the tunnel still serves, and no new tunnel is accepted.
	if got, want := get("/client/bot/new", nil), "200 done"; got != want {
		t.Errorf("GET of a new request during the shutdown delay = %q, want %q", got, want)
	}
	if got, want := get(httprelay.TunnelPath, http.Header{"X-Server-Name": {"late"}}), "503 Relay server is shutting down"; got != want {
		t.Errorf("GET %s during the shutdown delay = %q, want %q", httprelay.TunnelPath, got, want)
	}
	close(finish)
	if got, want := <-open, "200 done"; got != want {
		t.Errorf("GET of the request that was open at shutdown = %q, want %q", got, want)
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

	type getResult struct {
		status int
		err    error
	}
	resCh := make(chan getResult, 1)
	go func() {
		resp, err := http.Get(fmt.Sprintf("http://%s/client/bot/never", addr))
		if err != nil {
			resCh <- getResult{err: err}
			return
		}
		resp.Body.Close()
		resCh <- getResult{status: resp.StatusCode}
	}()
	select {
	case <-backendGotRequest:
	case got := <-resCh:
		t.Fatalf("the open request ended with (status=%d, err=%v) before it reached the backend", got.status, got.err)
	}
	shutdown()

	if got := <-resCh; got.err != nil || got.status != http.StatusBadGateway {
		t.Errorf("GET of open request at shutdown = (status=%d, err=%v), want (%d, nil)", got.status, got.err, http.StatusBadGateway)
	}
	for name, ch := range map[string]<-chan struct{}{"relay server": stopped, "relay client session": sess.CloseChan()} {
		select {
		case <-ch:
		case <-time.After(5 * time.Second):
			t.Errorf("%s still running 5s after shutdown", name)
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
		t.Error("the tunnel is still open after the relay server stopped")
	}
}

func TestTunnelRefusesSessionWhileDraining(t *testing.T) {
	// Create an open yamux session over an in-memory pipe. c2 stays open until
	// cleanup so yamux's read loop does not hit EOF and close the session early.
	c1, c2 := net.Pipe()
	defer c2.Close()
	sess, err := yamux.Client(c1, httprelay.YamuxConfig())
	if err != nil {
		t.Fatalf("yamux.Client() failed: %v", err)
	}
	defer sess.Close()

	s := newTunnelServer()
	s.startDrain()
	if s.registerSession("bot", sess) {
		t.Error("registerSession() = true while draining, want false")
	}
	if got := s.session("bot"); got != nil {
		t.Errorf("session(\"bot\") while draining = %p, want nil", got)
	}
}

func TestTunnelKeepsNewestSessionWhenPreviousOneCloses(t *testing.T) {
	newSession := func() *yamux.Session {
		// Create an open yamux session over an in-memory pipe. c2 stays open until
		// cleanup so yamux's read loop does not hit EOF and close the session early.
		c1, c2 := net.Pipe()
		t.Cleanup(func() { c2.Close() })
		sess, err := yamux.Client(c1, httprelay.YamuxConfig())
		if err != nil {
			t.Fatalf("yamux.Client() failed: %v", err)
		}
		t.Cleanup(func() { sess.Close() })
		return sess
	}
	previous, newest := newSession(), newSession()

	s := newTunnelServer()
	s.registerSession("bot", previous)
	s.registerSession("bot", newest)
	s.unregisterSession("bot", previous)
	if got := s.session("bot"); got != newest {
		t.Errorf("session(\"bot\") after the previous session was unregistered = %p, want the newest session %p", got, newest)
	}
	s.unregisterSession("bot", newest)
	if got := s.session("bot"); got != nil {
		t.Errorf("session(\"bot\") after the newest session was unregistered = %p, want nil", got)
	}
}

func TestTunnelClosesSessionWhenStreamCannotBeOpened(t *testing.T) {
	// net.Pipe blocks writes until the peer reads, so yamux.Open times out
	// with ErrConnectionWriteTimeout while leaving the session open.
	c1, c2 := net.Pipe()
	defer c2.Close()

	cfg := httprelay.YamuxConfig()
	cfg.EnableKeepAlive = false
	cfg.ConnectionWriteTimeout = 20 * time.Millisecond
	sess, err := yamux.Client(c1, cfg)
	if err != nil {
		t.Fatalf("yamux.Client() failed: %v", err)
	}
	defer sess.Close()

	s := newTunnelServer()
	ctx := context.WithValue(t.Context(), proxyTargetContextKey{}, proxyTarget{
		server:  "bot",
		path:    "/",
		session: sess,
	})
	if _, err := s.dialStream(ctx, "", ""); !errors.Is(err, yamux.ErrConnectionWriteTimeout) {
		t.Fatalf("dialStream() error = %v, want %v", err, yamux.ErrConnectionWriteTimeout)
	}

	select {
	case <-sess.CloseChan():
	case <-time.After(5 * time.Second):
		t.Fatal("relay client session still open 5s after dialStream failed")
	}
}

func TestTunnelRequestCancelledWhileStreamOpens(t *testing.T) {
	// net.Pipe blocks writes until the peer reads, so yamux.Open times out
	// when the peer does not read all of its first frame.
	c1, c2 := net.Pipe()
	defer c2.Close()

	cfg := httprelay.YamuxConfig()
	cfg.EnableKeepAlive = false
	cfg.ConnectionWriteTimeout = time.Second
	sess, err := yamux.Client(c1, cfg)
	if err != nil {
		t.Fatalf("yamux.Client() failed: %v", err)
	}
	defer sess.Close()

	// The user client gives up as soon as the stream is being opened.
	ctx, cancel := context.WithCancel(t.Context())
	go func() {
		c2.Read(make([]byte, 1))
		cancel()
	}()
	s := newTunnelServer()
	rw := httptest.NewRecorder()
	req := httptest.NewRequest(http.MethodGet, "/client/bot/slow", nil)
	s.proxyRequest(ctx, rw, req, backendContext{ServerName: "bot", Path: "/slow"}, sess)
	if rw.Code != http.StatusBadGateway {
		t.Errorf("status of the cancelled request = %d, want %d", rw.Code, http.StatusBadGateway)
	}
	// A request that ignores the cancellation ends only when the stream
	// cannot be opened, which closes the session first.
	if sess.IsClosed() {
		t.Error("proxyRequest() returned after the stream could not be opened, want it to return when the request is cancelled")
	}

	// The transport still waits for the stream after the request has ended,
	// and closes the session when the stream cannot be opened.
	select {
	case <-sess.CloseChan():
	case <-time.After(5 * time.Second):
		t.Fatal("relay client session still open 5s after the stream could not be opened")
	}
}

func TestTunnelGoAwayKeepsOpenRequests(t *testing.T) {
	s, addr, _ := startTunnelServer(t.Context(), t)
	backendGotRequest := make(chan struct{})
	finish := make(chan struct{})
	sess := connectRelayClient(t, s, addr, http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
		close(backendGotRequest)
		select {
		case <-finish:
		case <-t.Context().Done():
			return
		}
		w.Write([]byte("done"))
	}))

	result := make(chan string, 1)
	go func() {
		resp, err := http.Get(fmt.Sprintf("http://%s/client/bot/open", addr))
		if err != nil {
			result <- err.Error()
			return
		}
		defer resp.Body.Close()
		body, err := io.ReadAll(resp.Body)
		if err != nil {
			result <- fmt.Sprintf("io.ReadAll(resp.Body) failed: %v", err)
			return
		}
		result <- fmt.Sprintf("%d %s", resp.StatusCode, body)
	}()
	select {
	case <-backendGotRequest:
	case got := <-result:
		t.Fatalf("the open request ended with %q before it reached the backend", got)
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

	targetURL := fmt.Sprintf("http://%s/client/bot/new", addr)
	resp, err := http.Get(targetURL)
	if err != nil {
		t.Fatalf("GET %q failed: %v", targetURL, err)
	}
	resp.Body.Close()
	if resp.StatusCode != http.StatusBadGateway {
		t.Errorf("GET %q after GoAway: status = %d, want %d", targetURL, resp.StatusCode, http.StatusBadGateway)
	}
	if s.HasTunnel("bot") {
		t.Error("HasTunnel(\"bot\") = true after a request failed with GoAway, want false")
	}

	close(finish)
	if got, want := <-result, "200 done"; got != want {
		t.Errorf("the request that was open at GoAway ended with %q, want %q", got, want)
	}
}
