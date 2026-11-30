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
	"github.com/hashicorp/yamux"
)

// startWSServer starts a relay server with the WebSocket wire enabled. It
// returns the server, its address and a channel that is closed when the server
// has stopped. The test waits for that before it ends.
func startWSServer(ctx context.Context, t *testing.T) (*Server, string, <-chan struct{}) {
	t.Helper()
	ln, err := net.Listen("tcp", "127.0.0.1:0")
	if err != nil {
		t.Fatalf("net.Listen() failed: %v", err)
	}
	s := NewServer(Config{WSWire: true})
	stopped := make(chan struct{})
	go func() {
		defer close(stopped)
		s.StartOnListener(ctx, ln)
	}()
	t.Cleanup(func() { <-stopped })
	return s, ln.Addr().String(), stopped
}

// connectRelayClient opens a tunnel for the server name "bot" the way
// http-relay-client does, serves handler on it and waits until the relay
// server has registered it.
func connectRelayClient(t *testing.T, s *Server, addr string, handler http.Handler) *yamux.Session {
	t.Helper()
	wsURL := fmt.Sprintf("ws://%s%s?server=bot", addr, httprelay.WSPath)
	ws, _, err := websocket.Dial(t.Context(), wsURL, nil)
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
	go func() {
		_ = backend.Serve(sess)
	}()
	t.Cleanup(func() { backend.Close() })

	deadline := time.Now().Add(2 * time.Second)
	for !s.HasWSSession("bot") {
		if time.Now().After(deadline) {
			t.Fatal("timed out waiting for the relay server to register the WebSocket session")
		}
		time.Sleep(5 * time.Millisecond)
	}
	return sess
}

func TestWSRelayMissingServerParam(t *testing.T) {
	s := NewServer(Config{WSWire: true})
	req := httptest.NewRequest(http.MethodGet, httprelay.WSPath, nil)
	rw := httptest.NewRecorder()
	s.Handler().ServeHTTP(rw, req)
	if rw.Code != http.StatusBadRequest {
		t.Errorf("GET %s without server parameter: status = %d, want %d", httprelay.WSPath, rw.Code, http.StatusBadRequest)
	}
}

func TestWSRelayDisabledReturnsNotFound(t *testing.T) {
	s := NewServer(Config{})
	req := httptest.NewRequest(http.MethodGet, httprelay.WSPath+"?server=bot", nil)
	rw := httptest.NewRecorder()
	s.Handler().ServeHTTP(rw, req)
	if rw.Code != http.StatusNotFound {
		t.Errorf("GET %s with WSWire=false: status = %d, want %d", httprelay.WSPath, rw.Code, http.StatusNotFound)
	}
}

func TestWSRelayProxiesHTTPRequestsOverYamux(t *testing.T) {
	s, addr, _ := startWSServer(t.Context(), t)
	if s.HasWSSession("bot") {
		t.Fatal("HasWSSession(\"bot\") = true before connect, want false")
	}
	connectRelayClient(t, s, addr, http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
		body, _ := io.ReadAll(r.Body)
		w.Header().Set("X-Backend-Uri", r.RequestURI)
		w.Header().Set("X-Backend-Forwarded-For", r.Header.Get("X-Forwarded-For"))
		w.WriteHeader(http.StatusAccepted)
		fmt.Fprintf(w, "echo:%s", body)
	}))

	targetURL := fmt.Sprintf("http://%s/client/bot/hello/world?a=b", addr)
	req, err := http.NewRequestWithContext(t.Context(), http.MethodPost, targetURL, strings.NewReader("payload"))
	if err != nil {
		t.Fatalf("http.NewRequest(%q) failed: %v", targetURL, err)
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

func TestWSRelayMovesGRPCStatusToTrailers(t *testing.T) {
	s, addr, _ := startWSServer(t.Context(), t)
	// A gRPC Trailers-Only response: the status is in the headers, no body.
	connectRelayClient(t, s, addr, http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
		w.Header().Set("Content-Type", "application/grpc")
		w.Header().Set("Grpc-Status", "12")
		w.Header().Set("Grpc-Message", "unimplemented")
	}))

	targetURL := fmt.Sprintf("http://%s/client/bot/pkg.Service/Method", addr)
	resp, err := http.Get(targetURL)
	if err != nil {
		t.Fatalf("GET %q failed: %v", targetURL, err)
	}
	defer resp.Body.Close()
	if _, err := io.Copy(io.Discard, resp.Body); err != nil {
		t.Fatalf("reading body of %q failed: %v", targetURL, err)
	}
	if got := resp.Header.Get("Grpc-Status"); got != "" {
		t.Errorf("header Grpc-Status = %q, want it only in the trailers", got)
	}
	if got, want := resp.Trailer.Get("Grpc-Status"), "12"; got != want {
		t.Errorf("trailer Grpc-Status = %q, want %q", got, want)
	}
	if got, want := resp.Trailer.Get("Grpc-Message"), "unimplemented"; got != want {
		t.Errorf("trailer Grpc-Message = %q, want %q", got, want)
	}
}

func TestWSRelayKeepsGRPCWebStatusInHeaders(t *testing.T) {
	s, addr, _ := startWSServer(t.Context(), t)
	connectRelayClient(t, s, addr, http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
		w.Header().Set("Content-Type", "application/grpc-web+proto")
		w.Header().Set("Grpc-Status", "12")
	}))

	targetURL := fmt.Sprintf("http://%s/client/bot/pkg.Service/Method", addr)
	resp, err := http.Get(targetURL)
	if err != nil {
		t.Fatalf("GET %q failed: %v", targetURL, err)
	}
	resp.Body.Close()
	if got, want := resp.Header.Get("Grpc-Status"), "12"; got != want {
		t.Errorf("header Grpc-Status = %q, want %q", got, want)
	}
}

func TestWSRelayShutdownAnswersPendingRequest(t *testing.T) {
	ctx, shutdown := context.WithCancel(t.Context())
	defer shutdown()
	s, addr, stopped := startWSServer(ctx, t)
	backendGotRequest := make(chan struct{})
	sess := connectRelayClient(t, s, addr, http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
		close(backendGotRequest)
		<-r.Context().Done()
	}))

	status := make(chan int, 1)
	go func() {
		resp, err := http.Get(fmt.Sprintf("http://%s/client/bot/slow", addr))
		if err != nil {
			status <- 0
			return
		}
		resp.Body.Close()
		status <- resp.StatusCode
	}()
	<-backendGotRequest
	shutdown()

	if got := <-status; got != http.StatusBadGateway {
		t.Errorf("status of the pending request after shutdown = %d, want %d", got, http.StatusBadGateway)
	}
	for name, ch := range map[string]<-chan struct{}{"relay server": stopped, "relay client session": sess.CloseChan()} {
		select {
		case <-ch:
		case <-time.After(5 * time.Second):
			t.Errorf("%s still running 5s after shutdown", name)
		}
	}
}

func TestWSRelaySendsInstanceIDWhenTunnelIsOpened(t *testing.T) {
	s, addr, _ := startWSServer(t.Context(), t)
	wsURL := fmt.Sprintf("ws://%s%s?server=bot", addr, httprelay.WSPath)
	ws, resp, err := websocket.Dial(t.Context(), wsURL, nil)
	if err != nil {
		t.Fatalf("websocket.Dial(%q) failed: %v", wsURL, err)
	}
	defer ws.CloseNow()
	if got := resp.Header.Get(httprelay.ServerIDHeader); got != s.ws.id {
		t.Errorf("GET %s: header %s = %q, want %q", httprelay.WSPath, httprelay.ServerIDHeader, got, s.ws.id)
	}
}

func TestWSRelayAnswersPollOfTunnelOnOtherInstanceAtOnce(t *testing.T) {
	s := NewServer(Config{WSWire: true})
	req := httptest.NewRequest(http.MethodGet, "/server/request?server=bot", nil)
	req.Header.Set(httprelay.ServerIDHeader, "other-instance")
	rw := httptest.NewRecorder()
	s.serverRequest(rw, req)

	// An idle poll ends with the same status after getRequestTimeout; the
	// message tells the two apart.
	if rw.Code != http.StatusRequestTimeout || !strings.Contains(rw.Body.String(), "another relay server instance") {
		t.Errorf("poll with the ID of another instance = %d %q, want %d and a message about another instance", rw.Code, rw.Body.String(), http.StatusRequestTimeout)
	}
	if got := rw.Header().Get(httprelay.ServerIDHeader); got != s.ws.id {
		t.Errorf("poll with the ID of another instance: header %s = %q, want %q", httprelay.ServerIDHeader, got, s.ws.id)
	}
}

func TestWSRelayKeepsNewestSessionWhenPreviousOneCloses(t *testing.T) {
	newSession := func() *yamux.Session {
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

	w := newWSRelay()
	w.registerSession("bot", previous)
	w.registerSession("bot", newest)
	w.unregisterSession("bot", previous)
	if got := w.session("bot"); got != newest {
		t.Errorf("session(\"bot\") after the previous session was unregistered = %p, want the newest session %p", got, newest)
	}
	w.unregisterSession("bot", newest)
	if got := w.session("bot"); got != nil {
		t.Errorf("session(\"bot\") after the newest session was unregistered = %p, want nil", got)
	}
}

func TestWSRelayClosesSessionWhenStreamCannotBeOpened(t *testing.T) {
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

	w := newWSRelay()
	ctx := context.WithValue(t.Context(), targetKey{}, proxyTarget{
		server: "bot",
		path:   "/",
		sess:   sess,
	})
	if _, err := w.dialStream(ctx, "", ""); err == nil {
		t.Fatal("dialStream() = nil, want connection write timeout error")
	}

	select {
	case <-sess.CloseChan():
	case <-time.After(5 * time.Second):
		t.Fatal("relay client session still open 5s after dialStream failed")
	}
}
