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

package client

import (
	"context"
	"net"
	"net/http"
	"net/http/httptest"
	"os"
	"path/filepath"
	"runtime"
	"strings"
	"sync"
	"testing"
	"testing/synctest"
	"time"

	"github.com/coder/websocket"
	"github.com/googlecloudrobotics/core/src/go/pkg/httprelay"
	"github.com/hashicorp/yamux"
)

// tunnelSyncTest runs f inside a synctest bubble and clears yamux's global
// timerPool before and after. Callers must not use t.Parallel().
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

// newRefusedTunnelClient returns a tunnelClient for a relay server that answers
// every attempt to open a tunnel with handler.
func newRefusedTunnelClient(t *testing.T, handler http.HandlerFunc) *tunnelClient {
	t.Helper()
	relayServer := httptest.NewTestServer(t, handler)
	// Client sets the URL of the server.
	httpClient := relayServer.Client()
	cfg := DefaultClientConfig()
	cfg.RelayScheme = "http"
	cfg.RelayAddress = strings.TrimPrefix(relayServer.URL, "http://")
	return newTunnelClient(cfg, httpClient, http.DefaultTransport)
}

type testTunnelSession struct {
	serverSess *yamux.Session
	httpClient *http.Client
	cancelRun  context.CancelFunc
	serveDone  <-chan struct{}
	serveErr   error
}

// startTunnelSession pairs a tunnelClient with an in-memory yamux session and
// serves requests on it until cancelRun is called or the test ends.
func startTunnelSession(t *testing.T, backendHandler http.Handler) *testTunnelSession {
	t.Helper()
	backend := httptest.NewTestServer(t, backendHandler)
	// Client initializes URL on the in-memory test server.
	backendClient := backend.Client()
	cfg := DefaultClientConfig()
	cfg.BackendScheme = "http"
	cfg.BackendAddress = strings.TrimPrefix(backend.URL, "http://")
	c := newTunnelClient(cfg, http.DefaultClient, backendClient.Transport)

	serverPipe, clientPipe := net.Pipe()
	t.Cleanup(func() {
		_ = serverPipe.Close()
		_ = clientPipe.Close()
	})
	serverSess, err := yamux.Client(serverPipe, httprelay.YamuxConfig())
	if err != nil {
		t.Fatalf("yamux.Client() failed: %v", err)
	}
	clientSess, err := yamux.Server(clientPipe, httprelay.YamuxConfig())
	if err != nil {
		_ = serverSess.Close()
		t.Fatalf("yamux.Server() failed: %v", err)
	}

	runCtx, cancelRun := context.WithCancel(t.Context())
	serveDone := make(chan struct{})
	ts := &testTunnelSession{
		serverSess: serverSess,
		cancelRun:  cancelRun,
		serveDone:  serveDone,
		httpClient: &http.Client{
			Transport: &http.Transport{
				DialContext:       func(context.Context, string, string) (net.Conn, error) { return serverSess.Open() },
				DisableKeepAlives: true,
			},
		},
	}
	go func() {
		defer close(serveDone)
		ts.serveErr = c.serve(runCtx, clientSess)
	}()
	t.Cleanup(func() {
		cancelRun()
		_ = serverSess.Close()
		<-serveDone
	})
	return ts
}

func TestTunnelClientConnectErrorSaysWhyTunnelWasRefused(t *testing.T) {
	// A relay server from before the tunnel hands the attempt back to this
	// client as a user request, and handleRequest refuses it.
	const message = "the relay server has no WebSocket tunnel"
	var gotServerHeader string
	c := newRefusedTunnelClient(t, func(w http.ResponseWriter, r *http.Request) {
		gotServerHeader = r.Header.Get(serverNameHeader)
		http.Error(w, message, http.StatusNotFound)
	})

	_, err := c.connect(t.Context())
	if err == nil {
		t.Fatal("connect() error = nil, want non-nil")
	}
	if want := DefaultClientConfig().ServerName; gotServerHeader != want {
		t.Errorf("connect() %s header = %q, want %q", serverNameHeader, gotServerHeader, want)
	}
	for _, want := range []string{"404", message} {
		if !strings.Contains(err.Error(), want) {
			t.Errorf("connect() error = %q, want substring %q", err, want)
		}
	}
}

func TestTunnelClientBacksOffWhenTunnelIsRefused(t *testing.T) {
	synctest.Test(t, func(t *testing.T) {
		var mu sync.Mutex
		var attempts []time.Time
		c := newRefusedTunnelClient(t, func(w http.ResponseWriter, r *http.Request) {
			mu.Lock()
			attempts = append(attempts, time.Now())
			mu.Unlock()
			http.Error(w, "WebSocket relay disabled", http.StatusNotFound)
		})

		ctx, cancel := context.WithTimeout(t.Context(), time.Hour)
		defer cancel()
		c.run(ctx)

		mu.Lock()
		defer mu.Unlock()
		if len(attempts) < 3 {
			t.Fatalf("run() made %d attempts in 1h, want at least 3", len(attempts))
		}
		// The delays are changed by up to 50% at random.
		if first := attempts[1].Sub(attempts[0]); first > tunnelMinReconnectDelay*3/2 {
			t.Errorf("run() delay before second attempt = %v, want at most %v", first, tunnelMinReconnectDelay*3/2)
		}
		last := attempts[len(attempts)-1].Sub(attempts[len(attempts)-2])
		if last < tunnelMaxReconnectDelay/2 || last > tunnelMaxReconnectDelay*3/2 {
			t.Errorf("run() delay before last attempt after 1h = %v, want in [%v, %v]", last, tunnelMaxReconnectDelay/2, tunnelMaxReconnectDelay*3/2)
		}
	})
}

// backendRequest is what a backend got from the tunnel proxy.
type backendRequest struct {
	path          string
	query         string
	host          string
	authorization string
}

func TestTunnelClientProxyRequestToBackend(t *testing.T) {
	gotCh := make(chan backendRequest, 1)
	backend := httptest.NewServer(http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
		gotCh <- backendRequest{path: r.URL.Path, query: r.URL.RawQuery, host: r.Host, authorization: r.Header.Get("Authorization")}
		w.WriteHeader(http.StatusAccepted)
	}))
	defer backend.Close()
	backendAddress := strings.TrimPrefix(backend.URL, "http://")
	tokenFile := filepath.Join(t.TempDir(), "token")
	if err := os.WriteFile(tokenFile, []byte("token-of-relay-client"), 0600); err != nil {
		t.Fatalf("os.WriteFile(%q) failed: %v", tokenFile, err)
	}

	tests := []struct {
		name          string
		backendPath   string
		preserveHost  bool
		authTokenFile string
		want          backendRequest
	}{
		{
			name:         "default",
			preserveHost: true,
			want:         backendRequest{path: "/a/b", query: "x=1", host: "user.example.com", authorization: "Bearer token-of-user"},
		},
		{
			name:         "backend_path",
			backendPath:  "/prefix",
			preserveHost: true,
			want:         backendRequest{path: "/prefix/a/b", query: "x=1", host: "user.example.com", authorization: "Bearer token-of-user"},
		},
		{
			name:         "host_of_backend",
			preserveHost: false,
			want:         backendRequest{path: "/a/b", query: "x=1", host: backendAddress, authorization: "Bearer token-of-user"},
		},
		{
			name:          "authentication_token_file",
			preserveHost:  true,
			authTokenFile: tokenFile,
			want:          backendRequest{path: "/a/b", query: "x=1", host: "user.example.com", authorization: "Bearer token-of-relay-client"},
		},
	}
	for _, tc := range tests {
		t.Run(tc.name, func(t *testing.T) {
			cfg := DefaultClientConfig()
			cfg.BackendScheme = "http"
			cfg.BackendAddress = backendAddress
			cfg.BackendPath = tc.backendPath
			cfg.PreserveHost = tc.preserveHost
			cfg.AuthenticationTokenFile = tc.authTokenFile
			c := newTunnelClient(cfg, http.DefaultClient, http.DefaultTransport)

			req := httptest.NewRequest(http.MethodGet, "http://user.example.com/a/b?x=1", nil)
			req.Header.Set("Authorization", "Bearer token-of-user")
			rw := httptest.NewRecorder()
			c.proxy.ServeHTTP(rw, req)

			// The backend answers with a status that the proxy never sets.
			if rw.Code != http.StatusAccepted {
				t.Fatalf("proxy.ServeHTTP(%q) status = %d, want %d", req.URL, rw.Code, http.StatusAccepted)
			}
			if got := <-gotCh; got != tc.want {
				t.Errorf("proxy.ServeHTTP(%q) forwarded %+v, want %+v", req.URL, got, tc.want)
			}
		})
	}
}

func TestTunnelClientProxyBackendError(t *testing.T) {
	// A backend that refuses connections.
	backend := httptest.NewServer(nil)
	backend.Close()
	cfg := DefaultClientConfig()
	cfg.BackendScheme = "http"
	cfg.BackendAddress = strings.TrimPrefix(backend.URL, "http://")
	c := newTunnelClient(cfg, http.DefaultClient, http.DefaultTransport)

	req := httptest.NewRequest(http.MethodGet, "http://user.example.com/", nil)
	rw := httptest.NewRecorder()
	c.proxy.ServeHTTP(rw, req)

	if want := "Backend request failed"; rw.Code != http.StatusInternalServerError || !strings.Contains(rw.Body.String(), want) {
		t.Errorf("proxy.ServeHTTP(%q) = (%d, %q), want (%d, containing %q)", req.URL, rw.Code, rw.Body.String(), http.StatusInternalServerError, want)
	}
}

func TestTunnelClientBacksOffWhenTunnelClosesImmediately(t *testing.T) {
	tunnelSyncTest(t, func(t *testing.T) {
		var mu sync.Mutex
		var attempts []time.Time
		c := newRefusedTunnelClient(t, func(w http.ResponseWriter, r *http.Request) {
			mu.Lock()
			attempts = append(attempts, time.Now())
			mu.Unlock()
			ws, err := websocket.Accept(w, r, nil)
			if err != nil {
				return
			}
			_ = ws.Close(websocket.StatusNormalClosure, "")
		})

		ctx, cancel := context.WithTimeout(t.Context(), time.Hour)
		defer cancel()
		c.run(ctx)

		mu.Lock()
		defer mu.Unlock()
		if len(attempts) < 3 {
			t.Fatalf("run() made %d attempts in 1h, want at least 3", len(attempts))
		}
		if first := attempts[1].Sub(attempts[0]); first > tunnelMinReconnectDelay*3/2 {
			t.Errorf("run() delay before second attempt = %v, want at most %v", first, tunnelMinReconnectDelay*3/2)
		}
		last := attempts[len(attempts)-1].Sub(attempts[len(attempts)-2])
		if last < tunnelMaxReconnectDelay/2 || last > tunnelMaxReconnectDelay*3/2 {
			t.Errorf("run() delay before last attempt after 1h = %v, want in [%v, %v]", last, tunnelMaxReconnectDelay/2, tunnelMaxReconnectDelay*3/2)
		}
	})
}

func TestTunnelClientShutdownCutsOpenRequests(t *testing.T) {
	inFlight := make(chan struct{})
	backendCancelled := make(chan struct{})
	ts := startTunnelSession(t, http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
		close(inFlight)
		<-r.Context().Done()
		close(backendCancelled)
	}))

	const targetURL = "http://bot/stuck"
	reqDone := make(chan struct{})
	var reqErr error
	go func() {
		defer close(reqDone)
		req, err := http.NewRequestWithContext(t.Context(), http.MethodGet, targetURL, nil)
		if err != nil {
			reqErr = err
			return
		}
		resp, err := ts.httpClient.Do(req)
		if err == nil {
			resp.Body.Close()
		}
		reqErr = err
	}()
	t.Cleanup(func() { <-reqDone })

	select {
	case <-inFlight:
	case <-reqDone:
		t.Fatalf("GET %q ended with %v before reaching backend", targetURL, reqErr)
	}
	ts.cancelRun()

	for name, ch := range map[string]<-chan struct{}{
		"serve":           ts.serveDone,
		"server session":  ts.serverSess.CloseChan(),
		"backend request": backendCancelled,
		"open request":    reqDone,
	} {
		select {
		case <-ch:
		case <-time.After(2 * time.Second):
			t.Errorf("%s still running 2s after shutdown", name)
		}
	}
	if ts.serveErr != nil {
		t.Errorf("serve() after shutdown = %v, want nil", ts.serveErr)
	}
	if reqErr == nil {
		t.Error("GET of open request at shutdown succeeded, want error")
	}
}
