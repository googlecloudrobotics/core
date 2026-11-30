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
	"net/http"
	"net/http/httptest"
	"os"
	"path/filepath"
	"strings"
	"sync"
	"testing"
	"testing/synctest"
	"time"
)

// newRefusedWSRelay returns a wsRelay for a relay server that answers every
// attempt to open a tunnel with handler.
func newRefusedWSRelay(t *testing.T, handler http.HandlerFunc) *wsRelay {
	t.Helper()
	relayServer := httptest.NewTestServer(t, handler)
	// Client sets the URL of the server.
	httpClient := relayServer.Client()
	cfg := DefaultClientConfig()
	cfg.RelayScheme = "http"
	cfg.RelayAddress = strings.TrimPrefix(relayServer.URL, "http://")
	return newWSRelay(cfg, httpClient, http.DefaultTransport)
}

func TestWSRelayConnectErrorSaysWhyTunnelWasRefused(t *testing.T) {
	// A relay server without the tunnel treats /server/ws as a user request.
	const message = `missing required header "X-Server-Name" for path "/server/ws"`
	wsr := newRefusedWSRelay(t, func(w http.ResponseWriter, r *http.Request) {
		http.Error(w, message, http.StatusBadRequest)
	})

	_, _, err := wsr.connect(t.Context())
	if err == nil {
		t.Fatal("connect() = nil, want an error")
	}
	for _, want := range []string{"400", message} {
		if !strings.Contains(err.Error(), want) {
			t.Errorf("connect() = %q, want it to contain %q", err, want)
		}
	}
}

func TestWSRelayBacksOffWhenTunnelIsRefused(t *testing.T) {
	synctest.Test(t, func(t *testing.T) {
		var mu sync.Mutex
		var attempts []time.Time
		wsr := newRefusedWSRelay(t, func(w http.ResponseWriter, r *http.Request) {
			mu.Lock()
			attempts = append(attempts, time.Now())
			mu.Unlock()
			http.Error(w, "WebSocket relay disabled", http.StatusNotFound)
		})

		ctx, cancel := context.WithTimeout(t.Context(), time.Hour)
		defer cancel()
		wsr.run(ctx)

		mu.Lock()
		defer mu.Unlock()
		if len(attempts) < 3 {
			t.Fatalf("attempts in an hour = %d, want at least 3", len(attempts))
		}
		// The delays are changed by up to 50% at random.
		if first := attempts[1].Sub(attempts[0]); first > wsMinReconnectDelay*3/2 {
			t.Errorf("delay before the second attempt = %v, want at most %v", first, wsMinReconnectDelay*3/2)
		}
		last := attempts[len(attempts)-1].Sub(attempts[len(attempts)-2])
		if last < wsMaxReconnectDelay/2 || last > wsMaxReconnectDelay*3/2 {
			t.Errorf("delay before the last attempt, after an hour = %v, want between %v and %v", last, wsMaxReconnectDelay/2, wsMaxReconnectDelay*3/2)
		}
	})
}

// backendRequest is what a backend got from the handler of the tunnel.
type backendRequest struct {
	path          string
	query         string
	host          string
	authorization string
}

func TestWSRelayHandlerRequestToBackend(t *testing.T) {
	got := make(chan backendRequest, 1)
	backend := httptest.NewServer(http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
		got <- backendRequest{path: r.URL.Path, query: r.URL.RawQuery, host: r.Host, authorization: r.Header.Get("Authorization")}
		w.WriteHeader(http.StatusAccepted)
	}))
	defer backend.Close()
	backendAddress := strings.TrimPrefix(backend.URL, "http://")
	tokenFile := filepath.Join(t.TempDir(), "token")
	if err := os.WriteFile(tokenFile, []byte("token-of-relay-client"), 0600); err != nil {
		t.Fatalf("os.WriteFile(%q) failed: %v", tokenFile, err)
	}

	tests := []struct {
		name   string
		config func(cfg *ClientConfig)
		want   backendRequest
	}{
		{
			name:   "default",
			config: func(cfg *ClientConfig) {},
			want:   backendRequest{path: "/a/b", query: "x=1", host: "user.example.com", authorization: "Bearer token-of-user"},
		},
		{
			name:   "backend_path",
			config: func(cfg *ClientConfig) { cfg.BackendPath = "/prefix" },
			want:   backendRequest{path: "/prefix/a/b", query: "x=1", host: "user.example.com", authorization: "Bearer token-of-user"},
		},
		{
			name:   "host_of_backend",
			config: func(cfg *ClientConfig) { cfg.PreserveHost = false },
			want:   backendRequest{path: "/a/b", query: "x=1", host: backendAddress, authorization: "Bearer token-of-user"},
		},
		{
			name:   "authentication_token_file",
			config: func(cfg *ClientConfig) { cfg.AuthenticationTokenFile = tokenFile },
			want:   backendRequest{path: "/a/b", query: "x=1", host: "user.example.com", authorization: "Bearer token-of-relay-client"},
		},
	}
	for _, tc := range tests {
		t.Run(tc.name, func(t *testing.T) {
			cfg := DefaultClientConfig()
			cfg.BackendScheme = "http"
			cfg.BackendAddress = backendAddress
			tc.config(&cfg)
			wsr := newWSRelay(cfg, http.DefaultClient, http.DefaultTransport)

			req := httptest.NewRequest(http.MethodGet, "http://user.example.com/a/b?x=1", nil)
			req.Header.Set("Authorization", "Bearer token-of-user")
			rw := httptest.NewRecorder()
			wsr.handler.ServeHTTP(rw, req)

			// The backend answers with a status that the handler never sets.
			if rw.Code != http.StatusAccepted {
				t.Fatalf("status = %d, want %d from the backend", rw.Code, http.StatusAccepted)
			}
			if got := <-got; got != tc.want {
				t.Errorf("backend got %+v, want %+v", got, tc.want)
			}
		})
	}
}

func TestWSRelayHandlerBackendError(t *testing.T) {
	// A backend that refuses connections.
	backend := httptest.NewServer(nil)
	backend.Close()
	cfg := DefaultClientConfig()
	cfg.BackendScheme = "http"
	cfg.BackendAddress = strings.TrimPrefix(backend.URL, "http://")
	wsr := newWSRelay(cfg, http.DefaultClient, http.DefaultTransport)

	rw := httptest.NewRecorder()
	wsr.handler.ServeHTTP(rw, httptest.NewRequest(http.MethodGet, "http://user.example.com/", nil))

	if want := "Backend request failed"; rw.Code != http.StatusInternalServerError || !strings.Contains(rw.Body.String(), want) {
		t.Errorf("response = %d %q, want %d and a body that contains %q", rw.Code, rw.Body.String(), http.StatusInternalServerError, want)
	}
}

func TestWSRelayServerMoved(t *testing.T) {
	wsr := newWSRelay(DefaultClientConfig(), http.DefaultClient, http.DefaultTransport)
	moved := make(chan struct{})
	wsr.setTunnel("b", moved)

	// Polls that started without a tunnel, or with the previous tunnel, and
	// got their answer late.
	wsr.serverMoved("")
	wsr.serverMoved("a")
	select {
	case <-moved:
		t.Fatal("a poll that started before the tunnel was opened moved the tunnel")
	default:
	}
	if got, want := wsr.tunnelServerID(), "b"; got != want {
		t.Errorf("tunnelServerID() = %q, want %q", got, want)
	}

	// Two polls that started with this tunnel and reached another instance.
	wsr.serverMoved("b")
	wsr.serverMoved("b")
	select {
	case <-moved:
	default:
		t.Fatal("a poll that reached another instance than the tunnel did not move the tunnel")
	}
	if got := wsr.tunnelServerID(); got != "" {
		t.Errorf("tunnelServerID() after the move = %q, want it empty", got)
	}
}
