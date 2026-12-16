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
	"errors"
	"fmt"
	"io"
	"net"
	"net/http"
	"net/http/httptest"
	"os"
	"path/filepath"
	"runtime"
	"slices"
	"strings"
	"sync"
	"sync/atomic"
	"testing"
	"testing/synctest"
	"time"

	"github.com/coder/websocket"
	"github.com/google/go-cmp/cmp"
	"github.com/googlecloudrobotics/core/src/go/pkg/httprelay"
	"github.com/hashicorp/yamux"
	sdktrace "go.opentelemetry.io/otel/sdk/trace"
	"go.opentelemetry.io/otel/sdk/trace/tracetest"
	"go.opentelemetry.io/otel/trace"
	"golang.org/x/oauth2"
)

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

// newTestTunnelClient returns a tunnelClient for a relay server that answers
// every attempt to open a tunnel with handler.
func newTestTunnelClient(t *testing.T, handler http.HandlerFunc) *tunnelClient {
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
	serverSess  *yamux.Session
	client      *http.Client
	cancelServe context.CancelFunc
	serveErr    <-chan error
}

// startTunnelSession pairs a tunnelClient with an in-memory yamux session and
// serves requests on it until cancelServe is called or the test ends.
func startTunnelSession(t *testing.T, backendHandler http.Handler) *testTunnelSession {
	t.Helper()
	return startTunnelSessionWithProtocols(t, backendHandler, nil)
}

func startTunnelSessionWithProtocols(t *testing.T, backendHandler http.Handler, protocols *http.Protocols) *testTunnelSession {
	t.Helper()
	backend := httptest.NewTestServer(t, backendHandler)
	if protocols != nil {
		backend.Config.Protocols = protocols
	}
	// Client initializes URL on the in-memory test server.
	backendClient := backend.Client()
	if protocols != nil {
		backendClient.Transport.(*http.Transport).Protocols = protocols
	}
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

	serveCtx, cancelServe := context.WithCancel(t.Context())
	var replaced sync.WaitGroup
	serveErr := make(chan error, 1)
	ts := &testTunnelSession{
		serverSess:  serverSess,
		cancelServe: cancelServe,
		serveErr:    serveErr,
		client: &http.Client{
			Transport: &http.Transport{
				DialContext: func(context.Context, string, string) (net.Conn, error) {
					return serverSess.Open()
				},
				DisableKeepAlives: true,
			},
		},
	}
	go func() {
		defer close(serveErr)
		serveErr <- c.serve(serveCtx, clientSess, &replaced)
	}()
	t.Cleanup(func() {
		cancelServe()
		_ = serverSess.Close()
		<-serveErr
		replaced.Wait()
	})
	return ts
}

func TestTunnelClientConnectExplainsError(t *testing.T) {
	// A relay server from before the tunnel hands the attempt back to this
	// client as a user request, and handleRequest refuses it.
	tests := []struct {
		name string
		body string
	}{
		{name: "with_body", body: "the relay server has no WebSocket tunnel"},
		{name: "empty_body"},
	}
	for _, tc := range tests {
		t.Run(tc.name, func(t *testing.T) {
			var gotPath, gotServerHeader string
			c := newTestTunnelClient(t, func(w http.ResponseWriter, r *http.Request) {
				gotPath = r.URL.Path
				gotServerHeader = r.Header.Get(serverNameHeader)
				if tc.body != "" {
					http.Error(w, tc.body, http.StatusNotFound)
					return
				}
				w.WriteHeader(http.StatusNotFound)
			})
			c.config.ServerName = "foo"
			c.config.RelayPrefix = "/relay"

			_, err := c.connect(t.Context())
			if err == nil {
				t.Fatalf("connect() (body=%q) error = nil, want non-nil", tc.body)
			}
			if !errors.Is(err, errTunnelNotFound) {
				t.Errorf("connect() (body=%q) error = %v, want %v", tc.body, err, errTunnelNotFound)
			}
			if want := "/relay" + httprelay.TunnelPath; gotPath != want {
				t.Errorf("connect() (body=%q) path = %q, want %q", tc.body, gotPath, want)
			}
			if want := "foo"; gotServerHeader != want {
				t.Errorf("connect() (body=%q) %s header = %q, want %q", tc.body, serverNameHeader, gotServerHeader, want)
			}
			if !strings.Contains(err.Error(), "404") {
				t.Errorf("connect() (body=%q) error = %q, want substring %q", tc.body, err, "404")
			}
			if tc.body != "" {
				if want := fmt.Sprintf("%q", tc.body); !strings.Contains(err.Error(), want) {
					t.Errorf("connect() (body=%q) error = %q, want substring %q", tc.body, err, want)
				}
			} else if strings.Contains(err.Error(), "responded") {
				t.Errorf("connect() (body=%q) error = %q, want no response-body prefix for empty body", tc.body, err)
			}
		})
	}
}

// backendRequest is what a backend got from the tunnel proxy.
type backendRequest struct {
	Path          string
	Query         string
	Host          string
	Authorization string
	ForwardedFor  string
}

func TestTunnelClientProxyRequestToBackend(t *testing.T) {
	tokenFile := filepath.Join(t.TempDir(), "token")
	if err := os.WriteFile(tokenFile, []byte("token-of-relay-client"), 0600); err != nil {
		t.Fatalf("os.WriteFile(%q) failed: %v", tokenFile, err)
	}

	tests := []struct {
		name             string
		backendPath      string
		preserveHost     bool
		authTokenFile    string
		connectionHeader string
		want             backendRequest
	}{
		{
			name:         "default",
			preserveHost: true,
			want:         backendRequest{Path: "/a/b", Query: "x=1;y=2", Host: "user.example.com", Authorization: "Bearer token-of-user", ForwardedFor: "192.0.2.1"},
		},
		{
			name:         "backend_path",
			backendPath:  "/prefix",
			preserveHost: true,
			want:         backendRequest{Path: "/prefix/a/b", Query: "x=1;y=2", Host: "user.example.com", Authorization: "Bearer token-of-user", ForwardedFor: "192.0.2.1"},
		},
		{
			name:         "preserve_host_false",
			preserveHost: false,
			want:         backendRequest{Path: "/a/b", Query: "x=1;y=2", Authorization: "Bearer token-of-user", ForwardedFor: "192.0.2.1"},
		},
		{
			name:          "authentication_token_file",
			preserveHost:  true,
			authTokenFile: tokenFile,
			want:          backendRequest{Path: "/a/b", Query: "x=1;y=2", Host: "user.example.com", Authorization: "Bearer token-of-relay-client", ForwardedFor: "192.0.2.1"},
		},
		{
			name:             "authentication_token_file_survives_connection_header",
			preserveHost:     true,
			authTokenFile:    tokenFile,
			connectionHeader: "Authorization",
			want:             backendRequest{Path: "/a/b", Query: "x=1;y=2", Host: "user.example.com", Authorization: "Bearer token-of-relay-client", ForwardedFor: "192.0.2.1"},
		},
	}
	for _, tc := range tests {
		t.Run(tc.name, func(t *testing.T) {
			gotCh := make(chan backendRequest, 1)
			backend := httptest.NewTestServer(t, http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
				gotCh <- backendRequest{
					Path:          r.URL.Path,
					Query:         r.URL.RawQuery,
					Host:          r.Host,
					Authorization: r.Header.Get("Authorization"),
					ForwardedFor:  r.Header.Get("X-Forwarded-For"),
				}
				w.WriteHeader(http.StatusAccepted)
			}))
			backendClient := backend.Client()
			backendAddress := strings.TrimPrefix(backend.URL, "http://")
			want := tc.want
			if !tc.preserveHost {
				want.Host = backendAddress
			}

			cfg := DefaultClientConfig()
			cfg.BackendScheme = "http"
			cfg.BackendAddress = backendAddress
			cfg.BackendPath = tc.backendPath
			cfg.PreserveHost = tc.preserveHost
			cfg.AuthenticationTokenFile = tc.authTokenFile
			c := newTunnelClient(cfg, http.DefaultClient, backendClient.Transport)

			req := httptest.NewRequestWithContext(t.Context(), http.MethodGet, "http://user.example.com/a/b?x=1;y=2", nil)
			const origAuth = "Bearer token-of-user"
			req.Header.Set("Authorization", origAuth)
			req.Header.Set("X-Forwarded-For", "192.0.2.1")
			if tc.connectionHeader != "" {
				req.Header.Set("Connection", tc.connectionHeader)
			}
			rw := httptest.NewRecorder()
			c.proxy.ServeHTTP(rw, req)

			if got := req.Header.Get("Authorization"); got != origAuth {
				t.Errorf("proxy.ServeHTTP(%q) mutated input Authorization = %q, want %q", req.URL, got, origAuth)
			}

			// The backend answers with a status that the proxy never sets.
			if rw.Code != http.StatusAccepted {
				t.Fatalf("proxy.ServeHTTP(%q) status = %d, want %d", req.URL, rw.Code, http.StatusAccepted)
			}
			if diff := cmp.Diff(want, <-gotCh); diff != "" {
				t.Errorf("proxy.ServeHTTP(%q) (backendPath=%q, preserveHost=%v, authTokenFile=%q, connection=%q) mismatch (-want +got):\n%s",
					req.URL, tc.backendPath, tc.preserveHost, tc.authTokenFile, tc.connectionHeader, diff)
			}
		})
	}
}

func TestTunnelClientProxyUnreadableAuthTokenFile(t *testing.T) {
	var backendCalls atomic.Int32
	cfg := DefaultClientConfig()
	cfg.BackendScheme = "http"
	cfg.BackendAddress = "backend.test"
	cfg.AuthenticationTokenFile = filepath.Join(t.TempDir(), "missing")
	c := newTunnelClient(cfg, http.DefaultClient, &mockTransport{
		roundTrip: func(*http.Request) (*http.Response, error) {
			backendCalls.Add(1)
			return &http.Response{StatusCode: http.StatusOK, Body: http.NoBody}, nil
		},
	})

	req := httptest.NewRequestWithContext(t.Context(), http.MethodGet, "http://user.example.com/", nil)
	rw := httptest.NewRecorder()
	c.proxy.ServeHTTP(rw, req)

	if rw.Code != http.StatusInternalServerError {
		t.Errorf("proxy.ServeHTTP(%q) status = %d, want %d", req.URL, rw.Code, http.StatusInternalServerError)
	}
	if got := backendCalls.Load(); got != 0 {
		t.Errorf("proxy.ServeHTTP(%q) sent %d backend requests, want 0", req.URL, got)
	}
}

func TestTunnelClientProxyTracesRequest(t *testing.T) {
	exporter := tracetest.NewInMemoryExporter()
	tp := sdktrace.NewTracerProvider(
		sdktrace.WithSyncer(exporter),
		sdktrace.WithSampler(sdktrace.ParentBased(sdktrace.NeverSample())),
	)
	t.Cleanup(func() { _ = tp.Shutdown(context.Background()) })

	cfg := DefaultClientConfig()
	cfg.BackendScheme = "http"
	cfg.BackendAddress = "backend.test"
	cfg.TracerProvider = tp
	c := newTunnelClient(cfg, http.DefaultClient, &mockTransport{
		roundTrip: func(*http.Request) (*http.Response, error) {
			return &http.Response{StatusCode: http.StatusOK, Body: http.NoBody}, nil
		},
	})

	const parentTraceID = "4bf92f3577b34da6a3ce929d0e0e4736"
	const parentSpanID = "00f067aa0ba902b7"
	req := httptest.NewRequestWithContext(t.Context(), http.MethodPost, "http://user.example.com/pkg.Svc/Call", nil)
	req.Header.Set("Traceparent", "00-"+parentTraceID+"-"+parentSpanID+"-01")
	rw := httptest.NewRecorder()
	c.proxy.ServeHTTP(rw, req)

	if rw.Code != http.StatusOK {
		t.Fatalf("proxy.ServeHTTP(%q) status = %d, want %d", req.URL, rw.Code, http.StatusOK)
	}
	if err := tp.ForceFlush(t.Context()); err != nil {
		t.Fatalf("ForceFlush() failed: %v", err)
	}
	spans := exporter.GetSpans()
	if len(spans) != 1 {
		t.Fatalf("got %d spans, want 1: %v", len(spans), spans)
	}
	sp := spans[0]
	if sp.Name != "/pkg.Svc/Call" {
		t.Errorf("proxy.ServeHTTP(%q) span name = %q, want %q", req.URL, sp.Name, "/pkg.Svc/Call")
	}
	if sp.SpanKind != trace.SpanKindServer {
		t.Errorf("proxy.ServeHTTP(%q) span kind = %v, want SpanKindServer", req.URL, sp.SpanKind)
	}
	if sp.SpanContext.TraceID().String() != parentTraceID || sp.Parent.SpanID().String() != parentSpanID {
		t.Errorf("proxy.ServeHTTP(%q) span trace/parent = (%s, %s), want (%s, %s)",
			req.URL, sp.SpanContext.TraceID(), sp.Parent.SpanID(), parentTraceID, parentSpanID)
	}
}

func TestTunnelClientProxyBackendError(t *testing.T) {
	cfg := DefaultClientConfig()
	cfg.BackendScheme = "http"
	cfg.BackendAddress = "backend.test"
	c := newTunnelClient(cfg, http.DefaultClient, &mockTransport{
		roundTrip: func(*http.Request) (*http.Response, error) {
			return nil, errors.New("connection refused")
		},
	})

	req := httptest.NewRequestWithContext(t.Context(), http.MethodGet, "http://user.example.com/", nil)
	rw := httptest.NewRecorder()
	c.proxy.ServeHTTP(rw, req)

	if want := "Backend request failed"; rw.Code != http.StatusInternalServerError || !strings.Contains(rw.Body.String(), want) {
		t.Errorf("proxy.ServeHTTP(%q) = (%d, %q), want (%d, containing %q)", req.URL, rw.Code, rw.Body.String(), http.StatusInternalServerError, want)
	}
}

func TestTunnelClientBacksOffWhenTunnelIsRefused(t *testing.T) {
	synctest.Test(t, func(t *testing.T) {
		var attempts atomic.Int32
		c := newTestTunnelClient(t, func(w http.ResponseWriter, r *http.Request) {
			attempts.Add(1)
			http.Error(w, "WebSocket relay disabled", http.StatusNotFound)
		})

		ctx, cancel := context.WithTimeout(t.Context(), time.Hour)
		defer cancel()
		c.run(ctx)

		if got := attempts.Load(); got < 40 || got > 120 {
			t.Errorf("run() made %d attempts in 1h, want in [40, 120]", got)
		}
	})
}

func TestTunnelClientBacksOffWhenTunnelClosesImmediately(t *testing.T) {
	tunnelSyncTest(t, func(t *testing.T) {
		var attempts atomic.Int32
		c := newTestTunnelClient(t, func(w http.ResponseWriter, r *http.Request) {
			ws, err := websocket.Accept(w, r, nil)
			if err != nil {
				return
			}
			attempts.Add(1)
			_ = ws.Close(websocket.StatusNormalClosure, "")
		})

		ctx, cancel := context.WithTimeout(t.Context(), time.Hour)
		defer cancel()
		c.run(ctx)

		if got := attempts.Load(); got < 40 || got > 120 {
			t.Errorf("run() made %d attempts in 1h, want in [40, 120]", got)
		}
	})
}

func TestTunnelClientResetsBackoffAfterStableConnection(t *testing.T) {
	tunnelSyncTest(t, func(t *testing.T) {
		const initialFailures = 4
		ctx, cancel := context.WithCancel(t.Context())
		defer cancel()

		var attempt atomic.Int32
		var mu sync.Mutex
		var closedAt, reconnectAt, backoffStartAt, afterResetAt time.Time
		c := newTestTunnelClient(t, func(w http.ResponseWriter, r *http.Request) {
			i := int(attempt.Add(1)) - 1
			switch {
			case i < initialFailures:
				w.WriteHeader(http.StatusServiceUnavailable)
			case i == initialFailures:
				ws, err := websocket.Accept(w, r, nil)
				if err != nil {
					return
				}
				select {
				case <-time.After(tunnelResetBackoffAfter):
				case <-ctx.Done():
					_ = ws.CloseNow()
					return
				}
				mu.Lock()
				closedAt = time.Now()
				mu.Unlock()
				_ = ws.Close(websocket.StatusNormalClosure, "")
			case i == initialFailures+1:
				mu.Lock()
				reconnectAt = time.Now()
				mu.Unlock()
				w.WriteHeader(http.StatusServiceUnavailable)
			default:
				now := time.Now()
				mu.Lock()
				switch {
				case backoffStartAt.IsZero() && !now.Before(closedAt.Add(tunnelFastReconnectWindow)):
					backoffStartAt = now
				case !backoffStartAt.IsZero():
					afterResetAt = now
					cancel()
				}
				mu.Unlock()
				w.WriteHeader(http.StatusServiceUnavailable)
			}
		})

		c.run(ctx)

		mu.Lock()
		defer mu.Unlock()
		if closedAt.IsZero() || reconnectAt.IsZero() || backoffStartAt.IsZero() || afterResetAt.IsZero() {
			t.Fatalf("run() incomplete reconnect sequence: closedAt=%v reconnectAt=%v backoffStartAt=%v afterResetAt=%v", closedAt, reconnectAt, backoffStartAt, afterResetAt)
		}
		if got := reconnectAt.Sub(closedAt); got != 0 {
			t.Errorf("run() delay before immediate reconnect = %v, want 0", got)
		}
		if got := afterResetAt.Sub(backoffStartAt); got < tunnelMinReconnectDelay/2 || got > tunnelMinReconnectDelay*3/2 {
			t.Errorf("run() delay after reset backoff = %v, want in [%v, %v]", got, tunnelMinReconnectDelay/2, tunnelMinReconnectDelay*3/2)
		}
	})
}

type requestResult struct {
	status int
	err    error
}

// startInFlightRequest sends a GET to targetURL through ts, waits until the
// backend closes inFlight, and ensures the request exits during cleanup.
func startInFlightRequest(t *testing.T, ts *testTunnelSession, targetURL string, inFlight <-chan struct{}) <-chan requestResult {
	t.Helper()
	reqCh := make(chan requestResult, 1)
	go func() {
		defer close(reqCh)
		req, err := http.NewRequestWithContext(t.Context(), http.MethodGet, targetURL, nil)
		if err != nil {
			reqCh <- requestResult{err: err}
			return
		}
		resp, err := ts.client.Do(req)
		if err != nil {
			reqCh <- requestResult{err: err}
			return
		}
		_ = resp.Body.Close()
		reqCh <- requestResult{status: resp.StatusCode}
	}()
	t.Cleanup(func() {
		ts.cancelServe()
		_ = ts.serverSess.Close()
		<-reqCh
	})
	select {
	case <-inFlight:
	case res := <-reqCh:
		t.Fatalf("GET %q ended with (status=%d, err=%v) before reaching backend", targetURL, res.status, res.err)
	}
	return reqCh
}

func TestTunnelClientShutdownCutsOpenRequests(t *testing.T) {
	tunnelSyncTest(t, func(t *testing.T) {
		inFlight := make(chan struct{})
		backendCancelled := make(chan struct{})
		ts := startTunnelSession(t, http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
			close(inFlight)
			<-r.Context().Done()
			close(backendCancelled)
		}))

		const targetURL = "http://bot/stuck"
		reqCh := startInFlightRequest(t, ts, targetURL, inFlight)
		ts.cancelServe()
		synctest.Wait()

		select {
		case err := <-ts.serveErr:
			if err != nil {
				t.Errorf("serve() after shutdown = %v, want nil", err)
			}
		default:
			t.Error("serve() still running after shutdown")
		}
		select {
		case <-ts.serverSess.CloseChan():
		default:
			t.Error("server session still open after shutdown")
		}
		select {
		case <-backendCancelled:
		default:
			t.Error("backend request still running after shutdown")
		}
		select {
		case res := <-reqCh:
			if res.err == nil {
				t.Errorf("GET %q at shutdown = (status=%d, err=nil), want non-nil error", targetURL, res.status)
			}
		default:
			t.Error("open request still running after shutdown")
		}
	})
}

func TestTunnelClientPeerCloseCancelsOpenRequests(t *testing.T) {
	tunnelSyncTest(t, func(t *testing.T) {
		inFlight := make(chan struct{})
		backendCancelled := make(chan struct{})
		ts := startTunnelSession(t, http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
			close(inFlight)
			<-r.Context().Done()
			close(backendCancelled)
		}))

		const targetURL = "http://bot/stuck"
		reqCh := startInFlightRequest(t, ts, targetURL, inFlight)
		if err := ts.serverSess.Close(); err != nil {
			t.Fatalf("serverSess.Close() failed: %v", err)
		}
		synctest.Wait()

		select {
		case err := <-ts.serveErr:
			if err == nil {
				t.Error("serve() after peer close = nil, want non-nil error")
			}
		default:
			t.Error("serve() still running after peer close")
		}
		select {
		case <-backendCancelled:
		default:
			t.Error("backend request still running after peer close")
		}
		select {
		case res := <-reqCh:
			if res.err == nil {
				t.Errorf("GET %q after peer close = (status=%d, err=nil), want non-nil error", targetURL, res.status)
			}
		default:
			t.Error("open request still running after peer close")
		}
	})
}

func TestClientStartWithClientsEnableTunnel(t *testing.T) {
	tests := []struct {
		name         string
		enableTunnel bool
	}{
		{name: "enabled", enableTunnel: true},
		{name: "disabled", enableTunnel: false},
	}
	for _, tc := range tests {
		t.Run(tc.name, func(t *testing.T) {
			synctest.Test(t, func(t *testing.T) {
				var tunnelDials atomic.Int32
				relay := httptest.NewTestServer(t, http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
					if r.URL.Path == httprelay.TunnelPath {
						tunnelDials.Add(1)
					}
					w.WriteHeader(http.StatusServiceUnavailable)
				}))
				// Client sets the URL of the server.
				relayClient := relay.Client()
				cfg := DefaultClientConfig()
				cfg.EnableTunnel = tc.enableTunnel
				cfg.NumPendingRequests = 0
				cfg.RelayScheme = "http"
				cfg.RelayAddress = strings.TrimPrefix(relay.URL, "http://")

				ctx, cancel := context.WithCancel(t.Context())
				defer cancel()
				done := make(chan struct{})
				go func() {
					defer close(done)
					NewClient(cfg).StartWithClients(ctx, relayClient, &http.Client{})
				}()
				synctest.Wait()
				cancel()
				<-done

				if got := tunnelDials.Load() > 0; got != tc.enableTunnel {
					t.Errorf("StartWithClients(EnableTunnel=%v) dialed tunnel = %v (count=%d), want %v",
						tc.enableTunnel, got, tunnelDials.Load(), tc.enableTunnel)
				}
			})
		})
	}
}

func TestNewTunnelHTTPClient(t *testing.T) {
	base := &http.Transport{TLSHandshakeTimeout: 7 * time.Second}
	cfg := DefaultClientConfig()
	cfg.RemoteRequestTimeout = 12 * time.Second
	staticTS := oauth2.StaticTokenSource(&oauth2.Token{AccessToken: "tok"})

	tests := []struct {
		name        string
		tokenSource oauth2.TokenSource
	}{
		{name: "without_auth"},
		{name: "with_auth", tokenSource: staticTS},
	}
	for _, tc := range tests {
		t.Run(tc.name, func(t *testing.T) {
			hasAuth := tc.tokenSource != nil
			got := newTunnelHTTPClient(cfg, base, tc.tokenSource)
			if got.Timeout != cfg.RemoteRequestTimeout {
				t.Errorf("newTunnelHTTPClient(auth=%v) Timeout = %v, want %v", hasAuth, got.Timeout, cfg.RemoteRequestTimeout)
			}

			rt := got.Transport
			if hasAuth {
				oauthRT, ok := rt.(*oauth2.Transport)
				if !ok {
					t.Fatalf("newTunnelHTTPClient(auth=true) Transport type = %T, want *oauth2.Transport", rt)
				}
				if oauthRT.Source != tc.tokenSource {
					t.Errorf("newTunnelHTTPClient(auth=true) oauth2.Transport.Source = %v, want %v", oauthRT.Source, tc.tokenSource)
				}
				rt = oauthRT.Base
			}
			tr, ok := rt.(*http.Transport)
			if !ok {
				t.Fatalf("newTunnelHTTPClient(auth=%v) base transport type = %T, want *http.Transport", hasAuth, rt)
			}
			if tr == base {
				t.Errorf("newTunnelHTTPClient(auth=%v) reused base *http.Transport instead of cloning it", hasAuth)
			}
			if tr.TLSHandshakeTimeout != base.TLSHandshakeTimeout {
				t.Errorf("newTunnelHTTPClient(auth=%v) TLSHandshakeTimeout = %v, want %v", hasAuth, tr.TLSHandshakeTimeout, base.TLSHandshakeTimeout)
			}
			if !tr.DisableKeepAlives {
				t.Errorf("newTunnelHTTPClient(auth=%v) DisableKeepAlives = false, want true", hasAuth)
			}
			if tr.Protocols == nil || !tr.Protocols.HTTP1() || tr.Protocols.HTTP2() || tr.Protocols.UnencryptedHTTP2() {
				t.Errorf("newTunnelHTTPClient(auth=%v) Protocols = %v, want HTTP/1.1 only", hasAuth, tr.Protocols)
			}
			if base.DisableKeepAlives || base.Protocols != nil {
				t.Errorf("newTunnelHTTPClient(auth=%v) mutated base transport: DisableKeepAlives=%v Protocols=%v", hasAuth, base.DisableKeepAlives, base.Protocols)
			}
		})
	}
}

type deadlineRecordingWriter struct {
	*httptest.ResponseRecorder
	mu        sync.Mutex
	deadlines []time.Time
}

func (w *deadlineRecordingWriter) SetReadDeadline(d time.Time) error {
	w.mu.Lock()
	defer w.mu.Unlock()
	w.deadlines = append(w.deadlines, d)
	return nil
}

func (w *deadlineRecordingWriter) recordedDeadlines() []time.Time {
	w.mu.Lock()
	defer w.mu.Unlock()
	return slices.Clone(w.deadlines)
}

func TestAbortableBodyCloseStopsReadWithoutDeadline(t *testing.T) {
	rw := &deadlineRecordingWriter{ResponseRecorder: httptest.NewRecorder()}
	ab := &abortableBody{
		body: strings.NewReader("payload"),
		rc:   http.NewResponseController(rw),
	}
	if err := ab.Close(); err != nil {
		t.Fatalf("abortableBody.Close() failed: %v", err)
	}
	if got := rw.recordedDeadlines(); len(got) != 0 {
		t.Errorf("SetReadDeadline calls after Close() = %v, want none", got)
	}
	if _, err := ab.Read(make([]byte, 8)); !errors.Is(err, http.ErrBodyReadAfterClose) {
		t.Errorf("abortableBody.Read() after Close() = %v, want %v", err, http.ErrBodyReadAfterClose)
	}
}

func TestAbortableBodyAbortBeforeEOFSetsDeadlineOnce(t *testing.T) {
	rw := &deadlineRecordingWriter{ResponseRecorder: httptest.NewRecorder()}
	ab := &abortableBody{
		body: strings.NewReader("payload"),
		rc:   http.NewResponseController(rw),
	}
	before := time.Now()
	ab.abort()
	ab.abort()
	after := time.Now()
	got := rw.recordedDeadlines()
	if len(got) != 1 {
		t.Fatalf("SetReadDeadline calls after two abort() calls = %v, want 1", got)
	}
	if got[0].IsZero() || got[0].Before(before) || got[0].After(after) {
		t.Errorf("abort() read deadline = %v, want non-zero in [%v, %v]", got[0], before, after)
	}
}

func TestAbortableBodyAbortAfterEOFSkipsDeadline(t *testing.T) {
	rw := &deadlineRecordingWriter{ResponseRecorder: httptest.NewRecorder()}
	ab := &abortableBody{
		body: strings.NewReader("payload"),
		rc:   http.NewResponseController(rw),
	}
	if _, err := io.ReadAll(ab); err != nil {
		t.Fatalf("io.ReadAll(abortableBody) failed: %v", err)
	}
	ab.abort()
	if got := rw.recordedDeadlines(); len(got) != 0 {
		t.Errorf("SetReadDeadline calls after EOF + abort() = %v, want none", got)
	}
}

func TestTunnelClientProxyAbortsUnreadBodyOnEmptyResponse(t *testing.T) {
	cfg := DefaultClientConfig()
	cfg.BackendScheme = "http"
	cfg.BackendAddress = "backend.test"
	c := newTunnelClient(cfg, http.DefaultClient, &mockTransport{
		roundTrip: func(*http.Request) (*http.Response, error) {
			return &http.Response{
				StatusCode: http.StatusOK,
				Header:     http.Header{"Grpc-Status": {"10"}},
				Body:       http.NoBody,
			}, nil
		},
	})

	req := httptest.NewRequestWithContext(t.Context(), http.MethodPost, "http://user.example.com/trailers-only", strings.NewReader("payload"))
	rw := &deadlineRecordingWriter{ResponseRecorder: httptest.NewRecorder()}
	before := time.Now()
	c.proxy.ServeHTTP(rw, req)
	after := time.Now()

	if rw.Code != http.StatusOK {
		t.Errorf("proxy.ServeHTTP(%q) status = %d, want %d", req.URL, rw.Code, http.StatusOK)
	}
	got := rw.recordedDeadlines()
	if len(got) != 1 {
		t.Fatalf("proxy.ServeHTTP(%q) SetReadDeadline calls = %v, want 1", req.URL, got)
	}
	if got[0].IsZero() || got[0].Before(before) || got[0].After(after) {
		t.Errorf("proxy.ServeHTTP(%q) read deadline = %v, want non-zero in [%v, %v]", req.URL, got[0], before, after)
	}
}

func TestTunnelClientProxyEarlyHTTP2Response(t *testing.T) {
	protocols := new(http.Protocols)
	protocols.SetUnencryptedHTTP2(true)
	handler := http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
		switch r.URL.Path {
		case "/early413":
			w.Header().Set("Content-Type", "text/plain")
			w.WriteHeader(http.StatusRequestEntityTooLarge)
			if _, err := io.WriteString(w, "part1-"); err != nil {
				return
			}
			if err := http.NewResponseController(w).Flush(); err != nil {
				return
			}
			select {
			case <-time.After(50 * time.Millisecond):
			case <-r.Context().Done():
				return
			}
			_, _ = io.WriteString(w, "part2-complete")
		case "/midstream200":
			w.Header().Set("Content-Type", "application/grpc")
			w.WriteHeader(http.StatusOK)
			if _, err := io.WriteString(w, "frame1"); err != nil {
				return
			}
			if err := http.NewResponseController(w).Flush(); err != nil {
				return
			}
			w.Header().Set(http.TrailerPrefix+"Grpc-Status", "10")
		case "/trailers-only":
			w.Header().Set("Content-Type", "application/grpc")
			w.Header().Set("Grpc-Status", "10")
			w.WriteHeader(http.StatusOK)
		default:
			http.NotFound(w, r)
		}
	})

	tests := []struct {
		name             string
		path             string
		wantStatus       int
		wantBody         string
		wantHeaderStatus string
		wantTrailer      string
	}{
		{
			name:       "early_413_multi_chunk",
			path:       "/early413",
			wantStatus: http.StatusRequestEntityTooLarge,
			wantBody:   "part1-part2-complete",
		},
		{
			name:        "midstream_200_with_trailers",
			path:        "/midstream200",
			wantStatus:  http.StatusOK,
			wantBody:    "frame1",
			wantTrailer: "10",
		},
		{
			name:             "trailers_only_200",
			path:             "/trailers-only",
			wantStatus:       http.StatusOK,
			wantHeaderStatus: "10",
		},
	}
	for _, tc := range tests {
		t.Run(tc.name, func(t *testing.T) {
			ts := startTunnelSessionWithProtocols(t, handler, protocols)
			pr, pw := io.Pipe()
			writeDone := make(chan struct{})
			go func() {
				defer close(writeDone)
				// Send one chunk and leave the request body open so the backend
				// responds before EOF.
				_, _ = io.WriteString(pw, "chunk1")
			}()
			t.Cleanup(func() {
				_ = pw.Close()
				<-writeDone
			})

			ctx, cancel := context.WithTimeout(t.Context(), 2*time.Second)
			defer cancel()
			req, err := http.NewRequestWithContext(ctx, http.MethodPost, "http://bot"+tc.path, pr)
			if err != nil {
				t.Fatalf("http.NewRequestWithContext(%q) failed: %v", tc.path, err)
			}
			resp, err := ts.client.Do(req)
			if err != nil {
				t.Fatalf("POST %q failed: %v", tc.path, err)
			}
			body, err := io.ReadAll(resp.Body)
			_ = resp.Body.Close()
			if err != nil {
				t.Fatalf("io.ReadAll(POST %q) failed (partial=%q): %v", tc.path, body, err)
			}
			if resp.StatusCode != tc.wantStatus {
				t.Errorf("POST %q status = %d, want %d", tc.path, resp.StatusCode, tc.wantStatus)
			}
			if string(body) != tc.wantBody {
				t.Errorf("POST %q body = %q, want %q", tc.path, body, tc.wantBody)
			}
			if got := resp.Header.Get("Grpc-Status"); got != tc.wantHeaderStatus {
				t.Errorf("POST %q header Grpc-Status = %q, want %q", tc.path, got, tc.wantHeaderStatus)
			}
			if got := resp.Trailer.Get("Grpc-Status"); got != tc.wantTrailer {
				t.Errorf("POST %q trailer Grpc-Status = %q, want %q", tc.path, got, tc.wantTrailer)
			}
		})
	}
}

func TestTunnelClientControlCommands(t *testing.T) {
	tunnelSyncTest(t, func(t *testing.T) {
		var backendHits atomic.Int64
		ts := startTunnelSession(t, http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
			backendHits.Add(1)
			_, _ = io.WriteString(w, "backend-ok")
		}))

		// Rejected control requests (unknown path, wrong method, invalid JSON,
		// oversized body) must not reach the backend or end serve().
		rejected := []struct {
			name       string
			method     string
			path       string
			body       string
			wantStatus int
		}{
			{name: "unknown_path", method: http.MethodPost, path: "/unknown", wantStatus: http.StatusNotFound},
			{name: "wrong_method", method: http.MethodGet, path: httprelay.ControlReconnectPath, wantStatus: http.StatusMethodNotAllowed},
			{name: "invalid_json", method: http.MethodPost, path: httprelay.ControlReconnectPath, body: "{bad", wantStatus: http.StatusBadRequest},
			{name: "oversized_body", method: http.MethodPost, path: httprelay.ControlReconnectPath, body: fmt.Sprintf(`{"reason":%q}`, strings.Repeat("a", maxControlBodyBytes)), wantStatus: http.StatusBadRequest},
		}
		for _, tc := range rejected {
			req, err := http.NewRequestWithContext(t.Context(), tc.method, "http://relay-control"+tc.path, strings.NewReader(tc.body))
			if err != nil {
				t.Fatalf("http.NewRequestWithContext(%s %q) failed: %v", tc.method, tc.path, err)
			}
			req.Header.Set(httprelay.ControlHeader, "1")
			resp, err := ts.client.Do(req)
			if err != nil {
				t.Fatalf("Do(%s %q, %s) failed: %v", tc.method, tc.path, tc.name, err)
			}
			_ = resp.Body.Close()
			if resp.StatusCode != tc.wantStatus {
				t.Errorf("Do(%s %q, %s) status = %d, want %d", tc.method, tc.path, tc.name, resp.StatusCode, tc.wantStatus)
			}
		}
		// Advance fake time past net/http's rstAvoidanceDelay triggered by
		// MaxBytesReader rejecting the oversized body, then settle serve().
		time.Sleep(time.Second)
		synctest.Wait()
		if got := backendHits.Load(); got != 0 {
			t.Errorf("backendHits after rejected control requests = %d, want 0", got)
		}
		select {
		case err := <-ts.serveErr:
			t.Fatalf("serve() exited early with %v after rejected control requests", err)
		default:
		}

		// Valid reconnect (ignoring unknown JSON fields) returns 204, makes serve()
		// return nil, and keeps the session serving until the server closes it.
		reconnectReq, err := http.NewRequestWithContext(t.Context(), http.MethodPost, "http://relay-control"+httprelay.ControlReconnectPath,
			strings.NewReader(`{"reason":"rotate","extra":true}`))
		if err != nil {
			t.Fatalf("http.NewRequestWithContext(reconnect) failed: %v", err)
		}
		reconnectReq.Header.Set(httprelay.ControlHeader, "1")
		reconnectReq.Header.Set("Content-Type", "application/json")
		resp, err := ts.client.Do(reconnectReq)
		if err != nil {
			t.Fatalf("Do(reconnect) failed: %v", err)
		}
		_ = resp.Body.Close()
		if resp.StatusCode != http.StatusNoContent {
			t.Errorf("Do(reconnect) status = %d, want %d", resp.StatusCode, http.StatusNoContent)
		}
		select {
		case err := <-ts.serveErr:
			if err != nil {
				t.Errorf("serve() after reconnect = %v, want nil", err)
			}
		case <-time.After(2 * time.Second):
			t.Fatal("serve() did not return within 2s after reconnect")
		}
		if got := backendHits.Load(); got != 0 {
			t.Errorf("backendHits after reconnect = %d, want 0", got)
		}

		// The replaced session keeps serving requests until the server closes it.
		resp, err = ts.client.Get("http://bot/late")
		if err != nil {
			t.Fatalf("GET on replaced session failed: %v", err)
		}
		body, err := io.ReadAll(resp.Body)
		_ = resp.Body.Close()
		if err != nil || resp.StatusCode != http.StatusOK || string(body) != "backend-ok" {
			t.Errorf("GET on replaced session = (%d, %q, %v), want (%d, %q, nil)", resp.StatusCode, body, err, http.StatusOK, "backend-ok")
		}
	})
}

func TestTunnelClientReconnectKeepsOldSessionOpenUntilServerCloses(t *testing.T) {
	tunnelSyncTest(t, func(t *testing.T) {
		backend := httptest.NewTestServer(t, http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
			_, _ = io.WriteString(w, "ok")
		}))
		backendClient := backend.Client()

		acceptSession := func(w http.ResponseWriter, r *http.Request) *yamux.Session {
			t.Helper()
			ws, err := websocket.Accept(w, r, nil)
			if err != nil {
				if r.Context().Err() == nil {
					t.Errorf("websocket.Accept() failed: %v", err)
				}
				return nil
			}
			conn := websocket.NetConn(r.Context(), ws, websocket.MessageBinary)
			sess, err := yamux.Client(conn, httprelay.YamuxConfig())
			if err != nil {
				_ = conn.Close()
				t.Errorf("yamux.Client() failed: %v", err)
				return nil
			}
			return sess
		}

		var allowReplacement atomic.Bool
		var firstAccepted atomic.Bool
		var rejected atomic.Int32
		sess1Ch := make(chan *yamux.Session, 1)
		sess2Ch := make(chan *yamux.Session, 1)

		relayServer := httptest.NewTestServer(t, http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
			if firstAccepted.CompareAndSwap(false, true) {
				sess := acceptSession(w, r)
				if sess == nil {
					return
				}
				sess1Ch <- sess
				select {
				case <-sess.CloseChan():
				case <-r.Context().Done():
					_ = sess.Close()
				}
				return
			}
			if !allowReplacement.Load() {
				rejected.Add(1)
				w.WriteHeader(http.StatusServiceUnavailable)
				return
			}
			sess := acceptSession(w, r)
			if sess == nil {
				return
			}
			sess2Ch <- sess
			select {
			case <-sess.CloseChan():
			case <-r.Context().Done():
				_ = sess.Close()
			}
		}))
		relayClient := relayServer.Client()
		cfg := DefaultClientConfig()
		cfg.RelayScheme = "http"
		cfg.RelayAddress = strings.TrimPrefix(relayServer.URL, "http://")
		cfg.BackendScheme = "http"
		cfg.BackendAddress = strings.TrimPrefix(backend.URL, "http://")
		c := newTunnelClient(cfg, relayClient, backendClient.Transport)

		ctx, cancel := context.WithCancel(t.Context())
		var runWG sync.WaitGroup
		runWG.Go(func() { c.run(ctx) })
		t.Cleanup(func() {
			cancel()
			runWG.Wait()
		})

		sess1 := <-sess1Ch
		sess1Client := &http.Client{
			Transport: &http.Transport{
				DialContext:       func(context.Context, string, string) (net.Conn, error) { return sess1.Open() },
				DisableKeepAlives: true,
			},
		}
		// Empty body is also accepted by POST /reconnect.
		req, err := http.NewRequestWithContext(t.Context(), http.MethodPost, "http://relay-control"+httprelay.ControlReconnectPath, http.NoBody)
		if err != nil {
			t.Fatalf("http.NewRequestWithContext(reconnect) failed: %v", err)
		}
		req.Header.Set(httprelay.ControlHeader, "1")
		resp, err := sess1Client.Do(req)
		if err != nil {
			t.Fatalf("Do(reconnect) failed: %v", err)
		}
		_ = resp.Body.Close()
		if resp.StatusCode != http.StatusNoContent {
			t.Fatalf("Do(reconnect) status = %d, want %d", resp.StatusCode, http.StatusNoContent)
		}

		// While replacement dials fail, client retries rapidly and keeps sess1 open.
		time.Sleep(tunnelFastReconnectWindow + 2*time.Second)
		synctest.Wait()
		if sess1.IsClosed() {
			t.Fatal("sess1.IsClosed() = true before replacement connected, want false")
		}
		if got := rejected.Load(); got < 10 {
			t.Errorf("rejected reconnect attempts during fast window = %d, want >= 10", got)
		}

		// Once replacement connects, sess1 stays open and keeps serving until
		// the server closes it, even across a long drain delay.
		allowReplacement.Store(true)
		sess2 := <-sess2Ch
		time.Sleep(15 * time.Second)
		synctest.Wait()
		if sess1.IsClosed() {
			t.Fatal("sess1.IsClosed() = true before server closed it, want false")
		}
		lateResp, err := sess1Client.Get("http://bot/late")
		if err != nil {
			t.Fatalf("GET on replaced sess1 failed: %v", err)
		}
		lateBody, err := io.ReadAll(lateResp.Body)
		_ = lateResp.Body.Close()
		if err != nil || lateResp.StatusCode != http.StatusOK || string(lateBody) != "ok" {
			t.Errorf("GET on replaced sess1 = (%d, %q, %v), want (%d, %q, nil)", lateResp.StatusCode, lateBody, err, http.StatusOK, "ok")
		}

		if err := sess1.Close(); err != nil {
			t.Fatalf("sess1.Close() failed: %v", err)
		}
		synctest.Wait()
		if sess2.IsClosed() {
			t.Error("sess2.IsClosed() = true after closing sess1, want false")
		}
	})
}
