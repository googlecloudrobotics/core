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
	"crypto/tls"
	"errors"
	"fmt"
	"io"
	"log/slog"
	"net"
	"net/http"
	"net/http/httputil"
	"net/url"
	"os"
	"strings"
	"sync"
	"time"

	"github.com/cenkalti/backoff/v4"
	"github.com/coder/websocket"
	"github.com/googlecloudrobotics/core/src/go/pkg/httprelay"
	"github.com/googlecloudrobotics/core/src/go/pkg/telemetry"
	"github.com/googlecloudrobotics/ilog"
	"github.com/hashicorp/yamux"
	"go.opentelemetry.io/contrib/instrumentation/net/http/otelhttp"
	"golang.org/x/oauth2"
	"golang.org/x/oauth2/google"
)

const (
	wsPath                  = "/server/ws"
	wsHandshakeTimeout      = 30 * time.Second
	wsInitialReconnectDelay = time.Second
	wsMaxReconnectDelay     = time.Minute
	wsStableSessionDuration = 30 * time.Second
	wsMaxErrorBodyBytes     = 256
)

var preservedForwardHeaders = []string{
	"Forwarded",
	"X-Forwarded-For",
	"X-Forwarded-Host",
	"X-Forwarded-Proto",
}

type wsHandshakeError struct {
	statusCode int
	body       string
	err        error
}

func (e *wsHandshakeError) Error() string {
	if e.body != "" {
		return fmt.Sprintf("WebSocket handshake failed (HTTP %d %s: %s): %v", e.statusCode, http.StatusText(e.statusCode), e.body, e.err)
	}
	return fmt.Sprintf("WebSocket handshake failed (HTTP %d %s): %v", e.statusCode, http.StatusText(e.statusCode), e.err)
}

func (e *wsHandshakeError) Unwrap() error {
	return e.err
}

func (e *wsHandshakeError) isUnsupported() bool {
	switch e.statusCode {
	case http.StatusBadRequest, http.StatusNotFound, http.StatusMethodNotAllowed, http.StatusUpgradeRequired, http.StatusNotImplemented:
		return true
	default:
		return false
	}
}

// wsSession wraps a yamux session with active-stream tracking so a session
// can drain its in-flight requests after GoAway before closing.
type wsSession struct {
	serverID string
	sess     *yamux.Session

	mu       sync.Mutex
	active   int
	draining bool
	closed   bool
}

func (s *wsSession) Accept() (net.Conn, error) {
	conn, err := s.sess.Accept()
	if err != nil {
		return nil, err
	}
	s.mu.Lock()
	if s.closed {
		s.mu.Unlock()
		_ = conn.Close()
		return nil, net.ErrClosed
	}
	s.active++
	s.mu.Unlock()
	return &trackedConn{Conn: conn, session: s}, nil
}

func (s *wsSession) Close() error {
	s.mu.Lock()
	s.closed = true
	s.mu.Unlock()
	return s.sess.Close()
}

func (s *wsSession) Addr() net.Addr {
	return s.sess.Addr()
}

func (s *wsSession) drain() {
	_ = s.sess.GoAway()
	s.mu.Lock()
	s.draining = true
	shouldClose := s.active == 0 && !s.closed
	if shouldClose {
		s.closed = true
	}
	s.mu.Unlock()
	if shouldClose {
		_ = s.sess.Close()
	}
}

type trackedConn struct {
	net.Conn
	session *wsSession
	once    sync.Once
}

func (c *trackedConn) Close() error {
	err := c.Conn.Close()
	c.once.Do(func() {
		s := c.session
		s.mu.Lock()
		s.active--
		shouldClose := s.draining && s.active == 0 && !s.closed
		if shouldClose {
			s.closed = true
		}
		s.mu.Unlock()
		if shouldClose {
			_ = s.sess.Close()
		}
	})
	return err
}

// wsRelay maintains a persistent WebSocket + yamux.Server tunnel to
// http-relay-server and serves incoming yamux streams via net/http's
// ReverseProxy, completely independent of the HTTP polling path.
type wsRelay struct {
	config      ClientConfig
	httpClient  *http.Client
	tokenSource oauth2.TokenSource
	handler     http.Handler

	initialReconnectDelay time.Duration
	maxReconnectDelay     time.Duration
	stableSessionDuration time.Duration

	mu        sync.Mutex
	epoch     uint64
	current   *wsSession
	migrateCh chan struct{}
}

func newWSRelay(ctx context.Context, cfg ClientConfig, localTransport http.RoundTripper) (*wsRelay, error) {
	var ts oauth2.TokenSource
	if cfg.RelayScheme == "https" && !cfg.DisableAuthForRemote {
		const scope = "https://www.googleapis.com/auth/cloud-platform.read-only"
		var err error
		ts, err = google.DefaultTokenSource(ctx, scope)
		if err != nil {
			return nil, fmt.Errorf("configuring relay WebSocket credentials: %w", err)
		}
	}

	wsTransport := http.DefaultTransport.(*http.Transport).Clone()
	wsTransport.ForceAttemptHTTP2 = false
	wsTransport.TLSNextProto = map[string]func(string, *tls.Conn) http.RoundTripper{}

	return newWSRelayWithClient(cfg, &http.Client{Transport: wsTransport}, ts, localTransport), nil
}

func newWSRelayWithClient(cfg ClientConfig, httpClient *http.Client, tokenSource oauth2.TokenSource, localTransport http.RoundTripper) *wsRelay {
	proxy := &httputil.ReverseProxy{
		Transport:     localTransport,
		FlushInterval: -1,
		Rewrite: func(pr *httputil.ProxyRequest) {
			for _, h := range preservedForwardHeaders {
				if v, ok := pr.In.Header[h]; ok {
					pr.Out.Header[h] = v
				}
			}
			pr.Out.URL.Scheme = cfg.BackendScheme
			pr.Out.URL.Host = cfg.BackendAddress
			pr.Out.URL.Path = cfg.BackendPath + pr.In.URL.Path
			if pr.In.URL.RawPath != "" && cfg.BackendPath != "" {
				pr.Out.URL.RawPath = cfg.BackendPath + pr.In.URL.RawPath
			}
			if cfg.PreserveHost {
				pr.Out.Host = pr.In.Host
			} else {
				pr.Out.Host = cfg.BackendAddress
			}
		},
		ErrorHandler: func(w http.ResponseWriter, _ *http.Request, err error) {
			msg := fmt.Sprintf("Backend request failed with error: %v", err)
			if !errors.Is(err, context.Canceled) {
				slog.Error("BackendRequest", slog.String("Message", msg))
			}
			http.Error(w, msg, http.StatusInternalServerError)
		},
	}

	baseHandler := http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
		_ = http.NewResponseController(w).EnableFullDuplex()
		if cfg.AuthenticationTokenFile != "" {
			token, err := os.ReadFile(cfg.AuthenticationTokenFile)
			if err != nil {
				msg := fmt.Sprintf("Failed to read authentication token from %s: %v", cfg.AuthenticationTokenFile, err)
				slog.Error("BackendRequest", slog.String("Message", msg))
				http.Error(w, msg, http.StatusInternalServerError)
				return
			}
			r.Header.Set("Authorization", fmt.Sprintf("Bearer %s", token))
		}
		proxy.ServeHTTP(w, r)
	})

	tracedHandler := otelhttp.NewHandler(
		baseHandler,
		"",
		otelhttp.WithPropagators(telemetry.HTTPPropagator),
		otelhttp.WithSpanNameFormatter(func(_ string, r *http.Request) string {
			return "Recv." + r.URL.Path
		}),
	)

	return &wsRelay{
		config:                cfg,
		httpClient:            httpClient,
		tokenSource:           tokenSource,
		handler:               tracedHandler,
		initialReconnectDelay: wsInitialReconnectDelay,
		maxReconnectDelay:     wsMaxReconnectDelay,
		stableSessionDuration: wsStableSessionDuration,
		migrateCh:             make(chan struct{}, 1),
	}
}

// currentServer returns the server instance ID of the active WebSocket session
// along with its monotonic epoch. Polling requests capture both before sending
// so late responses from a previous shard cannot trigger a spurious migration.
func (w *wsRelay) currentServer() (string, uint64) {
	w.mu.Lock()
	defer w.mu.Unlock()
	if w.current == nil {
		return "", w.epoch
	}
	return w.current.serverID, w.epoch
}

// observeServerID triggers a tunnel migration when a polling response shows
// that consistent hashing has routed this backend to a different server replica.
func (w *wsRelay) observeServerID(reqEpoch uint64, serverID string) {
	if serverID == "" {
		return
	}
	w.mu.Lock()
	defer w.mu.Unlock()
	if reqEpoch != w.epoch || w.current == nil || w.current.serverID == "" || w.current.serverID == serverID {
		return
	}
	// Clear current synchronously so the next /server/request stops sending the
	// old server ID while the WebSocket reconnects to the new replica.
	w.current = nil
	w.epoch++
	select {
	case w.migrateCh <- struct{}{}:
	default:
	}
}

func (w *wsRelay) setCurrent(s *wsSession) {
	w.mu.Lock()
	defer w.mu.Unlock()
	select {
	case <-w.migrateCh:
	default:
	}
	w.epoch++
	w.current = s
}

func (w *wsRelay) clearCurrent(s *wsSession) {
	w.mu.Lock()
	defer w.mu.Unlock()
	if w.current == s {
		w.current = nil
		w.epoch++
	}
}

func (w *wsRelay) run(ctx context.Context) {
	var drainWg sync.WaitGroup
	defer drainWg.Wait()

	bo := backoff.NewExponentialBackOff()
	bo.InitialInterval = w.initialReconnectDelay
	bo.RandomizationFactor = 0.5
	bo.Multiplier = 2
	bo.MaxInterval = w.maxReconnectDelay
	bo.MaxElapsedTime = 0
	bo.Reset()

	loggedUnsupported := false
	var lastMigration time.Time
	for {
		if ctx.Err() != nil {
			return
		}
		ts, connectedAt, err := w.connect(ctx)
		if ctx.Err() != nil {
			if ts != nil {
				_ = ts.Close()
			}
			return
		}

		if err == nil {
			loggedUnsupported = false
			w.setCurrent(ts)

			srv := &http.Server{
				Handler: w.handler,
				BaseContext: func(net.Listener) context.Context {
					return ctx
				},
			}
			serveDone := make(chan error, 1)
			go func() {
				serveDone <- srv.Serve(ts)
			}()

			migrated := false
			select {
			case <-ctx.Done():
				_ = ts.Close()
				<-serveDone
				return
			case err = <-serveDone:
				w.clearCurrent(ts)
				_ = ts.Close()
			case <-w.migrateCh:
				migrated = true
				slog.Info("Relay server replica changed, migrating WebSocket tunnel",
					slog.String("ServerName", w.config.ServerName))
				drainWg.Go(func() {
					ts.drain()
					<-serveDone
				})
			}

			if ctx.Err() != nil {
				return
			}
			if migrated {
				// Migrate immediately on normal shard moves, but fall through
				// to exponential backoff if migrations repeat rapidly (e.g.
				// behind a non-sticky load balancer).
				if lastMigration.IsZero() || time.Since(lastMigration) >= w.stableSessionDuration {
					lastMigration = time.Now()
					bo.Reset()
					continue
				}
				lastMigration = time.Now()
			} else if time.Since(connectedAt) >= w.stableSessionDuration {
				bo.Reset()
			}
		}

		delay := bo.NextBackOff()
		if err != nil {
			var hsErr *wsHandshakeError
			switch {
			case errors.As(err, &hsErr) && hsErr.isUnsupported():
				if !loggedUnsupported {
					slog.Info("Relay server does not support WebSocket tunnel, backing off",
						slog.Int("StatusCode", hsErr.statusCode),
						slog.Duration("RetryIn", delay),
						ilog.Err(err))
					loggedUnsupported = true
				} else {
					slog.Debug("Relay server WebSocket endpoint still unavailable, retrying",
						slog.Int("StatusCode", hsErr.statusCode),
						slog.Duration("RetryIn", delay))
				}
			case errors.As(err, &hsErr) && (hsErr.statusCode == http.StatusUnauthorized || hsErr.statusCode == http.StatusForbidden):
				slog.Warn("WebSocket relay authentication failed, retrying",
					slog.Int("StatusCode", hsErr.statusCode),
					slog.Duration("RetryIn", delay),
					ilog.Err(err))
			default:
				slog.Warn("WebSocket relay tunnel disconnected, retrying",
					slog.Duration("RetryIn", delay),
					ilog.Err(err))
			}
		}

		timer := time.NewTimer(delay)
		select {
		case <-ctx.Done():
			timer.Stop()
			return
		case <-timer.C:
		}
	}
}

func (w *wsRelay) connect(ctx context.Context) (*wsSession, time.Time, error) {
	scheme := "ws"
	if w.config.RelayScheme == "https" {
		scheme = "wss"
	}
	query := url.Values{}
	query.Set("server", w.config.ServerName)
	wsURL := (&url.URL{
		Scheme:   scheme,
		Host:     w.config.RelayAddress,
		Path:     w.config.RelayPrefix + wsPath,
		RawQuery: query.Encode(),
	}).String()

	var header http.Header
	if w.tokenSource != nil {
		tok, err := w.tokenSource.Token()
		if err != nil {
			return nil, time.Time{}, fmt.Errorf("fetching relay auth token: %w", err)
		}
		header = http.Header{}
		tok.SetAuthHeader(&http.Request{Header: header})
	}

	dialCtx, cancelDial := context.WithTimeout(ctx, wsHandshakeTimeout)
	ws, resp, err := websocket.Dial(dialCtx, wsURL, &websocket.DialOptions{
		HTTPClient: w.httpClient,
		HTTPHeader: header,
	})
	cancelDial()
	if err != nil {
		if resp != nil {
			return nil, time.Time{}, formatHandshakeError(resp, err)
		}
		return nil, time.Time{}, err
	}

	nc := websocket.NetConn(ctx, ws, websocket.MessageBinary)
	sess, err := yamux.Server(nc, httprelay.YamuxConfig())
	if err != nil {
		_ = nc.Close()
		return nil, time.Time{}, err
	}

	var serverID string
	if resp != nil {
		serverID = resp.Header.Get(httprelay.ServerIDHeader)
	}
	connectedAt := time.Now()
	slog.Info("Connected to relay server over WebSocket", slog.String("ServerName", w.config.ServerName))
	return &wsSession{serverID: serverID, sess: sess}, connectedAt, nil
}

func formatHandshakeError(resp *http.Response, err error) error {
	var body string
	if resp.Body != nil {
		defer resp.Body.Close()
		b, _ := io.ReadAll(io.LimitReader(resp.Body, wsMaxErrorBodyBytes))
		body = strings.TrimSpace(string(b))
	}
	return &wsHandshakeError{
		statusCode: resp.StatusCode,
		body:       body,
		err:        err,
	}
}
