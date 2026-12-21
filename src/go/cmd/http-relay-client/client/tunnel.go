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
	"bytes"
	"context"
	"errors"
	"fmt"
	"io"
	"log/slog"
	"math/rand/v2"
	"net"
	"net/http"
	"net/http/httputil"
	"net/url"
	"os"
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
)

const (
	// serverNameHeader is the request header in which a relay client gives
	// its server name when it opens a tunnel.
	serverNameHeader = "X-Server-Name"

	// tunnelMinReconnectDelay and tunnelMaxReconnectDelay bound the
	// exponential backoff (with jitter) between reconnect attempts.
	tunnelMinReconnectDelay = time.Second
	tunnelMaxReconnectDelay = time.Minute

	// tunnelResetBackoffAfter is the minimum time a tunnel must stay open
	// before a disconnect resets the reconnect backoff and retries immediately.
	tunnelResetBackoffAfter = 10 * time.Second

	// tunnelRotateGrace bounds how long a replaced session keeps accepting
	// streams after its replacement connects so the server finishes switching
	// traffic to the new session before GoAway.
	tunnelRotateGrace = time.Second
)

// errTunnelNotFound reports that the relay server answered 404 to the tunnel
// handshake (tunneling disabled or a server predating tunnel support).
var errTunnelNotFound = errors.New("tunnel endpoint not found")

// authTokenContextKey stores the bearer token read from
// ClientConfig.AuthenticationTokenFile on a request context so Rewrite can set
// Authorization on httputil.ProxyRequest.Out.
type authTokenContextKey struct{}

// tunnelClient keeps a WebSocket tunnel to the relay server open and serves the
// requests that the relay server sends over it.
type tunnelClient struct {
	// config holds the relay client configuration.
	config ClientConfig
	// remote dials the WebSocket tunnel to the relay server. It must speak
	// HTTP/1.1.
	remote *http.Client
	// proxy forwards requests arriving on the tunnel to the local backend.
	proxy http.Handler
}

// newTunnelClient returns a tunnelClient that opens the tunnel with remote,
// which must speak HTTP/1.1, and sends requests to the backend with
// localTransport.
func newTunnelClient(cfg ClientConfig, remote *http.Client, localTransport http.RoundTripper) *tunnelClient {
	proxy := &httputil.ReverseProxy{
		Transport: localTransport,
		Rewrite: func(pr *httputil.ProxyRequest) {
			httprelay.PreserveRequest(pr)
			pr.Out.URL.Scheme = cfg.BackendScheme
			pr.Out.URL.Host = cfg.BackendAddress
			pr.Out.URL.Path = cfg.BackendPath + pr.In.URL.Path
			pr.Out.URL.RawPath = ""
			pr.Out.Host = cfg.BackendAddress
			if cfg.PreserveHost {
				pr.Out.Host = pr.In.Host
			}
			if token, ok := pr.In.Context().Value(authTokenContextKey{}).(string); ok {
				pr.Out.Header.Set("Authorization", "Bearer "+token)
			}
		},
		ErrorHandler: func(w http.ResponseWriter, r *http.Request, err error) {
			if !errors.Is(err, context.Canceled) {
				slog.ErrorContext(r.Context(), "Backend request failed on WebSocket tunnel", slog.String("ServerName", cfg.ServerName), slog.String("Path", r.URL.Path), ilog.Err(err))
			}
			http.Error(w, "Backend request failed", http.StatusInternalServerError)
		},
	}

	handler := http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
		if cfg.AuthenticationTokenFile != "" {
			token, err := os.ReadFile(cfg.AuthenticationTokenFile)
			if err != nil {
				slog.ErrorContext(r.Context(), "Failed to read authentication token", slog.String("ServerName", cfg.ServerName), slog.String("File", cfg.AuthenticationTokenFile), ilog.Err(err))
				http.Error(w, http.StatusText(http.StatusInternalServerError), http.StatusInternalServerError)
				return
			}
			r = r.WithContext(context.WithValue(r.Context(), authTokenContextKey{}, string(token)))
		}
		proxy.ServeHTTP(w, r)
	})

	otelOpts := []otelhttp.Option{
		otelhttp.WithPropagators(telemetry.RelayPropagator),
		otelhttp.WithSpanNameFormatter(func(_ string, r *http.Request) string {
			return r.URL.Path
		}),
	}
	if cfg.TracerProvider != nil {
		otelOpts = append(otelOpts, otelhttp.WithTracerProvider(cfg.TracerProvider))
	}

	return &tunnelClient{
		config: cfg,
		remote: remote,
		proxy:  otelhttp.NewHandler(handler, "", otelOpts...),
	}
}

func newReconnectBackoff() *backoff.ExponentialBackOff {
	return backoff.NewExponentialBackOff(
		backoff.WithInitialInterval(tunnelMinReconnectDelay),
		backoff.WithMaxInterval(tunnelMaxReconnectDelay),
		backoff.WithMaxElapsedTime(0),
	)
}

// rotateDelay returns when to proactively dial a replacement tunnel before
// maxAge expires: 80% of maxAge with up to 10% of maxAge downward jitter
// (in [0.7, 0.8] * maxAge), spreading fleet reconnects across a window.
func rotateDelay(maxAge time.Duration) time.Duration {
	target := (maxAge / 5) * 4
	if target <= 0 {
		return maxAge
	}
	if jitter := maxAge / 10; jitter > 0 {
		return target - rand.N(jitter)
	}
	return target
}

func rotateGrace(maxAge time.Duration) time.Duration {
	return min(tunnelRotateGrace, maxAge/10)
}

func sleepContext(ctx context.Context, d time.Duration) {
	timer := time.NewTimer(d)
	defer timer.Stop()
	select {
	case <-ctx.Done():
	case <-timer.C:
	}
}

func closeSession(ctx context.Context, serverName string, sess *yamux.Session) {
	if err := sess.Close(); err != nil {
		slog.WarnContext(ctx, "Session close error", slog.String("ServerName", serverName), ilog.Err(err))
	}
}

// run keeps the tunnel open until ctx is done, proactively rotating to a fresh
// tunnel before the server's max-age limit so in-flight requests drain cleanly.
func (c *tunnelClient) run(ctx context.Context) {
	reconnectBackoff := newReconnectBackoff()
	var retired sync.WaitGroup
	defer retired.Wait()

	var (
		active      *tunnelSession
		maxAge      time.Duration
		connectedAt time.Time
		warned      bool
	)
	for ctx.Err() == nil {
		if active == nil {
			sess, age, err := c.connect(ctx)
			if err != nil {
				if ctx.Err() != nil {
					return
				}
				delay := reconnectBackoff.NextBackOff()

				// A 404 means tunneling is disabled via flag or the relay server predates tunnel
				// support, so log it at debug without suppressing a later warning.
				// Other failures warn only once until a tunnel connects.
				level := slog.LevelDebug
				if !errors.Is(err, errTunnelNotFound) && !warned {
					level = slog.LevelWarn
					warned = true
				}
				if c.config.NumPendingRequests > 0 {
					slog.Log(ctx, level, "No WebSocket tunnel to relay server, requests use polling",
						slog.String("ServerName", c.config.ServerName), slog.Duration("RetryIn", delay), ilog.Err(err))
				} else {
					slog.Log(ctx, level, "No WebSocket tunnel to relay server",
						slog.String("ServerName", c.config.ServerName), slog.Duration("RetryIn", delay), ilog.Err(err))
				}

				sleepContext(ctx, delay)
				continue
			}

			slog.InfoContext(ctx, "Connected to relay server over WebSocket", slog.String("ServerName", c.config.ServerName))
			warned = false
			active = c.startSession(ctx, sess)
			maxAge = age
			connectedAt = time.Now()
		}

		nextSess, nextMaxAge, rotated := c.waitOrRotate(ctx, active, maxAge)
		if ctx.Err() != nil {
			if rotated {
				closeSession(ctx, c.config.ServerName, nextSess)
			}
			active.close(ctx, c.config.ServerName)
			return
		}
		if rotated {
			slog.InfoContext(ctx, "Rotated WebSocket tunnel to relay server", slog.String("ServerName", c.config.ServerName))
			reconnectBackoff.Reset()
			old := active
			grace := rotateGrace(maxAge)
			active = c.startSession(ctx, nextSess)
			maxAge = nextMaxAge
			connectedAt = time.Now()
			retired.Go(func() {
				old.drain(ctx, c.config.ServerName, grace)
			})
			continue
		}

		active.close(ctx, c.config.ServerName)
		err := active.serveErr
		active = nil

		if time.Since(connectedAt) >= tunnelResetBackoffAfter {
			reconnectBackoff.Reset()
			slog.WarnContext(ctx, "WebSocket tunnel closed, reconnecting immediately",
				slog.String("ServerName", c.config.ServerName), ilog.Err(err))
			continue
		}

		delay := reconnectBackoff.NextBackOff()
		slog.WarnContext(ctx, "WebSocket tunnel closed shortly after connecting, backing off",
			slog.String("ServerName", c.config.ServerName), slog.Duration("RetryIn", delay), ilog.Err(err))
		sleepContext(ctx, delay)
	}
	if active != nil {
		active.close(ctx, c.config.ServerName)
	}
}

// waitOrRotate waits until active ends, ctx is cancelled, or it is time to
// proactively rotate before maxAge. On rotation it dials a replacement while
// active continues serving, retrying on transient failures until a replacement
// connects, active ends, or ctx is cancelled.
func (c *tunnelClient) waitOrRotate(ctx context.Context, active *tunnelSession, maxAge time.Duration) (*yamux.Session, time.Duration, bool) {
	if maxAge <= 0 {
		select {
		case <-active.serveDone:
		case <-ctx.Done():
		}
		return nil, 0, false
	}

	timer := time.NewTimer(rotateDelay(maxAge))
	defer timer.Stop()
	select {
	case <-active.serveDone:
		return nil, 0, false
	case <-ctx.Done():
		return nil, 0, false
	case <-timer.C:
	}

	retryBackoff := newReconnectBackoff()
	var warned bool
	for ctx.Err() == nil {
		sess, nextMaxAge, err := c.connect(ctx)
		if err == nil {
			return sess, nextMaxAge, true
		}
		if ctx.Err() != nil {
			return nil, 0, false
		}
		select {
		case <-active.serveDone:
			return nil, 0, false
		default:
		}

		delay := retryBackoff.NextBackOff()
		level := slog.LevelDebug
		if !errors.Is(err, errTunnelNotFound) && !warned {
			level = slog.LevelWarn
			warned = true
		}
		slog.Log(ctx, level, "Failed to rotate WebSocket tunnel, keeping existing tunnel",
			slog.String("ServerName", c.config.ServerName), slog.Duration("RetryIn", delay), ilog.Err(err))

		retryTimer := time.NewTimer(delay)
		select {
		case <-active.serveDone:
			retryTimer.Stop()
			return nil, 0, false
		case <-ctx.Done():
			retryTimer.Stop()
			return nil, 0, false
		case <-retryTimer.C:
		}
	}
	return nil, 0, false
}

func parseTunnelMaxAge(ctx context.Context, serverName, raw string) time.Duration {
	if raw == "" {
		return 0
	}
	d, err := time.ParseDuration(raw)
	if err != nil || d <= 0 {
		slog.DebugContext(ctx, "Ignoring invalid tunnel max age header",
			slog.String("ServerName", serverName), slog.String("Header", raw))
		return 0
	}
	return d
}

// connect opens a WebSocket tunnel to the relay server, starts a yamux session
// on it, and returns any server-advertised maximum tunnel age (0 if omitted or
// invalid).
func (c *tunnelClient) connect(ctx context.Context) (*yamux.Session, time.Duration, error) {
	u := url.URL{
		Scheme: c.config.RelayScheme,
		Host:   c.config.RelayAddress,
		Path:   c.config.RelayPrefix + httprelay.TunnelPath,
	}
	ws, resp, err := websocket.Dial(ctx, u.String(), &websocket.DialOptions{
		HTTPClient: c.remote,
		HTTPHeader: http.Header{serverNameHeader: {c.config.ServerName}},
	})
	if err != nil {
		if resp != nil && resp.Body != nil {
			if body, readErr := io.ReadAll(resp.Body); readErr == nil {
				if trimmed := bytes.TrimSpace(body); len(trimmed) > 0 {
					err = fmt.Errorf("relay server responded %q: %w", trimmed, err)
				}
			}
		}
		if resp != nil && resp.StatusCode == http.StatusNotFound {
			err = errors.Join(err, errTunnelNotFound)
		}
		return nil, 0, err
	}

	var maxAge time.Duration
	if resp != nil {
		maxAge = parseTunnelMaxAge(ctx, c.config.ServerName, resp.Header.Get(httprelay.TunnelMaxAgeHeader))
	}

	// Decouple websocket.NetConn from ctx: cancelling a NetConn context closes
	// the underlying TCP connection abruptly without a WebSocket close frame.
	// Keeping it uncancelled lets serve call sess.Close() when ctx is
	// cancelled, which sends a normal close frame before tearing down the
	// connection.
	conn := websocket.NetConn(context.WithoutCancel(ctx), ws, websocket.MessageBinary)

	// The relay client is the yamux server because the relay server opens
	// streams: one for each user-client request.
	sess, err := yamux.Server(conn, httprelay.YamuxConfig())
	if err != nil {
		if closeErr := conn.Close(); closeErr != nil {
			slog.WarnContext(ctx, "WebSocket close error", slog.String("ServerName", c.config.ServerName), ilog.Err(closeErr))
		}
		return nil, 0, fmt.Errorf("creating yamux session: %w", err)
	}
	return sess, maxAge, nil
}

// tunnelSession owns a single yamux session being served by an http.Server.
type tunnelSession struct {
	sess       *yamux.Session
	ln         *drainListener
	cancelReqs context.CancelFunc
	serveDone  chan struct{}
	serveErr   error
}

func (c *tunnelClient) startSession(ctx context.Context, sess *yamux.Session) *tunnelSession {
	// Decouple reqCtx from ctx so sess.Close() tears down the session before
	// in-flight backend requests are cancelled; otherwise ErrorHandler can race
	// a synthetic 500 onto an open stream.
	reqCtx, cancelReqs := context.WithCancel(context.WithoutCancel(ctx))

	// Accept both HTTP/2 (h2c) for normal/gRPC requests and HTTP/1.1 for
	// protocol upgrades (101 Switching Protocols).
	protocols := new(http.Protocols)
	protocols.SetHTTP1(true)
	protocols.SetUnencryptedHTTP2(true)
	srv := &http.Server{
		Handler:     c.proxy,
		Protocols:   protocols,
		BaseContext: func(net.Listener) context.Context { return reqCtx },
		// Go's HTTP/2 server defaults to a 1 MiB receive window, which limits
		// upload throughput on high-RTT links. httprelay.YamuxConfig() uses a
		// 4 MiB per-stream window, and http.HTTP2Config requires values < 4 MiB,
		// so 3 MiB is the largest whole-MiB window that matches yamux closely.
		HTTP2: &http.HTTP2Config{
			MaxReceiveBufferPerConnection: 3 << 20,
			MaxReceiveBufferPerStream:     3 << 20,
		},
	}
	// Each yamux stream carries one request and is closed with it.
	srv.SetKeepAlivesEnabled(false)

	ln := newDrainListener(sess)
	ts := &tunnelSession{
		sess:       sess,
		ln:         ln,
		cancelReqs: cancelReqs,
		serveDone:  make(chan struct{}),
	}
	go func() {
		defer close(ts.serveDone)
		ts.serveErr = srv.Serve(ln)
	}()
	return ts
}

// close tears down the session immediately, cancels in-flight backend
// requests, and waits for Serve and all accepted streams to finish.
func (ts *tunnelSession) close(ctx context.Context, serverName string) {
	closeSession(ctx, serverName, ts.sess)
	ts.cancelReqs()
	<-ts.serveDone
	ts.ln.streams.Wait()
}

// drain stops accepting new streams on ts after a short grace period for the
// server to switch traffic to a replacement session, then waits for in-flight
// streams to finish before closing the session.
func (ts *tunnelSession) drain(ctx context.Context, serverName string, grace time.Duration) {
	if grace > 0 {
		timer := time.NewTimer(grace)
		select {
		case <-timer.C:
		case <-ts.serveDone:
			timer.Stop()
			ts.close(ctx, serverName)
			return
		case <-ctx.Done():
			timer.Stop()
			ts.close(ctx, serverName)
			return
		}
	}

	if err := ts.sess.GoAway(); err != nil && !errors.Is(err, yamux.ErrSessionShutdown) {
		slog.DebugContext(ctx, "Session GoAway error", slog.String("ServerName", serverName), ilog.Err(err))
	}
	_ = ts.ln.Close()
	<-ts.serveDone

	drained := make(chan struct{})
	go func() {
		defer close(drained)
		ts.ln.streams.Wait()
	}()
	select {
	case <-drained:
	case <-ts.sess.CloseChan():
	case <-ctx.Done():
	}

	closeSession(ctx, serverName, ts.sess)
	ts.cancelReqs()
	<-drained
}

// drainListener wraps a yamux.Session as a net.Listener that can stop
// accepting new streams without closing the underlying session, and tracks
// every accepted stream until it is closed.
type drainListener struct {
	sess    *yamux.Session
	cancel  context.CancelFunc
	accept  func() (*yamux.Stream, error)
	streams sync.WaitGroup
}

func newDrainListener(sess *yamux.Session) *drainListener {
	ctx, cancel := context.WithCancel(context.Background())
	return &drainListener{
		sess:   sess,
		cancel: cancel,
		accept: func() (*yamux.Stream, error) {
			return sess.AcceptStreamWithContext(ctx)
		},
	}
}

func (l *drainListener) Accept() (net.Conn, error) {
	stream, err := l.accept()
	if err != nil {
		if errors.Is(err, context.Canceled) {
			return nil, net.ErrClosed
		}
		return nil, err
	}
	l.streams.Add(1)
	return &trackedConn{Conn: stream, onClose: l.streams.Done}, nil
}

func (l *drainListener) Close() error {
	l.cancel()
	return nil
}

func (l *drainListener) Addr() net.Addr {
	return l.sess.Addr()
}

type trackedConn struct {
	net.Conn
	once    sync.Once
	onClose func()
}

func (c *trackedConn) Close() error {
	err := c.Conn.Close()
	c.once.Do(c.onClose)
	return err
}

// serve handles requests arriving on sess until the session ends or ctx is
// cancelled. It closes sess before returning and returns nil when ctx is
// cancelled.
func (c *tunnelClient) serve(ctx context.Context, sess *yamux.Session) error {
	ts := c.startSession(ctx, sess)
	select {
	case <-ts.serveDone:
	case <-ctx.Done():
	}
	ts.close(ctx, c.config.ServerName)
	if ctx.Err() != nil {
		return nil
	}
	return fmt.Errorf("serving tunnel session: %w", ts.serveErr)
}

// newTunnelHTTPClient returns an HTTP client for dialing the tunnel. It clones
// base, forces HTTP/1.1 for the WebSocket upgrade handshake, disables
// keep-alives so retries after a rejected dial (such as 503 while draining) do
// not stick to the same pod, and attaches tokenSource when non-nil. Callers
// should pass a caching tokenSource (for example, oauth2.ReuseTokenSource).
func newTunnelHTTPClient(cfg ClientConfig, base *http.Transport, tokenSource oauth2.TokenSource) *http.Client {
	transport := base.Clone()
	protocols := new(http.Protocols)
	protocols.SetHTTP1(true)
	transport.Protocols = protocols
	// Close non-101 connections immediately instead of pooling them. net/http
	// still omits "Connection: close" on WebSocket upgrade requests.
	transport.DisableKeepAlives = true

	var rt http.RoundTripper = transport
	if tokenSource != nil {
		rt = &oauth2.Transport{
			Base:   transport,
			Source: tokenSource,
		}
	}
	return &http.Client{
		Transport: rt,
		// Timeout limits the handshake, not the lifetime of the tunnel.
		Timeout: cfg.RemoteRequestTimeout,
	}
}
