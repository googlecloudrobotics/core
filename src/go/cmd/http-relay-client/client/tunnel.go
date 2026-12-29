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
	"sync/atomic"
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

// rotateDelay returns when to dial a replacement for a tunnel that the server
// closes after maxAge: at a random point in [0.7, 0.8] * maxAge, so that relay
// clients that connected together do not reconnect together.
func rotateDelay(maxAge time.Duration) time.Duration {
	return maxAge/10*7 + rand.N(maxAge/10+1)
}

// run connects to the relay server and serves tunnel requests in a loop until
// ctx is done. It opens a new tunnel before the server's max age closes the
// current one, which keeps serving its open requests until then. If a tunnel
// closes early, run reconnects immediately if it stayed open for at least
// tunnelResetBackoffAfter, and backs off exponentially otherwise.
func (c *tunnelClient) run(ctx context.Context) {
	reconnectBackoff := backoff.NewExponentialBackOff(
		backoff.WithInitialInterval(tunnelMinReconnectDelay),
		backoff.WithMaxInterval(tunnelMaxReconnectDelay),
		backoff.WithMaxElapsedTime(0),
	)
	var wg sync.WaitGroup
	defer wg.Wait()
	var activeSessions atomic.Int32

	var warned string // last failure message logged at Warn
	for ctx.Err() == nil {
		sess, maxAge, err := c.connect(ctx)
		if err != nil {
			if ctx.Err() != nil {
				return
			}
			delay := reconnectBackoff.NextBackOff()

			// A 404 means tunneling is disabled via flag or the relay server predates tunnel
			// support, so log it at debug without suppressing a later warning.
			// Other failures warn only once per message until a tunnel connects.
			msg := "No WebSocket tunnel to relay server"
			if activeSessions.Load() > 0 {
				msg = "Failed to replace WebSocket tunnel, older tunnel still open"
			}
			level := slog.LevelDebug
			if !errors.Is(err, errTunnelNotFound) && msg != warned {
				level, warned = slog.LevelWarn, msg
			}
			slog.Log(ctx, level, msg, slog.String("ServerName", c.config.ServerName),
				slog.Bool("Polling", c.config.NumPendingRequests > 0), slog.Duration("RetryIn", delay), ilog.Err(err))
			sleep(ctx, delay)
			continue
		}

		if activeSessions.Load() > 0 {
			slog.InfoContext(ctx, "Rotated WebSocket tunnel to relay server", slog.String("ServerName", c.config.ServerName))
		} else {
			slog.InfoContext(ctx, "Connected to relay server over WebSocket", slog.String("ServerName", c.config.ServerName))
		}
		warned = ""
		connectedAt := time.Now()

		// Serve in the background so rotation can dial the next tunnel while
		// this one finishes in-flight requests until the server closes it or
		// maxAge elapses.
		sessCtx := ctx
		cancelSess := func() {}
		if maxAge > 0 {
			sessCtx, cancelSess = context.WithTimeout(ctx, maxAge)
		}
		serveErr := make(chan error, 1)
		activeSessions.Add(1)
		wg.Go(func() {
			defer cancelSess()
			err := c.serve(sessCtx, sess)
			activeSessions.Add(-1)
			serveErr <- err
		})

		var rotate <-chan time.Time
		if maxAge > 0 {
			rotate = time.After(rotateDelay(maxAge))
		}
		select {
		case <-rotate:
			reconnectBackoff.Reset()
			continue
		case err = <-serveErr:
		}
		if ctx.Err() != nil {
			return
		}

		var delay time.Duration
		if time.Since(connectedAt) >= tunnelResetBackoffAfter {
			reconnectBackoff.Reset()
		} else {
			delay = reconnectBackoff.NextBackOff()
		}
		slog.WarnContext(ctx, "WebSocket tunnel closed, reconnecting",
			slog.String("ServerName", c.config.ServerName), slog.Duration("RetryIn", delay), slog.Any("Error", err))
		sleep(ctx, delay)
	}
}

// sleep waits for d or until ctx is done.
func sleep(ctx context.Context, d time.Duration) {
	select {
	case <-ctx.Done():
	case <-time.After(d):
	}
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

	maxAge := parseTunnelMaxAge(ctx, c.config.ServerName, resp.Header.Get(httprelay.TunnelMaxAgeHeader))

	// Cancelling the context of a NetConn closes the connection. Only
	// sess.Close should do that, which serve calls when ctx is done.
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

// serve handles requests arriving on sess until the session ends or ctx is
// cancelled. It closes sess before returning and returns nil when ctx is
// cancelled.
func (c *tunnelClient) serve(ctx context.Context, sess *yamux.Session) error {
	// Decouple reqCtx from ctx so sess.Close() tears down the session before
	// in-flight backend requests are cancelled; otherwise ErrorHandler can race
	// a synthetic 500 onto an open stream.
	reqCtx, cancelReqs := context.WithCancel(context.WithoutCancel(ctx))
	defer cancelReqs()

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

	stop := context.AfterFunc(ctx, func() {
		if err := sess.Close(); err != nil {
			slog.WarnContext(ctx, "Session close error", slog.String("ServerName", c.config.ServerName), ilog.Err(err))
		}
	})
	defer stop()
	// Serve returns when the session is closed, and always closes it.
	err := srv.Serve(sess)
	if ctx.Err() != nil {
		return nil
	}
	return fmt.Errorf("serving tunnel session: %w", err)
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
