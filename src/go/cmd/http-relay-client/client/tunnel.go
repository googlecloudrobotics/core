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
	"encoding/json"
	"errors"
	"fmt"
	"io"
	"log/slog"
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

	// After a graceful reconnect request or the loss of a stable tunnel, the
	// client dials again immediately and uses a shorter retry interval briefly
	// in case the load balancer is still routing to a draining relay-server pod.
	tunnelFastReconnectDelay  = 200 * time.Millisecond
	tunnelFastReconnectWindow = 3 * time.Second

	// maxControlBodyBytes caps the JSON body size of an in-band control request.
	maxControlBodyBytes = 64 << 10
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

// run keeps the tunnel open until ctx is done.
func (c *tunnelClient) run(ctx context.Context) {
	// Tunnels draining after a server-requested reconnect.
	var replaced sync.WaitGroup
	defer replaced.Wait()
	reconnectBackoff := backoff.NewExponentialBackOff(
		backoff.WithInitialInterval(tunnelMinReconnectDelay),
		backoff.WithMaxInterval(tunnelMaxReconnectDelay),
		backoff.WithMaxElapsedTime(0),
	)
	var warned, hadShortReconnect bool
	var fastUntil time.Time
	for ctx.Err() == nil {
		sess, err := c.connect(ctx)
		if err != nil {
			if ctx.Err() != nil {
				return
			}
			delay := tunnelFastReconnectDelay
			if !time.Now().Before(fastUntil) {
				delay = reconnectBackoff.NextBackOff()
			}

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

			select {
			case <-ctx.Done():
			case <-time.After(delay):
			}
			continue
		}

		slog.InfoContext(ctx, "Connected to relay server over WebSocket", slog.String("ServerName", c.config.ServerName))
		warned = false
		fastUntil = time.Time{}
		connectedAt := time.Now()
		err = c.serve(ctx, sess, &replaced)
		if ctx.Err() != nil {
			return
		}

		lived := time.Since(connectedAt)
		if lived >= tunnelResetBackoffAfter {
			reconnectBackoff.Reset()
			hadShortReconnect = false
		}
		immediate := lived >= tunnelResetBackoffAfter
		if err == nil { // if NO error: server requested a reconnect
			if !hadShortReconnect {
				immediate = true
			}
			if lived < tunnelResetBackoffAfter {
				hadShortReconnect = true
			}
		}
		if immediate {
			fastUntil = time.Now().Add(tunnelFastReconnectWindow)
			if err != nil {
				slog.WarnContext(ctx, "WebSocket tunnel closed, reconnecting immediately",
					slog.String("ServerName", c.config.ServerName), ilog.Err(err))
			}
			continue
		}

		delay := reconnectBackoff.NextBackOff()
		if err == nil { // if NO error
			slog.WarnContext(ctx, "WebSocket tunnel reconnect requested shortly after connecting, backing off",
				slog.String("ServerName", c.config.ServerName), slog.Duration("RetryIn", delay))
		} else {
			slog.WarnContext(ctx, "WebSocket tunnel closed shortly after connecting, backing off",
				slog.String("ServerName", c.config.ServerName), slog.Duration("RetryIn", delay), ilog.Err(err))
		}
		select {
		case <-ctx.Done():
		case <-time.After(delay):
		}
	}
}

// connect opens a WebSocket tunnel to the relay server and starts a yamux
// session on it.
func (c *tunnelClient) connect(ctx context.Context) (*yamux.Session, error) {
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
		return nil, err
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
		return nil, fmt.Errorf("creating yamux session: %w", err)
	}
	return sess, nil
}

func (c *tunnelClient) closeSession(ctx context.Context, sess *yamux.Session) {
	if err := sess.Close(); err != nil {
		slog.WarnContext(ctx, "Session close error", slog.String("ServerName", c.config.ServerName), ilog.Err(err))
	}
}

// serve handles requests arriving on sess until the session ends, the relay
// server asks for a reconnect, or ctx is cancelled. On reconnect, sess stays
// open in replaced until the relay server closes it or ctx is cancelled;
// otherwise serve closes sess before returning and returns nil when ctx is
// cancelled.
func (c *tunnelClient) serve(ctx context.Context, sess *yamux.Session, replaced *sync.WaitGroup) error {
	reconnect := make(chan string, 1)
	controlMux := http.NewServeMux()
	controlMux.HandleFunc("POST "+httprelay.ControlReconnectPath, func(w http.ResponseWriter, r *http.Request) {
		var req httprelay.ReconnectRequest
		if err := json.NewDecoder(http.MaxBytesReader(w, r.Body, maxControlBodyBytes)).Decode(&req); err != nil && !errors.Is(err, io.EOF) {
			http.Error(w, "Invalid control request body", http.StatusBadRequest)
			return
		}
		select {
		case reconnect <- req.Reason:
		default:
		}
		w.WriteHeader(http.StatusNoContent)
	})
	handler := http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
		if r.Header.Get(httprelay.ControlHeader) != "" {
			controlMux.ServeHTTP(w, r)
			return
		}
		c.proxy.ServeHTTP(w, r)
	})

	// Decouple reqCtx from ctx so sess.Close() tears down the session before
	// in-flight backend requests are cancelled; otherwise ErrorHandler can race
	// a synthetic 500 onto an open stream.
	reqCtx, cancelReqs := context.WithCancel(context.WithoutCancel(ctx))

	// Accept both HTTP/2 (h2c) for normal/gRPC requests and HTTP/1.1 for
	// protocol upgrades (101 Switching Protocols) and control requests.
	protocols := new(http.Protocols)
	protocols.SetHTTP1(true)
	protocols.SetUnencryptedHTTP2(true)
	srv := &http.Server{
		Handler:     handler,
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

	var serveErr error
	done := make(chan struct{})
	go func() {
		defer close(done)
		// Returns when the session is closed.
		serveErr = srv.Serve(sess)
	}()

	finish := func() {
		c.closeSession(ctx, sess)
		cancelReqs()
		<-done
	}

	select {
	case <-done:
	case <-ctx.Done():
	case reason := <-reconnect:
		slog.InfoContext(ctx, "Relay server requested WebSocket tunnel reconnect",
			slog.String("ServerName", c.config.ServerName), slog.String("Reason", reason))
		replaced.Go(func() {
			defer finish()
			select {
			case <-done:
			case <-ctx.Done():
			}
		})
		return nil
	}

	finish()
	if ctx.Err() != nil {
		return nil
	}
	return fmt.Errorf("serving tunnel session: %w", serveErr)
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
