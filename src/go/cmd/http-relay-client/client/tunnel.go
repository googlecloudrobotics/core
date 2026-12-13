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
	"net"
	"net/http"
	"net/http/httputil"
	"net/url"
	"os"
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
	"golang.org/x/oauth2/google"
)

const (
	// serverNameHeader is the request header in which a relay client gives
	// its server name when it opens a tunnel.
	serverNameHeader = "X-Server-Name"

	// The tunnel is opened again after a delay that grows from the minimum to
	// the maximum exponentially. When a tunnel that stayed open for at least
	// the minimum delay is lost, the first attempt is made at once and
	// the delays start at the minimum again.
	tunnelMinReconnectDelay = time.Second
	tunnelMaxReconnectDelay = time.Minute
)

// tunnelClient keeps a WebSocket tunnel to the relay server open and serves the
// requests that the relay server sends over it. It runs next to the polling
// workers, the relay server picks one of the two for each request.
type tunnelClient struct {
	// config holds the relay client configuration.
	config ClientConfig
	// httpClient dials the WebSocket tunnel to the relay server. It must speak
	// HTTP/1.1.
	httpClient *http.Client
	// proxy forwards requests arriving on the tunnel to the local backend.
	proxy http.Handler
}

// newTunnelClient returns a tunnelClient that opens the tunnel with httpClient,
// which must speak HTTP/1.1, and sends requests to the backend with
// localTransport.
func newTunnelClient(cfg ClientConfig, httpClient *http.Client, localTransport http.RoundTripper) *tunnelClient {
	reverseProxy := &httputil.ReverseProxy{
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
		},
		ErrorHandler: func(w http.ResponseWriter, r *http.Request, err error) {
			msg := fmt.Sprintf("Backend request failed with error: %v", err)
			if !errors.Is(err, context.Canceled) {
				slog.ErrorContext(r.Context(), "Backend request failed on WebSocket tunnel",
					slog.String("ServerName", cfg.ServerName),
					slog.String("Path", r.URL.Path),
					ilog.Err(err))
			}
			http.Error(w, msg, http.StatusInternalServerError)
		},
	}

	proxy := http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
		r.Body = &abortableBody{body: r.Body, rc: http.NewResponseController(w)}
		if cfg.AuthenticationTokenFile != "" {
			token, err := os.ReadFile(cfg.AuthenticationTokenFile)
			if err != nil {
				msg := fmt.Sprintf("Failed to read authentication token from %s: %v", cfg.AuthenticationTokenFile, err)
				slog.ErrorContext(r.Context(), "Failed to read authentication token",
					slog.String("ServerName", cfg.ServerName),
					slog.String("File", cfg.AuthenticationTokenFile),
					ilog.Err(err))
				http.Error(w, msg, http.StatusInternalServerError)
				return
			}
			r.Header.Set("Authorization", fmt.Sprintf("Bearer %s", token))
		}
		reverseProxy.ServeHTTP(w, r)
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
		config:     cfg,
		httpClient: httpClient,
		proxy:      otelhttp.NewHandler(proxy, "", otelOpts...),
	}
}

// run keeps the tunnel open until ctx is done.
func (c *tunnelClient) run(ctx context.Context) {
	delays := backoff.NewExponentialBackOff(
		backoff.WithInitialInterval(tunnelMinReconnectDelay),
		backoff.WithMaxInterval(tunnelMaxReconnectDelay),
		backoff.WithMaxElapsedTime(0),
	)
	failing := false
	for ctx.Err() == nil {
		sess, err := c.connect(ctx)
		if err != nil {
			if ctx.Err() != nil {
				return
			}
			delay := delays.NextBackOff()
			// A relay server without the tunnel refuses every attempt, so
			// only the first of a series of refused attempts is a warning.
			//
			// A relay server with the tunnel disabled answers 404. One from
			// before the tunnel hands the attempt to a relay client with this
			// server name, as a user request for its backend:
			//   - 404 from this client, see handleRequest.
			//   - From a relay client without that check, the answer of its
			//     backend, or 500 with --force_http2, which does not send a
			//     request with an Upgrade header.
			//   - 503 while no relay client with this server name polls.
			level := slog.LevelWarn
			if failing {
				level = slog.LevelDebug
			}
			failing = true
			slog.Log(ctx, level, "No WebSocket tunnel to relay server, requests use polling",
				slog.String("ServerName", c.config.ServerName), slog.Duration("RetryIn", delay), ilog.Err(err))
			select {
			case <-ctx.Done():
			case <-time.After(delay):
			}
			continue
		}

		slog.InfoContext(ctx, "Connected to relay server over WebSocket", slog.String("ServerName", c.config.ServerName))
		failing = false
		connected := time.Now()
		err = c.serve(ctx, sess)
		if ctx.Err() != nil {
			return
		}
		if time.Since(connected) >= tunnelMinReconnectDelay {
			delays.Reset()
			slog.WarnContext(ctx, "WebSocket tunnel closed, reconnecting immediately",
				slog.String("ServerName", c.config.ServerName), ilog.Err(err))
			continue
		}
		delay := delays.NextBackOff()
		slog.WarnContext(ctx, "WebSocket tunnel closed shortly after connecting, backing off",
			slog.String("ServerName", c.config.ServerName), slog.Duration("RetryIn", delay), ilog.Err(err))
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
		HTTPClient: c.httpClient,
		HTTPHeader: http.Header{serverNameHeader: {c.config.ServerName}},
	})
	if err != nil {
		if resp != nil && resp.Body != nil {
			if body, readErr := io.ReadAll(resp.Body); readErr == nil {
				if trimmed := bytes.TrimSpace(body); len(trimmed) > 0 {
					err = fmt.Errorf("relay server answered %q: %w", trimmed, err)
				}
			}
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

// serve handles requests arriving on sess until the session ends or ctx is
// cancelled.
func (c *tunnelClient) serve(ctx context.Context, sess *yamux.Session) error {
	reqCtx, cancelReqs := context.WithCancel(ctx)
	defer cancelReqs()

	srv := &http.Server{
		Handler:     c.proxy,
		BaseContext: func(net.Listener) context.Context { return reqCtx },
	}
	srv.SetKeepAlivesEnabled(false)

	var serveErr error
	done := make(chan struct{})
	go func() {
		defer close(done)
		// Returns when the session is closed.
		serveErr = srv.Serve(sess)
	}()

	select {
	case <-done:
	case <-ctx.Done():
	}
	cancelReqs()

	if err := sess.Close(); err != nil {
		slog.WarnContext(ctx, "Session close error", slog.String("ServerName", c.config.ServerName), ilog.Err(err))
	}

	<-done
	if ctx.Err() != nil {
		return nil
	}
	return fmt.Errorf("serving tunnel session: %w", serveErr)
}

// newTunnelHTTPClient returns the HTTP client that opens the tunnel. It
// authenticates like the polling client, but speaks HTTP/1.1 only, as the
// WebSocket handshake needs it.
func newTunnelHTTPClient(ctx context.Context, cfg ClientConfig) (*http.Client, error) {
	transport := http.DefaultTransport.(*http.Transport).Clone()
	protocols := new(http.Protocols)
	protocols.SetHTTP1(true)
	transport.Protocols = protocols
	httpClient := &http.Client{Transport: transport}
	if !cfg.DisableAuthForRemote {
		ctx := context.WithValue(ctx, oauth2.HTTPClient, httpClient)
		scope := "https://www.googleapis.com/auth/cloud-platform.read-only"
		var err error
		if httpClient, err = google.DefaultClient(ctx, scope); err != nil {
			return nil, err
		}
	}
	// Limits the handshake, not the lifetime of the tunnel.
	httpClient.Timeout = cfg.RemoteRequestTimeout
	return httpClient, nil
}

// abortableBody is the body of a request from the tunnel. Unlike the body of
// an HTTP/1 request, which waits for the rest of the request when it is
// closed, its Close stops a Read that is in flight. ReverseProxy and the
// backend transport close the body when the backend has answered. Without
// this, the end of a response would wait for the user client to end its
// request, e.g. when the backend ends a gRPC stream with an error while the
// user client keeps its side open.
type abortableBody struct {
	// body is the underlying request body read from the yamux stream.
	body io.Reader
	// rc controls the read deadline on the underlying stream connection.
	rc *http.ResponseController
	// eof is set when the request has been read to its end. The connection is
	// then only read to notice that the relay server closed it, which cancels
	// the request, so that Close must not stop that Read.
	eof atomic.Bool
}

func (b *abortableBody) Read(p []byte) (int, error) {
	n, err := b.body.Read(p)
	if errors.Is(err, io.EOF) {
		b.eof.Store(true)
	}
	return n, err
}

func (b *abortableBody) Close() error {
	if b.eof.Load() {
		return nil
	}
	return b.rc.SetReadDeadline(time.Now())
}
