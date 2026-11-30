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
	"golang.org/x/oauth2/google"
)

const (
	// The tunnel is opened again after a delay that grows from the minimum to
	// the maximum, each changed by up to 50% at random. A tunnel that stayed
	// open for wsStableDuration starts at the minimum again.
	wsMinReconnectDelay = time.Second
	wsMaxReconnectDelay = time.Minute
	wsStableDuration    = 30 * time.Second
)

// wsRelay keeps a WebSocket tunnel to the relay server open and serves the
// requests that the relay server sends over it. It runs next to the polling
// workers; the relay server picks one of the two for each request.
type wsRelay struct {
	config     ClientConfig
	httpClient *http.Client
	handler    http.Handler

	mu sync.Mutex
	// serverID is the relay-server instance that the tunnel is connected to,
	// or "" without a tunnel.
	serverID string
	// moved is closed when polling reaches another instance than serverID.
	moved chan struct{}
}

// newWSHTTPClient returns the client that opens the tunnel. It authenticates
// like the polling client, but speaks HTTP/1.1 only, as the WebSocket
// handshake needs it.
func newWSHTTPClient(ctx context.Context, cfg ClientConfig) (*http.Client, error) {
	transport := http.DefaultTransport.(*http.Transport).Clone()
	transport.TLSNextProto = map[string]func(string, *tls.Conn) http.RoundTripper{}
	client := &http.Client{Transport: transport}
	if !cfg.DisableAuthForRemote {
		ctx := context.WithValue(ctx, oauth2.HTTPClient, client)
		scope := "https://www.googleapis.com/auth/cloud-platform.read-only"
		var err error
		if client, err = google.DefaultClient(ctx, scope); err != nil {
			return nil, err
		}
	}
	// Limits the handshake, not the lifetime of the tunnel.
	client.Timeout = cfg.RemoteRequestTimeout
	return client, nil
}

// newWSRelay returns a wsRelay that opens the tunnel with httpClient, which
// must speak HTTP/1.1, and sends requests to the backend with localTransport.
func newWSRelay(cfg ClientConfig, httpClient *http.Client, localTransport http.RoundTripper) *wsRelay {
	proxy := &httputil.ReverseProxy{
		Transport: localTransport,
		// Flush every write, e.g. each message of a gRPC stream.
		FlushInterval: -1,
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
		ErrorHandler: func(w http.ResponseWriter, _ *http.Request, err error) {
			msg := fmt.Sprintf("Backend request failed with error: %v", err)
			if !errors.Is(err, context.Canceled) {
				slog.Error("BackendRequest", slog.String("Message", msg))
			}
			http.Error(w, msg, http.StatusInternalServerError)
		},
	}

	handler := http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
		rc := http.NewResponseController(w)
		// Let the backend answer while the request body is still open.
		_ = rc.EnableFullDuplex()
		r.Body = &abortableBody{body: r.Body, rc: rc}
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

	return &wsRelay{
		config:     cfg,
		httpClient: httpClient,
		handler: otelhttp.NewHandler(handler, "",
			otelhttp.WithPropagators(telemetry.HTTPPropagator),
			otelhttp.WithSpanNameFormatter(func(_ string, r *http.Request) string {
				return "Recv." + r.URL.Path
			}),
		),
	}
}

// abortableBody is the body of a request from the tunnel. Unlike the body of
// an HTTP/1 request, which waits for the rest of the request when it is
// closed, its Close stops a Read that is in flight. ReverseProxy and the
// backend transport close the body when the backend has answered. Without
// this, the end of a response would wait for the user client to end its
// request, e.g. when the backend ends a gRPC stream with an error while the
// user client keeps its side open.
type abortableBody struct {
	body io.Reader
	rc   *http.ResponseController
	// eof is set when the request has been read to its end. The connection is
	// then only read to notice that the relay server closed it, which cancels
	// the request, so that Close must not stop that Read.
	eof atomic.Bool
}

func (b *abortableBody) Read(p []byte) (int, error) {
	n, err := b.body.Read(p)
	if err == io.EOF {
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

// tunnelServerID returns the relay-server instance that the tunnel is
// connected to, or "" without a tunnel.
func (w *wsRelay) tunnelServerID() string {
	w.mu.Lock()
	defer w.mu.Unlock()
	return w.serverID
}

// serverMoved tells the tunnel that a poll was answered by another relay-server
// instance than from, which the tunnel was connected to when the poll started.
// A load balancer in front of several instances does that when it moves this
// relay client to another one. The tunnel then has to move as well, as user
// requests arrive at that instance from now on.
func (w *wsRelay) serverMoved(from string) {
	w.mu.Lock()
	defer w.mu.Unlock()
	// Polls run concurrently, so the tunnel can have moved already.
	if from != "" && w.serverID == from {
		w.serverID = ""
		close(w.moved)
	}
}

// run keeps the tunnel open until ctx is done.
func (w *wsRelay) run(ctx context.Context) {
	// Tunnels that were replaced after a move and still have open requests.
	var replaced sync.WaitGroup
	defer replaced.Wait()

	delays := backoff.NewExponentialBackOff(
		backoff.WithInitialInterval(wsMinReconnectDelay),
		backoff.WithMaxInterval(wsMaxReconnectDelay),
		backoff.WithMaxElapsedTime(0),
	)
	failing := false
	for ctx.Err() == nil {
		sess, serverID, err := w.connect(ctx)
		if err == nil {
			slog.Info("Connected to relay server over WebSocket", slog.String("ServerName", w.config.ServerName))
			failing = false
			connected := time.Now()
			err = w.serve(ctx, sess, serverID, &replaced)
			if time.Since(connected) >= wsStableDuration {
				delays.Reset()
			}
		}
		if ctx.Err() != nil {
			return
		}

		delay := delays.NextBackOff()
		if err != nil {
			// A relay server without the tunnel refuses every attempt, so
			// only the first of a series of refused attempts is a warning.
			level := slog.LevelWarn
			if failing {
				level = slog.LevelDebug
			}
			failing = true
			slog.Log(ctx, level, "No WebSocket tunnel to relay server, requests use polling",
				slog.String("ServerName", w.config.ServerName), slog.Duration("RetryIn", delay), ilog.Err(err))
		}
		select {
		case <-ctx.Done():
		case <-time.After(delay):
		}
	}
}

// connect opens a tunnel. The relay server opens one stream per request on the
// returned session. The string names the relay-server instance.
func (w *wsRelay) connect(ctx context.Context) (*yamux.Session, string, error) {
	u := url.URL{
		Scheme:   w.config.RelayScheme,
		Host:     w.config.RelayAddress,
		Path:     w.config.RelayPrefix + httprelay.WSPath,
		RawQuery: url.Values{"server": {w.config.ServerName}}.Encode(),
	}
	ws, resp, err := websocket.Dial(ctx, u.String(), &websocket.DialOptions{HTTPClient: w.httpClient})
	if err != nil {
		if resp != nil && resp.Body != nil {
			// The body says why the relay server, or a proxy in front of it,
			// refused the tunnel.
			body, _ := io.ReadAll(resp.Body)
			err = fmt.Errorf("relay server answered %s: %w", bytes.TrimSpace(body), err)
		}
		return nil, "", err
	}
	// The connection is closed when ctx is done.
	sess, err := yamux.Server(websocket.NetConn(ctx, ws, websocket.MessageBinary), httprelay.YamuxConfig())
	if err != nil {
		_ = ws.CloseNow()
		return nil, "", err
	}
	return sess, resp.Header.Get(httprelay.ServerIDHeader), nil
}

// serve handles the requests of a tunnel. It returns an error when the tunnel
// was closed, and nil when the relay client was moved to another relay-server
// instance. The tunnel then stays open in the background for as long as it has
// open requests.
func (w *wsRelay) serve(ctx context.Context, sess *yamux.Session, serverID string, replaced *sync.WaitGroup) error {
	moved := make(chan struct{})
	w.setTunnel(serverID, moved)
	defer w.setTunnel("", nil)

	srv := &http.Server{
		Handler:     w.handler,
		BaseContext: func(net.Listener) context.Context { return ctx },
	}
	closed := make(chan struct{})
	go func() {
		defer close(closed)
		// Returns when the session is closed.
		_ = srv.Serve(sess)
	}()

	select {
	case <-closed:
		_ = sess.Close()
		return errors.New("tunnel closed")
	case <-moved:
		slog.Info("Moved to another relay server instance, opening the WebSocket tunnel again",
			slog.String("ServerName", w.config.ServerName))
		replaced.Go(func() {
			closeWhenIdle(sess)
			<-closed
		})
		return nil
	}
}

func (w *wsRelay) setTunnel(serverID string, moved chan struct{}) {
	w.mu.Lock()
	defer w.mu.Unlock()
	w.serverID = serverID
	w.moved = moved
}

// closeWhenIdle closes sess once it has no open requests.
func closeWhenIdle(sess *yamux.Session) {
	for sess.NumStreams() > 0 {
		select {
		case <-sess.CloseChan():
			return
		case <-time.After(time.Second):
		}
	}
	_ = sess.Close()
}
