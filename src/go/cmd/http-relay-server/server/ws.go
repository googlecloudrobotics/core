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
	"errors"
	"fmt"
	"log/slog"
	"net"
	"net/http"
	"net/http/httputil"
	"strings"
	"sync"
	"sync/atomic"
	"time"

	"github.com/coder/websocket"
	"github.com/googlecloudrobotics/core/src/go/pkg/httprelay"
	"github.com/googlecloudrobotics/ilog"
	"github.com/hashicorp/yamux"
	"go.opentelemetry.io/contrib/instrumentation/net/http/otelhttp"
	"go.opentelemetry.io/otel/attribute"
	"go.opentelemetry.io/otel/metric"
	metricnoop "go.opentelemetry.io/otel/metric/noop"
	tracenoop "go.opentelemetry.io/otel/trace/noop"
)

const (
	// streamCloseTimeout is how long a stream that this side closed may wait
	// for the relay client to close its side before it is reset. This side
	// only closes a stream when it is done with it, so a short timeout frees
	// the relay client's blocked writes and the buffered data of an abandoned
	// request (yamux's default is 5 minutes).
	streamCloseTimeout = 10 * time.Second

	proxyReadBufferSize = 64 * 1024

	// shutdownCheckInterval is how often shutdown looks for open requests.
	shutdownCheckInterval = 50 * time.Millisecond
)

// tunnelShutdownTimeout is how long requests that are open on a tunnel get to
// finish when the server shuts down. It has to be shorter than
// cleanShutdownTimeout, after which the server gives up on a clean shutdown.
// It is a variable so that tests can shorten it.
var tunnelShutdownTimeout = 15 * time.Second

// grpcStatusHeaders carry the status of a gRPC Trailers-Only response.
var grpcStatusHeaders = []string{
	"Grpc-Status",
	"Grpc-Message",
	"Grpc-Status-Details-Bin",
}

type targetKey struct{}

type proxyTarget struct {
	server string
	path   string
	sess   *yamux.Session
}

// wsRelay accepts inbound WebSocket connections from http-relay-client, wraps
// each in a yamux.Client session, and opens yamux streams on demand to proxy
// user-client HTTP requests via httputil.ReverseProxy.
type wsRelay struct {
	// id names this relay-server instance, see httprelay.ServerIDHeader.
	id string
	// handler proxies a request over the tunnel that is in its context.
	handler http.Handler

	// The server shuts down in two steps, so that requests that are open on a
	// tunnel can finish. When stopping is done, the server takes no new
	// connections. shutdown then waits for the open requests and ends
	// tunnels, which closes the tunnels and with them the requests that are
	// left.
	stopping   context.Context
	tunnels    context.Context
	endTunnels context.CancelFunc
	// requests is the number of requests that are open on tunnels.
	requests atomic.Int64

	// tunnelDuration records how long each tunnel was open.
	tunnelDuration metric.Float64Histogram
	// abortedRequests counts the requests that were open on a tunnel when it
	// closed.
	abortedRequests metric.Int64Counter

	mu       sync.Mutex
	sessions map[string]*yamux.Session
}

// newWSRelay returns a wsRelay that records its metrics with meterProvider,
// which can be nil.
func newWSRelay(meterProvider metric.MeterProvider) *wsRelay {
	w := &wsRelay{
		id:       createId(),
		stopping: context.Background(),
		sessions: make(map[string]*yamux.Session),
	}
	w.tunnels, w.endTunnels = context.WithCancel(context.Background())
	transport := &http.Transport{
		DialContext:        w.dialStream,
		DisableKeepAlives:  true,
		DisableCompression: true,
		ReadBufferSize:     proxyReadBufferSize,
	}
	proxy := &httputil.ReverseProxy{
		Transport:     transport,
		FlushInterval: -1,
		Rewrite: func(pr *httputil.ProxyRequest) {
			target, _ := pr.In.Context().Value(targetKey{}).(proxyTarget)
			httprelay.PreserveRequest(pr)
			pr.Out.URL.Scheme = "http"
			pr.Out.URL.Host = target.server
			pr.Out.URL.Path = target.path
			pr.Out.URL.RawPath = ""
		},
		ModifyResponse: moveGRPCStatusToTrailers,
		ErrorHandler: func(rw http.ResponseWriter, r *http.Request, err error) {
			target, _ := r.Context().Value(targetKey{}).(proxyTarget)
			if !errors.Is(err, context.Canceled) {
				slog.Error("WebSocket relay proxy error", slog.String("ServerName", target.server), ilog.Err(err))
			}
			msg := fmt.Sprintf("request failed on the WebSocket tunnel to the client %q: %v", target.server, err)
			http.Error(rw, msg, http.StatusBadGateway)
		},
	}

	if meterProvider == nil {
		meterProvider = metricnoop.NewMeterProvider()
	}
	// The HTTP server metrics of OpenTelemetry for the requests on tunnels.
	// The requests are traced by userClientRequest already.
	w.handler = otelhttp.NewHandler(proxy, "",
		otelhttp.WithMeterProvider(meterProvider),
		otelhttp.WithTracerProvider(tracenoop.NewTracerProvider()),
		// Name and port replace the ones of the Host header, which can have
		// any value, as attributes of the metrics. Port 80 is left out.
		otelhttp.WithServerName("http-relay-server:80"),
		otelhttp.WithMetricAttributesFn(func(*http.Request) []attribute.KeyValue {
			return []attribute.KeyValue{attribute.String("relay.wire", "tunnel")}
		}),
	)
	// Errors are only returned for invalid instrument names. No metric has
	// the name of the relay client as an attribute: relay clients come and go,
	// and OpenTelemetry keeps every attribute value that it has seen.
	meter := meterProvider.Meter("github.com/googlecloudrobotics/core/src/go/cmd/http-relay-server/server")
	w.tunnelDuration, _ = meter.Float64Histogram("relay.tunnel.duration",
		metric.WithDescription("How long a WebSocket tunnel was open, recorded when it closes."),
		metric.WithUnit("s"),
		metric.WithExplicitBucketBoundaries(1, 10, 60, 600, 3600, 6*3600, 24*3600, 7*24*3600))
	w.abortedRequests, _ = meter.Int64Counter("relay.tunnel.aborted_requests",
		metric.WithDescription("Requests that were open on a WebSocket tunnel when it closed."))
	_, _ = meter.Int64ObservableGauge("relay.tunnel.sessions",
		metric.WithDescription("Relay clients with an open WebSocket tunnel."),
		metric.WithInt64Callback(func(_ context.Context, o metric.Int64Observer) error {
			w.mu.Lock()
			defer w.mu.Unlock()
			o.Observe(int64(len(w.sessions)))
			return nil
		}))
	_, _ = meter.Int64ObservableGauge("relay.tunnel.active_requests",
		metric.WithDescription("Requests that are open on WebSocket tunnels."),
		metric.WithInt64Callback(func(_ context.Context, o metric.Int64Observer) error {
			o.Observe(w.requests.Load())
			return nil
		}))
	return w
}

// moveGRPCStatusToTrailers turns a gRPC Trailers-Only response (status in the
// headers, no body) into headers followed by trailers. The proxy flushes the
// headers before it knows that the body is empty, and the user client would
// then get headers plus an empty DATA frame and report "server closed the
// stream without sending trailers" instead of the real status.
func moveGRPCStatusToTrailers(res *http.Response) error {
	if res.Header.Get("Grpc-Status") == "" {
		return nil
	}
	// gRPC-Web clients read the status from the headers, as a browser does not
	// give them the trailers.
	if strings.HasPrefix(res.Header.Get("Content-Type"), "application/grpc-web") {
		return nil
	}
	if res.Trailer == nil {
		res.Trailer = http.Header{}
	}
	for _, h := range grpcStatusHeaders {
		if v, ok := res.Header[h]; ok {
			res.Trailer[h] = v
			res.Header.Del(h)
		}
	}
	// A response with a declared length cannot carry trailers over HTTP/1.1.
	res.Header.Del("Content-Length")
	return nil
}

func (w *wsRelay) handleConnect(rw http.ResponseWriter, r *http.Request) {
	server := r.URL.Query().Get("server")
	if server == "" {
		http.Error(rw, "Missing server query parameter", http.StatusBadRequest)
		return
	}

	rw.Header().Set(httprelay.ServerIDHeader, w.id)
	ws, err := websocket.Accept(rw, r, nil)
	if err != nil {
		slog.Error("Failed to accept relay WebSocket", slog.String("ServerName", server), ilog.Err(err))
		return
	}
	// The tunnel is not bound to the request context, which ends when the
	// server starts to shut down.
	nc := websocket.NetConn(w.tunnels, ws, websocket.MessageBinary)
	cfg := httprelay.YamuxConfig()
	cfg.StreamCloseTimeout = streamCloseTimeout
	sess, err := yamux.Client(nc, cfg)
	if err != nil {
		slog.Error("Failed to create yamux session", slog.String("ServerName", server), ilog.Err(err))
		_ = nc.Close()
		return
	}

	opened := time.Now()
	w.registerSession(server, sess)
	slog.Info("Relay client connected over WebSocket", slog.String("ServerName", server))

	<-sess.CloseChan()
	w.unregisterSession(server, sess)
	// A closed session keeps its streams, so this is the number of requests
	// that were cut off.
	aborted := sess.NumStreams()
	w.tunnelDuration.Record(context.Background(), time.Since(opened).Seconds())
	w.abortedRequests.Add(context.Background(), int64(aborted))
	slog.Warn("Relay client WebSocket tunnel closed", slog.String("ServerName", server), slog.Int("AbortedRequests", aborted))
}

func (w *wsRelay) registerSession(server string, sess *yamux.Session) {
	w.mu.Lock()
	defer w.mu.Unlock()
	// A previous session that is still alive is not closed here: it keeps
	// serving its open streams while new requests go to the newest session.
	// It belongs to another relay client process with the same name (e.g.
	// during a rolling restart), or to this relay client, which left it open
	// for its requests when it was moved to another instance and back.
	w.sessions[server] = sess
}

func (w *wsRelay) unregisterSession(server string, sess *yamux.Session) {
	w.mu.Lock()
	defer w.mu.Unlock()
	if w.sessions[server] == sess {
		delete(w.sessions, server)
	}
}

// session returns the live session for server, or nil if it has none.
func (w *wsRelay) session(server string) *yamux.Session {
	w.mu.Lock()
	defer w.mu.Unlock()
	sess := w.sessions[server]
	if sess == nil || sess.IsClosed() {
		return nil
	}
	return sess
}

func (w *wsRelay) dialStream(ctx context.Context, _, _ string) (net.Conn, error) {
	target, ok := ctx.Value(targetKey{}).(proxyTarget)
	if !ok {
		return nil, errors.New("missing proxy target in context")
	}

	stream, err := target.sess.Open()
	if err != nil {
		// yamux can fail to open a stream and keep the session alive, e.g.
		// after a write timeout. Close it so that the relay client reconnects
		// instead of keeping a tunnel that is no longer used.
		go target.sess.Close()
		return nil, fmt.Errorf("opening stream to relay client %q: %w", target.server, err)
	}
	return stream, nil
}

func (w *wsRelay) serveHTTP(ctx context.Context, rw http.ResponseWriter, r *http.Request, backendCtx backendContext, sess *yamux.Session) {
	w.requests.Add(1)
	defer w.requests.Add(-1)
	_ = http.NewResponseController(rw).EnableFullDuplex()

	// ctx ends when the user client is gone, and when the server starts to
	// shut down. Only the first ends the request, see wsRelay.stopping. Once
	// the server shuts down the two cannot be told apart, so the request then
	// goes on without its user client too.
	reqCtx, cancel := context.WithCancel(context.WithoutCancel(ctx))
	defer cancel()
	defer context.AfterFunc(ctx, func() {
		if w.stopping.Err() == nil {
			cancel()
		}
	})()

	reqCtx = context.WithValue(reqCtx, targetKey{}, proxyTarget{
		server: backendCtx.ServerName,
		path:   backendCtx.Path,
		sess:   sess,
	})
	w.handler.ServeHTTP(rw, r.WithContext(reqCtx))
}

// shutdown closes the tunnels when no request is open on them anymore, and at
// the latest after tunnelShutdownTimeout. It is called when the server has
// started to shut down.
func (w *wsRelay) shutdown() {
	deadline := time.Now().Add(tunnelShutdownTimeout)
	// The tunnels count as idle when no request was open at two checks in a
	// row. One check is not enough: the connection of the user client sends
	// the end of a response just after the request stops to count.
	for idle := 0; idle < 2 && time.Now().Before(deadline); time.Sleep(shutdownCheckInterval) {
		if w.requests.Load() > 0 {
			idle = 0
		} else {
			idle++
		}
	}
	w.endTunnels()
}
