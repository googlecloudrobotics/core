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
	"io"
	"log/slog"
	"maps"
	"net"
	"net/http"
	"net/http/httputil"
	"sync"
	"time"

	"github.com/coder/websocket"
	"github.com/googlecloudrobotics/core/src/go/pkg/httprelay"
	"github.com/googlecloudrobotics/ilog"
	"github.com/hashicorp/yamux"
	"go.opentelemetry.io/otel/attribute"
	"go.opentelemetry.io/otel/metric"
	metricnoop "go.opentelemetry.io/otel/metric/noop"
)

const (
	// serverNameHeader is the request header in which a relay client gives
	// its server name when it opens a tunnel.
	serverNameHeader = "X-Server-Name"

	// streamCloseTimeout is how long a stream that this side closed waits for
	// the relay client to close its side before yamux resets it. This side
	// closes a stream only when it is done with the request, for example
	// because the user-client went away in the middle of a download. Until
	// the reset, the relay client stays blocked writing the rest of the
	// response, and what it already sent stays buffered here. yamux's default
	// of 5 minutes is far too long for that.
	streamCloseTimeout = 10 * time.Second

	tunnelCloseReasonPeerClosed = "peer_closed"
	tunnelCloseReasonReplaced   = "replaced"
	tunnelCloseReasonMaxAge     = "max_age"
	tunnelCloseReasonShutdown   = "shutdown"
)

type proxyTargetContextKey struct{}

// proxyTarget is where the proxy sends a request. The context of the request
// holds it by value.
type proxyTarget struct {
	server  string
	path    string
	session *yamux.Session
}

// tunnelServer accepts WebSocket connections from relay clients on /server/ws
// and runs a yamux session on each of them, with the relay server as the yamux
// client. To proxy a user-client request, it opens a stream on the session of
// the relay client and sends the request over it with httputil.ReverseProxy.
//
// New requests for a server name use one session. When a relay client connects
// with a name that already has a session, the new session takes over and the
// old one is left open: it finishes the requests that are open on it, and ends
// when its relay client closes it or stops answering the yamux keepalives, or
// when it reaches maxAge.
//
// When the server shuts down, startDrain is called first so /server/ws returns
// 503 while open tunnels keep serving. Then the HTTP server's BaseContext is
// cancelled so each serveTunnel closes its session, and wait waits for the
// handlers to return.
type tunnelServer struct {
	// proxy sends a request over the session that is in its context.
	proxy http.Handler

	// waitTimeout bounds how long a caller request waits for a relay client
	// tunnel to appear again after a disconnect or during the startup window.
	waitTimeout time.Duration
	// startupUntil ends the post-start window in which requests wait even for
	// servers that have not connected yet.
	startupUntil time.Time
	// maxAge bounds how long a single tunnel session stays open before the
	// server closes it (<= 0 disables the limit).
	maxAge time.Duration

	// draining is closed when the server starts to shut down. /server/ws
	// refuses new tunnels and wait queues stop waiting from then on.
	draining chan struct{}
	// tunnels counts the serveTunnel calls that were let in. wait waits for
	// them, because http.Server.Shutdown does not wait for the connections
	// that were hijacked for a WebSocket.
	tunnels sync.WaitGroup

	// openSessions tracks currently open WebSocket tunnel sessions,
	// including replaced sessions still draining in-flight requests.
	openSessions metric.Int64UpDownCounter
	// activeRequests tracks requests currently open on tunnels.
	activeRequests metric.Int64UpDownCounter
	// tunnelDuration records how long each tunnel was open.
	tunnelDuration metric.Float64Histogram
	// abortedRequests counts user requests disrupted by tunnel close.
	abortedRequests metric.Int64Counter
	// mu protects the fields below. It is also held to close draining and to
	// add to tunnels, so that no Add can follow the Wait in wait.
	mu sync.Mutex
	// sessions holds, by server name, the session that new requests use. When
	// a server name has several sessions, it is the one that connected last.
	sessions map[string]*yamux.Session
	// disconnectedAt holds when a server lost its tunnel. Requests wait for it
	// to reconnect until waitTimeout after that, and then use polling.
	disconnectedAt map[string]time.Time
	// sessionAdded is closed and replaced under mu whenever registerSession
	// adds a session, waking parked waiters to re-check sessions.
	sessionAdded chan struct{}
}

// newTunnelServer returns a tunnelServer configured from conf.
func newTunnelServer(conf Config) *tunnelServer {
	s := &tunnelServer{
		waitTimeout:    conf.TunnelWaitTimeout,
		startupUntil:   time.Now().Add(conf.TunnelStartupWaitWindow),
		maxAge:         conf.TunnelMaxAge,
		draining:       make(chan struct{}),
		sessions:       make(map[string]*yamux.Session),
		disconnectedAt: make(map[string]time.Time),
		sessionAdded:   make(chan struct{}),
	}
	h2Protocols := new(http.Protocols)
	h2Protocols.SetUnencryptedHTTP2(true)
	transport := &tunnelTransport{
		h2: &http.Transport{
			DialContext:        dialStream,
			Protocols:          h2Protocols,
			DisableCompression: true,
		},
		h1: &http.Transport{
			DialContext: dialStream,
			// A stream carries one request and is closed with it.
			DisableKeepAlives: true,
			// The response is passed on as the backend sent it.
			DisableCompression: true,
		},
	}
	proxy := &httputil.ReverseProxy{
		Transport: transport,
		Rewrite: func(pr *httputil.ProxyRequest) {
			target := pr.In.Context().Value(proxyTargetContextKey{}).(proxyTarget)
			httprelay.PreserveRequest(pr)
			pr.Out.URL.Scheme = "http"
			pr.Out.URL.Host = target.server
			pr.Out.URL.Path = target.path
			pr.Out.URL.RawPath = ""
		},
		ErrorHandler: func(rw http.ResponseWriter, r *http.Request, err error) {
			target := r.Context().Value(proxyTargetContextKey{}).(proxyTarget)
			if !errors.Is(err, context.Canceled) {
				slog.WarnContext(r.Context(), "Request failed on WebSocket tunnel", slog.String("ServerName", target.server), slog.String("Path", target.path), ilog.Err(err))
			}
			http.Error(rw, http.StatusText(http.StatusBadGateway), http.StatusBadGateway)
		},
	}

	s.proxy = proxy
	s.initMetrics(conf.MeterProvider)
	return s
}

func (s *tunnelServer) initMetrics(mp metric.MeterProvider) {
	if mp == nil {
		mp = metricnoop.NewMeterProvider()
	}
	// No metric has the name of the relay client as an attribute: relay clients
	// come and go, and OpenTelemetry retains every attribute value it sees.
	meter := mp.Meter(otelScopeName)
	var err error
	s.tunnelDuration, err = meter.Float64Histogram("relay.tunnel.duration",
		metric.WithDescription("How long a WebSocket tunnel was open, recorded when it closes."),
		metric.WithUnit("s"),
		metric.WithExplicitBucketBoundaries(1, 10, 60, 300, 900, 1800, 3000, 3600, 7200, 21600, 86400))
	if err != nil {
		slog.Error("Failed to register tunnel metric", slog.String("Metric", "relay.tunnel.duration"), ilog.Err(err))
		s.tunnelDuration = metricnoop.Float64Histogram{}
	}
	s.abortedRequests, err = meter.Int64Counter("relay.tunnel.aborted_requests",
		metric.WithDescription("User requests disrupted by WebSocket tunnel close."))
	if err != nil {
		slog.Error("Failed to register tunnel metric", slog.String("Metric", "relay.tunnel.aborted_requests"), ilog.Err(err))
		s.abortedRequests = metricnoop.Int64Counter{}
	}
	s.openSessions, err = meter.Int64UpDownCounter("relay.tunnel.sessions",
		metric.WithDescription("Open WebSocket tunnel sessions, including replaced sessions still draining."))
	if err != nil {
		slog.Error("Failed to register tunnel metric", slog.String("Metric", "relay.tunnel.sessions"), ilog.Err(err))
		s.openSessions = metricnoop.Int64UpDownCounter{}
	}
	s.activeRequests, err = meter.Int64UpDownCounter("relay.tunnel.active_requests",
		metric.WithDescription("Requests that are open on WebSocket tunnels."))
	if err != nil {
		slog.Error("Failed to register tunnel metric", slog.String("Metric", "relay.tunnel.active_requests"), ilog.Err(err))
		s.activeRequests = metricnoop.Int64UpDownCounter{}
	}
}

// startDrain makes /server/ws refuse new tunnels with 503, so that relay
// clients open their tunnel to an instance that is not shutting down. During a
// rollout the load balancer can still route them to this one for a moment.
// Open tunnels are not affected.
func (s *tunnelServer) startDrain() {
	s.mu.Lock()
	defer s.mu.Unlock()
	if !s.isDraining() {
		close(s.draining)
	}
}

func (s *tunnelServer) isDraining() bool {
	select {
	case <-s.draining:
		return true
	default:
		return false
	}
}

// trackTunnel counts a serveTunnel call that is about to run. It reports
// false when the server is draining, and the call must then not run. The check
// and the Add are done under mu, which startDrain holds as well, so that no Add
// can follow the Wait in wait.
func (s *tunnelServer) trackTunnel() bool {
	s.mu.Lock()
	defer s.mu.Unlock()

	if s.isDraining() {
		return false
	}

	s.tunnels.Add(1)
	return true
}

// wait blocks until every active serveTunnel call has returned. The caller must
// call startDrain and cancel the HTTP server's BaseContext first, so that no new
// tunnels can start and open ones close.
func (s *tunnelServer) wait() {
	s.tunnels.Wait()
}

// serveTunnel serves /server/ws. It upgrades the request of a relay
// client to a WebSocket, runs a yamux session on it and registers the session
// under the server name of the relay client, so that user-client requests for
// that name are sent over it. It returns when the session has ended: closed by
// the relay client, by a failed keepalive, or by r.Context() being cancelled
// when the server stops serving.
func (s *tunnelServer) serveTunnel(rw http.ResponseWriter, r *http.Request) {
	if !s.trackTunnel() {
		http.Error(rw, "Relay server is shutting down", http.StatusServiceUnavailable)
		return
	}
	defer s.tunnels.Done()

	ctx := r.Context()
	server := r.Header.Get(serverNameHeader)
	if server == "" {
		http.Error(rw, "Missing "+serverNameHeader+" header", http.StatusBadRequest)
		return
	}

	if s.maxAge > 0 {
		rw.Header().Set(httprelay.TunnelMaxAgeHeader, s.maxAge.String())
	}
	ws, err := websocket.Accept(rw, r, nil)
	if err != nil {
		slog.ErrorContext(ctx, "Failed to accept relay WebSocket", slog.String("ServerName", server), ilog.Err(err))
		return
	}

	// Cancelling the context of a NetConn closes the connection. Only
	// sess.Close should do that, which is called below when ctx is done.
	conn := websocket.NetConn(context.WithoutCancel(ctx), ws, websocket.MessageBinary)
	cfg := httprelay.YamuxConfig()
	cfg.StreamCloseTimeout = streamCloseTimeout

	// The relay server is the yamux client because it is the side that opens
	// streams: one for each user-client request.
	sess, err := yamux.Client(conn, cfg)
	if err != nil {
		slog.ErrorContext(ctx, "Failed to create yamux session", slog.String("ServerName", server), ilog.Err(err))
		if err := conn.Close(); err != nil {
			slog.WarnContext(ctx, "WebSocket close error", slog.String("ServerName", server), ilog.Err(err))
		}
		return
	}

	s.registerSession(server, sess)
	opened := time.Now()
	s.openSessions.Add(context.WithoutCancel(ctx), 1)
	slog.InfoContext(ctx, "Relay client connected over WebSocket", slog.String("ServerName", server))

	var maxAgeC <-chan time.Time
	if s.maxAge > 0 {
		maxAgeC = time.After(s.maxAge)
	}

	var closeReason string
	select {
	case <-sess.CloseChan():
		closeReason = tunnelCloseReasonPeerClosed
	case <-ctx.Done():
		closeReason = tunnelCloseReasonShutdown
	case <-maxAgeC:
		closeReason = tunnelCloseReasonMaxAge
	}
	if s.unregisterSession(server, sess) && closeReason != tunnelCloseReasonShutdown {
		closeReason = tunnelCloseReasonReplaced
	}
	if err := sess.Close(); err != nil {
		slog.WarnContext(ctx, "Session close error", slog.String("ServerName", server), ilog.Err(err))
	}
	s.openSessions.Add(context.WithoutCancel(ctx), -1)

	s.tunnelDuration.Record(context.WithoutCancel(ctx), time.Since(opened).Seconds(),
		metric.WithAttributes(attribute.String("close_reason", closeReason)))
	slog.InfoContext(ctx, "Relay client WebSocket tunnel closed",
		slog.String("ServerName", server), slog.String("Reason", closeReason))
}

// registerSession makes sess the session that new requests for server use. A
// session that server already has is replaced but not closed, see tunnelServer.
func (s *tunnelServer) registerSession(server string, sess *yamux.Session) {
	s.mu.Lock()
	defer s.mu.Unlock()
	s.sessions[server] = sess
	delete(s.disconnectedAt, server)
	close(s.sessionAdded)
	s.sessionAdded = make(chan struct{})
}

// unregisterSession removes sess as the session of server, unless a newer
// session has replaced it. It reports whether a newer session is active for
// server. Requests for server then wait for a new tunnel or use polling, even
// if an older session is still open.
func (s *tunnelServer) unregisterSession(server string, sess *yamux.Session) bool {
	s.mu.Lock()
	defer s.mu.Unlock()
	if s.sessions[server] == sess {
		delete(s.sessions, server)
		s.disconnectedAt[server] = time.Now()
		return false
	}
	return s.sessions[server] != nil
}

// reapDisconnected forgets servers whose requests no longer wait for a tunnel.
func (s *tunnelServer) reapDisconnected(now time.Time) {
	s.mu.Lock()
	defer s.mu.Unlock()
	maps.DeleteFunc(s.disconnectedAt, func(_ string, at time.Time) bool {
		return now.Sub(at) >= s.waitTimeout
	})
}

// session returns the session that new requests for server use, or nil if
// server has none or it is closed.
func (s *tunnelServer) session(server string) *yamux.Session {
	s.mu.Lock()
	defer s.mu.Unlock()
	return s.sessionLocked(server)
}

func (s *tunnelServer) sessionLocked(server string) *yamux.Session {
	sess := s.sessions[server]
	if sess == nil || sess.IsClosed() {
		return nil
	}
	return sess
}

var errTunnelDraining = errors.New("relay server is shutting down")

// waitForSession returns a live session for server. If there is none, it blocks
// until one is added, for at most as long as maxWaitLocked allows. It returns
// (nil, nil) when the request should use polling, and an error when ctx is
// cancelled or the server starts to drain during the wait.
func (s *tunnelServer) waitForSession(ctx context.Context, server string) (*yamux.Session, error) {
	var timeout <-chan time.Time
	for {
		sess, sessionAdded, maxWait := s.lookupSession(server)
		if sess != nil || maxWait <= 0 {
			return sess, nil
		}
		if timeout == nil {
			timeout = time.After(maxWait)
		}
		select {
		case <-sessionAdded:
		case <-timeout:
			return nil, nil
		case <-ctx.Done():
			return nil, ctx.Err()
		case <-s.draining:
			return nil, errTunnelDraining
		}
	}
}

// lookupSession returns the live session of server without blocking. If there is
// none, it returns the channel that is closed when a session is added and how
// long the request may wait for that.
func (s *tunnelServer) lookupSession(server string) (*yamux.Session, <-chan struct{}, time.Duration) {
	s.mu.Lock()
	defer s.mu.Unlock()
	if sess := s.sessionLocked(server); sess != nil {
		return sess, nil, 0
	}
	return nil, s.sessionAdded, s.maxWaitLocked(server)
}

// maxWaitLocked returns how long a request for server, which has no live
// session, may wait for one: waitTimeout during the startup window, and
// otherwise until waitTimeout after the server lost its tunnel.
func (s *tunnelServer) maxWaitLocked(server string) time.Duration {
	_, closing := s.sessions[server] // closed, but not unregistered yet
	if closing || time.Now().Before(s.startupUntil) {
		return s.waitTimeout
	}
	return time.Until(s.disconnectedAt[server].Add(s.waitTimeout))
}

// dialStream is the [http.Transport.DialContext] of the proxy. Instead of
// dialing an address, it opens a yamux stream on the session of the request's
// proxyTarget. The transport uses the stream as the [net.Conn] of that one
// request.
//
// Open takes no context, so a cancelled request ends only when Open returns:
// at once if the session closes, and otherwise after a yamux timeout.
func dialStream(ctx context.Context, _, _ string) (net.Conn, error) {
	target := ctx.Value(proxyTargetContextKey{}).(proxyTarget)
	stream, err := target.session.Open()
	if err != nil {
		// yamux can fail to open a stream and keep the session alive, e.g.
		// when the first frame of the stream is not written within the
		// connection write timeout. Close the session so that the relay
		// client reconnects instead of keeping a tunnel that does not work.
		if closeErr := target.session.Close(); closeErr != nil {
			slog.WarnContext(ctx, "Session close error", slog.String("ServerName", target.server), ilog.Err(closeErr))
		}
		return nil, fmt.Errorf("opening stream to relay client %q: %w", target.server, err)
	}
	return stream, nil
}

// proxyRequest sends a user-client request over sess. It puts the target of the
// request (server name, path and session) into the request context, where the
// Rewrite function of the proxy and dialStream read it.
func (s *tunnelServer) proxyRequest(ctx context.Context, rw http.ResponseWriter, r *http.Request, backendCtx backendContext, sess *yamux.Session) {
	target := proxyTarget{
		server:  backendCtx.ServerName,
		path:    backendCtx.Path,
		session: sess,
	}
	s.activeRequests.Add(ctx, 1)
	defer s.activeRequests.Add(context.WithoutCancel(ctx), -1)

	// Bidirectional streaming needs the response to be written while the
	// request body is still being read. An HTTP/1.1 server does not allow that
	// by default.
	if err := http.NewResponseController(rw).EnableFullDuplex(); err != nil {
		slog.WarnContext(ctx, "Failed to enable full duplex", slog.String("ServerName", target.server), ilog.Err(err))
	}

	// A request that is still open when its tunnel closes was cut off.
	defer func() {
		if sess.IsClosed() {
			s.abortedRequests.Add(ctx, 1)
		}
	}()
	s.proxy.ServeHTTP(rw, r.WithContext(context.WithValue(ctx, proxyTargetContextKey{}, target)))
}

// tunnelTransport sends each normal request over a fresh unencrypted HTTP/2
// (h2c) connection on its own yamux stream and routes HTTP/1.1 protocol
// upgrades (101 Switching Protocols) over h1.
type tunnelTransport struct {
	h2 *http.Transport
	h1 *http.Transport
}

func (t *tunnelTransport) RoundTrip(req *http.Request) (*http.Response, error) {
	if req.Header.Get("Upgrade") != "" {
		return t.h1.RoundTrip(req)
	}
	cc, err := t.h2.NewClientConn(req.Context(), "http", "relay-tunnel:80")
	if err != nil {
		return nil, err
	}
	resp, err := cc.RoundTrip(req)
	if err != nil {
		return nil, errors.Join(err, cc.Close())
	}
	resp.Body = &closeConnBody{ReadCloser: resp.Body, cc: cc}
	return resp, nil
}

type closeConnBody struct {
	io.ReadCloser
	cc *http.ClientConn
}

func (b *closeConnBody) Close() error {
	return errors.Join(b.ReadCloser.Close(), b.cc.Close())
}
