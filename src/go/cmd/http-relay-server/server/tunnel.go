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
	"bytes"
	"context"
	"encoding/json"
	"errors"
	"fmt"
	"io"
	"log/slog"
	"math/rand/v2"
	"net"
	"net/http"
	"net/http/httputil"
	"sync"
	"sync/atomic"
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

	// controlRequestTimeout bounds how long sendReconnect waits for the relay
	// client to acknowledge an HTTP control request.
	controlRequestTimeout = 5 * time.Second

	reconnectReasonShutdown = "shutdown"
	reconnectReasonRotate   = "rotate"

	tunnelCloseReasonPeerClosed = "peer_closed"
	tunnelCloseReasonReplaced   = "replaced"
	tunnelCloseReasonMaxAge     = "max_age"
	tunnelCloseReasonShutdown   = "shutdown"
)

// tunnelSession pairs a yamux session with its replacement drain state. Once
// replaced is set, no new requests acquire the session, and drained is closed
// as soon as inFlight reaches zero.
type tunnelSession struct {
	server string
	sess   *yamux.Session

	mu       sync.Mutex
	inFlight int
	replaced bool
	drained  chan struct{}
}

func newTunnelSession(server string, sess *yamux.Session) *tunnelSession {
	return &tunnelSession{
		server:  server,
		sess:    sess,
		drained: make(chan struct{}),
	}
}

func (ts *tunnelSession) acquire() {
	ts.mu.Lock()
	ts.inFlight++
	ts.mu.Unlock()
}

func (ts *tunnelSession) release() {
	ts.mu.Lock()
	ts.inFlight--
	if ts.replaced && ts.inFlight == 0 {
		close(ts.drained)
	}
	ts.mu.Unlock()
}

func (ts *tunnelSession) markReplaced() {
	ts.mu.Lock()
	if !ts.replaced {
		ts.replaced = true
		if ts.inFlight == 0 {
			close(ts.drained)
		}
	}
	ts.mu.Unlock()
}

func (ts *tunnelSession) isReplaced() bool {
	ts.mu.Lock()
	replaced := ts.replaced
	ts.mu.Unlock()
	return replaced
}

func (ts *tunnelSession) sendReconnect(ctx context.Context, reason string) {
	if ts.sess.IsClosed() {
		return
	}
	body, err := json.Marshal(httprelay.ReconnectRequest{Reason: reason})
	if err != nil {
		slog.WarnContext(ctx, "Failed to marshal tunnel reconnect request", slog.String("ServerName", ts.server), slog.String("Reason", reason), ilog.Err(err))
		return
	}
	reqCtx, cancel := context.WithTimeout(ctx, controlRequestTimeout)
	defer cancel()
	req, err := http.NewRequestWithContext(reqCtx, http.MethodPost, "http://relay-control"+httprelay.ControlReconnectPath, bytes.NewReader(body))
	if err != nil {
		slog.WarnContext(ctx, "Failed to build tunnel reconnect request", slog.String("ServerName", ts.server), slog.String("Reason", reason), ilog.Err(err))
		return
	}
	req.Header.Set(httprelay.ControlHeader, "1")
	req.Header.Set("Content-Type", "application/json")
	hc := &http.Client{
		Transport: &http.Transport{
			DialContext: func(context.Context, string, string) (net.Conn, error) {
				return ts.sess.Open()
			},
			DisableKeepAlives: true,
		},
	}
	resp, err := hc.Do(req)
	if err != nil {
		slog.DebugContext(ctx, "Failed to send tunnel reconnect request", slog.String("ServerName", ts.server), slog.String("Reason", reason), ilog.Err(err))
		return
	}
	defer resp.Body.Close()
	if _, err := io.Copy(io.Discard, resp.Body); err != nil {
		slog.DebugContext(ctx, "Failed to read tunnel reconnect response",
			slog.String("ServerName", ts.server), slog.String("Reason", reason), ilog.Err(err))
		return
	}
	if resp.StatusCode < http.StatusOK || resp.StatusCode >= http.StatusMultipleChoices {
		slog.WarnContext(ctx, "Unexpected status for tunnel reconnect request",
			slog.String("ServerName", ts.server), slog.String("Reason", reason), slog.Int("StatusCode", resp.StatusCode))
	}
}

type proxyTargetContextKey struct{}

// proxyTarget is where the proxy sends a request. The context of the request
// holds it by value.
type proxyTarget struct {
	server  string
	path    string
	session *tunnelSession
}

// tunnelServer accepts WebSocket connections from relay clients on /server/ws
// and runs a yamux session on each of them, with the relay server as the yamux
// client. To proxy a user-client request, it opens a stream on the session of
// the relay client and sends the request over it with httputil.ReverseProxy.
//
// New requests for a server name use one session. When a relay client connects
// with a name that already has a session, the new session takes over. The old
// one finishes the requests that are open on it and is then closed, at the
// latest when it reaches its maximum age. A session whose relay client stops
// answering the yamux keepalives ends as well.
//
// When the server shuts down, startDrain is called first so /server/ws returns
// 503 and open tunnels ask their relay clients to reconnect elsewhere while
// continuing to serve. Then the HTTP server's BaseContext is cancelled so each
// serveTunnel closes its session, and wait waits for the handlers to return.
type tunnelServer struct {
	// proxy sends a request over the session that is in its context.
	proxy http.Handler

	// maxAge hard-caps how long a single tunnel may stay open (<= 0 disables
	// both forced close and periodic rotation).
	// reconnectAge sets how long a tunnel stays open before asking the relay
	// client to rotate smoothly and re-authenticate (<= 0 disables; requires
	// maxAge > 0).
	maxAge       time.Duration
	reconnectAge time.Duration

	// waitTimeout bounds how long a caller request waits for a relay client
	// tunnel to appear again after a disconnect or during the startup window.
	waitTimeout time.Duration
	// startupUntil ends the post-start window in which requests wait even for
	// servers that have not connected yet.
	startupUntil time.Time

	// draining is closed when the server starts to shut down. /server/ws
	// refuses new tunnels, wait queues stop waiting, and open sessions ask
	// their relay clients to reconnect elsewhere.
	draining chan struct{}
	// tunnels counts the serveTunnel calls that were let in. wait waits for
	// them, because http.Server.Shutdown does not wait for the connections
	// that were hijacked for a WebSocket.
	tunnels sync.WaitGroup
	// dials tracks in-flight dialStream goroutines waiting on yamux.Session.Open
	// so wait can ensure they exit during shutdown.
	dials sync.WaitGroup

	// openSessions is the number of currently open WebSocket tunnel sessions,
	// including replaced sessions still draining in-flight requests.
	openSessions atomic.Int64
	// activeRequests is the number of requests currently open on tunnels.
	activeRequests atomic.Int64
	// tunnelDuration records how long each tunnel was open.
	tunnelDuration metric.Float64Histogram
	// abortedRequests counts user requests disrupted by tunnel close.
	abortedRequests metric.Int64Counter
	// mu protects the fields below. It is also held to close draining and to
	// add to tunnels/dials, so neither WaitGroup can grow once waited on.
	mu sync.Mutex
	// stopped is set in wait before awaiting dials so no new dial goroutines
	// can start concurrently with dials.Wait.
	stopped bool
	// sessions holds, by server name, the session that new requests use. When
	// a server name has several sessions, it is the one that connected last.
	sessions map[string]*tunnelSession
	// seen tracks the most recent register or unregister time per server so
	// requests wait briefly across reconnects but fail fast for unknown names.
	seen map[string]time.Time
	// sessionAdded is closed and replaced under mu whenever registerSession
	// adds a session, waking parked waiters to re-check sessions.
	sessionAdded chan struct{}
}

// newTunnelServer returns a tunnelServer configured from conf.
func newTunnelServer(conf Config) *tunnelServer {
	var startupUntil time.Time
	if conf.TunnelStartupWaitWindow > 0 {
		startupUntil = time.Now().Add(conf.TunnelStartupWaitWindow)
	}
	reconnectAge := conf.TunnelReconnectAge
	if reconnectAge > 0 {
		if conf.TunnelMaxAge <= 0 {
			slog.Warn("TunnelReconnectAge requires TunnelMaxAge > 0; periodic rotation disabled",
				slog.Duration("TunnelReconnectAge", reconnectAge), slog.Duration("TunnelMaxAge", conf.TunnelMaxAge))
			reconnectAge = 0
		} else if reconnectAge >= conf.TunnelMaxAge {
			slog.Warn("TunnelReconnectAge is >= TunnelMaxAge; tunnels will hit max age before rotating",
				slog.Duration("TunnelReconnectAge", reconnectAge), slog.Duration("TunnelMaxAge", conf.TunnelMaxAge))
			reconnectAge = 0
		}
	}
	s := &tunnelServer{
		maxAge:       conf.TunnelMaxAge,
		reconnectAge: reconnectAge,
		waitTimeout:  conf.TunnelWaitTimeout,
		startupUntil: startupUntil,
		draining:     make(chan struct{}),
		sessions:     make(map[string]*tunnelSession),
		seen:         make(map[string]time.Time),
		sessionAdded: make(chan struct{}),
	}
	h2Protocols := new(http.Protocols)
	h2Protocols.SetUnencryptedHTTP2(true)
	transport := &tunnelTransport{
		h2: &http.Transport{
			DialContext:        s.dialStream,
			Protocols:          h2Protocols,
			DisableCompression: true,
		},
		h1: &http.Transport{
			DialContext: s.dialStream,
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
			pr.Out.Header.Del(httprelay.ControlHeader)
			pr.Out.URL.Scheme = "http"
			pr.Out.URL.Host = target.server
			pr.Out.URL.Path = target.path
			pr.Out.URL.RawPath = ""
		},
		ErrorHandler: func(rw http.ResponseWriter, r *http.Request, err error) {
			target := r.Context().Value(proxyTargetContextKey{}).(proxyTarget)
			if target.session.sess.IsClosed() {
				s.abortedRequests.Add(context.WithoutCancel(r.Context()), 1)
			}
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
	if _, err := meter.Int64ObservableGauge("relay.tunnel.sessions",
		metric.WithDescription("Open WebSocket tunnel sessions, including replaced sessions still draining."),
		metric.WithInt64Callback(func(_ context.Context, o metric.Int64Observer) error {
			o.Observe(s.openSessions.Load())
			return nil
		})); err != nil {
		slog.Error("Failed to register tunnel metric", slog.String("Metric", "relay.tunnel.sessions"), ilog.Err(err))
	}
	if _, err := meter.Int64ObservableGauge("relay.tunnel.active_requests",
		metric.WithDescription("Requests that are open on WebSocket tunnels."),
		metric.WithInt64Callback(func(_ context.Context, o metric.Int64Observer) error {
			o.Observe(s.activeRequests.Load())
			return nil
		})); err != nil {
		slog.Error("Failed to register tunnel metric", slog.String("Metric", "relay.tunnel.active_requests"), ilog.Err(err))
	}
}

// startDrain makes /server/ws refuse new tunnels with 503 and signals open
// sessions to ask their relay clients to reconnect elsewhere. During a rollout
// the load balancer can still route them to this instance for a moment. Open
// tunnels keep serving until the server stops serving.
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

func (s *tunnelServer) trackDial() bool {
	s.mu.Lock()
	defer s.mu.Unlock()

	if s.stopped {
		return false
	}

	s.dials.Add(1)
	return true
}

// wait blocks until every active serveTunnel call and dialStream goroutine has
// returned. The caller must call startDrain and cancel the HTTP server's
// BaseContext before calling wait, so that no new tunnels can start and open
// ones close their sessions (unblocking any in-flight yamux.Session.Open).
func (s *tunnelServer) wait() {
	s.tunnels.Wait()
	s.mu.Lock()
	s.stopped = true
	s.mu.Unlock()
	s.dials.Wait()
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

	ws, err := websocket.Accept(rw, r, nil)
	if err != nil {
		slog.ErrorContext(ctx, "Failed to accept relay WebSocket", slog.String("ServerName", server), ilog.Err(err))
		return
	}

	// Decouple websocket.NetConn from ctx: cancelling a NetConn context closes
	// the underlying TCP connection abruptly without a WebSocket close frame.
	// Keeping it uncancelled lets serveTunnel close the session when ctx is
	// cancelled, sending a normal close frame before tearing down the
	// connection.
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
	ts := newTunnelSession(server, sess)
	if !s.registerSession(server, ts) {
		closeSession(ctx, server, sess)
		return
	}
	opened := time.Now()
	s.openSessions.Add(1)
	slog.InfoContext(ctx, "Relay client connected over WebSocket", slog.String("ServerName", server))

	closeReason := s.manageSessionLifecycle(ctx, ts)
	closeSession(ctx, server, sess)
	s.unregisterSession(server, ts)
	s.openSessions.Add(-1)

	s.tunnelDuration.Record(context.WithoutCancel(ctx), time.Since(opened).Seconds(),
		metric.WithAttributes(attribute.String("close_reason", closeReason)))
	slog.InfoContext(ctx, "Relay client WebSocket tunnel closed",
		slog.String("ServerName", server), slog.String("Reason", closeReason))
}

func closeSession(ctx context.Context, server string, sess *yamux.Session) {
	if err := sess.Close(); err != nil {
		slog.WarnContext(ctx, "Session close error", slog.String("ServerName", server), ilog.Err(err))
	}
}

// reconnectDelay returns reconnectAge minus up to 10% downward jitter so
// tunnels do not rotate in lockstep.
func (s *tunnelServer) reconnectDelay() time.Duration {
	if maxJitter := s.reconnectAge / 10; maxJitter > 0 {
		return s.reconnectAge - rand.N(maxJitter)
	}
	return s.reconnectAge
}

func (s *tunnelServer) manageSessionLifecycle(ctx context.Context, ts *tunnelSession) string {
	var softCh, hardCh <-chan time.Time
	if s.maxAge > 0 {
		hardTimer := time.NewTimer(s.maxAge)
		defer hardTimer.Stop()
		hardCh = hardTimer.C
		if s.reconnectAge > 0 && s.reconnectAge < s.maxAge {
			softTimer := time.NewTimer(s.reconnectDelay())
			defer softTimer.Stop()
			softCh = softTimer.C
		}
	}
	drainingCh := s.draining

	for {
		select {
		case <-ts.sess.CloseChan():
			return tunnelCloseReasonPeerClosed
		case <-ctx.Done():
			return tunnelCloseReasonShutdown
		case <-ts.drained:
			return tunnelCloseReasonReplaced
		case <-hardCh:
			slog.InfoContext(ctx, "Closing relay client WebSocket tunnel at max age", slog.String("ServerName", ts.server))
			return tunnelCloseReasonMaxAge
		case <-drainingCh:
			drainingCh = nil
			if !ts.isReplaced() {
				slog.InfoContext(ctx, "Notifying relay client to reconnect for server shutdown", slog.String("ServerName", ts.server))
				ts.sendReconnect(ctx, reconnectReasonShutdown)
			}
		case <-softCh:
			softCh = nil
			if !s.isDraining() && !ts.isReplaced() {
				slog.InfoContext(ctx, "Requesting relay client tunnel rotation", slog.String("ServerName", ts.server))
				ts.sendReconnect(ctx, reconnectReasonRotate)
			}
		}
	}
}

// registerSession makes ts the session that new requests for server use. It
// reports false when the server is draining. A session that server already has
// is marked as replaced: it finishes its open requests and is then closed.
func (s *tunnelServer) registerSession(server string, ts *tunnelSession) bool {
	s.mu.Lock()
	defer s.mu.Unlock()
	if s.isDraining() {
		return false
	}
	// A previous session that is still alive is not closed immediately: it
	// keeps serving its open streams while new requests go to the newest
	// session, and is closed once its in-flight requests finish or at max age.
	prev := s.sessions[server]
	s.sessions[server] = ts
	s.seen[server] = time.Now()
	close(s.sessionAdded)
	s.sessionAdded = make(chan struct{})
	if prev != nil && prev != ts {
		prev.markReplaced()
	}
	return true
}

// unregisterSession removes ts as the session of server, unless a newer
// session has replaced it. Requests for server then wait for a new tunnel or
// use polling, even if an older session is still open.
func (s *tunnelServer) unregisterSession(server string, ts *tunnelSession) {
	s.mu.Lock()
	defer s.mu.Unlock()
	if s.sessions[server] == ts {
		delete(s.sessions, server)
		s.seen[server] = time.Now()
	}
}

// reapSeen removes disconnected servers whose last activity is before cutoff.
func (s *tunnelServer) reapSeen(cutoff time.Time) {
	s.mu.Lock()
	defer s.mu.Unlock()
	for server, seenAt := range s.seen {
		if _, active := s.sessions[server]; active {
			continue
		}
		if seenAt.Before(cutoff) {
			delete(s.seen, server)
		}
	}
}

// session returns the session that new requests for server use, or nil if
// server has none or it is closed.
func (s *tunnelServer) session(server string) *yamux.Session {
	s.mu.Lock()
	defer s.mu.Unlock()
	ts := s.sessionLocked(server)
	if ts == nil {
		return nil
	}
	return ts.sess
}

func (s *tunnelServer) sessionLocked(server string) *tunnelSession {
	ts := s.sessions[server]
	if ts == nil || ts.sess.IsClosed() {
		return nil
	}
	return ts
}

var errTunnelDraining = errors.New("relay server is shutting down")

// acquireOrWaitSession returns a live tunnelSession for server with inFlight
// incremented; callers must call ts.release() when done. When no session is
// open and waitTimeout > 0, it waits if server was recently seen on this
// instance or the server is still in its startup window. It returns (nil, nil)
// when the request should fall back to polling (not eligible to wait or wait
// timed out), and a non-nil error if an eligible wait is aborted because ctx
// is cancelled or the server is draining.
func (s *tunnelServer) acquireOrWaitSession(ctx context.Context, server string) (*tunnelSession, error) {
	ts, sessionAdded, err := s.sessionOrWait(server)
	if ts != nil || err != nil || sessionAdded == nil {
		return ts, err
	}
	if err := ctx.Err(); err != nil {
		return nil, err
	}

	timer := time.NewTimer(s.waitTimeout)
	defer timer.Stop()
	for {
		select {
		case <-sessionAdded:
		case <-timer.C:
			return nil, nil
		case <-ctx.Done():
			return nil, ctx.Err()
		case <-s.draining:
			return nil, errTunnelDraining
		}

		ts, sessionAdded, err = s.sessionOrWait(server)
		if ts != nil || err != nil || sessionAdded == nil {
			return ts, err
		}
	}
}

func (s *tunnelServer) sessionOrWait(server string) (*tunnelSession, <-chan struct{}, error) {
	s.mu.Lock()
	defer s.mu.Unlock()
	if ts := s.sessionLocked(server); ts != nil {
		ts.acquire()
		return ts, nil, nil
	}
	if s.waitTimeout <= 0 || !s.shouldWaitLocked(server) {
		return nil, nil, nil
	}
	if s.isDraining() {
		return nil, nil, errTunnelDraining
	}
	return nil, s.sessionAdded, nil
}

func (s *tunnelServer) shouldWaitLocked(server string) bool {
	if time.Now().Before(s.startupUntil) {
		return true
	}
	_, ok := s.seen[server]
	return ok
}

// dialStream is the [http.Transport.DialContext] of the proxy. Instead of
// dialing an address, it opens a yamux stream on the session of the request's
// proxyTarget. The transport uses the stream as the [net.Conn] of that one
// request.
func (s *tunnelServer) dialStream(ctx context.Context, _, _ string) (net.Conn, error) {
	target, ok := ctx.Value(proxyTargetContextKey{}).(proxyTarget)
	if !ok {
		return nil, errors.New("missing proxy target in context")
	}
	if err := ctx.Err(); err != nil {
		return nil, err
	}

	// yamux.Session.Open does not accept a context and can block in rare cases
	// (stalled socket writes or a full SYN backlog), so run it in a tracked
	// goroutine to honor ctx cancellation. On server shutdown, serveTunnel
	// closes every session before wait awaits dials, which unblocks Open
	// immediately.
	if !s.trackDial() {
		return nil, errors.New("relay server is shutting down")
	}

	type openResult struct {
		stream net.Conn
		err    error
	}
	ch := make(chan openResult)
	go func() {
		defer s.dials.Done()
		stream, err := target.session.sess.Open()
		if err != nil {
			if errors.Is(err, yamux.ErrRemoteGoAway) {
				// The relay client is shutting down: it takes no new streams and
				// lets its open requests finish. Stop using the tunnel for new
				// requests and leave it open.
				s.unregisterSession(target.server, target.session)
			} else {
				// yamux can fail to open a stream and keep the session alive, e.g.
				// when the first frame of the stream is not written within the
				// connection write timeout. Close the session so that the relay
				// client reconnects instead of keeping a tunnel that does not work.
				closeSession(context.WithoutCancel(ctx), target.server, target.session.sess)
			}
			select {
			case ch <- openResult{err: fmt.Errorf("opening stream to relay client %q: %w", target.server, err)}:
			case <-ctx.Done():
			}
			return
		}
		select {
		case ch <- openResult{stream: stream}:
		case <-ctx.Done():
			_ = stream.Close()
		}
	}()

	select {
	case res := <-ch:
		return res.stream, res.err
	case <-ctx.Done():
		return nil, ctx.Err()
	}
}

// proxyRequest sends a user-client request over ts. It puts the target of the
// request (server name, path and session) into the request context, where the
// Rewrite function of the proxy and dialStream read it.
func (s *tunnelServer) proxyRequest(ctx context.Context, rw http.ResponseWriter, r *http.Request, backendCtx backendContext, ts *tunnelSession) {
	target := proxyTarget{
		server:  backendCtx.ServerName,
		path:    backendCtx.Path,
		session: ts,
	}
	s.activeRequests.Add(1)
	defer s.activeRequests.Add(-1)

	// Bidirectional streaming needs the response to be written while the
	// request body is still being read. An HTTP/1.1 server does not allow that
	// by default. HTTP/2 always does, and reports ErrNotSupported.
	if err := http.NewResponseController(rw).EnableFullDuplex(); err != nil && !errors.Is(err, http.ErrNotSupported) {
		slog.WarnContext(ctx, "Failed to enable full duplex", slog.String("ServerName", target.server), ilog.Err(err))
	}

	// ReverseProxy panics with http.ErrAbortHandler when the tunnel closes
	// after response headers were already written; ErrorHandler covers failures
	// before headers. Track mid-response aborts here without swallowing the panic.
	completed := false
	defer func() {
		if !completed && ts.sess.IsClosed() {
			s.abortedRequests.Add(context.WithoutCancel(ctx), 1)
		}
	}()
	s.proxy.ServeHTTP(rw, r.WithContext(context.WithValue(ctx, proxyTargetContextKey{}, target)))
	completed = true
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
		_ = cc.Close()
		return nil, err
	}
	resp.Body = &closeConnBody{ReadCloser: resp.Body, cc: cc}
	return resp, nil
}

type closeConnBody struct {
	io.ReadCloser
	cc *http.ClientConn
}

func (b *closeConnBody) Close() error {
	err := b.ReadCloser.Close()
	_ = b.cc.Close()
	return err
}
