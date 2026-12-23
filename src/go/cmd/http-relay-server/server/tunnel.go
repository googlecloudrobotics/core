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
	"net"
	"net/http"
	"net/http/httputil"
	"sync"
	"time"

	"github.com/coder/websocket"
	"github.com/googlecloudrobotics/core/src/go/pkg/httprelay"
	"github.com/googlecloudrobotics/ilog"
	"github.com/hashicorp/yamux"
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
// when its relay client closes it or stops answering the yamux keepalives.
//
// When the server shuts down, startDrain is called first so /server/ws returns
// 503 while open tunnels keep serving. Then the HTTP server's BaseContext is
// cancelled so each serveTunnel closes its session, and wait waits for the
// handlers to return.
type tunnelServer struct {
	// proxy sends a request over the session that is in its context.
	proxy http.Handler

	// draining is closed when the server starts to shut down. /server/ws
	// refuses new tunnels from then on.
	draining chan struct{}
	// tunnels counts the serveTunnel calls that were let in. wait waits for
	// them, because http.Server.Shutdown does not wait for the connections
	// that were hijacked for a WebSocket.
	tunnels sync.WaitGroup
	// dials tracks in-flight dialStream goroutines waiting on yamux.Session.Open
	// so wait can ensure they exit during shutdown.
	dials sync.WaitGroup

	// mu protects sessions and stopped. It is also held to close draining and
	// to add to tunnels/dials, so neither WaitGroup can grow once waited on.
	mu sync.Mutex
	// stopped is set in wait before awaiting dials so no new dial goroutines
	// can start concurrently with dials.Wait.
	stopped bool
	// sessions holds, by server name, the session that new requests use. When
	// a server name has several sessions, it is the one that connected last.
	sessions map[string]*yamux.Session
}

// newTunnelServer returns a tunnelServer.
func newTunnelServer() *tunnelServer {
	s := &tunnelServer{
		draining: make(chan struct{}),
		sessions: make(map[string]*yamux.Session),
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
	return s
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

func (s *tunnelServer) startDial(fn func()) bool {
	s.mu.Lock()
	defer s.mu.Unlock()

	if s.stopped {
		return false
	}

	s.dials.Go(fn)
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
	// Keeping it uncancelled lets the select below call sess.Close()
	// when ctx is cancelled, which sends a normal close frame
	// before tearing down the connection.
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

	if !s.registerSession(server, sess) {
		if err := sess.Close(); err != nil {
			slog.WarnContext(ctx, "Session close error", slog.String("ServerName", server), ilog.Err(err))
		}
		return
	}
	slog.InfoContext(ctx, "Relay client connected over WebSocket", slog.String("ServerName", server))

	select {
	case <-sess.CloseChan():
	case <-ctx.Done():
	}
	if err := sess.Close(); err != nil {
		slog.WarnContext(ctx, "Session close error", slog.String("ServerName", server), ilog.Err(err))
	}
	s.unregisterSession(server, sess)
	slog.InfoContext(ctx, "Relay client WebSocket tunnel closed", slog.String("ServerName", server))
}

// registerSession makes sess the session that new requests for server use. It
// reports false when the server is draining. A session that server already has
// is replaced but not closed, see tunnelServer.
func (s *tunnelServer) registerSession(server string, sess *yamux.Session) bool {
	s.mu.Lock()
	defer s.mu.Unlock()
	if s.isDraining() {
		return false
	}
	s.sessions[server] = sess
	return true
}

// unregisterSession removes sess as the session of server, unless a newer
// session has replaced it. Requests for server then use polling until a relay
// client opens a tunnel, even if an older session is still open.
func (s *tunnelServer) unregisterSession(server string, sess *yamux.Session) {
	s.mu.Lock()
	defer s.mu.Unlock()
	if s.sessions[server] == sess {
		delete(s.sessions, server)
	}
}

// session returns the session that new requests for server use, or nil if
// server has none or it is closed.
func (s *tunnelServer) session(server string) *yamux.Session {
	s.mu.Lock()
	defer s.mu.Unlock()
	sess := s.sessions[server]
	if sess == nil || sess.IsClosed() {
		return nil
	}
	return sess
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
	type openResult struct {
		stream net.Conn
		err    error
	}
	ch := make(chan openResult)
	started := s.startDial(func() {
		stream, err := target.session.Open()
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
				if closeErr := target.session.Close(); closeErr != nil {
					slog.WarnContext(context.WithoutCancel(ctx), "Session close error", slog.String("ServerName", target.server), ilog.Err(closeErr))
				}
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
			if closeErr := stream.Close(); closeErr != nil {
				slog.WarnContext(context.WithoutCancel(ctx), "Stream close error", slog.String("ServerName", target.server), ilog.Err(closeErr))
			}
		}
	})
	if !started {
		return nil, errors.New("relay server is shutting down")
	}

	select {
	case res := <-ch:
		return res.stream, res.err
	case <-ctx.Done():
		return nil, ctx.Err()
	}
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

	// Bidirectional streaming needs the response to be written while the
	// request body is still being read. An HTTP/1.1 server does not allow that
	// by default. HTTP/2 always does, and reports ErrNotSupported.
	if err := http.NewResponseController(rw).EnableFullDuplex(); err != nil && !errors.Is(err, http.ErrNotSupported) {
		slog.WarnContext(ctx, "Failed to enable full duplex", slog.String("ServerName", target.server), ilog.Err(err))
	}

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
		if closeErr := cc.Close(); closeErr != nil {
			err = errors.Join(err, closeErr)
		}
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
	return errors.Join(b.ReadCloser.Close(), b.cc.Close())
}
