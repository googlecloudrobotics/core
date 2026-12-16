// Copyright 2023 The Cloud Robotics Authors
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
	"crypto/rand"
	"encoding/hex"
	"errors"
	"fmt"
	"io"
	"log/slog"
	"net"
	"net/http"
	"net/http/httputil"
	"net/url"
	"strconv"
	"strings"
	"time"

	pb "github.com/googlecloudrobotics/core/src/proto/http-relay"
	"github.com/googlecloudrobotics/ilog"
	"github.com/prometheus/client_golang/prometheus/promhttp"
	"google.golang.org/protobuf/proto"

	"github.com/googlecloudrobotics/core/src/go/pkg/httprelay"
	"github.com/googlecloudrobotics/core/src/go/pkg/telemetry"
	"go.opentelemetry.io/contrib/instrumentation/net/http/otelhttp"
	"go.opentelemetry.io/otel"
	"go.opentelemetry.io/otel/attribute"
	"go.opentelemetry.io/otel/codes"
	"go.opentelemetry.io/otel/metric"
	"go.opentelemetry.io/otel/propagation"
	"go.opentelemetry.io/otel/trace"
	"golang.org/x/sync/errgroup"
)

var (
	ErrRequestPathTooShort     = errors.New("request path too short")
	ErrMissingServerNameHeader = errors.New("missing required header")
)

const (
	otelScopeName = "github.com/googlecloudrobotics/core/src/go/cmd/http-relay-server/server"
	clientPrefix  = "/client/"
	// Time to wait for requests to complete before calling panic(). This should
	// be less that the kubelet's timeout (30s by default) so that we can print
	// a stack trace and debug what is still running.
	cleanShutdownTimeout = 20 * time.Second
	// Print more detailed logs when enabled.
	debugLogs = false

	// DefaultPort is the default port number to listen on.
	DefaultPort = 80
	// DefaultBlockSize is the default size of i/o buffer in bytes.
	DefaultBlockSize = 10 * 1024
	// DefaultInactiveRequestTimeout is the default timeout for inactive requests. In particular, this sets a limit on how long the backend can wait before writing headers and the response status.
	DefaultInactiveRequestTimeout = 60 * time.Second
	// DefaultInactiveBackendTimeout is the default timeout for inactive backends.
	DefaultInactiveBackendTimeout = 30 * time.Minute
)

type Config struct {
	// Port number to listen on.
	Port int
	// BlockSize is the size of i/o buffer in bytes.
	BlockSize int
	// InactiveRequestTimeout is the timeout for inactive requests.
	InactiveRequestTimeout time.Duration
	// InactiveBackendTimeout is the timeout for inactive backends.
	InactiveBackendTimeout time.Duration
	// TracerProvider optionally overrides the global OpenTelemetry TracerProvider.
	TracerProvider trace.TracerProvider
	// ShutdownDelay keeps the HTTP listener accepting requests briefly after
	// cancellation starts. This covers load-balancer endpoint propagation.
	// With EnableTunnel, /server/ws returns 503 meanwhile and relay clients
	// have been asked to reconnect elsewhere.
	ShutdownDelay time.Duration
	// EnableTunnel lets relay clients connect over a WebSocket yamux tunnel.
	// Without it they fall back to HTTP polling.
	EnableTunnel bool
	// TunnelMaxAge hard-caps how long a single WebSocket tunnel may stay open
	// before forced close (<= 0 disables forced close and periodic rotation).
	TunnelMaxAge time.Duration
	// TunnelReconnectAge controls how long a WebSocket tunnel stays open before
	// asking the relay client to open a replacement (jittered downward up to
	// 10%; <= 0 disables periodic rotation). Requires TunnelMaxAge > 0 and
	// TunnelReconnectAge < TunnelMaxAge.
	TunnelReconnectAge time.Duration
	// TunnelWaitTimeout bounds how long user requests wait for a WebSocket
	// tunnel to appear after a disconnect or during TunnelStartupWaitWindow
	// (<= 0 disables waiting).
	TunnelWaitTimeout time.Duration
	// TunnelStartupWaitWindow is how long after server start a fresh server
	// waits for never-seen relay clients when TunnelWaitTimeout > 0
	// (<= 0 disables startup waiting).
	TunnelStartupWaitWindow time.Duration
	// MeterProvider optionally overrides the global OpenTelemetry MeterProvider
	// for HTTP request and WebSocket tunnel metrics.
	MeterProvider metric.MeterProvider
}

type Server struct {
	conf   Config
	b      *broker
	tracer trace.Tracer
	tunnel *tunnelServer
}

func NewServer(conf Config) *Server {
	if conf.Port == -1 { // let tests pass a value of 0 to let the os pick a port
		conf.Port = DefaultPort
	}
	if conf.BlockSize == 0 {
		conf.BlockSize = DefaultBlockSize
	}
	if conf.InactiveRequestTimeout == 0 {
		conf.InactiveRequestTimeout = DefaultInactiveRequestTimeout
	}
	if conf.InactiveBackendTimeout == 0 {
		conf.InactiveBackendTimeout = DefaultInactiveBackendTimeout
	}
	tracer := otel.Tracer(otelScopeName)
	if conf.TracerProvider != nil {
		tracer = conf.TracerProvider.Tracer(otelScopeName)
	}
	if conf.MeterProvider == nil {
		conf.MeterProvider = otel.GetMeterProvider()
	}
	s := &Server{
		conf:   conf,
		b:      newBroker(),
		tracer: tracer,
		tunnel: newTunnelServer(conf),
	}
	return s
}

func createId() string {
	u := make([]byte, 16)
	// No error handling as it never returns an error, cf. https://pkg.go.dev/crypto/rand#Read
	rand.Read(u)
	return hex.EncodeToString(u)
}

func marshalHeader(h *http.Header) []*pb.HttpHeader {
	r := []*pb.HttpHeader{}
	for k, vs := range *h {
		for _, v := range vs {
			r = append(r, &pb.HttpHeader{Name: proto.String(k), Value: proto.String(v)})
		}
	}
	return r
}

func unmarshalHeader(w http.ResponseWriter, protoHeader []*pb.HttpHeader) {
	for _, h := range protoHeader {
		w.Header().Add(*h.Name, *h.Value)
	}
}

func extractBackendNameAndPath(r *http.Request) (backendName string, path string, err error) {
	if strings.HasPrefix(r.URL.Path, clientPrefix) {
		// After stripping, the path is "${SERVER_NAME}/${REQUEST}"
		pathParts := strings.SplitN(strings.TrimPrefix(r.URL.Path, clientPrefix), "/", 2)
		backendName = pathParts[0]
		if backendName == "" {
			err = fmt.Errorf("%w: %q missing remote server identifier after %q", ErrRequestPathTooShort, r.URL.Path, clientPrefix)
			return
		}
		path = "/"
		if len(pathParts) > 1 {
			path += pathParts[1]
		}
	} else {
		// Requests without the /client/ prefix are gRPC requests. The backend is
		// identified by "X-Server-Name" header.
		headers, ok := r.Header["X-Server-Name"]
		if !ok {
			err = fmt.Errorf("%w: %q missing for path %q", ErrMissingServerNameHeader, "X-Server-Name", r.URL.Path)
			return
		}
		backendName = headers[0]
		path = r.URL.Path
	}
	return
}

type responseChunk struct {
	Body     []byte
	Trailers []*pb.HttpHeader
}

// responseFilter enforces that there's at least one HttpResponse in the 'in'
// channel and that the first response has a status code. It collects the
// responses and then returns headers and status-code. Additionally, it
// returns body and trailers asynchronously via the returned channel.
func (s *Server) responseFilter(backendCtx backendContext, in <-chan *pb.HttpResponse) ([]*pb.HttpHeader, int, <-chan *responseChunk) {
	responseChunks := make(chan *responseChunk, 1)
	firstMessage, more := <-in
	if !more {
		brokerResponses.WithLabelValues("client", "missing_message", backendCtx.ServerName).Inc()
		responseChunks <- &responseChunk{
			Body: []byte(fmt.Sprintf("Timeout after %v, indicating that the backend request took too long", s.conf.InactiveRequestTimeout)),
		}
		close(responseChunks)
		return nil, http.StatusGatewayTimeout, responseChunks
	}
	if firstMessage.StatusCode == nil {
		brokerResponses.WithLabelValues("client", "missing_header", backendCtx.ServerName).Inc()
		responseChunks <- &responseChunk{
			Body: []byte("Received no header from relay client"),
		}
		close(responseChunks)
		// Flush remaining messages
		for range in {
		}
		return nil, http.StatusInternalServerError, responseChunks
	}

	responseChunks <- &responseChunk{
		Body:     []byte(firstMessage.Body),
		Trailers: []*pb.HttpHeader(firstMessage.Trailer),
	}

	go func() {
		for backendResp := range in {
			brokerResponses.WithLabelValues("client", "ok", backendCtx.ServerName).Inc()
			responseChunks <- &responseChunk{
				Body:     []byte(backendResp.Body),
				Trailers: []*pb.HttpHeader(backendResp.Trailer),
			}
		}
		close(responseChunks)
	}()
	return firstMessage.Header, int(*firstMessage.StatusCode), responseChunks
}

type backendContext struct {
	Id         string
	ServerName string
	Path       string
}

func newBackendContext(r *http.Request) (*backendContext, error) {
	serverName, path, err := extractBackendNameAndPath(r)
	if err != nil {
		return nil, err
	}
	return &backendContext{
		Id:         serverName + ":" + createId(),
		ServerName: serverName,
		Path:       path,
	}, nil
}

func (s *Server) health(w http.ResponseWriter, r *http.Request) {
	timer := time.AfterFunc(8*time.Second, func() {
		slog.Warn("While checking server health, unable to acquire lock after 8 seconds")
	})
	defer timer.Stop()

	if err := s.b.Healthy(); err != nil {
		slog.Error("Health check failed", ilog.Err(err))
		http.Error(w, err.Error(), http.StatusInternalServerError)
		return
	}
	w.Header().Set("Content-Type", "text/plain")
	w.Write([]byte("ok"))
}

// bidirectionalStream handles a 101 Switching Protocols response from the
// backend, by "hijacking" to get a bidirectional connection to the client,
// and streaming data between client and broker/relay client.
func (s *Server) bidirectionalStream(backendCtx backendContext, w http.ResponseWriter, responseChunks <-chan *responseChunk) {
	hj, ok := w.(http.Hijacker)
	if !ok {
		http.Error(w, "Backend returned 101 Switching Protocols, which is not supported by the relay server", http.StatusInternalServerError)
		return
	}
	w.WriteHeader(http.StatusSwitchingProtocols)
	conn, bufrw, err := hj.Hijack()
	if err != nil {
		// After a failed hijack, the connection is in an unknown state and
		// we can't report an error to the client.
		slog.Error("Failed to hijack connection after 101", slog.String("ID", backendCtx.Id), ilog.Err(err))
		return
	}
	slog.Info("Switched protocols", slog.String("ID", backendCtx.Id))
	defer conn.Close()

	go func() {
		// This goroutine handles the request stream from client to backend.
		slog.Info("Trying to read from bidi-stream", slog.String("ID", backendCtx.Id))
		for {
			// This must be a new buffer each time, as the channel is not making a copy
			bytes := make([]byte, s.conf.BlockSize)
			// Here we get the client stream (e.g. kubectl or k9s)
			if n, err := bufrw.Read(bytes); err != nil {
				if errors.Is(err, net.ErrClosed) {
					// Request ended and connection closed by HTTP server.
					slog.Info("End of bidi-stream stream (closed socket)", slog.String("ID", backendCtx.Id))
				} else {
					// Connection has unexpectedly failed for some other reason.
					slog.Error("Error reading from bidi-stream", slog.String("ID", backendCtx.Id), ilog.Err(err))
				}
				return
			} else {
				slog.Info("Read from bidi-stream", slog.String("ID", backendCtx.Id), slog.Int("Bytes", n))
				if ok = s.b.PutRequestStream(backendCtx.Id, bytes[:n]); !ok {
					slog.Info("End of bidi-stream stream", slog.String("ID", backendCtx.Id))
					return
				}
				slog.Info("Uploaded from bidi-stream", slog.String("ID", backendCtx.Id), slog.Int("Bytes", n))
			}
		}
	}()

	numBytes := 0
	for responseChunk := range responseChunks {
		if _, err := bufrw.Write(responseChunk.Body); err != nil {
			slog.Error("Error writing response to bidi-stream", slog.String("ID", backendCtx.Id), ilog.Err(err))
			return
		}
		bufrw.Flush()
		numBytes += len(responseChunk.Body)
	}
	slog.Info("Wrote response chunk to bidi-stream", slog.String("ID", backendCtx.Id), slog.Int("Bytes", numBytes))
}

func (s *Server) readRequestBody(ctx context.Context, r *http.Request) ([]byte, error) {
	_, span := s.tracer.Start(ctx, "Read request body")
	defer span.End()
	return io.ReadAll(r.Body)
}

func (s *Server) createBackendRequest(backendCtx backendContext, r *http.Request, body []byte) *pb.HttpRequest {
	backendUrl := url.URL{
		Scheme:   "http",
		Host:     "invalid",
		Path:     backendCtx.Path,
		RawQuery: r.URL.RawQuery,
		Fragment: r.URL.Fragment,
	}

	backendReq := &pb.HttpRequest{
		Id:     proto.String(backendCtx.Id),
		Method: proto.String(r.Method),
		Host:   proto.String(r.Host),
		Url:    proto.String(backendUrl.String()),
		Header: marshalHeader(&r.Header),
		Body:   body,
	}

	return backendReq
}

func (s *Server) relayRequest(ctx context.Context, backendCtx backendContext, request *pb.HttpRequest) (<-chan *pb.HttpResponse, error) {
	_, span := s.tracer.Start(ctx, "Schedule request for pickup")
	defer span.End()

	backendRespChan, err := s.b.RelayRequest(backendCtx.ServerName, request)
	if err != nil {
		return nil, err
	}
	return backendRespChan, nil
}

func (s *Server) waitForFirstResponseAndHandleSwitching(ctx context.Context, backendCtx backendContext, w http.ResponseWriter, backendRespChan <-chan *pb.HttpResponse) ([]*pb.HttpHeader, <-chan *responseChunk, bool) {
	_, span := s.tracer.Start(ctx, "Waiting for first response")
	defer span.End()

	header, status, responseChunksChan := s.responseFilter(backendCtx, backendRespChan)
	if header != nil {
		unmarshalHeader(w, header)
	}

	if status == http.StatusSwitchingProtocols {
		span.SetAttributes(attribute.String("notes", "Received 101 switching protocols."))
		// Note: call s.bidirectionalStream before w.WriteHeader so that
		// bidirectionalStream can set the status on error.
		// TODO(haukeheibel): I don't get this comment. We never write the
		// header and just return.
		s.bidirectionalStream(backendCtx, w, responseChunksChan)
		return nil, nil, true
	}

	w.WriteHeader(status)

	return header, responseChunksChan, false
}

// This function is used to handle requests by the user-client.
// This is e.g. a browser request.
func (s *Server) userClientRequest(w http.ResponseWriter, r *http.Request) {
	ctx, span := s.tracer.Start(r.Context(), "Received user client request "+r.URL.Path)
	// Embedding the span in the request ensures that the server side spans are correctly
	// nested.
	// Note: We are overwriting the previous one with the current one which is not a
	// problem since we have already read the previous one.
	telemetry.RelayPropagator.Inject(ctx, propagation.HeaderCarrier(r.Header))
	// We can actually defer span.end() since this function will wait until a response from
	// a server is being received.
	defer span.End()

	if debugLogs {
		dump, _ := httputil.DumpRequest(r, false)
		slog.Info("Received user client request", slog.String("HttpRequest", string(dump)))
	}

	backendCtx, err := newBackendContext(r)
	if err != nil {
		http.Error(w, err.Error(), http.StatusBadRequest)
		return
	}
	serverNameAttr := attribute.String("relay.server_name", backendCtx.ServerName)
	span.SetAttributes(serverNameAttr)
	trace.SpanFromContext(r.Context()).SetAttributes(serverNameAttr)

	labeler, _ := otelhttp.LabelerFromContext(r.Context())
	if s.conf.EnableTunnel {
		if ts := s.tunnel.acquireOrWaitSession(ctx, backendCtx.ServerName); ts != nil {
			labeler.Add(attribute.String("relay.wire", "tunnel"))
			defer ts.release()
			s.tunnel.proxyRequest(ctx, w, r, *backendCtx, ts)
			recordGRPCStatus(w.Header(), span, trace.SpanFromContext(r.Context()))
			return
		}
		if ctx.Err() != nil || s.tunnel.isDraining() {
			http.Error(w, http.StatusText(http.StatusServiceUnavailable), http.StatusServiceUnavailable)
			return
		}
	}
	labeler.Add(attribute.String("relay.wire", "polling"))

	body, err := s.readRequestBody(ctx, r)
	if err != nil {
		http.Error(w, err.Error(), http.StatusInternalServerError)
		return
	}

	backendReq := s.createBackendRequest(*backendCtx, r, body)

	// Pipe a request into the request channel to it get polled by the relay client.
	// Then return the response channel, so we can pass it on and wait on a response
	// from the relay-client.
	backendRespChan, err := s.relayRequest(ctx, *backendCtx, backendReq)
	if err != nil {
		if _, ok := err.(*RelayClientUnavailableError); ok {
			w.WriteHeader(http.StatusServiceUnavailable)
			w.Header().Set("X-CLOUDROBOTICS-HTTP-RELAY", backendCtx.Id)
			w.Write([]byte(err.Error()))
			return
		}
		http.Error(w, err.Error(), http.StatusInternalServerError)
		return
	}
	defer s.b.StopRelayRequest(backendCtx.Id)

	header, responseChunksChan, done := s.waitForFirstResponseAndHandleSwitching(ctx, *backendCtx, w, backendRespChan)
	if done {
		return
	}

	_, forwardingResponseSpan := s.tracer.Start(ctx, "Forwarding backend response to user-client")
	defer forwardingResponseSpan.End()

	// gRPC status trailers (e.g. Grpc-Status, Grpc-Message) must be
	// single-valued; proxies such as Envoy coalesce repeated values into
	// comma-separated strings (e.g. "0,0"), which gRPC clients reject.
	setGrpcTrailer := func(name, value string) {
		key := http.TrailerPrefix + name
		if prev := w.Header().Get(key); prev != "" && prev != value {
			slog.ErrorContext(ctx, "Overwriting trailer with different value",
				slog.String("ID", backendCtx.Id),
				slog.String("Name", name),
				slog.String("PreviousValue", prev),
				slog.String("Value", value))
		}
		w.Header().Set(key, value)
	}

	// This code here will block until we have actually received a response from the backend,
	// i.e. this will block until
	numBytes := 0
	for responseChunk := range responseChunksChan {
		if _, err := w.Write(responseChunk.Body); err != nil {
			slog.Error("Error writing response to user-client", slog.String("ID", backendCtx.Id), ilog.Err(err))
			return
		}
		if flush, ok := w.(http.Flusher); ok {
			flush.Flush()
		}
		numBytes += len(responseChunk.Body)

		// Only the last chunk should contain trailers, but an older client or retry
		// could send them on multiple chunks.
		for _, h := range responseChunk.Trailers {
			name := http.CanonicalHeaderKey(*h.Name)
			if strings.HasPrefix(name, "Grpc-") {
				setGrpcTrailer(name, *h.Value)
			} else {
				// Non-gRPC HTTP trailers may legitimately contain multiple values
				// for the same header name per RFC 9110.
				w.Header().Add(http.TrailerPrefix+name, *h.Value)
			}
			slog.Info("Adding real trailer", slog.String("ID", backendCtx.Id), slog.String("Name", name), slog.String("Value", *h.Value))
		}
	}

	// Standard gRPC servers use a "Trailers-Only" response for immediate errors,
	// sending the gRPC status and message in the initial HTTP headers (no body).
	// The http-relay-client forwards these to us as HTTP headers.
	//
	// However, when we write them back to the user-client, Go's net/http server
	// does not send a true HTTP/2 Trailers-Only response (it sends a HEADERS
	// frame, followed by an empty DATA frame). Because of the DATA frame,
	// standard gRPC clients expect the gRPC status in the HTTP Trailers at the
	// end of the stream, rather than in the initial Headers.
	//
	// To ensure clients receive the error correctly, we duplicate all "Grpc-"
	// prefixed headers into the HTTP Trailers.
	for _, h := range header {
		name := http.CanonicalHeaderKey(*h.Name)
		if strings.HasPrefix(name, "Grpc-") {
			setGrpcTrailer(name, *h.Value)
			slog.Info("Adding trailer from header", slog.String("ID", backendCtx.Id), slog.String("Name", name), slog.String("Value", *h.Value))
		}
	}

	// Record gRPC status on the relay spans because gRPC errors still travel
	// over HTTP 200 OK (which otelhttp leaves as codes.Unset).
	recordGRPCStatus(w.Header(), span, trace.SpanFromContext(r.Context()))

	slog.Info("Wrote response chunk to request", slog.String("ID", backendCtx.Id), slog.Int("Bytes", numBytes))
}

func recordGRPCStatus(h http.Header, spans ...trace.Span) {
	status := h.Get(http.TrailerPrefix + "Grpc-Status")
	msgKey := http.TrailerPrefix + "Grpc-Message"
	if status == "" {
		status = h.Get("Grpc-Status")
		msgKey = "Grpc-Message"
	}
	if status == "" {
		return
	}
	code, err := strconv.Atoi(status)
	if err != nil {
		return
	}
	attr := attribute.Int("rpc.grpc.status_code", code)
	for _, sp := range spans {
		sp.SetAttributes(attr)
	}
	if code != 0 {
		msg := h.Get(msgKey)
		if unescaped, err := url.PathUnescape(msg); err == nil { // if NO error
			msg = unescaped
		}
		for _, sp := range spans {
			sp.SetStatus(codes.Error, msg)
		}
	}
}

// relay-client pulls a request
func (s *Server) serverRequest(w http.ResponseWriter, r *http.Request) {
	server := r.Header.Get("X-Server-Name")
	if server == "" {
		// Fall back to the server query parameter for backwards compatibility with older clients.
		server = r.URL.Query().Get("server")
	}
	if server == "" {
		http.Error(w, "Missing X-Server-Name header or server query parameter", http.StatusBadRequest)
		return
	}
	slog.Info("Relay client connected", slog.String("ServerName", server))

	// Get pending request from client and sent as a reply to the relay-client.
	request, err := s.b.GetRequest(r.Context(), server, r.URL.Path)
	if err != nil {
		// Expected if the relay is idle, or if the server is restarting.
		slog.Debug("Relay client got no request", slog.String("ID", server), ilog.Err(err))
		http.Error(w, err.Error(), http.StatusRequestTimeout)
		return
	}

	body, err := proto.Marshal(request)
	if err != nil {
		slog.Error("Failed to marshal request", slog.String("ID", *request.Id), ilog.Err(err))
		http.Error(w, err.Error(), http.StatusInternalServerError)
		return
	}

	w.Header().Set("Content-Type", "application/vnd.google.protobuf;proto=cloudrobotics.http_relay.v1alpha1.HttpRequest")
	w.Write(body)
	slog.Info("Relay client accepted request", slog.String("ID", *request.Id))
}

func (s *Server) serverRequestStream(w http.ResponseWriter, r *http.Request) {
	id := r.URL.Query().Get("id")
	if id == "" {
		http.Error(w, "Missing id query parameter", http.StatusBadRequest)
		return
	}
	if r.URL.Query().Get("server") == "" {
		backendName := strings.SplitN(id, ":", 2)[0]
		brokerRequestsMissingServerParam.WithLabelValues("server_requeststream", backendName).Inc()
	}
	data, ok := s.b.GetRequestStream(id)
	if !ok {
		// Using the 410 Gone error tells the relay client that this request
		// has completed.
		http.Error(w, "No ongoing request with id "+id, http.StatusGone)
		return
	}

	w.Header().Set("Content-Type", "application/octet-data")
	w.Write(data)
	slog.Info("Relay client pulled streamed request chunk", slog.String("ID", id), slog.Int("Bytes", len(data)))
}

// This function receives the response from the relay-client after it processed
// the initial request in the backend.
// The response is stored in the response channel through which the data is relayed
// to the initial requester.
func (s *Server) serverResponse(w http.ResponseWriter, r *http.Request) {
	body, err := io.ReadAll(r.Body)
	if err != nil {
		http.Error(w, err.Error(), http.StatusInternalServerError)
		return
	}

	br := &pb.HttpResponse{}
	if err := proto.Unmarshal(body, br); err != nil {
		http.Error(w, err.Error(), http.StatusBadRequest)
		return
	}
	if r.URL.Query().Get("server") == "" {
		backendName := strings.SplitN(br.GetId(), ":", 2)[0]
		brokerRequestsMissingServerParam.WithLabelValues("server_response", backendName).Inc()
	}

	// Send the response to the actual user-client using our broker.
	if err := s.b.SendResponse(br); err != nil {
		// SendResponse fails if and only if the request ID is bad.
		http.Error(w, err.Error(), http.StatusBadRequest)
		return
	}
	// Respond to the relay-client and notify on successful propagation of
	// the backend response.
	w.Header().Set("Content-Type", "text/plain")
	w.Write([]byte("ok"))

	slog.Info("Relay client sent response", slog.String("ID", *br.Id))
}

// HasTunnel reports whether server currently has an active WebSocket tunnel.
func (s *Server) HasTunnel(server string) bool {
	return s.tunnel.session(server) != nil
}

func (s *Server) Start(ctx context.Context) {
	addr := fmt.Sprintf(":%d", s.conf.Port)
	ln, err := net.Listen("tcp", addr)
	if err != nil {
		slog.Error("Failed to listen", slog.String("Address", addr), ilog.Err(err))
		panic("Failed to listen")
	}
	s.StartOnListener(ctx, ln)
}

// shouldTraceRequest filters out health/metrics probes and internal relay
// control-plane endpoints (such as idle 30s /server/request long-polls) so
// they do not emit noisy unlinked root traces.
func shouldTraceRequest(r *http.Request) bool {
	if !telemetry.IgnoreHealthAndMetrics(r) {
		return false
	}
	return !strings.HasPrefix(r.URL.Path, "/server/")
}

func (s *Server) Handler() http.Handler {
	serverMux := http.NewServeMux()
	serverMux.HandleFunc("/server/request", s.serverRequest)
	serverMux.HandleFunc("/server/requeststream", s.serverRequestStream)
	serverMux.HandleFunc("/server/response", s.serverResponse)
	if s.conf.EnableTunnel {
		serverMux.HandleFunc(httprelay.TunnelPath, s.tunnel.serveTunnel)
	}

	h := http.NewServeMux()
	h.HandleFunc("/healthz", s.health)
	h.HandleFunc("/", s.userClientRequest)
	// Reserve /server/ for relay-client endpoints so unknown paths return 404
	// instead of falling through to userClientRequest.
	h.Handle("/server/", serverMux)
	h.Handle("/metrics", promhttp.Handler())

	opts := []otelhttp.Option{
		otelhttp.WithPropagators(telemetry.RelayPropagator),
		otelhttp.WithFilter(shouldTraceRequest),
		otelhttp.WithSpanNameFormatter(func(_ string, r *http.Request) string {
			return r.URL.Path
		}),
		otelhttp.WithMeterProvider(s.conf.MeterProvider),
		// Replace the untrusted Host header in server.address/server.port
		// metric attributes. Port 80 is omitted for HTTP.
		otelhttp.WithServerName("http-relay-server:80"),
	}
	if s.conf.TracerProvider != nil {
		opts = append(opts, otelhttp.WithTracerProvider(s.conf.TracerProvider))
	}
	return otelhttp.NewHandler(h, "", opts...)
}

// StartReaper periodically reaps inactive requests and backends until ctx is cancelled.
func (s *Server) StartReaper(ctx context.Context) {
	ticker := time.NewTicker(10 * time.Second)
	defer ticker.Stop()
	for {
		select {
		case <-ctx.Done():
			return
		case t := <-ticker.C:
			s.b.ReapInactiveRequests(t.Add(-1 * s.conf.InactiveRequestTimeout))
			// Reap backends that have been inactive for InactiveBackendTimeout.
			cutoff := t.Add(-s.conf.InactiveBackendTimeout)
			s.b.ReapInactiveBackends(cutoff)
			s.tunnel.reapSeen(cutoff)
		}
	}
}

func (s *Server) StartOnListener(ctx context.Context, ln net.Listener) {
	protocols := new(http.Protocols)
	protocols.SetHTTP1(true)
	protocols.SetUnencryptedHTTP2(true)
	serveCtx, stopServing := context.WithCancel(context.WithoutCancel(ctx))
	defer stopServing()
	h1s := &http.Server{
		Protocols: protocols,
		Handler:   s.Handler(),
		BaseContext: func(l net.Listener) context.Context {
			return serveCtx
		},
	}
	// Wait for the server to terminate, either because it failed to create a
	// listener, or because the context was cancelled.
	g, gCtx := errgroup.WithContext(ctx)
	var port int
	if addr, ok := ln.Addr().(*net.TCPAddr); ok {
		port = addr.Port
	}
	slog.Info("Relay server listening", slog.Int("Port", port))

	g.Go(func() error {
		s.StartReaper(serveCtx)
		return nil
	})

	g.Go(func() error {
		if err := h1s.Serve(ln); err != nil && !errors.Is(err, http.ErrServerClosed) {
			return err
		}
		// ErrServerClosed follows Shutdown.
		return nil
	})
	g.Go(func() error {
		<-gCtx.Done()
		s.tunnel.startDrain()
		if ctx.Err() != nil && s.conf.ShutdownDelay > 0 {
			slog.Info("Delaying HTTP listener shutdown for endpoint drain", slog.Duration("Remaining", s.conf.ShutdownDelay))
			time.Sleep(s.conf.ShutdownDelay)
		}
		stopServing()
		shutdownCtx, cancel := context.WithTimeout(context.Background(), cleanShutdownTimeout)
		defer cancel()

		g.Go(func() error {
			s.tunnel.wait()
			return nil
		})
		return h1s.Shutdown(shutdownCtx)
	})

	if err := g.Wait(); err != nil {
		if errors.Is(err, context.Canceled) {
			return
		}
		// A non-nil error indicates either an abnormal shutdown or a failed
		// liveness check (eg broker deadlock).
		slog.Error("Server terminated abnormally", ilog.Err(err))
		panic("Server terminated abnormally")
	}
}
