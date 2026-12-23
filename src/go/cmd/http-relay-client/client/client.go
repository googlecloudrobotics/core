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

// Package main runs a local HTTP relay client.
//
// See the documentation of ../http-relay-server/main.go for details about
// the system architecture. In a nutshell, this program pulls serialized HTTP
// requests from a remote relay server, redirects them to a local backend, and
// posts the serialized response to the relay server.
package client

import (
	"bytes"
	"context"
	"crypto/tls"
	"crypto/x509"
	"errors"
	"fmt"
	"io"
	"log/slog"
	"net/http"
	"net/http/httputil"
	"net/url"
	"os"
	"strings"
	"sync"
	"syscall"
	"time"

	"github.com/googlecloudrobotics/core/src/go/pkg/httprelay"
	pb "github.com/googlecloudrobotics/core/src/proto/http-relay"
	"github.com/googlecloudrobotics/ilog"

	"github.com/cenkalti/backoff/v4"
	"go.opentelemetry.io/contrib/instrumentation/net/http/otelhttp"
	"go.opentelemetry.io/otel"
	"go.opentelemetry.io/otel/attribute"
	"go.opentelemetry.io/otel/codes"
	"go.opentelemetry.io/otel/propagation"
	"go.opentelemetry.io/otel/trace"
	"golang.org/x/net/http2"
	"golang.org/x/oauth2"
	"golang.org/x/oauth2/google"
	"google.golang.org/protobuf/proto"

	"github.com/googlecloudrobotics/core/src/go/pkg/telemetry"
)

const tracerName = "github.com/googlecloudrobotics/core/src/go/cmd/http-relay-client/client"

var (
	ErrTimeout        = errors.New(http.StatusText(http.StatusRequestTimeout))
	ErrForbidden      = errors.New(http.StatusText(http.StatusForbidden))
	debugLogs    bool = false
)

// This is a package internal variable which we define to be able to overwrite
// the measured time during unit tests. This is a light weight alternative
// to mocking the entire time interface and passing it along all call paths.
var timeSince = time.Since

type ClientConfig struct {
	RemoteRequestTimeout   time.Duration
	BackendResponseTimeout time.Duration
	IdleConnTimeout        time.Duration
	ReadIdleTimeout        time.Duration

	DisableAuthForRemote    bool
	RootCAFile              string
	AuthenticationTokenFile string

	BackendScheme  string
	BackendAddress string
	BackendPath    string
	PreserveHost   bool

	RelayScheme  string
	RelayAddress string
	RelayPrefix  string

	ServerName string

	NumPendingRequests  int
	MaxIdleConnsPerHost int

	MaxChunkSize int
	BlockSize    int

	DisableHttp2 bool
	ForceHttp2   bool
	// EnableTunnel keeps a WebSocket tunnel to the relay server open alongside
	// HTTP polling. A relay server that supports the tunnel uses it instead of
	// polling.
	EnableTunnel bool

	// TracerProvider optionally overrides the global OpenTelemetry TracerProvider.
	TracerProvider trace.TracerProvider
}

type RelayServerError struct {
	msg string
}

func NewRelayServerError(msg string) error {
	return &RelayServerError{msg}
}

func (e *RelayServerError) Error() string {
	return e.msg
}

func DefaultClientConfig() ClientConfig {
	return ClientConfig{
		RemoteRequestTimeout:   60 * time.Second,
		BackendResponseTimeout: 100 * time.Millisecond,

		// ReadIdleTimeout works around an upstream issue by enabling
		// HTTP/2 PING, so we recover faster after the node IP changes.
		// IdleConnTimeout is here because I was worried this would
		// create unnecessary load with PINGs on long-idle connections.
		// https://github.com/golang/go/issues/59690
		ReadIdleTimeout: 30 * time.Second,
		IdleConnTimeout: 120 * time.Second,

		DisableAuthForRemote:    false,
		RootCAFile:              "",
		AuthenticationTokenFile: "",

		BackendScheme:  "https",
		BackendAddress: "localhost:8080",
		BackendPath:    "",
		PreserveHost:   true,

		RelayScheme:  "https",
		RelayAddress: "localhost:8081",
		RelayPrefix:  "",

		ServerName: "server_name",

		NumPendingRequests:  1,
		MaxIdleConnsPerHost: 100,

		MaxChunkSize: 1024 * 1024, // 1MB. High throughput (e.g. 100MB/s) would otherwise trigger ~2000 POST requests/s at 50KB chunks.
		BlockSize:    64 * 1024,   // 64KB. Controls the granularity of reads from the backend and internal channel pressure. Aligned with io.Copy.

		DisableHttp2: false,
		ForceHttp2:   false,
		EnableTunnel: false,
	}
}

type Client struct {
	config ClientConfig
	wg     sync.WaitGroup
	tracer trace.Tracer
}

func NewClient(config ClientConfig) *Client {
	tracer := otel.Tracer(tracerName)
	if config.TracerProvider != nil {
		tracer = config.TracerProvider.Tracer(tracerName)
	}
	return &Client{
		config: config,
		tracer: tracer,
	}
}

func (c *Client) Start(ctx context.Context) {
	baseTransport, ok := http.DefaultTransport.(*http.Transport)
	if !ok || baseTransport == nil {
		slog.ErrorContext(ctx, "Unexpected http.DefaultTransport type",
			slog.String("Type", fmt.Sprintf("%T", http.DefaultTransport)))
		os.Exit(1)
	}

	remoteTransport := baseTransport.Clone()
	remoteTransport.MaxIdleConns = c.config.MaxIdleConnsPerHost
	remoteTransport.MaxIdleConnsPerHost = c.config.MaxIdleConnsPerHost
	remoteTransport.IdleConnTimeout = c.config.IdleConnTimeout
	http2Trans, err := http2.ConfigureTransports(remoteTransport)
	if err == nil {
		http2Trans.ReadIdleTimeout = c.config.ReadIdleTimeout
	}

	var tokenSource oauth2.TokenSource
	remote := &http.Client{
		Transport: remoteTransport,
		Timeout:   c.config.RemoteRequestTimeout,
	}
	if !c.config.DisableAuthForRemote {
		// Pass remote with Timeout already set: oauth2.Transport calls
		// TokenSource.Token without the caller's request context, so token
		// refreshes would otherwise have no timeout.
		authCtx := context.WithValue(ctx, oauth2.HTTPClient, remote)
		scope := "https://www.googleapis.com/auth/cloud-platform.read-only"
		ts, err := google.DefaultTokenSource(authCtx, scope)
		if err != nil {
			slog.ErrorContext(ctx, "Unable to set up credentials for relay-server authentication", ilog.Err(err))
			os.Exit(1)
		}
		tokenSource = oauth2.ReuseTokenSource(nil, ts)
		remote = oauth2.NewClient(authCtx, tokenSource)
	}

	var tlsConfig *tls.Config
	if c.config.RootCAFile != "" {
		rootCAs := x509.NewCertPool()
		certs, err := os.ReadFile(c.config.RootCAFile)
		if err != nil {
			slog.Error("Failed to read CA file", slog.String("File", c.config.RootCAFile), ilog.Err(err))
			os.Exit(1)
		}
		if ok := rootCAs.AppendCertsFromPEM(certs); !ok {
			slog.Error("No certs found", slog.String("File", c.config.RootCAFile))
			os.Exit(1)
		}
		tlsConfig = &tls.Config{RootCAs: rootCAs}

		if keyLogFile := os.Getenv("SSLKEYLOGFILE"); keyLogFile != "" {
			keyLog, err := os.OpenFile(keyLogFile, os.O_WRONLY|os.O_CREATE|os.O_TRUNC, 0600)
			if err != nil {
				slog.Warn("Cannot open keylog file (check SSLKEYLOGFILE env var)", slog.String("File", keyLogFile), ilog.Err(err))
			} else {
				tlsConfig.KeyLogWriter = keyLog
			}
		}
	}

	var transport http.RoundTripper
	if c.config.ForceHttp2 {
		if c.config.DisableHttp2 {
			slog.Error("Cannot use --force_http2 together with --disable_http2")
			os.Exit(1)
		}

		h2transport := http.DefaultTransport.(*http.Transport).Clone()
		h2transport.MaxIdleConns = c.config.MaxIdleConnsPerHost
		h2transport.MaxIdleConnsPerHost = c.config.MaxIdleConnsPerHost
		h2transport.TLSClientConfig = tlsConfig
		protocols := new(http.Protocols)
		if c.config.BackendScheme == "http" {
			// Enable HTTP/2 Cleartext (H2C) for gRPC backends.
			protocols.SetUnencryptedHTTP2(true)
		} else {
			protocols.SetHTTP2(true)
		}
		h2transport.Protocols = protocols

		transport = h2transport
	} else {
		h1transport := http.DefaultTransport.(*http.Transport).Clone()
		h1transport.MaxIdleConns = c.config.MaxIdleConnsPerHost
		h1transport.MaxIdleConnsPerHost = c.config.MaxIdleConnsPerHost
		h1transport.TLSClientConfig = tlsConfig

		if c.config.DisableHttp2 {
			// Fix for: http2: invalid Upgrade request header: ["SPDY/3.1"]
			// according to the docs:
			//    Programs that must disable HTTP/2 can do so by setting Transport.TLSNextProto (for clients) or
			//    Server.TLSNextProto (for servers) to a non-nil, empty map.
			//
			h1transport.TLSNextProto = map[string]func(authority string, c *tls.Conn) http.RoundTripper{}
		}

		transport = h1transport
	}

	transportOpts := []otelhttp.Option{
		otelhttp.WithPropagators(telemetry.RelayPropagator),
		otelhttp.WithSpanNameFormatter(func(_ string, r *http.Request) string {
			return r.URL.Path
		}),
	}
	if c.config.TracerProvider != nil {
		transportOpts = append(transportOpts, otelhttp.WithTracerProvider(c.config.TracerProvider))
	}

	// TODO(https://github.com/golang/go/issues/31391): reimplement timeouts if possible
	// (see also https://github.com/golang/go/issues/30876)
	local := &http.Client{
		CheckRedirect: func(*http.Request, []*http.Request) error {
			// Don't follow redirects: instead, pass them through the relay untouched.
			return http.ErrUseLastResponse
		},
		Transport: otelhttp.NewTransport(transport, transportOpts...),
	}

	var tunnelRemote *http.Client
	if c.config.EnableTunnel {
		tunnelRemote = newTunnelHTTPClient(c.config, baseTransport, tokenSource)
	}

	c.startWithClients(ctx, remote, tunnelRemote, local)
}

// StartWithClients starts the client with caller-supplied HTTP clients. When
// EnableTunnel is set, remote must speak HTTP/1.1.
func (c *Client) StartWithClients(ctx context.Context, remote, local *http.Client) {
	c.startWithClients(ctx, remote, remote, local)
}

func (c *Client) startWithClients(ctx context.Context, remote, tunnelRemote, local *http.Client) {
	if c.config.EnableTunnel {
		tunnel := newTunnelClient(c.config, tunnelRemote, local.Transport)
		c.wg.Go(func() {
			tunnel.run(ctx)
		})
	}
	for i := 0; i < c.config.NumPendingRequests; i++ {
		c.wg.Go(func() {
			c.localProxyWorker(ctx, remote, local)
		})
	}
	// Wait for context to be done or all workers to finish
	c.wg.Go(func() {
		<-ctx.Done()
	})
	c.wg.Wait()
}

func (c *Client) getRequest(ctx context.Context, remote *http.Client, relayURL string) (*pb.HttpRequest, error) {
	if debugLogs {
		slog.Info("Connecting to relay server to get next request", slog.String("ServerName", c.config.ServerName))
	}

	req, err := http.NewRequestWithContext(ctx, "GET", relayURL, nil)
	if err != nil {
		return nil, err
	}
	req.Header.Set("X-Server-Name", c.config.ServerName)

	resp, err := remote.Do(req)
	if err != nil {
		return nil, err
	}
	defer resp.Body.Close()
	body, err := io.ReadAll(resp.Body)
	if err != nil {
		return nil, err
	}

	if resp.StatusCode == http.StatusRequestTimeout {
		return nil, ErrTimeout
	}
	if resp.StatusCode == http.StatusForbidden {
		return nil, ErrForbidden
	}
	if resp.StatusCode != http.StatusOK {
		return nil, fmt.Errorf("server status %s: %s", http.StatusText(resp.StatusCode), string(body))
	}
	breq := pb.HttpRequest{}
	err = proto.Unmarshal(body, &breq)
	if err != nil {
		return nil, fmt.Errorf("failed to unmarshal request: %v. request was: %q", err, string(body))
	}

	return &breq, nil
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

func extractRequestHeader(breq *pb.HttpRequest, header *http.Header) {
	for _, h := range breq.Header {
		header.Add(*h.Name, *h.Value)
	}
}

func (c *Client) createBackendRequest(breq *pb.HttpRequest) (*http.Request, error) {
	id := *breq.Id
	targetUrl, err := url.Parse(*breq.Url)
	if err != nil {
		return nil, err
	}
	targetUrl.Scheme = c.config.BackendScheme
	targetUrl.Host = c.config.BackendAddress
	targetUrl.Path = c.config.BackendPath + targetUrl.Path
	slog.Debug("Sending request to backend",
		slog.String("ID", id),
		slog.String("Method", *breq.Method),
		slog.Any("TargetURL", *targetUrl))
	req, err := http.NewRequest(*breq.Method, targetUrl.String(), bytes.NewReader(breq.Body))
	if err != nil {
		return nil, err
	}
	if c.config.PreserveHost && breq.Host != nil {
		req.Host = *breq.Host
	}
	extractRequestHeader(breq, &req.Header)
	if c.config.AuthenticationTokenFile != "" {
		token, err := os.ReadFile(c.config.AuthenticationTokenFile)
		if err != nil {
			return nil, fmt.Errorf("Failed to read authentication token from %s: %v", c.config.AuthenticationTokenFile, err)
		}
		req.Header.Set("Authorization", fmt.Sprintf("Bearer %s", token))
	}

	if debugLogs {
		dump, _ := httputil.DumpRequest(req, false)
		slog.Info("DumpRequest", slog.String("Request", string(dump)))
	}

	return req, nil
}

// This function builds and executes a http.Request from the proto request we
// received from the user-client. This user-client (e.g. Chrome) request is
// executed in the network in which the relay-client is running. In case of
// our on-prem cluster, these requests are processed by Istio and sent to the
// relevant in-cluster service.
// It returns both a new pb.HttpResponse as well as the related http.Response so
// that the caller can access e.g. http trailers once the response body has
// been read.
func (c *Client) makeBackendRequest(ctx context.Context, local *http.Client, req *http.Request, id string) (*pb.HttpResponse, *http.Response, error) {
	// otelhttp.Transport creates a SpanKindClient span covering the full
	// backend request and streaming response body lifetime until EOF/Close.
	resp, err := local.Do(req.WithContext(ctx))
	if err != nil {
		return nil, nil, err
	}

	_, backendResp := c.tracer.Start(ctx, "Creating response (proto marshaling)")
	defer backendResp.End()

	if debugLogs {
		slog.Info("Backend responded", slog.String("ID", id), slog.Int("Status", resp.StatusCode))

		dump, _ := httputil.DumpResponse(resp, false)
		slog.Info("DumpResponse", slog.String("Response", string(dump)))
		// We get 'Grpc-Status' and 'Grpc-Message' headers that we need to persist.
		// Why is it not part of Trailers?
		slog.Info("Headers",
			slog.String("ID", id),
			slog.String("Header", fmt.Sprintf("%+v", resp.Header)))
		// Initially only keys, values are set after body has be read (EOF)
		slog.Info("Trailers",
			slog.String("ID", id),
			slog.String("Trailer", fmt.Sprintf("%+v", resp.Trailer)))
	}

	return &pb.HttpResponse{
		Id:         proto.String(id),
		StatusCode: proto.Int32(int32(resp.StatusCode)),
		Header:     marshalHeader(&resp.Header),
		Trailer:    marshalHeader(&resp.Trailer),
	}, resp, nil
}

func (c *Client) postResponse(remote *http.Client, br *pb.HttpResponse) error {
	body, err := proto.Marshal(br)
	if err != nil {
		return err
	}

	responseUrl := url.URL{
		Scheme: c.config.RelayScheme,
		Host:   c.config.RelayAddress,
		Path:   c.config.RelayPrefix + "/server/response",
	}

	req, err := http.NewRequest(http.MethodPost, responseUrl.String(), bytes.NewReader(body))
	if err != nil {
		return fmt.Errorf("couldn't create response request: %v", err)
	}
	req.Header.Set("Content-Type", "application/vnd.google.protobuf;proto=cloudrobotics.http_relay.v1alpha1.HttpResponse")
	req.Header.Set("X-Server-Name", c.config.ServerName)

	resp, err := remote.Do(req)
	if err != nil {
		return fmt.Errorf("couldn't post response to relay server: %v", err)
	}

	defer resp.Body.Close()
	body, err = io.ReadAll(resp.Body)
	if err != nil {
		return fmt.Errorf("couldn't read relay server's response body: %v", err)
	}
	if resp.StatusCode != http.StatusOK {
		err := NewRelayServerError(fmt.Sprintf("relay server responded %s: %s", http.StatusText(resp.StatusCode), body))
		if resp.StatusCode == http.StatusBadRequest {
			// http-relay-server may have restarted or the client cancelled the request.
			return backoff.Permanent(err)
		}
		return err
	}
	// body is only 2 bytes 'ok'
	return nil
}

// streamBytes converts an io.Reader into a channel to enable select{}-style timeouts.
func (c *Client) streamBytes(id string, in io.ReadCloser, out chan<- []byte) {
	eof := false
	for !eof {
		// This must be a new buffer each time, as the channel is not making a copy
		buffer := make([]byte, c.config.BlockSize)
		if debugLogs {
			slog.Info("Reading from backend", slog.String("ID", id))
		}
		n, err := in.Read(buffer)
		if err != nil && err != io.EOF {
			slog.Error("Failed to read from backend", slog.String("ID", id), ilog.Err(err))
		}
		eof = err != nil
		if n > 0 {
			if debugLogs {
				slog.Info("Forward from backend", slog.String("ID", id), slog.Int("ByteCount", n))
			}
			out <- buffer[:n]
		}
	}
	if debugLogs {
		slog.Info("Got EOF reading from backend", slog.String("ID", id))
	}
	close(out)
}

// buildResponses collates the bytes from the in stream into HttpResponse objects.
// This function needs to consider three cases:
//   - Data is coming fast. We chunk the data into 'maxChunkSize' blocks and keep sending it.
//   - Data is trickling slow. We accumulate data for the timeout duration and then send it.
//     Timeout is determined by the maximum latency the user should see.
//   - No data needs to be transferred. We keep sending empty responses every few seconds
//     to show the relay server that we're still alive.
func (c *Client) buildResponses(in <-chan []byte, resp *pb.HttpResponse, out chan<- *pb.HttpResponse) {
	defer close(out)
	timer := time.NewTimer(c.config.BackendResponseTimeout)
	timeouts := 0

	// Chunking is required for two reasons:
	// 1. Streaming: long-lived connections (gRPC, WebSockets, kubectl exec) don't send EOF.
	//    We must forward data as it arrives to maintain responsiveness.
	// 2. Memory: large responses (e.g. 100MB+) would otherwise be buffered in memory,
	//    potentially causing OOMs when marshaled into a single Protobuf message.
	// MaxChunkSize limits the buffer size for fast data, while BackendResponseTimeout
	// ensures low latency for slow/interactive data.
	for {
		select {
		case b, more := <-in:
			resp.Body = append(resp.Body, b...)
			if !more {
				if debugLogs {
					slog.Info("Posting final response to relay",
						slog.String("ID", *resp.Id), slog.Int("ByteCount", len(resp.Body)))
				}
				resp.Eof = proto.Bool(true)
				out <- resp
				return
			} else if len(resp.Body) > c.config.MaxChunkSize {
				if debugLogs {
					slog.Info("Posting intermediate response to relay",
						slog.String("ID", *resp.Id), slog.Int("ByteCount", len(resp.Body)))
				}
				out <- resp
				resp = &pb.HttpResponse{Id: resp.Id}
				timeouts = 0
			}
		case <-timer.C:
			timer.Reset(c.config.BackendResponseTimeout)
			timeouts += 1
			// We send an (empty) response after 30 timeouts as a keep-alive packet.
			if len(resp.Body) > 0 || resp.StatusCode != nil || timeouts > 30 {
				if debugLogs {
					slog.Info("Posting partial response to relay",
						slog.String("ID", *resp.Id), slog.Int("ByteCount", len(resp.Body)))
				}
				out <- resp
				resp = &pb.HttpResponse{Id: resp.Id}
				timeouts = 0
			}
		}
	}
}

// postErrorResponse resolves the client's request in case of an internal error.
// This is not strictly necessary, but avoids kubectl hanging in such cases. As
// this is best-effort, errors posting the response are logged and ignored.
func (c *Client) postErrorResponse(remote *http.Client, id string, message string) {
	c.postTextResponse(remote, id, http.StatusInternalServerError, message)
}

// postTextResponse answers the client's request with a status and a plain-text
// body. Errors posting the response are logged and ignored.
func (c *Client) postTextResponse(remote *http.Client, id string, status int, message string) {
	resp := &pb.HttpResponse{
		Id:         proto.String(id),
		StatusCode: proto.Int32(int32(status)),
		Header: []*pb.HttpHeader{{
			Name:  proto.String("Content-Type"),
			Value: proto.String("text/plain"),
		}},
		Body: []byte(message),
		Eof:  proto.Bool(true),
	}
	if err := c.postResponse(remote, resp); err != nil {
		slog.Error("Failed to post response to relay",
			slog.String("ID", *resp.Id), ilog.Err(err))
	}
}

// streamToBackend streams data from the client (eg kubectl) to the
// backend. For example, when using `kubectl exec` this handles stdin.
// It fails permanently and closes the backend connection on any failure, as
// the relay-server doesn't have sufficiently advanced flow control to recover
// from dropped/duplicate "packets".
func (c *Client) streamToBackend(remote *http.Client, id string, backendWriter io.WriteCloser) {
	// Close the backend connection on stream failure. This should cause the
	// response stream to end and prevent the client from hanging in the case
	// of an error in the request stream.
	defer backendWriter.Close()

	streamURL := (&url.URL{
		Scheme:   c.config.RelayScheme,
		Host:     c.config.RelayAddress,
		Path:     c.config.RelayPrefix + "/server/requeststream",
		RawQuery: url.Values{"id": {id}}.Encode(),
	}).String()
	for {
		// Get data from the "request stream", then copy it to the backend.
		// We use a Post with empty body to avoid caching.
		req, err := http.NewRequest(http.MethodPost, streamURL, http.NoBody)
		if err != nil {
			slog.Error("Failed to create request stream request",
				slog.String("ID", id), ilog.Err(err))
			return
		}
		req.Header.Set("Content-Type", "text/plain")
		req.Header.Set("X-Server-Name", c.config.ServerName)
		resp, err := remote.Do(req)
		if err != nil {
			// TODO(rodrigoq): detect transient failure and retry w/ backoff?
			// e.g. "server status Request Timeout: No request received within timeout"
			slog.Error("Failed to get request stream",
				slog.String("ID", id), ilog.Err(err))
			return
		}
		defer resp.Body.Close()
		if resp.StatusCode == http.StatusGone {
			if debugLogs {
				slog.Info("End of request stream", slog.String("ID", id))
			}
			return
		} else if resp.StatusCode != http.StatusOK {
			msg, err := io.ReadAll(resp.Body)
			if err != nil {
				msg = []byte(fmt.Sprintf("<failed to read response body: %v>", err))
			}
			if debugLogs {
				slog.Info("Relay server request stream responded",
					slog.String("ID", id),
					slog.String("Status", http.StatusText(resp.StatusCode)),
					slog.String("Message", string(msg)))
			}
			return
		}
		if n, err := io.Copy(backendWriter, resp.Body); err != nil {
			slog.Error("Failed to write to backend:",
				slog.String("ID", id), ilog.Err(err))
			return
		} else {
			if debugLogs {
				slog.Info("Wrote to backend",
					slog.String("ID", id), slog.Int64("ByteCount", n))
			}
		}
	}
}

// isOwnTunnelRequest reports whether a polled request is the attempt of a relay
// client with this server name to open the WebSocket tunnel.
func (c *Client) isOwnTunnelRequest(req *pb.HttpRequest) bool {
	u, err := url.Parse(req.GetUrl())
	if err != nil || u.Path != httprelay.TunnelPath {
		return false
	}
	for _, h := range req.GetHeader() {
		if h.GetName() == serverNameHeader && h.GetValue() == c.config.ServerName {
			return true
		}
	}
	return false
}

func (c *Client) handleRequest(ctx context.Context, remote *http.Client, local *http.Client, pbreq *pb.HttpRequest) {
	ts := time.Now()
	id := *pbreq.Id
	if c.isOwnTunnelRequest(pbreq) {
		// Older relay servers have no handler for the tunnel path and forward
		// the handshake as a normal request to the backend named by
		// X-Server-Name (this client). Refuse it here instead of sending it to
		// the backend.
		c.postTextResponse(remote, id, http.StatusNotFound, "the relay server has no WebSocket tunnel")
		return
	}
	req, err := c.createBackendRequest(pbreq)
	if err != nil {
		c.postErrorResponse(remote, id, fmt.Sprintf("Failed to create request for backend: %v", err))
		return
	}
	// Measure edge processing time.
	extractedCtx := telemetry.RelayPropagator.Extract(ctx, propagation.HeaderCarrier(req.Header))
	ctx, span := c.tracer.Start(extractedCtx, "Recv."+req.URL.Path, trace.WithSpanKind(trace.SpanKindServer))
	defer span.End()

	backendCtx, cancelBackend := context.WithCancel(ctx)
	defer cancelBackend()

	resp, hresp, err := c.makeBackendRequest(backendCtx, local, req, id)
	if err != nil {
		// Even if we couldn't handle the backend request, send an
		// answer to the relay that signals the error.
		span.RecordError(err)
		span.SetStatus(codes.Error, err.Error())
		errorMessage := fmt.Sprintf("Backend request failed with error: %v", err)
		slog.Error("BackendRequest",
			slog.String("ID", id), slog.String("Message", errorMessage))
		c.postErrorResponse(remote, id, errorMessage)
		return
	}

	if hresp.StatusCode == http.StatusSwitchingProtocols {
		// A 101 Switching Protocols response means that the request will be
		// used for bidirectional streaming, so start a goroutine to stream
		// from client to backend.
		bodyWriter, ok := hresp.Body.(io.WriteCloser)
		if !ok {
			slog.Warn("Error: 101 Switching Protocols response with non-writable body.")
			slog.Warn("       This occurs when using Go <1.12 or when http.Client.Timeout > 0.")
			c.postErrorResponse(remote, id, "Backend returned 101 Switching Protocols, which is not supported.")
			return
		}
		// Stream stdin from remote to backend
		go c.streamToBackend(remote, id, bodyWriter)
	} else {
		// `streamToBackend` will close `hresp.Body` but it is only called on websocket connections.
		// We need to close it here for http connections.
		defer hresp.Body.Close()
	}

	_, respChSpan := c.tracer.Start(ctx, "Building (chunked) response channel")

	bodyChannel := make(chan []byte)
	responseChannel := make(chan *pb.HttpResponse)
	// Stream stdout from backend to bodyChannel
	go c.streamBytes(*resp.Id, hresp.Body, bodyChannel)
	// collect data from bodyChannel and send to remote (relay-server)
	go c.buildResponses(bodyChannel, resp, responseChannel)

	respChSpan.End()

	exponentialBackoff := backoff.ExponentialBackOff{
		InitialInterval:     time.Second,
		RandomizationFactor: 0,
		Multiplier:          2,
		MaxInterval:         10 * time.Second,
		MaxElapsedTime:      0,
		Clock:               backoff.SystemClock,
	}

	_, forwardSpan := c.tracer.Start(ctx, "Forwarding response to relay")
	var chunks, keepalives, totalBytes int64
	defer func() {
		forwardSpan.SetAttributes(
			attribute.Int64("relay.chunks", chunks),
			attribute.Int64("relay.bytes", totalBytes),
			attribute.Int64("relay.keepalives", keepalives),
		)
		forwardSpan.End()
	}()

	// This call here blocks until all data from the bodyChannel has been read.
	for resp := range responseChannel {
		if len(resp.Body) == 0 && resp.StatusCode == nil && !resp.GetEof() {
			keepalives++
		} else {
			chunks++
			totalBytes += int64(len(resp.Body))
		}

		// Q(hauke): do we really need exponential backoff in the relay?
		exponentialBackoff.Reset()
		err := backoff.RetryNotify(
			func() error {
				if len(hresp.Trailer) > 0 {
					slog.Info("Trailers",
						slog.String("ID", *resp.Id),
						slog.String("Trailer", fmt.Sprintf("%+v", hresp.Trailer)))
					resp.Trailer = append(resp.Trailer, marshalHeader(&hresp.Trailer)...)
				}
				if resp.Eof != nil && *resp.Eof {
					duration := timeSince(ts)
					resp.BackendDurationMs = proto.Int64(duration.Milliseconds())
					// see makeBackendRequest()
					urlPath := strings.TrimPrefix(*pbreq.Url, "http://invalid")
					slog.Debug("Backend request",
						slog.String("ID", *resp.Id),
						slog.Float64("Duration", duration.Seconds()),
						slog.String("Path", urlPath))
				} else {
					// Q(hauke): When are we ending up in this branch?
					// What are the semantics and why are we not setting a request duration?
					// Even in a streaming case I would expect a duration which represents the
					// processing time of the last item.
				}
				return c.postResponse(remote, resp)
			},
			backoff.WithContext(backoff.WithMaxRetries(&exponentialBackoff, 10), ctx),
			func(err error, _ time.Duration) {
				slog.Error("Failed to post response to relay",
					slog.String("ID", *resp.Id), ilog.Err(err))
			},
		)
		// Any error suggests the request should be aborted.
		// A missing chunk will cause clients to receive corrupted data, in most cases it is better
		// to close the connection to avoid that.
		if err != nil {
			forwardSpan.RecordError(err)
			forwardSpan.SetStatus(codes.Error, err.Error())
			slog.Error("Closing backend connection",
				slog.String("ID", *resp.Id), ilog.Err(err))
			if hresp.StatusCode == http.StatusSwitchingProtocols {
				// For 101 Switching Protocols, hresp.Body wraps the hijacked net.Conn
				// and is no longer tied to backendCtx.
				hresp.Body.Close()
			} else {
				// Cancel the request context rather than calling hresp.Body.Close()
				// concurrently with streamBytes's Read; defer hresp.Body.Close() will
				// run once responseChannel finishes draining.
				cancelBackend()
			}
			// Drain the response channel to avoid blocking buildResponses.
			for range responseChannel {
			}
			break
		}
	}
}

func (c *Client) localProxy(ctx context.Context, remote, local *http.Client) error {
	// Read pending request from the relay-server.
	relayURL := c.buildRelayURL()

	var req *pb.HttpRequest = nil

	exponentialBackoff := backoff.ExponentialBackOff{
		InitialInterval:     100 * time.Millisecond,
		RandomizationFactor: 0,
		Multiplier:          1.5,
		MaxInterval:         10 * time.Second,
		MaxElapsedTime:      60 * time.Second,
		Clock:               backoff.SystemClock,
	}

	err := backoff.RetryNotify(func() error {
		var err error
		req, err = c.getRequest(ctx, remote, relayURL)
		if errors.Is(err, ErrTimeout) {
			return backoff.Permanent(err)
		}
		return err
	}, backoff.WithContext(&exponentialBackoff, ctx), func(err error, _ time.Duration) {
		if err == nil {
			return
		}
		if errors.Is(err, ErrForbidden) {
			slog.Error("failed to authenticate to cloud-api, restarting", ilog.Err(err))
			os.Exit(1)
		} else if errors.Is(err, syscall.ECONNREFUSED) {
			slog.Warn("Failed to connect to relay server. Retrying.")
			return
		}
	})
	if err != nil {
		return err
	}

	// Forward the request to the backend.
	c.wg.Go(func() {
		c.handleRequest(ctx, remote, local, req)
	})
	return nil
}

func (c *Client) localProxyWorker(ctx context.Context, remote, local *http.Client) {
	slog.Info("Starting to relay server request loop", slog.String("ServerName", c.config.ServerName))
	for {
		select {
		case <-ctx.Done():
			return
		default:
		}
		err := c.localProxy(ctx, remote, local)
		if err != nil && !errors.Is(err, ErrTimeout) {
			if errors.Is(err, context.Canceled) {
				return
			}
			slog.Error("localProxy", ilog.Err(err))
			select {
			case <-ctx.Done():
				return
			case <-time.After(1 * time.Second):
			}
		}
	}
}

func (c *Client) buildRelayURL() string {
	query := url.Values{}
	query.Add("server", c.config.ServerName)
	relayURL := url.URL{
		Scheme:   c.config.RelayScheme,
		Host:     c.config.RelayAddress,
		Path:     c.config.RelayPrefix + "/server/request",
		RawQuery: query.Encode(),
	}
	return relayURL.String()
}
