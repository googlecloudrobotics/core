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

package client

import (
	"bytes"
	"context"
	"fmt"
	"io"
	"net/http"
	"net/http/httptest"
	"strings"
	"sync/atomic"
	"testing"
	"testing/synctest"
	"time"

	pb "github.com/googlecloudrobotics/core/src/proto/http-relay"

	"github.com/google/go-cmp/cmp"
	"github.com/googlecloudrobotics/core/src/go/pkg/httprelay"
	"go.opentelemetry.io/otel/attribute"
	sdktrace "go.opentelemetry.io/otel/sdk/trace"
	"go.opentelemetry.io/otel/sdk/trace/tracetest"
	"go.opentelemetry.io/otel/trace"
	"google.golang.org/protobuf/proto"
	"google.golang.org/protobuf/testing/protocmp"
)

type mockTransport struct {
	roundTrip func(*http.Request) (*http.Response, error)
}

func (m *mockTransport) RoundTrip(req *http.Request) (*http.Response, error) {
	return m.roundTrip(req)
}

func TestLocalProxy(t *testing.T) {
	synctest.Test(t, func(t *testing.T) {
		// We expect the response below to always contain 0 milliseconds.
		timeSince = func(t time.Time) time.Duration { return 0 * time.Millisecond }

		reqPayload, _ := proto.Marshal(&pb.HttpRequest{
			Id:     proto.String("15"),
			Method: proto.String("GET"),
			Url:    proto.String("http://invalid/foo/bar?a=b"),
			Header: []*pb.HttpHeader{{
				Name:  proto.String("X-GFE"),
				Value: proto.String("google.com"),
			}},
			Body: []byte("thebody"),
		})
		respPayload, _ := proto.Marshal(&pb.HttpResponse{
			Id:         proto.String("15"),
			StatusCode: proto.Int32(201),
			Header: []*pb.HttpHeader{
				{
					Name:  proto.String("Priority"),
					Value: proto.String("High"),
				},
			},
			Body:              []byte("theresponsebody"),
			Eof:               proto.Bool(true),
			BackendDurationMs: proto.Int64(0),
		})

		relayRequests := 0
		relayTransport := &mockTransport{
			roundTrip: func(req *http.Request) (*http.Response, error) {
				relayRequests++
				switch relayRequests {
				case 1:
					if req.Method != "GET" || req.URL.Path != "/server/request" {
						t.Errorf("Relay Req 1: expected GET /server/request, got %s %s", req.Method, req.URL.Path)
					}
					if got := req.URL.Query().Get("server"); got != "foo" {
						t.Errorf("Relay Req 1: expected query server=foo, got %q", got)
					}
					if got := req.Header.Get("X-Server-Name"); got != "foo" {
						t.Errorf("Relay Req 1: expected header X-Server-Name=foo, got %q", got)
					}
					return &http.Response{
						StatusCode: 200,
						Body:       io.NopCloser(bytes.NewReader(reqPayload)),
					}, nil
				case 2:
					if req.Method != "POST" || req.URL.Path != "/server/response" {
						t.Errorf("Relay Req 2: expected POST /server/response, got %s %s", req.Method, req.URL.Path)
					}
					if got := req.Header.Get("X-Server-Name"); got != "foo" {
						t.Errorf("Relay Req 2: expected header X-Server-Name=foo, got %q", got)
					}
					body, _ := io.ReadAll(req.Body)
					if !bytes.Equal(body, respPayload) {
						t.Errorf("Relay Req 2: body mismatch")
					}
					return &http.Response{
						StatusCode: 200,
						Body:       io.NopCloser(strings.NewReader("")),
					}, nil
				default:
					t.Errorf("Unexpected extra request to relay: %s %s", req.Method, req.URL.Path)
					return nil, fmt.Errorf("unexpected request")
				}
			},
		}

		backendRequests := 0
		backendTransport := &mockTransport{
			roundTrip: func(req *http.Request) (*http.Response, error) {
				backendRequests++
				if req.Method != "GET" || req.URL.Path != "/foo/bar" {
					t.Errorf("Backend Req: expected GET /foo/bar, got %s %s", req.Method, req.URL.Path)
				}
				if req.URL.Query().Get("a") != "b" {
					t.Errorf("Backend Req: expected query a=b, got %q", req.URL.RawQuery)
				}
				if req.Header.Get("X-GFE") != "google.com" {
					t.Errorf("Backend Req: expected header X-GFE=google.com, got %q", req.Header.Get("X-GFE"))
				}
				body, _ := io.ReadAll(req.Body)
				if !bytes.Equal(body, []byte("thebody")) {
					t.Errorf("Backend Req: body mismatch, got %q", body)
				}
				return &http.Response{
					StatusCode: 201,
					Header:     http.Header{"Priority": []string{"High"}},
					Body:       io.NopCloser(bytes.NewReader([]byte("theresponsebody"))),
				}, nil
			},
		}

		config := DefaultClientConfig()
		config.ServerName = "foo"
		client := NewClient(config)

		relayClient := &http.Client{Transport: relayTransport}
		backendClient := &http.Client{Transport: backendTransport}

		err := client.localProxy(t.Context(), relayClient, backendClient)
		if err != nil {
			t.Errorf("Unexpected error: %v", err)
		}

		synctest.Wait()

		if relayRequests != 2 {
			t.Errorf("Expected 2 requests to relay, got %d", relayRequests)
		}
		if backendRequests != 1 {
			t.Errorf("Expected 1 request to backend, got %d", backendRequests)
		}
	})
}

func TestBackendError(t *testing.T) {
	synctest.Test(t, func(t *testing.T) {
		// We expect the response below to always contain 0 milliseconds.
		timeSince = func(t time.Time) time.Duration { return 0 * time.Millisecond }

		reqPayload, _ := proto.Marshal(&pb.HttpRequest{
			Id:     proto.String("15"),
			Method: proto.String("GET"),
			Url:    proto.String("http://invalid/foo/bar?a=b"),
			Header: []*pb.HttpHeader{{
				Name:  proto.String("X-GFE"),
				Value: proto.String("google.com"),
			}},
			Body: []byte("thebody"),
		})

		respPayload, _ := proto.Marshal(&pb.HttpResponse{
			Id:                proto.String("15"),
			StatusCode:        proto.Int32(400),
			Body:              []byte("theresponsebody"),
			Eof:               proto.Bool(true),
			BackendDurationMs: proto.Int64(0),
		})

		relayRequests := 0
		relayTransport := &mockTransport{
			roundTrip: func(req *http.Request) (*http.Response, error) {
				relayRequests++
				switch relayRequests {
				case 1:
					if req.Method != "GET" || req.URL.Path != "/server/request" {
						t.Errorf("Relay Req 1: expected GET /server/request, got %s %s", req.Method, req.URL.Path)
					}
					return &http.Response{
						StatusCode: 200,
						Body:       io.NopCloser(bytes.NewReader(reqPayload)),
					}, nil
				case 2:
					if req.Method != "POST" || req.URL.Path != "/server/response" {
						t.Errorf("Relay Req 2: expected POST /server/response, got %s %s", req.Method, req.URL.Path)
					}
					body, _ := io.ReadAll(req.Body)
					if !bytes.Equal(body, respPayload) {
						t.Errorf("Relay Req 2: body mismatch")
					}
					return &http.Response{
						StatusCode: 200,
						Body:       io.NopCloser(strings.NewReader("")),
					}, nil
				default:
					t.Errorf("Unexpected extra request to relay: %s %s", req.Method, req.URL.Path)
					return nil, fmt.Errorf("unexpected request")
				}
			},
		}

		backendRequests := 0
		backendTransport := &mockTransport{
			roundTrip: func(req *http.Request) (*http.Response, error) {
				backendRequests++
				if req.Method != "GET" || req.URL.Path != "/foo/bar" {
					t.Errorf("Backend Req: expected GET /foo/bar, got %s %s", req.Method, req.URL.Path)
				}
				return &http.Response{
					StatusCode: 400,
					Body:       io.NopCloser(bytes.NewReader([]byte("theresponsebody"))),
				}, nil
			},
		}

		config := DefaultClientConfig()
		config.ServerName = "foo"
		client := NewClient(config)

		relayClient := &http.Client{Transport: relayTransport}
		backendClient := &http.Client{Transport: backendTransport}

		err := client.localProxy(t.Context(), relayClient, backendClient)
		if err != nil {
			t.Errorf("Unexpected error: %v", err)
		}

		synctest.Wait()

		if relayRequests != 2 {
			t.Errorf("Expected 2 requests to relay, got %d", relayRequests)
		}
		if backendRequests != 1 {
			t.Errorf("Expected 1 request to backend, got %d", backendRequests)
		}
	})
}

func TestOwnTunnelRequestIsRefused(t *testing.T) {
	refusedResp := &pb.HttpResponse{
		Id:         proto.String("15"),
		StatusCode: proto.Int32(http.StatusNotFound),
		Header: []*pb.HttpHeader{{
			Name:  proto.String("Content-Type"),
			Value: proto.String("text/plain"),
		}},
		Body: []byte("the relay server has no WebSocket tunnel"),
		Eof:  proto.Bool(true),
	}
	forwardedResp := &pb.HttpResponse{
		Id:         proto.String("15"),
		StatusCode: proto.Int32(http.StatusOK),
		Eof:        proto.Bool(true),
	}
	tests := []struct {
		name       string
		url        string
		headerName string
		serverName string
		// wantBackendRequests is how many requests reach the backend.
		wantBackendRequests int
		wantResp            *pb.HttpResponse
	}{
		{
			name:       "own_tunnel_request",
			url:        "http://invalid/server/ws",
			headerName: serverNameHeader,
			serverName: "foo",
			wantResp:   refusedResp,
		},
		{
			name:       "own_tunnel_request_with_query",
			url:        "http://invalid/server/ws?x=1",
			headerName: serverNameHeader,
			serverName: "foo",
			wantResp:   refusedResp,
		},
		{
			name:       "own_tunnel_request_with_lowercase_header_name",
			url:        "http://invalid/server/ws",
			headerName: strings.ToLower(serverNameHeader),
			serverName: "foo",
			wantResp:   refusedResp,
		},
		{
			name:                "other_server_name",
			url:                 "http://invalid/server/ws",
			headerName:          serverNameHeader,
			serverName:          "bar",
			wantBackendRequests: 1,
			wantResp:            forwardedResp,
		},
		{
			name:                "other_header_name",
			url:                 "http://invalid/server/ws",
			headerName:          "X-Other-Header",
			serverName:          "foo",
			wantBackendRequests: 1,
			wantResp:            forwardedResp,
		},
		{
			name:                "other_path",
			url:                 "http://invalid/server/wss",
			headerName:          serverNameHeader,
			serverName:          "foo",
			wantBackendRequests: 1,
			wantResp:            forwardedResp,
		},
	}
	for _, tc := range tests {
		t.Run(tc.name, func(t *testing.T) {
			synctest.Test(t, func(t *testing.T) {
				reqPayload, err := proto.Marshal(&pb.HttpRequest{
					Id:     proto.String("15"),
					Method: proto.String(http.MethodGet),
					Url:    proto.String(tc.url),
					Header: []*pb.HttpHeader{{
						Name:  proto.String(tc.headerName),
						Value: proto.String(tc.serverName),
					}},
				})
				if err != nil {
					t.Fatalf("proto.Marshal() failed: %v", err)
				}

				var relayRequests int
				var gotResp *pb.HttpResponse
				relayClient := &http.Client{Transport: &mockTransport{
					roundTrip: func(req *http.Request) (*http.Response, error) {
						relayRequests++
						if relayRequests == 1 {
							return &http.Response{StatusCode: http.StatusOK, Body: io.NopCloser(bytes.NewReader(reqPayload))}, nil
						}
						body, err := io.ReadAll(req.Body)
						if err != nil {
							t.Errorf("io.ReadAll() of %s %q failed: %v", req.Method, req.URL.Path, err)
						}
						resp := &pb.HttpResponse{}
						if err := proto.Unmarshal(body, resp); err != nil {
							t.Errorf("proto.Unmarshal() of %s %q failed: %v", req.Method, req.URL.Path, err)
						}
						gotResp = resp
						return &http.Response{StatusCode: http.StatusOK, Body: http.NoBody}, nil
					},
				}}
				var backendRequests int
				backendClient := &http.Client{Transport: &mockTransport{
					roundTrip: func(req *http.Request) (*http.Response, error) {
						backendRequests++
						return &http.Response{StatusCode: http.StatusOK, Body: http.NoBody}, nil
					},
				}}

				cfg := DefaultClientConfig()
				cfg.ServerName = "foo"
				c := NewClient(cfg)
				if err := c.localProxy(t.Context(), relayClient, backendClient); err != nil {
					t.Errorf("localProxy(%q, %s=%q) = %v, want nil", tc.url, tc.headerName, tc.serverName, err)
				}
				synctest.Wait()

				if backendRequests != tc.wantBackendRequests {
					t.Errorf("localProxy(%q, %s=%q) sent %d requests to backend, want %d", tc.url, tc.headerName, tc.serverName, backendRequests, tc.wantBackendRequests)
				}
				if relayRequests != 2 {
					t.Fatalf("localProxy(%q, %s=%q) made %d relay requests, want 2", tc.url, tc.headerName, tc.serverName, relayRequests)
				}
				if diff := cmp.Diff(tc.wantResp, gotResp, protocmp.Transform(), protocmp.IgnoreFields(&pb.HttpResponse{}, "backend_duration_ms")); diff != "" {
					t.Errorf("localProxy(%q, %s=%q) posted response mismatch (-want +got):\n%s", tc.url, tc.headerName, tc.serverName, diff)
				}
			})
		})
	}
}

func TestServerTimeout(t *testing.T) {
	synctest.Test(t, func(t *testing.T) {
		relayRequests := 0
		relayTransport := &mockTransport{
			roundTrip: func(req *http.Request) (*http.Response, error) {
				relayRequests++
				if req.Method != "GET" || req.URL.Path != "/server/request" {
					t.Errorf("Relay Req: expected GET /server/request, got %s %s", req.Method, req.URL.Path)
				}
				return &http.Response{
					StatusCode: 408,
					Body:       io.NopCloser(strings.NewReader("")),
				}, nil
			},
		}

		config := DefaultClientConfig()
		config.ServerName = "foo"
		client := NewClient(config)

		relayClient := &http.Client{Transport: relayTransport}
		backendClient := &http.Client{} // not used

		err := client.localProxy(t.Context(), relayClient, backendClient)
		if err != ErrTimeout {
			t.Errorf("Unexpected error: %v", err)
		}

		synctest.Wait()

		if relayRequests != 1 {
			t.Errorf("Expected 1 request to relay, got %d", relayRequests)
		}
	})
}

func TestBuildResponsesTimesOut(t *testing.T) {
	bodyChannel := make(chan []byte)
	responseChannel := make(chan *pb.HttpResponse)
	resp := &pb.HttpResponse{
		Id:         proto.String("20"),
		StatusCode: proto.Int32(200),
	}
	config := DefaultClientConfig()
	config.BackendResponseTimeout = 10 * time.Millisecond
	client := NewClient(config)
	go client.buildResponses(bodyChannel, resp, responseChannel)
	bodyChannel <- []byte("foo")
	resp = <-responseChannel
	if got, want := resp.GetId(), "20"; got != want {
		t.Errorf("resp.Id = %q; want %q", got, want)
	}
	if got, want := resp.GetStatusCode(), int32(200); got != want {
		t.Errorf("resp.StatusCode = %d; want %d", got, want)
	}
	if got, want := string(resp.Body), "foo"; got != want {
		t.Errorf("resp.Body = %q; want %q", got, want)
	}
	if resp.Eof != nil {
		t.Errorf("resp.Eof = %v; want nil", *resp.Eof)
	}
	bodyChannel <- []byte("bar")
	resp = <-responseChannel
	if got, want := resp.GetId(), "20"; got != want {
		t.Errorf("resp.Id = %q; want %q", got, want)
	}
	if resp.StatusCode != nil {
		t.Errorf("resp.StatusCode = %d; want nil", *resp.StatusCode)
	}
	if got, want := string(resp.Body), "bar"; got != want {
		t.Errorf("resp.Body = %q; want %q", got, want)
	}
	if resp.Eof != nil {
		t.Errorf("resp.Eof = %v; want nil", *resp.Eof)
	}
	close(bodyChannel)
	resp = <-responseChannel
	if got, want := resp.GetId(), "20"; got != want {
		t.Errorf("resp.Id = %q; want %q", got, want)
	}
	if resp.StatusCode != nil {
		t.Errorf("resp.StatusCode = %d; want nil", *resp.StatusCode)
	}
	if got, want := string(resp.Body), ""; got != want {
		t.Errorf("resp.Body = %q; want %q", got, want)
	}
	if resp.Eof == nil || !*resp.Eof {
		t.Errorf("resp.Eof = %v; want true", resp.Eof)
	}
}

type mockWriteCloser struct {
	bytes.Buffer
	closed bool
}

func (m *mockWriteCloser) Close() error {
	m.closed = true
	return nil
}

func TestStreamToBackend(t *testing.T) {
	relayRequests := 0
	relayTransport := &mockTransport{
		roundTrip: func(req *http.Request) (*http.Response, error) {
			relayRequests++
			if req.Method != http.MethodPost || req.URL.Path != "/server/requeststream" {
				t.Errorf("Relay Req %d: expected POST /server/requeststream, got %s %s", relayRequests, req.Method, req.URL.Path)
			}
			if got := req.URL.Query().Get("id"); got != "15" {
				t.Errorf("Relay Req %d: expected query id=15, got %q", relayRequests, req.URL.RawQuery)
			}
			if got := req.Header.Get("X-Server-Name"); got != "foo" {
				t.Errorf("Relay Req %d: expected header X-Server-Name=foo, got %q", relayRequests, got)
			}
			switch relayRequests {
			case 1:
				return &http.Response{
					StatusCode: http.StatusOK,
					Body:       io.NopCloser(strings.NewReader("streamdata")),
				}, nil
			case 2:
				return &http.Response{
					StatusCode: http.StatusGone,
					Body:       io.NopCloser(strings.NewReader("")),
				}, nil
			default:
				t.Errorf("Unexpected extra request to relay: %s %s", req.Method, req.URL.Path)
				return nil, fmt.Errorf("unexpected request")
			}
		},
	}

	config := DefaultClientConfig()
	config.ServerName = "foo"
	client := NewClient(config)

	relayClient := &http.Client{Transport: relayTransport}
	backendWriter := &mockWriteCloser{}

	client.streamToBackend(relayClient, "15", backendWriter)

	if relayRequests != 2 {
		t.Errorf("Expected 2 requests to relay, got %d", relayRequests)
	}
	if got := backendWriter.String(); got != "streamdata" {
		t.Errorf("Expected backend to receive %q, got %q", "streamdata", got)
	}
	if !backendWriter.closed {
		t.Errorf("Expected backendWriter to be closed")
	}
}

func TestHandleRequestSpanHierarchy(t *testing.T) {
	exporter := tracetest.NewInMemoryExporter()
	tp := sdktrace.NewTracerProvider(
		sdktrace.WithSyncer(exporter),
		sdktrace.WithSampler(sdktrace.ParentBased(sdktrace.NeverSample())),
	)
	t.Cleanup(func() { _ = tp.Shutdown(context.Background()) })

	cfg := DefaultClientConfig()
	cfg.ServerName = "foo"
	cfg.MaxChunkSize = 4
	cfg.BlockSize = 4
	cfg.TracerProvider = tp
	c := NewClient(cfg)

	var postCount int
	relayClient := &http.Client{
		Transport: &mockTransport{
			roundTrip: func(req *http.Request) (*http.Response, error) {
				postCount++
				_, _ = io.ReadAll(req.Body)
				return &http.Response{
					StatusCode: http.StatusOK,
					Body:       io.NopCloser(strings.NewReader("ok")),
				}, nil
			},
		},
	}
	backendClient := &http.Client{
		Transport: &mockTransport{
			roundTrip: func(req *http.Request) (*http.Response, error) {
				return &http.Response{
					StatusCode: http.StatusOK,
					Header:     http.Header{"Content-Type": []string{"application/grpc"}},
					Body:       io.NopCloser(strings.NewReader("chunk1-chunk2-chunk3")),
				}, nil
			},
		},
	}

	const parentTraceID = "4bf92f3577b34da6a3ce929d0e0e4736"
	const parentSpanID = "00f067aa0ba902b7"
	pbreq := &pb.HttpRequest{
		Id:     proto.String("foo:1"),
		Method: proto.String(http.MethodPost),
		Url:    proto.String("http://invalid/pkg.Svc/Stream"),
		Header: []*pb.HttpHeader{
			{Name: proto.String("Content-Type"), Value: proto.String("application/grpc")},
			{Name: proto.String("Traceparent"), Value: proto.String("00-" + parentTraceID + "-" + parentSpanID + "-01")},
		},
	}

	c.handleRequest(t.Context(), relayClient, backendClient, pbreq)
	if err := tp.ForceFlush(t.Context()); err != nil {
		t.Fatalf("ForceFlush() failed: %v", err)
	}
	if postCount < 2 {
		t.Fatalf("expected chunked response (>1 posts), got %d", postCount)
	}

	byName := map[string]tracetest.SpanStub{}
	var forwardSpans int
	for _, sp := range exporter.GetSpans() {
		if sp.Name == "Forwarding response to relay" {
			forwardSpans++
		}
		byName[sp.Name] = sp
	}
	if forwardSpans != 1 {
		t.Fatalf("got %d 'Forwarding response to relay' spans across %d chunks, want 1", forwardSpans, postCount)
	}

	recvSpan, ok := byName["Recv./pkg.Svc/Stream"]
	if !ok {
		t.Fatalf("missing Recv./pkg.Svc/Stream span; got %v", byName)
	}
	if recvSpan.SpanKind != trace.SpanKindServer {
		t.Errorf("Recv span kind = %v, want SpanKindServer", recvSpan.SpanKind)
	}
	if recvSpan.SpanContext.TraceID().String() != parentTraceID || recvSpan.Parent.SpanID().String() != parentSpanID {
		t.Errorf("Recv span trace/parent = (%s, %s), want (%s, %s)",
			recvSpan.SpanContext.TraceID(), recvSpan.Parent.SpanID(), parentTraceID, parentSpanID)
	}

	fwdSpan := byName["Forwarding response to relay"]
	if fwdSpan.Parent.SpanID() != recvSpan.SpanContext.SpanID() {
		t.Errorf("Forwarding response span parent = %s, want Recv span %s (not ended channel span)",
			fwdSpan.Parent.SpanID(), recvSpan.SpanContext.SpanID())
	}
	var gotBytes int64
	for _, a := range fwdSpan.Attributes {
		if a.Key == attribute.Key("relay.bytes") {
			gotBytes = a.Value.AsInt64()
		}
	}
	if gotBytes != int64(len("chunk1-chunk2-chunk3")) {
		t.Errorf("relay.bytes = %d, want %d", gotBytes, len("chunk1-chunk2-chunk3"))
	}
}

func TestClientStartWithClientsEnableTunnel(t *testing.T) {
	tests := []struct {
		name         string
		enableTunnel bool
	}{
		{name: "enabled", enableTunnel: true},
		{name: "disabled", enableTunnel: false},
	}
	for _, tc := range tests {
		t.Run(tc.name, func(t *testing.T) {
			synctest.Test(t, func(t *testing.T) {
				var tunnelDials atomic.Int32
				relay := httptest.NewTestServer(t, http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
					if r.URL.Path == httprelay.TunnelPath {
						tunnelDials.Add(1)
					}
					w.WriteHeader(http.StatusServiceUnavailable)
				}))
				// Client sets the URL of the server.
				relayClient := relay.Client()
				cfg := DefaultClientConfig()
				cfg.EnableTunnel = tc.enableTunnel
				cfg.NumPendingRequests = 0
				cfg.RelayScheme = "http"
				cfg.RelayAddress = strings.TrimPrefix(relay.URL, "http://")

				ctx, cancel := context.WithCancel(t.Context())
				defer cancel()
				done := make(chan struct{})
				go func() {
					defer close(done)
					NewClient(cfg).StartWithClients(ctx, relayClient, &http.Client{})
				}()
				synctest.Wait()
				cancel()
				<-done

				if got := tunnelDials.Load() > 0; got != tc.enableTunnel {
					t.Errorf("StartWithClients(EnableTunnel=%v) dialed tunnel = %v (count=%d), want %v",
						tc.enableTunnel, got, tunnelDials.Load(), tc.enableTunnel)
				}
			})
		})
	}
}
