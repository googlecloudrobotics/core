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
	"bytes"
	"context"
	"errors"
	"fmt"
	"io"
	"net"
	"net/http"
	"net/http/httptest"
	"reflect"
	"slices"
	"strings"
	"sync"
	"testing"
	"testing/synctest"
	"time"

	pb "github.com/googlecloudrobotics/core/src/proto/http-relay"

	hijacktest "github.com/getlantern/httptest"
	"go.opentelemetry.io/otel/attribute"
	"go.opentelemetry.io/otel/codes"
	sdktrace "go.opentelemetry.io/otel/sdk/trace"
	"go.opentelemetry.io/otel/sdk/trace/tracetest"
	"go.opentelemetry.io/otel/trace"
	"google.golang.org/grpc/test/bufconn"
	"google.golang.org/protobuf/proto"
)

func checkResponse(t *testing.T, resp *http.Response, wantStatus int, wantBody string) {
	t.Helper()
	if want, got := wantStatus, resp.StatusCode; want != got {
		t.Errorf("Wrong response code; want %d; got %d", want, got)
	}
	body, err := io.ReadAll(resp.Body)
	if err != nil {
		t.Errorf("Failed to read body stream")
	}
	if want, got := wantBody, string(body); want != got {
		t.Errorf("Wrong body; want %s; got %s", want, got)
	}
}

func TestClientHandler(t *testing.T) {
	req := httptest.NewRequest("GET", "/client/foo/bar?a=b#c", strings.NewReader("body"))
	req.Header.Add("X-Deadline", "now")
	respRecorder := httptest.NewRecorder()
	server := NewServer(Config{})
	server.b.req["foo"] = &backendState{reqChan: make(chan *pb.HttpRequest), lastActivity: time.Now()}
	wg := sync.WaitGroup{}
	wg.Add(1)
	go func() { server.userClientRequest(respRecorder, req); wg.Done() }()
	relayRequest, err := server.b.GetRequest(t.Context(), "foo", "/")
	if err != nil {
		t.Fatalf("Error when getting request: %v", err)
	}

	wantRequest := &pb.HttpRequest{
		Id:     relayRequest.Id,
		Method: proto.String("GET"),
		Host:   proto.String("example.com"),
		Url:    proto.String("http://invalid/bar?a=b#c"),
		Header: []*pb.HttpHeader{{
			Name:  proto.String("X-Deadline"),
			Value: proto.String("now"),
		}},
		Body: []byte("body"),
	}
	// Remove trace headers entry since we cannot assert on their values.
	tempHeader := relayRequest.Header[:0]
	for _, header := range relayRequest.Header {
		if *header.Name != "Traceparent" && !strings.HasPrefix(*header.Name, "X-B3-") {
			tempHeader = append(tempHeader, header)
		}
	}
	relayRequest.Header = tempHeader
	if !proto.Equal(wantRequest, relayRequest) {
		t.Errorf("Wrong encapsulated request; want %s; got '%s'", wantRequest, relayRequest)
	}

	server.b.SendResponse(&pb.HttpResponse{
		Id:         relayRequest.Id,
		StatusCode: proto.Int32(201),
		Header: []*pb.HttpHeader{{
			Name:  proto.String("X-GFE"),
			Value: proto.String("google.com"),
		}},
		Body: []byte("thebody"),
		Trailer: []*pb.HttpHeader{{
			Name:  proto.String("Some-Trailer"),
			Value: proto.String("trailer value"),
		}},
		Eof: proto.Bool(true),
	})

	wg.Wait()
	resp := respRecorder.Result()
	checkResponse(t, resp, 201, "thebody")
	if want, got := 1, len(resp.Header); want != got {
		t.Errorf("Wrong # of headers; want %d; got %d", want, got)
	}
	if want, got := "google.com", resp.Header.Get("X-GFE"); want != got {
		t.Errorf("Wrong header value; want %s; got %s", want, got)
	}
	if want, got := 1, len(resp.Trailer); want != got {
		t.Errorf("Wrong # of trailers; want %d; got %d", want, got)
	}
	if want, got := "trailer value", resp.Trailer.Get("Some-Trailer"); want != got {
		t.Errorf("Wrong trailer value; want %s; got %s", want, got)
	}
}

func TestClientHandlerWithChunkedResponse(t *testing.T) {
	req := httptest.NewRequest("GET", "/client/foo/bar?a=b#c", strings.NewReader("body"))
	req.Header.Add("X-Deadline", "now")
	respRecorder := httptest.NewRecorder()
	server := NewServer(Config{})
	server.b.req["foo"] = &backendState{reqChan: make(chan *pb.HttpRequest), lastActivity: time.Now()}
	wg := sync.WaitGroup{}
	wg.Add(1)
	go func() { server.userClientRequest(respRecorder, req); wg.Done() }()
	relayRequest, err := server.b.GetRequest(t.Context(), "foo", "/")
	if err != nil {
		t.Fatalf("Error when getting request: %v", err)
	}

	wantRequest := &pb.HttpRequest{
		Id:     relayRequest.Id,
		Method: proto.String("GET"),
		Host:   proto.String("example.com"),
		Url:    proto.String("http://invalid/bar?a=b#c"),
		Header: []*pb.HttpHeader{{
			Name:  proto.String("X-Deadline"),
			Value: proto.String("now"),
		}},
		Body: []byte("body"),
	}
	// Remove trace headers entry since we cannot assert on their values.
	tempHeader := relayRequest.Header[:0]
	for _, header := range relayRequest.Header {
		if *header.Name != "Traceparent" && !strings.HasPrefix(*header.Name, "X-B3-") {
			tempHeader = append(tempHeader, header)
		}
	}
	relayRequest.Header = tempHeader
	if !proto.Equal(wantRequest, relayRequest) {
		t.Errorf("Wrong encapsulated request; want %s; got '%s'", wantRequest, relayRequest)
	}

	server.b.SendResponse(&pb.HttpResponse{
		Id:         relayRequest.Id,
		StatusCode: proto.Int32(201),
		Header: []*pb.HttpHeader{{
			Name:  proto.String("X-GFE"),
			Value: proto.String("google.com"),
		}},
		Body: []byte("the"),
	})

	server.b.SendResponse(&pb.HttpResponse{
		Id:   relayRequest.Id,
		Body: []byte("body"),
		Trailer: []*pb.HttpHeader{{
			Name:  proto.String("Some-Trailer"),
			Value: proto.String("trailer value"),
		}},
		Eof: proto.Bool(true),
	})

	wg.Wait()
	resp := respRecorder.Result()
	checkResponse(t, resp, 201, "thebody")
	if want, got := 1, len(resp.Header); want != got {
		t.Errorf("Wrong # of headers; want %d; got %d", want, got)
	}
	if want, got := "google.com", resp.Header.Get("X-GFE"); want != got {
		t.Errorf("Wrong header value; want %s; got %s", want, got)
	}
	if want, got := 1, len(resp.Trailer); want != got {
		t.Errorf("Wrong # of trailers; want %d; got %d", want, got)
	}
	if want, got := "trailer value", resp.Trailer.Get("Some-Trailer"); want != got {
		t.Errorf("Wrong trailer value; want %s; got %s", want, got)
	}
}

func TestClientHandlerDeduplicatesTrailersAcrossChunks(t *testing.T) {
	req := httptest.NewRequest("POST", "/client/foo/grpc.Service/Method", strings.NewReader("body"))
	respRecorder := httptest.NewRecorder()
	server := NewServer(Config{})
	server.b.req["foo"] = &backendState{reqChan: make(chan *pb.HttpRequest), lastActivity: time.Now()}
	var wg sync.WaitGroup
	wg.Add(1)
	go func() {
		defer wg.Done()
		server.userClientRequest(respRecorder, req)
	}()
	relayRequest, err := server.b.GetRequest(t.Context(), "foo", "/")
	if err != nil {
		t.Fatalf("Error when getting request: %v", err)
	}

	server.b.SendResponse(&pb.HttpResponse{
		Id:         relayRequest.Id,
		StatusCode: proto.Int32(200),
		Header: []*pb.HttpHeader{
			{
				Name:  proto.String("Grpc-Status"),
				Value: proto.String("0"),
			},
			{
				Name:  proto.String("Grpc-Message"),
				Value: proto.String("ok"),
			},
		},
		Body: []byte("chunk1-"),
		Trailer: []*pb.HttpHeader{{
			Name:  proto.String("Grpc-Status"),
			Value: proto.String("0"),
		}},
	})

	server.b.SendResponse(&pb.HttpResponse{
		Id:   relayRequest.Id,
		Body: []byte("chunk2"),
		Trailer: []*pb.HttpHeader{
			{
				Name:  proto.String("Grpc-Status"),
				Value: proto.String("0"),
			},
			{
				Name:  proto.String("Grpc-Message"),
				Value: proto.String("ok"),
			},
			{
				Name:  proto.String("X-Multi"),
				Value: proto.String("v1"),
			},
			{
				Name:  proto.String("X-Multi"),
				Value: proto.String("v2"),
			},
		},
		Eof: proto.Bool(true),
	})

	wg.Wait()
	resp := respRecorder.Result()
	checkResponse(t, resp, 200, "chunk1-chunk2")
	if got, want := resp.Trailer.Values("Grpc-Status"), []string{"0"}; !slices.Equal(got, want) {
		t.Errorf("resp.Trailer.Values(%q) = %q, want %q", "Grpc-Status", got, want)
	}
	if got, want := resp.Trailer.Values("Grpc-Message"), []string{"ok"}; !slices.Equal(got, want) {
		t.Errorf("resp.Trailer.Values(%q) = %q, want %q", "Grpc-Message", got, want)
	}
	if got, want := resp.Trailer.Values("X-Multi"), []string{"v1", "v2"}; !slices.Equal(got, want) {
		t.Errorf("resp.Trailer.Values(%q) = %q, want %q", "X-Multi", got, want)
	}
}

func TestClientHandlerWithChunkedRequest(t *testing.T) {
	pr, pw := io.Pipe()
	req := httptest.NewRequest("POST", "/client/foo/upload", pr)
	respRecorder := httptest.NewRecorder()
	server := NewServer(Config{})
	server.b.req["foo"] = &backendState{reqChan: make(chan *pb.HttpRequest), lastActivity: time.Now()}

	wg := sync.WaitGroup{}
	wg.Add(1)
	go func() {
		defer wg.Done()
		server.userClientRequest(respRecorder, req)
	}()

	// Concurrently write chunks into the pipe
	go func() {
		pw.Write([]byte("chunk1-"))
		pw.Write([]byte("chunk2-"))
		pw.Write([]byte("chunk3"))
		pw.Close()
	}()

	relayRequest, err := server.b.GetRequest(t.Context(), "foo", "/")
	if err != nil {
		t.Fatalf("Error when getting request: %v", err)
	}

	if got, want := string(relayRequest.Body), "chunk1-chunk2-chunk3"; got != want {
		t.Errorf("Wrong request body; got %q; want %q", got, want)
	}

	server.b.SendResponse(&pb.HttpResponse{
		Id:         relayRequest.Id,
		StatusCode: proto.Int32(200),
		Body:       []byte("ok"),
		Eof:        proto.Bool(true),
	})

	wg.Wait()
	resp := respRecorder.Result()
	checkResponse(t, resp, 200, "ok")
}

func TestHeaderMarshaling(t *testing.T) {
	h := http.Header{}
	h.Add("X-Test", "value1")
	h.Add("X-Test", "value2")
	h.Add("Y-Test", "value3")

	marshaled := marshalHeader(&h)
	if len(marshaled) != 3 {
		t.Errorf("Expected 3 marshaled headers, got %d", len(marshaled))
	}

	w := httptest.NewRecorder()
	unmarshalHeader(w, marshaled)

	if got := w.Header().Values("X-Test"); len(got) != 2 || got[0] != "value1" || got[1] != "value2" {
		t.Errorf("X-Test header unmarshaled incorrectly: %v", got)
	}
	if got := w.Header().Get("Y-Test"); got != "value3" {
		t.Errorf("Y-Test header unmarshaled incorrectly: %s", got)
	}
}

func TestExtractBackendNameAndPath(t *testing.T) {
	tests := []struct {
		desc        string
		path        string
		headers     map[string]string
		wantBackend string
		wantPath    string
		wantErr     error
	}{
		{
			desc:        "client prefix with backend and path",
			path:        "/client/my-backend/foo/bar",
			wantBackend: "my-backend",
			wantPath:    "/foo/bar",
		},
		{
			desc:        "client prefix with backend and no path",
			path:        "/client/my-backend",
			wantBackend: "my-backend",
			wantPath:    "/",
		},
		{
			desc:        "client prefix with backend and trailing slash",
			path:        "/client/my-backend/",
			wantBackend: "my-backend",
			wantPath:    "/",
		},
		{
			desc:    "client prefix missing backend",
			path:    "/client/",
			wantErr: ErrRequestPathTooShort,
		},
		{
			desc:        "grpc request with header",
			path:        "/my.Service/Method",
			headers:     map[string]string{"X-Server-Name": "my-backend"},
			wantBackend: "my-backend",
			wantPath:    "/my.Service/Method",
		},
		{
			desc:    "grpc request missing header",
			path:    "/my.Service/Method",
			wantErr: ErrMissingServerNameHeader,
		},
	}

	for _, tc := range tests {
		t.Run(tc.desc, func(t *testing.T) {
			req := httptest.NewRequest("GET", tc.path, nil)
			for k, v := range tc.headers {
				req.Header.Set(k, v)
			}

			backend, path, err := extractBackendNameAndPath(req)
			if tc.wantErr != nil {
				if !errors.Is(err, tc.wantErr) {
					t.Errorf("Expected error %v, got %v", tc.wantErr, err)
				}
				return
			}
			if err != nil {
				t.Fatalf("Unexpected error: %v", err)
			}
			if backend != tc.wantBackend {
				t.Errorf("Expected backend %q, got %q", tc.wantBackend, backend)
			}
			if path != tc.wantPath {
				t.Errorf("Expected path %q, got %q", tc.wantPath, path)
			}
		})
	}
}

func TestClientBadRequest(t *testing.T) {
	tests := []struct {
		desc     string
		req      *http.Request
		wantCode int
		wantMsg  string
	}{
		{
			desc:     "url-path misses the backend name and path",
			req:      httptest.NewRequest("GET", "/client/", strings.NewReader("body")),
			wantCode: 400,
			wantMsg:  "request path too short:",
		},
		{
			desc:     "url-path misses the backend header",
			req:      httptest.NewRequest("GET", "/", strings.NewReader("body")),
			wantCode: 400,
			wantMsg:  "missing required header:",
		},
	}

	for _, tc := range tests {
		t.Run(tc.desc, func(t *testing.T) {
			respRecorder := httptest.NewRecorder()
			server := NewServer(Config{})
			wg := sync.WaitGroup{}
			wg.Add(1)
			go func() { server.userClientRequest(respRecorder, tc.req); wg.Done() }()
			wg.Wait()

			resp := respRecorder.Result()
			if got := resp.StatusCode; tc.wantCode != got {
				t.Errorf("Wrong response code; want %d; got %d", tc.wantCode, got)
			}
			if tc.wantMsg != "" {
				body, err := io.ReadAll(resp.Body)
				if err != nil {
					t.Errorf("Failed to read body stream: %v", err)
				}
				if !strings.Contains(string(body), tc.wantMsg) {
					t.Errorf("Wrong response body; want %q; got %q", tc.wantMsg, body)
				}
			}
		})
	}
}

func nonRepeatingByteArray(n int) []byte {
	result := make([]byte, 0, n)
	i := 0
	for len(result) < n {
		result = append(result, []byte(fmt.Sprintf("%8d", i))...)
		i += 1
	}
	return result
}

func TestRequestStreamHandler(t *testing.T) {
	blockSize := 64
	wantRequestStream := nonRepeatingByteArray(3 * blockSize)

	// In a background goroutine, run a client request with post-request data
	// in the request stream.
	req := httptest.NewRequest("GET", "/client/foo/bar?a=b#c", strings.NewReader("body"))
	req.Header.Add("X-Deadline", "now")
	respRecorder := hijacktest.NewRecorder(wantRequestStream)
	server := NewServer(Config{BlockSize: blockSize})
	server.b.req["foo"] = &backendState{reqChan: make(chan *pb.HttpRequest), lastActivity: time.Now()}
	wg := sync.WaitGroup{}
	wg.Add(1)
	go func() { server.userClientRequest(respRecorder, req); wg.Done() }()

	// Simulate a 101 Switching Protocols response from the backend.
	relayRequest, err := server.b.GetRequest(t.Context(), "foo", "/")
	if err != nil {
		t.Fatalf("Error when getting request: %v", err)
	}
	server.b.SendResponse(&pb.HttpResponse{
		Id:         relayRequest.Id,
		StatusCode: proto.Int32(101),
		Header: []*pb.HttpHeader{{
			Name:  proto.String("Upgrade"),
			Value: proto.String("SPDY/3.1"),
		}},
		Body: []byte("the"),
	})

	// Get the data from the request stream and check its contents.
	gotRequestStream := []byte{}
	for len(gotRequestStream) < len(wantRequestStream) {
		reqstreamRecorder := httptest.NewRecorder()
		streamreq := httptest.NewRequest("POST", "/server/requeststream?id="+*relayRequest.Id, nil)
		server.serverRequestStream(reqstreamRecorder, streamreq)
		switch sc := reqstreamRecorder.Result().StatusCode; sc {
		case http.StatusOK:
			gotRequestStream = append(gotRequestStream, reqstreamRecorder.Body.Bytes()...)
		case http.StatusGone:
			break
		default:
			t.Errorf("POST /server/requeststream returned unexpected status %d, want %d or %d", sc, http.StatusOK, http.StatusGone)
		}
	}
	if !bytes.Equal(wantRequestStream, gotRequestStream) {
		t.Errorf("POST /server/requeststream returned unexpected data, got:\n%s\nwant:\n%s", gotRequestStream, wantRequestStream)
	}

	// Terminate the client request and verify the response.
	server.b.SendResponse(&pb.HttpResponse{
		Id:   relayRequest.Id,
		Body: []byte("body"),
		Eof:  proto.Bool(true),
	})
	wg.Wait()
	checkResponse(t, respRecorder.Result(), 101, "thebody")
}

func TestServerRequestResponseHandler(t *testing.T) {
	backendReq := &pb.HttpRequest{
		Id:     proto.String("15"),
		Method: proto.String("GET"),
		Url:    proto.String("http://invalid/my/url"),
		Header: []*pb.HttpHeader{{
			Name:  proto.String("X-GFE"),
			Value: proto.String("google.com"),
		}},
		Body: []byte("thebody"),
	}

	backendResp := &pb.HttpResponse{
		Id:         backendReq.Id,
		StatusCode: proto.Int32(201),
		Header: []*pb.HttpHeader{{
			Name:  proto.String("X-GFE"),
			Value: proto.String("google.com"),
		}},
		Body: []byte("thebody"),
		Eof:  proto.Bool(true),
	}
	backendRespBody, err := proto.Marshal(backendResp)
	if err != nil {
		t.Errorf("Failed to marshal test response: %v", err)
	}

	req := httptest.NewRequest("GET", "/server/request?server=b", strings.NewReader(""))
	resp := httptest.NewRequest("POST", "/server/response", bytes.NewReader(backendRespBody))
	reqRecorder := httptest.NewRecorder()
	respRecorder := httptest.NewRecorder()
	server := NewServer(Config{})
	// Create the request channel before starting the handler goroutine to avoid
	// racing with broker.GetRequest and to prevent 503 for unknown clients.
	server.b.req["b"] = &backendState{reqChan: make(chan *pb.HttpRequest), lastActivity: time.Now()}
	wg := sync.WaitGroup{}
	wg.Add(1)
	go func() {
		server.serverRequest(reqRecorder, req)
		server.serverResponse(respRecorder, resp)
		wg.Done()
	}()

	serverRespChan, err := server.b.RelayRequest("b", backendReq)
	if err != nil {
		t.Fatalf("Got relay request error: %v", err)
	}
	serverResp := <-serverRespChan
	wg.Wait()

	if want, got := 200, reqRecorder.Result().StatusCode; want != got {
		t.Errorf("Wrong response code; want %d; got %d", want, got)
	}
	body, err := io.ReadAll(reqRecorder.Result().Body)
	if err != nil {
		t.Errorf("Failed to read body stream: %v", err)
	}
	if !strings.Contains(string(body), "/my/url") {
		t.Errorf("Serialize request didn't contain URL: %s", string(body))
	}
	if !strings.Contains(string(body), "X-GFE") {
		t.Errorf("Serialize request didn't contain header: %s", string(body))
	}

	if want, got := 200, respRecorder.Result().StatusCode; want != got {
		t.Errorf("Wrong response code; want %d; got %d", want, got)
	}

	if !proto.Equal(serverResp, backendResp) {
		t.Errorf("Encapsulated response was garbled; want %s; got %s", backendResp, serverResp)
	}
}

func TestServerResponseHandlerWithInvalidRequestID(t *testing.T) {
	backendResp := &pb.HttpResponse{
		Id:         proto.String("not found"),
		StatusCode: proto.Int32(201),
		Header: []*pb.HttpHeader{{
			Name:  proto.String("X-GFE"),
			Value: proto.String("google.com"),
		}},
		Body: []byte("thebody"),
		Eof:  proto.Bool(true),
	}
	backendRespBody, err := proto.Marshal(backendResp)
	if err != nil {
		t.Errorf("Failed to marshal test response: %v", err)
	}

	resp := httptest.NewRequest("POST", "/server/response", bytes.NewReader(backendRespBody))
	respRecorder := httptest.NewRecorder()
	server := NewServer(Config{})
	server.serverResponse(respRecorder, resp)

	if want, got := http.StatusBadRequest, respRecorder.Result().StatusCode; want != got {
		t.Errorf("serverResponse() gave wrong status code; want %d; got %d", want, got)
	}
}

// Test that a user client request to a backend that has not been seen before
// immediately returns 503 Service Unavailable.
func TestRequestToUnknownBackendResponse503(t *testing.T) {
	req := httptest.NewRequest("GET", "/client/test/path", bytes.NewReader([]byte{}))
	respRecorder := httptest.NewRecorder()
	server := NewServer(Config{})
	server.userClientRequest(respRecorder, req)
	if respRecorder.Code != http.StatusServiceUnavailable {
		t.Errorf("Expected status 503, got %d", respRecorder.Code)
	}
	body, err := io.ReadAll(respRecorder.Body)
	if err != nil {
		t.Fatal(err)
	}
	expected := []byte("cannot reach the client \"test\"")
	if !bytes.HasPrefix(body, expected) {
		t.Errorf("Unexpected body prefix\nWant: %s\nGot: %s", expected, body)
	}
	if respRecorder.Header().Get("X-CLOUDROBOTICS-HTTP-RELAY") == "" {
		t.Error("Missing X-CLOUDROBOTICS-HTTP-RELAY header")
	}
}

func BenchmarkCreateId(b *testing.B) {
	for b.Loop() {
		createId()
	}
}

func TestHealthHandler(t *testing.T) {
	server := NewServer(Config{})
	req := httptest.NewRequest("GET", "/healthz", nil)
	w := httptest.NewRecorder()
	server.health(w, req)

	resp := w.Result()
	if resp.StatusCode != http.StatusOK {
		t.Errorf("Expected status OK, got %v", resp.Status)
	}
	body, _ := io.ReadAll(resp.Body)
	if string(body) != "ok" {
		t.Errorf("Expected body 'ok', got %q", string(body))
	}
}

func TestServerRequestStreamErrors(t *testing.T) {
	server := NewServer(Config{})

	t.Run("missing id", func(t *testing.T) {
		req := httptest.NewRequest("GET", "/server/requeststream", nil)
		w := httptest.NewRecorder()
		server.serverRequestStream(w, req)
		if w.Code != http.StatusBadRequest {
			t.Errorf("Expected status 400, got %d", w.Code)
		}
	})

	t.Run("unknown id", func(t *testing.T) {
		req := httptest.NewRequest("GET", "/server/requeststream?id=unknown", nil)
		w := httptest.NewRecorder()
		server.serverRequestStream(w, req)
		if w.Code != http.StatusGone {
			t.Errorf("Expected status 410, got %d", w.Code)
		}
	})
}

func TestServerResponseInvalidBody(t *testing.T) {
	server := NewServer(Config{})
	req := httptest.NewRequest("POST", "/server/response", strings.NewReader("invalid proto"))
	w := httptest.NewRecorder()
	server.serverResponse(w, req)
	if w.Code != http.StatusBadRequest {
		t.Errorf("Expected status 400, got %d", w.Code)
	}
}

func TestServerRequestMissingServer(t *testing.T) {
	server := NewServer(Config{})
	req := httptest.NewRequest("GET", "/server/request", nil)
	w := httptest.NewRecorder()
	server.serverRequest(w, req)
	if w.Code != http.StatusBadRequest {
		t.Errorf("Expected status 400, got %d", w.Code)
	}
}

func TestServerRequestWithHeader(t *testing.T) {
	backendReq := &pb.HttpRequest{
		Id:     proto.String("b:1234"),
		Method: proto.String("GET"),
		Url:    proto.String("/my/url"),
	}

	req := httptest.NewRequest("GET", "/server/request", nil)
	req.Header.Set("X-Server-Name", "b")
	w := httptest.NewRecorder()
	server := NewServer(Config{})
	server.b.req["b"] = &backendState{reqChan: make(chan *pb.HttpRequest, 1), lastActivity: time.Now()}
	server.b.req["b"].reqChan <- backendReq

	server.serverRequest(w, req)

	if w.Code != http.StatusOK {
		t.Fatalf("Expected status 200, got %d (body=%q)", w.Code, w.Body.String())
	}
	got := &pb.HttpRequest{}
	if err := proto.Unmarshal(w.Body.Bytes(), got); err != nil {
		t.Fatalf("Failed to unmarshal response: %v", err)
	}
	if got.GetId() != "b:1234" {
		t.Errorf("got request ID %q, want %q", got.GetId(), "b:1234")
	}
}

func TestNewServerConfig(t *testing.T) {
	t.Run("default config", func(t *testing.T) {
		s := NewServer(Config{})
		if s.conf.Port != 0 {
			t.Errorf("Expected port 0, got %d", s.conf.Port)
		}
		if s.conf.BlockSize != DefaultBlockSize {
			t.Errorf("Expected BlockSize %d, got %d", DefaultBlockSize, s.conf.BlockSize)
		}
		if s.conf.InactiveRequestTimeout != DefaultInactiveRequestTimeout {
			t.Errorf("Expected InactiveRequestTimeout %v, got %v", DefaultInactiveRequestTimeout, s.conf.InactiveRequestTimeout)
		}
	})

	t.Run("custom config", func(t *testing.T) {
		conf := Config{
			Port:                   8080,
			BlockSize:              1024,
			InactiveRequestTimeout: 10 * time.Second,
		}
		s := NewServer(conf)
		if s.conf.Port != 8080 {
			t.Errorf("Expected port 8080, got %d", s.conf.Port)
		}
		if s.conf.BlockSize != 1024 {
			t.Errorf("Expected BlockSize 1024, got %d", s.conf.BlockSize)
		}
		if s.conf.InactiveRequestTimeout != 10*time.Second {
			t.Errorf("Expected InactiveRequestTimeout 10s, got %v", s.conf.InactiveRequestTimeout)
		}
	})

	t.Run("port -1", func(t *testing.T) {
		s := NewServer(Config{Port: -1})
		if s.conf.Port != DefaultPort {
			t.Errorf("Expected port %d, got %d", DefaultPort, s.conf.Port)
		}
	})
}

func TestTrailers(t *testing.T) {
	tests := []struct {
		name string
		resp *pb.HttpResponse
		want http.Header
	}{
		{
			name: "Regular trailers",
			resp: &pb.HttpResponse{
				StatusCode: proto.Int32(200),
				Body:       []byte("body"),
				Trailer: []*pb.HttpHeader{{
					Name:  proto.String("X-Trailer"),
					Value: proto.String("value"),
				}},
				Eof: proto.Bool(true),
			},
			want: http.Header{"X-Trailer": []string{"value"}},
		},
		{
			name: "Grpc headers as trailers",
			resp: &pb.HttpResponse{
				StatusCode: proto.Int32(200),
				Header: []*pb.HttpHeader{{
					Name:  proto.String("Grpc-Status"),
					Value: proto.String("0"),
				}},
				Body: []byte("body"),
				Eof:  proto.Bool(true),
			},
			want: http.Header{"Grpc-Status": []string{"0"}},
		},
	}

	for _, tt := range tests {
		t.Run(tt.name, func(t *testing.T) {
			req := httptest.NewRequest("GET", "/client/foo/", nil)
			respRecorder := httptest.NewRecorder()
			server := NewServer(Config{})
			server.b.req["foo"] = &backendState{reqChan: make(chan *pb.HttpRequest), lastActivity: time.Now()}
			wg := sync.WaitGroup{}
			wg.Add(1)
			go func() {
				defer wg.Done()
				server.userClientRequest(respRecorder, req)
			}()

			relayRequest, err := server.b.GetRequest(t.Context(), "foo", "/")
			if err != nil {
				t.Fatalf("Failed to get request: %v", err)
			}

			tt.resp.Id = relayRequest.Id
			server.b.SendResponse(tt.resp)

			wg.Wait()
			resp := respRecorder.Result()
			for k, wantValues := range tt.want {
				gotValues := resp.Trailer.Values(k)
				if !reflect.DeepEqual(gotValues, []string(wantValues)) {
					t.Errorf("Trailer %s = %v, want %v", k, gotValues, wantValues)
				}
			}
		})
	}
}

func TestResponseFilterChunking(t *testing.T) {
	server := NewServer(Config{})
	backendCtx := backendContext{ServerName: "test"}
	in := make(chan *pb.HttpResponse, 2)
	in <- &pb.HttpResponse{StatusCode: proto.Int32(200), Body: []byte("chunk1")}
	in <- &pb.HttpResponse{Body: []byte("chunk2")}
	close(in)

	_, status, chunks := server.responseFilter(backendCtx, in)
	if status != 200 {
		t.Errorf("Expected status 200, got %d", status)
	}

	c1 := <-chunks
	if string(c1.Body) != "chunk1" {
		t.Errorf("Expected chunk1, got %q", string(c1.Body))
	}
	c2 := <-chunks
	if string(c2.Body) != "chunk2" {
		t.Errorf("Expected chunk2, got %q", string(c2.Body))
	}

	_, more := <-chunks
	if more {
		t.Error("Expected chunks channel to be closed")
	}
}

func TestH2CPerStreamTracing(t *testing.T) {
	exporter := tracetest.NewInMemoryExporter()
	tp := sdktrace.NewTracerProvider(
		sdktrace.WithSyncer(exporter),
		sdktrace.WithSampler(sdktrace.ParentBased(sdktrace.NeverSample())),
	)
	t.Cleanup(func() { _ = tp.Shutdown(context.Background()) })

	ln, err := net.Listen("tcp", "127.0.0.1:0")
	if err != nil {
		t.Fatalf("net.Listen() failed: %v", err)
	}
	s := NewServer(Config{TracerProvider: tp})
	s.b.req["robot"] = &backendState{reqChan: make(chan *pb.HttpRequest), lastActivity: time.Now()}

	ctx, cancel := context.WithCancel(t.Context())
	var srvWG sync.WaitGroup
	srvWG.Go(func() { s.StartOnListener(ctx, ln) })
	t.Cleanup(func() {
		cancel()
		srvWG.Wait()
	})

	// Answer two relayed requests from the broker in the background.
	relayed := make(chan *pb.HttpRequest, 2)
	go func() {
		for range 2 {
			req, err := s.b.GetRequest(ctx, "robot", "/")
			if err != nil {
				return
			}
			relayed <- req
			_ = s.b.SendResponse(&pb.HttpResponse{
				Id:         req.Id,
				StatusCode: proto.Int32(http.StatusOK),
				Body:       []byte("ok"),
				Eof:        proto.Bool(true),
			})
		}
	}()

	h2cProtocols := new(http.Protocols)
	h2cProtocols.SetUnencryptedHTTP2(true)
	httpClient := &http.Client{
		Transport: &http.Transport{
			Protocols:       h2cProtocols,
			MaxConnsPerHost: 1,
		},
	}
	t.Cleanup(httpClient.CloseIdleConnections)

	traceIDs := []string{
		"11111111111111111111111111111111",
		"22222222222222222222222222222222",
	}
	parentSpanIDs := []string{
		"aaaaaaaaaaaaaaaa",
		"bbbbbbbbbbbbbbbb",
	}

	for i, tid := range traceIDs {
		req, err := http.NewRequestWithContext(ctx, http.MethodPost,
			fmt.Sprintf("http://%s/pkg.Svc/Method%d", ln.Addr().String(), i),
			strings.NewReader("payload"))
		if err != nil {
			t.Fatalf("http.NewRequestWithContext() failed: %v", err)
		}
		req.Header.Set("X-Server-Name", "robot")
		req.Header.Set("Content-Type", "application/grpc")
		req.Header.Set("traceparent", fmt.Sprintf("00-%s-%s-01", tid, parentSpanIDs[i]))

		resp, err := httpClient.Do(req)
		if err != nil {
			t.Fatalf("request %d failed: %v", i, err)
		}
		_, _ = io.ReadAll(resp.Body)
		resp.Body.Close()
		if resp.ProtoMajor != 2 {
			t.Fatalf("request %d used HTTP/%d.%d, want HTTP/2", i, resp.ProtoMajor, resp.ProtoMinor)
		}

		backendReq := <-relayed
		var gotTraceparent string
		for _, h := range backendReq.Header {
			if strings.EqualFold(h.GetName(), "traceparent") {
				gotTraceparent = h.GetValue()
			}
		}
		wantPrefix := fmt.Sprintf("00-%s-", tid)
		if !strings.HasPrefix(gotTraceparent, wantPrefix) || !strings.HasSuffix(gotTraceparent, "-01") {
			t.Errorf("request %d forwarded traceparent = %q, want prefix %q and sampled flag -01", i, gotTraceparent, wantPrefix)
		}
	}

	if err := tp.ForceFlush(t.Context()); err != nil {
		t.Fatalf("tp.ForceFlush() failed: %v", err)
	}

	spans := exporter.GetSpans()
	seenTrace := map[string]bool{}
	for _, sp := range spans {
		if sp.Name == "*" {
			t.Errorf("unexpected HTTP/2 preface span %q recorded", sp.Name)
		}
		if sp.Name == "/pkg.Svc/Method0" || sp.Name == "/pkg.Svc/Method1" {
			tid := sp.SpanContext.TraceID().String()
			seenTrace[tid] = true
			if sp.SpanKind != trace.SpanKindServer {
				t.Errorf("span %q kind = %v, want SpanKindServer", sp.Name, sp.SpanKind)
			}
			idx := 0
			if sp.Name == "/pkg.Svc/Method1" {
				idx = 1
			}
			if sp.Parent.SpanID().String() != parentSpanIDs[idx] {
				t.Errorf("span %q parent = %s, want %s", sp.Name, sp.Parent.SpanID(), parentSpanIDs[idx])
			}
		}
	}
	for _, tid := range traceIDs {
		if !seenTrace[tid] {
			t.Errorf("missing server span for trace ID %s (recorded spans: %d)", tid, len(spans))
		}
	}
}

func TestUnknownServerPathReturnsNotFound(t *testing.T) {
	tests := []struct {
		name         string
		enableTunnel bool
		path         string
	}{
		{name: "unknown_with_tunnel_disabled", enableTunnel: false, path: "/server/unknown"},
		{name: "unknown_with_tunnel_enabled", enableTunnel: true, path: "/server/unknown"},
		{name: "server_root", enableTunnel: true, path: "/server/"},
	}
	for _, tc := range tests {
		t.Run(tc.name, func(t *testing.T) {
			s := NewServer(Config{EnableTunnel: tc.enableTunnel})
			req := httptest.NewRequestWithContext(t.Context(), http.MethodGet, tc.path, nil)
			req.Header.Set(serverNameHeader, "bot")
			rw := httptest.NewRecorder()
			s.Handler().ServeHTTP(rw, req)
			if rw.Code != http.StatusNotFound {
				t.Errorf("GET %s (enableTunnel=%v) with %s = %d, want %d", tc.path, tc.enableTunnel, serverNameHeader, rw.Code, http.StatusNotFound)
			}
		})
	}
}

func TestShouldTraceRequest(t *testing.T) {
	tests := []struct {
		path string
		want bool
	}{
		{"/healthz", false},
		{"/readyz", false},
		{"/metrics", false},
		{"/server/request", false},
		{"/server/requeststream", false},
		{"/server/response", false},
		{"/server/ws", false},
		{"/server/unknown", false},
		{"/client/robot/api/v1/pods", true},
		{"/pkg.Service/Method", true},
	}
	for _, tc := range tests {
		req := httptest.NewRequest(http.MethodGet, tc.path, nil)
		if got := shouldTraceRequest(req); got != tc.want {
			t.Errorf("shouldTraceRequest(%q) = %v, want %v", tc.path, got, tc.want)
		}
	}
}

func TestGRPCErrorSetsSpanStatus(t *testing.T) {
	exporter := tracetest.NewInMemoryExporter()
	tp := sdktrace.NewTracerProvider(
		sdktrace.WithSyncer(exporter),
		sdktrace.WithSampler(sdktrace.AlwaysSample()),
	)
	t.Cleanup(func() { _ = tp.Shutdown(context.Background()) })

	s := NewServer(Config{TracerProvider: tp})
	s.b.req["robot"] = &backendState{reqChan: make(chan *pb.HttpRequest), lastActivity: time.Now()}

	req := httptest.NewRequest(http.MethodPost, "/pkg.Svc/Fail", strings.NewReader("payload"))
	req.Header.Set("X-Server-Name", "robot")
	req.Header.Set("Content-Type", "application/grpc")
	rec := httptest.NewRecorder()

	var wg sync.WaitGroup
	wg.Go(func() { s.Handler().ServeHTTP(rec, req) })

	relayReq, err := s.b.GetRequest(t.Context(), "robot", "/")
	if err != nil {
		t.Fatalf("GetRequest() failed: %v", err)
	}
	_ = s.b.SendResponse(&pb.HttpResponse{
		Id:         relayReq.Id,
		StatusCode: proto.Int32(http.StatusOK),
		Header: []*pb.HttpHeader{
			{Name: proto.String("Content-Type"), Value: proto.String("application/grpc")},
			{Name: proto.String("Grpc-Status"), Value: proto.String("12")},
			{Name: proto.String("Grpc-Message"), Value: proto.String("method%20unimplemented")},
		},
		Eof: proto.Bool(true),
	})
	wg.Wait()

	if err := tp.ForceFlush(t.Context()); err != nil {
		t.Fatalf("ForceFlush() failed: %v", err)
	}

	wantSpans := map[string]bool{
		"/pkg.Svc/Fail": false,
		"Received user client request /pkg.Svc/Fail": false,
	}
	for _, sp := range exporter.GetSpans() {
		if _, tracked := wantSpans[sp.Name]; !tracked {
			continue
		}
		wantSpans[sp.Name] = true
		if sp.Status.Code != codes.Error || sp.Status.Description != "method unimplemented" {
			t.Errorf("span %q status = (%v, %q), want (Error, %q)", sp.Name, sp.Status.Code, sp.Status.Description, "method unimplemented")
		}
		var gotCode int64 = -1
		for _, a := range sp.Attributes {
			if a.Key == attribute.Key("rpc.grpc.status_code") {
				gotCode = a.Value.AsInt64()
			}
		}
		if gotCode != 12 {
			t.Errorf("span %q rpc.grpc.status_code = %d, want 12", sp.Name, gotCode)
		}
	}
	for name, seen := range wantSpans {
		if !seen {
			t.Errorf("expected span %q to be recorded", name)
		}
	}
}

func TestServerNameSpanAttribute(t *testing.T) {
	tests := []struct {
		name       string
		path       string
		headerName string
		headerVal  string
		wantServer string
	}{
		{
			name:       "http client path",
			path:       "/client/robot-http/api/v1/nodes",
			wantServer: "robot-http",
		},
		{
			name:       "grpc X-Server-Name header",
			path:       "/pkg.Svc/Method",
			headerName: "X-Server-Name",
			headerVal:  "robot-grpc",
			wantServer: "robot-grpc",
		},
	}

	for _, tc := range tests {
		t.Run(tc.name, func(t *testing.T) {
			exporter := tracetest.NewInMemoryExporter()
			tp := sdktrace.NewTracerProvider(
				sdktrace.WithSyncer(exporter),
				sdktrace.WithSampler(sdktrace.AlwaysSample()),
			)
			t.Cleanup(func() { _ = tp.Shutdown(context.Background()) })

			s := NewServer(Config{TracerProvider: tp})
			s.b.req[tc.wantServer] = &backendState{reqChan: make(chan *pb.HttpRequest), lastActivity: time.Now()}

			req := httptest.NewRequest(http.MethodPost, tc.path, strings.NewReader("payload"))
			if tc.headerName != "" {
				req.Header.Set(tc.headerName, tc.headerVal)
			}
			rec := httptest.NewRecorder()

			var wg sync.WaitGroup
			wg.Go(func() { s.Handler().ServeHTTP(rec, req) })

			relayReq, err := s.b.GetRequest(t.Context(), tc.wantServer, "/")
			if err != nil {
				t.Fatalf("GetRequest() failed: %v", err)
			}
			_ = s.b.SendResponse(&pb.HttpResponse{
				Id:         relayReq.Id,
				StatusCode: proto.Int32(http.StatusOK),
				Body:       []byte("ok"),
				Eof:        proto.Bool(true),
			})
			wg.Wait()

			if err := tp.ForceFlush(t.Context()); err != nil {
				t.Fatalf("ForceFlush() failed: %v", err)
			}

			wantSpans := map[string]bool{
				tc.path: false,
				"Received user client request " + tc.path: false,
			}
			for _, sp := range exporter.GetSpans() {
				if _, tracked := wantSpans[sp.Name]; !tracked {
					continue
				}
				wantSpans[sp.Name] = true
				var gotServer string
				for _, a := range sp.Attributes {
					if a.Key == attribute.Key("relay.server_name") {
						gotServer = a.Value.AsString()
					}
				}
				if gotServer != tc.wantServer {
					t.Errorf("span %q relay.server_name = %q, want %q", sp.Name, gotServer, tc.wantServer)
				}
			}
			for name, seen := range wantSpans {
				if !seen {
					t.Errorf("expected span %q to be recorded", name)
				}
			}
		})
	}
}
func TestMissingServerHeaderMetric(t *testing.T) {
	s := NewServer(Config{})
	handler := s.Handler()

	missingBackend := "missing-hdr-backend"
	presentBackend := "present-hdr-backend"
	t.Cleanup(func() {
		for _, method := range []string{"server_request", "server_requeststream", "server_response"} {
			brokerRequestsMissingServerHeader.DeleteLabelValues(method, missingBackend)
			brokerRequestsMissingServerHeader.DeleteLabelValues(method, presentBackend)
		}
	})

	cancelledCtx, cancel := context.WithCancel(t.Context())
	cancel()

	// /server/request without X-Server-Name (falling back to server query param)
	req := httptest.NewRequest(http.MethodGet, "/server/request?server="+missingBackend, nil).WithContext(cancelledCtx)
	handler.ServeHTTP(httptest.NewRecorder(), req)

	// /server/request with X-Server-Name
	req = httptest.NewRequest(http.MethodGet, "/server/request", nil).WithContext(cancelledCtx)
	req.Header.Set("X-Server-Name", presentBackend)
	handler.ServeHTTP(httptest.NewRecorder(), req)

	// /server/requeststream without X-Server-Name (even with server query param present)
	req = httptest.NewRequest(http.MethodGet, "/server/requeststream?id="+missingBackend+":1&server="+missingBackend, nil)
	handler.ServeHTTP(httptest.NewRecorder(), req)

	// /server/requeststream with X-Server-Name
	req = httptest.NewRequest(http.MethodGet, "/server/requeststream?id="+presentBackend+":1", nil)
	req.Header.Set("X-Server-Name", presentBackend)
	handler.ServeHTTP(httptest.NewRecorder(), req)

	// /server/response without X-Server-Name (even with server query param present)
	missingBody, err := proto.Marshal(&pb.HttpResponse{Id: proto.String(missingBackend + ":1")})
	if err != nil {
		t.Fatalf("proto.Marshal() failed: %v", err)
	}
	req = httptest.NewRequest(http.MethodPost, "/server/response?server="+missingBackend, bytes.NewReader(missingBody))
	handler.ServeHTTP(httptest.NewRecorder(), req)

	// /server/response with X-Server-Name
	presentBody, err := proto.Marshal(&pb.HttpResponse{Id: proto.String(presentBackend + ":1")})
	if err != nil {
		t.Fatalf("proto.Marshal() failed: %v", err)
	}
	req = httptest.NewRequest(http.MethodPost, "/server/response", bytes.NewReader(presentBody))
	req.Header.Set("X-Server-Name", presentBackend)
	handler.ServeHTTP(httptest.NewRecorder(), req)

	metricsRec := httptest.NewRecorder()
	handler.ServeHTTP(metricsRec, httptest.NewRequest(http.MethodGet, "/metrics", nil))
	metricsBody := metricsRec.Body.String()

	for _, method := range []string{"server_request", "server_requeststream", "server_response"} {
		want := fmt.Sprintf(`broker_requests_missing_server_header{backend=%q,method=%q} 1`, missingBackend, method)
		if !strings.Contains(metricsBody, want) {
			t.Errorf("expected metrics to contain %q", want)
		}
		unwanted := fmt.Sprintf(`broker_requests_missing_server_header{backend=%q,method=%q}`, presentBackend, method)
		if strings.Contains(metricsBody, unwanted) {
			t.Errorf("did not expect metrics to contain %q", unwanted)
		}
	}
}

func TestShutdownDelay(t *testing.T) {
	synctest.Test(t, func(t *testing.T) {
		const delay = time.Minute
		ln := bufconn.Listen(64 << 10)
		ctx, shutdown := context.WithCancel(t.Context())

		s := NewServer(Config{ShutdownDelay: delay})
		stopped := make(chan struct{})
		go func() {
			defer close(stopped)
			s.StartOnListener(ctx, ln)
		}()
		defer func() {
			shutdown()
			<-stopped
		}()

		hc := &http.Client{Transport: &http.Transport{
			DialContext: func(ctx context.Context, _, _ string) (net.Conn, error) {
				return ln.DialContext(ctx)
			},
			DisableKeepAlives: true,
		}}
		get := func(path string) int {
			t.Helper()
			resp, err := hc.Get("http://relay" + path)
			if err != nil {
				t.Fatalf("GET %s failed: %v", path, err)
			}
			defer resp.Body.Close()
			return resp.StatusCode
		}

		if got := get("/healthz"); got != http.StatusOK {
			t.Fatalf("GET /healthz before shutdown = %d, want 200", got)
		}

		shutdown()
		start := time.Now()

		// Just before the delay ends, the server still serves and keeps
		// request contexts live until stopServing runs at the end of the delay.
		time.Sleep(delay - time.Nanosecond)
		if got := get("/healthz"); got != http.StatusOK {
			t.Errorf("GET /healthz during shutdown delay = %d, want 200", got)
		}

		type pollResult struct {
			status int
			body   string
			err    error
		}
		pollCh := make(chan pollResult, 1)
		go func() {
			resp, err := hc.Get("http://relay/server/request?server=foo")
			if err != nil {
				pollCh <- pollResult{err: err}
				return
			}
			defer resp.Body.Close()
			body, err := io.ReadAll(resp.Body)
			if err != nil {
				pollCh <- pollResult{err: err}
				return
			}
			pollCh <- pollResult{status: resp.StatusCode, body: string(body)}
		}()
		synctest.Wait()
		select {
		case res := <-pollCh:
			t.Fatalf("GET /server/request during shutdown delay returned early: %+v", res)
		default:
		}

		<-stopped
		if got, limit := time.Since(start), delay+50*time.Millisecond; got > limit {
			t.Errorf("server stopped %v after shutdown, want at most %v", got, limit)
		}
		if res := <-pollCh; res.err != nil || res.status != http.StatusRequestTimeout || !strings.Contains(res.body, ErrServerRestarting.Error()) {
			t.Errorf("GET /server/request at end of shutdown delay = %+v, want status %d with %q", res, http.StatusRequestTimeout, ErrServerRestarting.Error())
		}
	})
}
