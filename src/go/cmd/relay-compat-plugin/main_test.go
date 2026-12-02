package main

import (
	"net/http"
	"testing"

	"github.com/proxy-wasm/proxy-wasm-go-sdk/proxywasm/proxytest"
	"github.com/proxy-wasm/proxy-wasm-go-sdk/proxywasm/types"
	"google.golang.org/protobuf/proto"

	http_relay "github.com/googlecloudrobotics/core/src/proto/http-relay"
)

func startTestHost(t *testing.T) (proxytest.HostEmulator, func()) {
	t.Helper()
	opt := proxytest.NewEmulatorOption().
		WithHttpContext(func(contextID uint32) types.HttpContext {
			return &httpContext{}
		})
	host, reset := proxytest.NewHostEmulator(opt)
	if status := host.StartPlugin(); status != types.OnPluginStartStatusOK {
		reset()
		t.Fatalf("StartPlugin() = %v, want %v", status, types.OnPluginStartStatusOK)
	}
	return host, reset
}

func marshalResponse(t *testing.T, resp *http_relay.HttpResponse) []byte {
	t.Helper()
	b, err := proto.Marshal(resp)
	if err != nil {
		t.Fatalf("proto.Marshal() error = %v", err)
	}
	return b
}

func getHeaderValues(headers [][2]string, key string) []string {
	var vals []string
	for _, h := range headers {
		if h[0] == key {
			vals = append(vals, h[1])
		}
	}
	return vals
}

func TestInjectServerHeaderFromQuery(t *testing.T) {
	tests := []struct {
		name        string
		path        string
		endOfStream bool
		wantServer  string
	}{
		{
			name:        "server query param",
			path:        "/apis/core.kubernetes-relay/server/request?server=relay-server-0",
			endOfStream: true,
			wantServer:  "relay-server-0",
		},
		{
			name:        "encoded colon without body",
			path:        "/apis/core.kubernetes-relay/server/requeststream?id=relay-server-1%3Areq-42",
			endOfStream: true,
			wantServer:  "relay-server-1",
		},
		{
			name:        "plain colon with body",
			path:        "/apis/core.kubernetes-relay/server/response?id=relay-server-2:req-99",
			endOfStream: false,
			wantServer:  "relay-server-2",
		},
	}

	for _, tc := range tests {
		t.Run(tc.name, func(t *testing.T) {
			host, reset := startTestHost(t)
			defer reset()

			id := host.InitializeHttpContext()
			defer host.CompleteHttpContext(id)

			action := host.CallOnRequestHeaders(id, [][2]string{
				{":method", "POST"},
				{":path", tc.path},
			}, tc.endOfStream)
			if action != types.ActionContinue {
				t.Fatalf("OnHttpRequestHeaders() = %v, want %v", action, types.ActionContinue)
			}

			if !tc.endOfStream {
				// Body should be passed through without parsing when server was extracted from query.
				action = host.CallOnRequestBody(id, []byte("not-a-proto"), true)
				if action != types.ActionContinue {
					t.Fatalf("OnHttpRequestBody() = %v, want %v", action, types.ActionContinue)
				}
			}

			if resp := host.GetSentLocalResponse(id); resp != nil {
				t.Fatalf("unexpected local response: status=%d body=%q", resp.StatusCode, string(resp.Data))
			}

			got := getHeaderValues(host.GetCurrentRequestHeaders(id), "x-server-name")
			if len(got) != 1 || got[0] != tc.wantServer {
				t.Errorf("x-server-name header = %v, want [%s]", got, tc.wantServer)
			}
		})
	}
}

func TestInvalidQueryId(t *testing.T) {
	tests := []struct {
		name string
		path string
	}{
		{
			name: "id without colon",
			path: "/apis/core.kubernetes-relay/server/requeststream?id=no-colon",
		},
		{
			name: "id with empty server",
			path: "/apis/core.kubernetes-relay/server/requeststream?id=%3Areq-1",
		},
	}

	for _, tc := range tests {
		t.Run(tc.name, func(t *testing.T) {
			host, reset := startTestHost(t)
			defer reset()

			id := host.InitializeHttpContext()
			defer host.CompleteHttpContext(id)

			action := host.CallOnRequestHeaders(id, [][2]string{
				{":method", "POST"},
				{":path", tc.path},
			}, true)
			if action != types.ActionPause {
				t.Fatalf("OnHttpRequestHeaders() = %v, want %v", action, types.ActionPause)
			}

			resp := host.GetSentLocalResponse(id)
			if resp == nil {
				t.Fatal("expected local response, got nil")
			}
			if resp.StatusCode != http.StatusBadRequest {
				t.Errorf("status = %d, want %d (body=%q)", resp.StatusCode, http.StatusBadRequest, string(resp.Data))
			}
		})
	}
}

func TestInjectServerHeaderFromBody(t *testing.T) {
	host, reset := startTestHost(t)
	defer reset()

	id := host.InitializeHttpContext()
	defer host.CompleteHttpContext(id)

	action := host.CallOnRequestHeaders(id, [][2]string{
		{":method", "POST"},
		{":path", "/apis/core.kubernetes-relay/server/response"},
		{"x-server-name", "spoofed-server"},
	}, false)
	if action != types.ActionPause {
		t.Fatalf("OnHttpRequestHeaders() = %v, want %v", action, types.ActionPause)
	}

	body := marshalResponse(t, &http_relay.HttpResponse{Id: proto.String("relay-server-1:req-42")})
	action = host.CallOnRequestBody(id, body, true)
	if action != types.ActionContinue {
		t.Fatalf("OnHttpRequestBody() = %v, want %v", action, types.ActionContinue)
	}

	if resp := host.GetSentLocalResponse(id); resp != nil {
		t.Fatalf("unexpected local response: status=%d body=%q", resp.StatusCode, string(resp.Data))
	}

	got := getHeaderValues(host.GetCurrentRequestHeaders(id), "x-server-name")
	if len(got) != 1 || got[0] != "relay-server-1" {
		t.Errorf("x-server-name header = %v, want [relay-server-1]", got)
	}
}

func TestInjectServerHeaderChunkedBody(t *testing.T) {
	host, reset := startTestHost(t)
	defer reset()

	id := host.InitializeHttpContext()
	defer host.CompleteHttpContext(id)

	if action := host.CallOnRequestHeaders(id, [][2]string{
		{":method", "POST"},
		{":path", "/apis/core.kubernetes-relay/server/response"},
	}, false); action != types.ActionPause {
		t.Fatalf("OnHttpRequestHeaders() = %v, want %v", action, types.ActionPause)
	}

	body := marshalResponse(t, &http_relay.HttpResponse{Id: proto.String("chunked-server:req-99")})
	mid := len(body) / 2

	if action := host.CallOnRequestBody(id, body[:mid], false); action != types.ActionPause {
		t.Fatalf("first OnHttpRequestBody() = %v, want %v", action, types.ActionPause)
	}
	if action := host.CallOnRequestBody(id, body[mid:], true); action != types.ActionContinue {
		t.Fatalf("second OnHttpRequestBody() = %v, want %v", action, types.ActionContinue)
	}

	if resp := host.GetSentLocalResponse(id); resp != nil {
		t.Fatalf("unexpected local response: status=%d body=%q", resp.StatusCode, string(resp.Data))
	}

	got := getHeaderValues(host.GetCurrentRequestHeaders(id), "x-server-name")
	if len(got) != 1 || got[0] != "chunked-server" {
		t.Errorf("x-server-name header = %v, want [chunked-server]", got)
	}
}

func TestMissingBodyInHeaders(t *testing.T) {
	host, reset := startTestHost(t)
	defer reset()

	id := host.InitializeHttpContext()
	defer host.CompleteHttpContext(id)

	action := host.CallOnRequestHeaders(id, [][2]string{
		{":method", "POST"},
		{":path", "/apis/core.kubernetes-relay/server/response"},
	}, true)
	if action != types.ActionPause {
		t.Fatalf("OnHttpRequestHeaders() = %v, want %v", action, types.ActionPause)
	}

	resp := host.GetSentLocalResponse(id)
	if resp == nil {
		t.Fatal("expected local response, got nil")
	}
	if resp.StatusCode != http.StatusBadRequest {
		t.Errorf("status = %d, want %d", resp.StatusCode, http.StatusBadRequest)
	}
}

func TestRequestBodyErrors(t *testing.T) {
	tests := []struct {
		name       string
		body       []byte
		wantStatus uint32
	}{
		{
			name:       "empty body",
			body:       nil,
			wantStatus: http.StatusBadRequest,
		},
		{
			name:       "invalid protobuf",
			body:       []byte{0xff, 0xff, 0xff},
			wantStatus: http.StatusBadRequest,
		},
		{
			name:       "missing id field",
			body:       marshalResponse(t, &http_relay.HttpResponse{StatusCode: proto.Int32(200)}),
			wantStatus: http.StatusBadRequest,
		},
		{
			name:       "id without colon",
			body:       marshalResponse(t, &http_relay.HttpResponse{Id: proto.String("no-colon")}),
			wantStatus: http.StatusBadRequest,
		},
		{
			name:       "id with empty server",
			body:       marshalResponse(t, &http_relay.HttpResponse{Id: proto.String(":req-1")}),
			wantStatus: http.StatusBadRequest,
		},
	}

	for _, tc := range tests {
		t.Run(tc.name, func(t *testing.T) {
			host, reset := startTestHost(t)
			defer reset()

			id := host.InitializeHttpContext()
			defer host.CompleteHttpContext(id)

			if action := host.CallOnRequestHeaders(id, [][2]string{{":method", "POST"}}, false); action != types.ActionPause {
				t.Fatalf("OnHttpRequestHeaders() = %v, want %v", action, types.ActionPause)
			}

			action := host.CallOnRequestBody(id, tc.body, true)
			if action != types.ActionPause {
				t.Fatalf("OnHttpRequestBody() = %v, want %v", action, types.ActionPause)
			}

			resp := host.GetSentLocalResponse(id)
			if resp == nil {
				t.Fatal("expected local response, got nil")
			}
			if resp.StatusCode != tc.wantStatus {
				t.Errorf("status = %d, want %d (body=%q)", resp.StatusCode, tc.wantStatus, string(resp.Data))
			}
		})
	}
}
