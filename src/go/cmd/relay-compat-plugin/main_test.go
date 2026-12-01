package main

import (
	"net/http"
	"testing"

	"github.com/proxy-wasm/proxy-wasm-go-sdk/proxywasm/proxytest"
	"github.com/proxy-wasm/proxy-wasm-go-sdk/proxywasm/types"
	"google.golang.org/protobuf/proto"

	http_relay "github.com/googlecloudrobotics/core/src/proto/http-relay"
)

func newTestHost(t *testing.T, pluginConfig []byte) (proxytest.HostEmulator, func()) {
	t.Helper()
	opt := proxytest.NewEmulatorOption().
		WithPluginContext(func(contextID uint32) types.PluginContext {
			return &pluginContext{}
		}).
		WithPluginConfiguration(pluginConfig)
	return proxytest.NewHostEmulator(opt)
}

func startTestHost(t *testing.T, pluginConfig string) (proxytest.HostEmulator, func()) {
	t.Helper()
	host, reset := newTestHost(t, []byte(pluginConfig))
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

func TestOnPluginStart(t *testing.T) {
	tests := []struct {
		name   string
		config []byte
		want   types.OnPluginStartStatus
	}{
		{
			name:   "valid config",
			config: []byte(`{"maxBodySize": 1024}`),
			want:   types.OnPluginStartStatusOK,
		},
		{
			name:   "invalid json",
			config: []byte(`{invalid`),
			want:   types.OnPluginStartStatusFailed,
		},
		{
			name:   "empty config",
			config: nil,
			want:   types.OnPluginStartStatusFailed,
		},
	}

	for _, tc := range tests {
		t.Run(tc.name, func(t *testing.T) {
			host, reset := newTestHost(t, tc.config)
			defer reset()

			if got := host.StartPlugin(); got != tc.want {
				t.Errorf("StartPlugin() = %v, want %v", got, tc.want)
			}
		})
	}
}

func TestInjectServerHeader(t *testing.T) {
	host, reset := startTestHost(t, `{"maxBodySize": 1024}`)
	defer reset()

	id := host.InitializeHttpContext()
	defer host.CompleteHttpContext(id)

	action := host.CallOnRequestHeaders(id, [][2]string{
		{":method", "POST"},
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
	host, reset := startTestHost(t, `{"maxBodySize": 1024}`)
	defer reset()

	id := host.InitializeHttpContext()
	defer host.CompleteHttpContext(id)

	if action := host.CallOnRequestHeaders(id, [][2]string{{":method", "POST"}}, false); action != types.ActionPause {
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
	host, reset := startTestHost(t, `{"maxBodySize": 1024}`)
	defer reset()

	id := host.InitializeHttpContext()
	defer host.CompleteHttpContext(id)

	action := host.CallOnRequestHeaders(id, [][2]string{{":method", "POST"}}, true)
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
		name        string
		maxBodySize string
		body        []byte
		wantStatus  uint32
	}{
		{
			name:        "empty body",
			maxBodySize: `{"maxBodySize": 1024}`,
			body:        nil,
			wantStatus:  http.StatusBadRequest,
		},
		{
			name:        "body exceeds maxBodySize",
			maxBodySize: `{"maxBodySize": 4}`,
			body:        marshalResponse(t, &http_relay.HttpResponse{Id: proto.String("server:req-1")}),
			wantStatus:  http.StatusBadRequest,
		},
		{
			name:        "invalid protobuf",
			maxBodySize: `{"maxBodySize": 1024}`,
			body:        []byte{0xff, 0xff, 0xff},
			wantStatus:  http.StatusBadRequest,
		},
		{
			name:        "missing id field",
			maxBodySize: `{"maxBodySize": 1024}`,
			body:        marshalResponse(t, &http_relay.HttpResponse{StatusCode: proto.Int32(200)}),
			wantStatus:  http.StatusBadRequest,
		},
		{
			name:        "id without colon",
			maxBodySize: `{"maxBodySize": 1024}`,
			body:        marshalResponse(t, &http_relay.HttpResponse{Id: proto.String("no-colon")}),
			wantStatus:  http.StatusBadRequest,
		},
		{
			name:        "id with empty server",
			maxBodySize: `{"maxBodySize": 1024}`,
			body:        marshalResponse(t, &http_relay.HttpResponse{Id: proto.String(":req-1")}),
			wantStatus:  http.StatusBadRequest,
		},
	}

	for _, tc := range tests {
		t.Run(tc.name, func(t *testing.T) {
			host, reset := startTestHost(t, tc.maxBodySize)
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
