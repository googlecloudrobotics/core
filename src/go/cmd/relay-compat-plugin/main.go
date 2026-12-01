package main

import (
	"encoding/json"
	"net/http"
	"strings"

	"github.com/proxy-wasm/proxy-wasm-go-sdk/proxywasm"
	"github.com/proxy-wasm/proxy-wasm-go-sdk/proxywasm/types"
	"google.golang.org/protobuf/proto"

	http_relay "github.com/googlecloudrobotics/core/src/proto/http-relay"
)

type config struct {
	MaxBodySize int `json:"maxBodySize"`
}

type httpContext struct {
	types.DefaultHttpContext
	maxBodySize int
}

func sendError(status uint32, msg string) types.Action {
	if err := proxywasm.SendHttpResponse(
		status,
		[][2]string{{"content-type", "text/plain"}},
		[]byte(msg),
		-1, // -1 for non-gRPC responses
	); err != nil {
		proxywasm.LogErrorf("failed to send %d response: %v", status, err)
	}
	return types.ActionPause
}

func (ctx *httpContext) OnHttpRequestHeaders(numHeaders int, endOfStream bool) types.Action {
	if endOfStream {
		return sendError(http.StatusBadRequest, "missing request body")
	}
	return types.ActionPause
}

func (ctx *httpContext) OnHttpRequestBody(bodySize int, endOfStream bool) types.Action {
	if !endOfStream {
		return types.ActionPause
	}
	if bodySize == 0 {
		return sendError(http.StatusBadRequest, "empty request body")
	}
	if bodySize > ctx.maxBodySize {
		return sendError(http.StatusBadRequest, "body size exceed maximum allowed")
	}

	rawBody, err := proxywasm.GetHttpRequestBody(0, ctx.maxBodySize)
	if err != nil {
		proxywasm.LogErrorf("error reading body: %v", err)
		return sendError(500, "failed to read request body")
	}
	var resp http_relay.HttpResponse
	if err := proto.Unmarshal(rawBody, &resp); err != nil {
		proxywasm.LogErrorf("fail to unmarshal http response: %v", err)
		return sendError(400, "invalid request body")
	}

	server, _, ok := strings.Cut(resp.GetId(), ":")
	if !ok || server == "" {
		proxywasm.LogErrorf("fail to extract server from id")
		return sendError(http.StatusBadRequest, "invalid request body")
	}

	if err := proxywasm.ReplaceHttpRequestHeader("x-server-name", server); err != nil {
		proxywasm.LogErrorf("failed to set x-server-name header: %v", err)
		return sendError(http.StatusInternalServerError, "failed to set request header")
	}

	return types.ActionContinue
}

type pluginContext struct {
	types.DefaultPluginContext
	config config
}

func (ctx *pluginContext) OnPluginStart(pluginConfigurationSize int) types.OnPluginStartStatus {
	rawConfig, err := proxywasm.GetPluginConfiguration()
	if err != nil {
		proxywasm.LogCriticalf("error reading plugin configuration: %v", err)
		return types.OnPluginStartStatusFailed
	}
	if err := json.Unmarshal(rawConfig, &ctx.config); err != nil {
		proxywasm.LogCriticalf("error unmarshaling plugin configuration: %v", err)
		return types.OnPluginStartStatusFailed
	}
	return types.OnPluginStartStatusOK
}

func (ctx *pluginContext) NewHttpContext(contextID uint32) types.HttpContext {
	return &httpContext{maxBodySize: ctx.config.MaxBodySize}
}

func main() {}

func init() {
	proxywasm.SetPluginContext(func(contextId uint32) types.PluginContext {
		return &pluginContext{}
	})
}
