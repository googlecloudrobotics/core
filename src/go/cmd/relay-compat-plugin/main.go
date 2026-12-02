package main

import (
	"net/http"
	"net/url"
	"strings"

	"github.com/proxy-wasm/proxy-wasm-go-sdk/proxywasm"
	"github.com/proxy-wasm/proxy-wasm-go-sdk/proxywasm/types"
	"google.golang.org/protobuf/proto"

	http_relay "github.com/googlecloudrobotics/core/src/proto/http-relay"
)

type httpContext struct {
	types.DefaultHttpContext
	serverSet bool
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

func extractServer(id string) (string, bool) {
	server, _, ok := strings.Cut(id, ":")
	return server, ok && server != ""
}

func (ctx *httpContext) OnHttpRequestHeaders(numHeaders int, endOfStream bool) types.Action {
	path, err := proxywasm.GetHttpRequestHeader(":path")
	if err != nil {
		proxywasm.LogErrorf("failed to get :path header: %v", err)
		return sendError(http.StatusBadRequest, "missing :path header")
	}
	u, err := url.Parse(path)
	if err != nil {
		proxywasm.LogWarnf("failed to parse :path %q: %v", path, err)
		return sendError(http.StatusBadRequest, "invalid request path")
	}

	q := u.Query()
	if server := q.Get("server"); server != "" {
		if err := proxywasm.ReplaceHttpRequestHeader("x-server-name", server); err != nil {
			proxywasm.LogErrorf("failed to set x-server-name header: %v", err)
			return sendError(http.StatusInternalServerError, "failed to set request header")
		}
		ctx.serverSet = true
		return types.ActionContinue
	}
	if id := q.Get("id"); id != "" {
		server, ok := extractServer(id)
		if !ok {
			proxywasm.LogErrorf("fail to extract server from id query")
			return sendError(http.StatusBadRequest, "invalid id query parameter")
		}
		if err := proxywasm.ReplaceHttpRequestHeader("x-server-name", server); err != nil {
			proxywasm.LogErrorf("failed to set x-server-name header: %v", err)
			return sendError(http.StatusInternalServerError, "failed to set request header")
		}
		ctx.serverSet = true
		return types.ActionContinue
	}

	if endOfStream {
		proxywasm.LogErrorf("missing request body for path %q", path)
		return sendError(http.StatusBadRequest, "missing request body")
	}
	return types.ActionPause
}

func (ctx *httpContext) OnHttpRequestBody(bodySize int, endOfStream bool) types.Action {
	if ctx.serverSet {
		return types.ActionContinue
	}
	if !endOfStream {
		return types.ActionPause
	}
	if bodySize == 0 {
		return sendError(http.StatusBadRequest, "empty request body")
	}

	rawBody, err := proxywasm.GetHttpRequestBody(0, bodySize)
	if err != nil {
		proxywasm.LogErrorf("error reading body: %v", err)
		return sendError(500, "failed to read request body")
	}
	var resp http_relay.HttpResponse
	if err := proto.Unmarshal(rawBody, &resp); err != nil {
		proxywasm.LogErrorf("fail to unmarshal http response: %v", err)
		return sendError(400, "invalid request body")
	}

	server, ok := extractServer(resp.GetId())
	if !ok {
		proxywasm.LogErrorf("fail to extract server from id")
		return sendError(http.StatusBadRequest, "invalid request body")
	}

	if err := proxywasm.ReplaceHttpRequestHeader("x-server-name", server); err != nil {
		proxywasm.LogErrorf("failed to set x-server-name header: %v", err)
		return sendError(http.StatusInternalServerError, "failed to set request header")
	}

	return types.ActionContinue
}

func main() {}

func init() {
	proxywasm.SetHttpContext(func(contextID uint32) types.HttpContext {
		return &httpContext{}
	})
}
