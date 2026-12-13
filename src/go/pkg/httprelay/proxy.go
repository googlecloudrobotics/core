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

package httprelay

import (
	"net/http/httputil"
	"slices"
)

// forwardedHeaders are removed from a request by httputil.ReverseProxy before
// it calls Rewrite.
var forwardedHeaders = []string{
	"Forwarded",
	"X-Forwarded-For",
	"X-Forwarded-Host",
	"X-Forwarded-Proto",
}

// PreserveRequest undoes what httputil.ReverseProxy changes in a request
// before it calls Rewrite, so that the tunnel passes requests on like polling
// does: it keeps the forwarding headers that the request came in with, and
// its query string, including parameters that do not parse.
func PreserveRequest(pr *httputil.ProxyRequest) {
	for _, h := range forwardedHeaders {
		if v, ok := pr.In.Header[h]; ok {
			pr.Out.Header[h] = slices.Clone(v)
		}
	}
	pr.Out.URL.RawQuery = pr.In.URL.RawQuery
}
