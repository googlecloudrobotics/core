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
	"maps"
	"net/http"
	"net/http/httptest"
	"net/http/httputil"
	"net/url"
	"slices"
	"testing"

	"github.com/google/go-cmp/cmp"
)

func TestPreserveRequest(t *testing.T) {
	type request struct {
		Query   string
		Headers map[string][]string
	}
	gotCh := make(chan request, 1)
	backend := httptest.NewTestServer(t, http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
		headers := make(map[string][]string)
		for _, h := range forwardedHeaders {
			if v, ok := r.Header[h]; ok {
				headers[h] = slices.Clone(v)
			}
		}
		gotCh <- request{Query: r.URL.RawQuery, Headers: headers}
	}))
	backendClient := backend.Client()
	backendURL, err := url.Parse(backend.URL)
	if err != nil {
		t.Fatalf("url.Parse(%q) failed: %v", backend.URL, err)
	}

	proxy := httptest.NewTestServer(t, &httputil.ReverseProxy{
		Transport: backendClient.Transport,
		Rewrite: func(pr *httputil.ProxyRequest) {
			PreserveRequest(pr)
			pr.SetURL(backendURL)
		},
	})
	proxyClient := proxy.Client()

	// ReverseProxy drops query parameters containing semicolons and strips
	// incoming forwarding headers unless PreserveRequest restores them.
	tests := []struct {
		name string
		want request
	}{
		{
			name: "all_forwarded_headers",
			want: request{
				Query: "a=1;b=2&c=3",
				Headers: map[string][]string{
					"Forwarded":         {"for=1.1.1.1;proto=https", "for=2.2.2.2"},
					"X-Forwarded-For":   {"1.1.1.1", "2.2.2.2"},
					"X-Forwarded-Host":  {"example.com", "proxy.example.com"},
					"X-Forwarded-Proto": {"https", "http"},
				},
			},
		},
		{
			name: "absent_forwarded_headers",
			want: request{
				Query:   "a=1;b=2",
				Headers: map[string][]string{},
			},
		},
	}

	for _, tc := range tests {
		t.Run(tc.name, func(t *testing.T) {
			req, err := http.NewRequestWithContext(t.Context(), http.MethodGet, proxy.URL+"/?"+tc.want.Query, nil)
			if err != nil {
				t.Fatalf("http.NewRequestWithContext() failed: %v", err)
			}
			maps.Copy(req.Header, tc.want.Headers)
			resp, err := proxyClient.Do(req)
			if err != nil {
				t.Fatalf("GET %s failed: %v", req.URL, err)
			}
			defer resp.Body.Close()
			if resp.StatusCode != http.StatusOK {
				t.Fatalf("GET %s: status = %d, want %d", req.URL, resp.StatusCode, http.StatusOK)
			}

			got := <-gotCh
			if diff := cmp.Diff(tc.want, got); diff != "" {
				t.Errorf("PreserveRequest() mismatch (-want +got):\n%s", diff)
			}
		})
	}
}
