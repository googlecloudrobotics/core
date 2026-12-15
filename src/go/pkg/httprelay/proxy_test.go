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
	"net/http"
	"net/http/httptest"
	"net/http/httputil"
	"net/url"
	"testing"
)

func TestPreserveRequest(t *testing.T) {
	type request struct {
		query        string
		forwardedFor string
	}
	got := make(chan request, 1)
	backend := httptest.NewServer(http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
		got <- request{query: r.URL.RawQuery, forwardedFor: r.Header.Get("X-Forwarded-For")}
	}))
	defer backend.Close()
	backendURL, err := url.Parse(backend.URL)
	if err != nil {
		t.Fatalf("url.Parse(%q) failed: %v", backend.URL, err)
	}

	proxy := httptest.NewServer(&httputil.ReverseProxy{
		Rewrite: func(pr *httputil.ProxyRequest) {
			PreserveRequest(pr)
			pr.SetURL(backendURL)
		},
	})
	defer proxy.Close()

	// ReverseProxy drops a query parameter with a semicolon and the
	// X-Forwarded-For header of the incoming request.
	want := request{query: "a=1;b=2&c=3", forwardedFor: "1.1.1.1"}
	req, err := http.NewRequest(http.MethodGet, proxy.URL+"/?"+want.query, nil)
	if err != nil {
		t.Fatalf("http.NewRequest() failed: %v", err)
	}
	req.Header.Set("X-Forwarded-For", want.forwardedFor)
	resp, err := http.DefaultClient.Do(req)
	if err != nil {
		t.Fatalf("GET %s failed: %v", req.URL, err)
	}
	resp.Body.Close()
	if resp.StatusCode != http.StatusOK {
		t.Fatalf("GET %s: status = %d, want %d", req.URL, resp.StatusCode, http.StatusOK)
	}

	if got := <-got; got != want {
		t.Errorf("backend got %+v, want %+v", got, want)
	}
}
