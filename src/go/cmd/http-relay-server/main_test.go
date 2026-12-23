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

package main

import (
	"context"
	"errors"
	"io"
	"net/http"
	"net/http/httptest"
	"strings"
	"sync"
	"testing"
	"time"

	"github.com/coder/websocket"
	"github.com/googlecloudrobotics/core/src/go/cmd/http-relay-server/server"
	"github.com/googlecloudrobotics/core/src/go/pkg/httprelay"
	"github.com/hashicorp/yamux"
	"github.com/prometheus/client_golang/prometheus"
	"github.com/prometheus/client_golang/prometheus/promhttp"
)

func TestNewMeterProviderPrometheusOutput(t *testing.T) {
	reg := prometheus.NewRegistry()
	mp, err := newMeterProvider(reg)
	if err != nil {
		t.Fatalf("newMeterProvider() failed: %v", err)
	}
	t.Cleanup(func() {
		if err := mp.Shutdown(context.Background()); err != nil {
			t.Errorf("mp.Shutdown() failed: %v", err)
		}
	})

	s := server.NewServer(server.Config{
		EnableTunnel:  true,
		MeterProvider: mp,
	})
	ts := httptest.NewTestServer(t, s.Handler())
	hc := ts.Client()

	wsURL := "ws" + strings.TrimPrefix(ts.URL, "http") + httprelay.TunnelPath
	ws, _, err := websocket.Dial(t.Context(), wsURL, &websocket.DialOptions{
		HTTPClient: hc,
		HTTPHeader: http.Header{"X-Server-Name": {"bot"}},
	})
	if err != nil {
		t.Fatalf("websocket.Dial(%q) failed: %v", wsURL, err)
	}
	conn := websocket.NetConn(context.Background(), ws, websocket.MessageBinary)
	sess, err := yamux.Server(conn, httprelay.YamuxConfig())
	if err != nil {
		_ = conn.Close() // setup error fails test below
		t.Fatalf("yamux.Server() failed: %v", err)
	}

	openReached := make(chan struct{})
	protocols := new(http.Protocols)
	protocols.SetHTTP1(true)
	protocols.SetUnencryptedHTTP2(true)
	backendSrv := &http.Server{
		Protocols: protocols,
		Handler: http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
			if r.URL.Path == "/open" {
				close(openReached)
				<-r.Context().Done()
				return
			}
			_, _ = io.WriteString(w, "hello") // client checks response status
		}),
	}
	serveDone := make(chan error, 1)
	go func() {
		serveDone <- backendSrv.Serve(sess)
	}()
	t.Cleanup(func() {
		_ = backendSrv.Close() // may already be closed
		_ = sess.Close()       // may already be closed by test
		if err := <-serveDone; err != nil && !errors.Is(err, http.ErrServerClosed) && !errors.Is(err, yamux.ErrSessionShutdown) {
			t.Errorf("backendSrv.Serve() failed: %v", err)
		}
	})

	doGET := func(ctx context.Context, rawURL string) (int, error) {
		req, err := http.NewRequestWithContext(ctx, http.MethodGet, rawURL, nil)
		if err != nil {
			return 0, err
		}
		r, err := hc.Do(req)
		if err != nil {
			return 0, err
		}
		defer r.Body.Close()
		if _, err := io.Copy(io.Discard, r.Body); err != nil {
			return 0, err
		}
		return r.StatusCode, nil
	}

	// Wait until the tunnel is registered and answers a tunneled request.
	okURL := ts.URL + "/client/bot/ok"
	deadline := time.Now().Add(5 * time.Second)
	for {
		if code, err := doGET(t.Context(), okURL); err == nil && code == http.StatusOK {
			break
		}
		if time.Now().After(deadline) {
			t.Fatalf("GET %q did not return 200 within 5s", okURL)
		}
		time.Sleep(10 * time.Millisecond)
	}

	// Exercise the polling wire on an unknown backend (returns 503).
	if code, err := doGET(t.Context(), ts.URL+"/client/no-tunnel/ping"); err != nil || code != http.StatusServiceUnavailable {
		t.Fatalf("GET polling URL = (%d, %v), want (%d, nil)", code, err, http.StatusServiceUnavailable)
	}

	// Leave one request open and close the tunnel to record duration and abort metrics.
	type getResult struct {
		code int
		err  error
	}
	openCtx, cancelOpen := context.WithCancel(t.Context())
	openRes := make(chan getResult, 1)
	var openWG sync.WaitGroup
	t.Cleanup(func() {
		cancelOpen()
		openWG.Wait()
	})
	openWG.Go(func() {
		code, err := doGET(openCtx, ts.URL+"/client/bot/open")
		openRes <- getResult{code: code, err: err}
	})
	select {
	case <-openReached:
	case got := <-openRes:
		t.Fatalf("GET /open finished with %+v before reaching backend", got)
	case <-time.After(5 * time.Second):
		t.Fatal("timed out waiting for /open to reach backend")
	}

	if err := sess.Close(); err != nil {
		t.Fatalf("sess.Close() failed: %v", err)
	}
	if got := <-openRes; got.err != nil || got.code != http.StatusBadGateway {
		t.Errorf("GET /open after tunnel close = %+v, want status %d", got, http.StatusBadGateway)
	}

	scrape := func() string {
		rw := httptest.NewRecorder()
		req := httptest.NewRequestWithContext(t.Context(), http.MethodGet, "/metrics", nil)
		promhttp.HandlerFor(reg, promhttp.HandlerOpts{}).ServeHTTP(rw, req)
		if rw.Code != http.StatusOK {
			t.Fatalf("GET /metrics status = %d, want %d", rw.Code, http.StatusOK)
		}
		return rw.Body.String()
	}

	var body string
	scrapeDeadline := time.Now().Add(5 * time.Second)
	for {
		body = scrape()
		if strings.Contains(body, `relay_tunnel_duration_seconds_count{close_reason="peer_closed"} 1`) &&
			strings.Contains(body, "relay_tunnel_aborted_requests_total 1") &&
			strings.Contains(body, "relay_tunnel_sessions 0") {
			break
		}
		if time.Now().After(scrapeDeadline) {
			t.Fatalf("timed out waiting for closed tunnel Prometheus metrics;\n%s", body)
		}
		time.Sleep(10 * time.Millisecond)
	}

	wantSubstrings := []string{
		`http_server_request_duration_seconds_count{`,
		`relay_wire="tunnel"`,
		`relay_wire="polling"`,
		`relay_tunnel_sessions 0`,
		`relay_tunnel_active_requests 0`,
		`relay_tunnel_duration_seconds_count{close_reason="peer_closed"} 1`,
		`relay_tunnel_aborted_requests_total 1`,
	}
	for _, want := range wantSubstrings {
		if !strings.Contains(body, want) {
			t.Errorf("/metrics output missing %q;\nfull output:\n%s", want, body)
		}
	}
	// Verify both body-size views applied the 32 MiB upper bucket boundary.
	for _, metric := range []string{"http_server_request_body_size_bytes_bucket{", "http_server_response_body_size_bytes_bucket{"} {
		var matched bool
		for line := range strings.SplitSeq(body, "\n") {
			if strings.HasPrefix(line, metric) && strings.Contains(line, `le="3.3554432e+07"`) {
				matched = true
				break
			}
		}
		if !matched {
			t.Errorf("/metrics output missing %s with 32 MiB bucket;\nfull output:\n%s", metric, body)
		}
	}
	for _, unwanted := range []string{"target_info", "otel_scope_"} {
		if strings.Contains(body, unwanted) {
			t.Errorf("/metrics output unexpectedly contains %q", unwanted)
		}
	}
}
