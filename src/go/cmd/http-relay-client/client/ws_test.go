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

package client

import (
	"context"
	"errors"
	"net"
	"net/http"
	"net/http/httptest"
	"strings"
	"sync/atomic"
	"testing"
	"time"

	"github.com/googlecloudrobotics/core/src/go/pkg/httprelay"
	"github.com/hashicorp/yamux"
)

func TestWSHandshakeErrorIncludesStatusAndBody(t *testing.T) {
	oldServer := httptest.NewServer(http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
		http.Error(w, `missing required header "X-Server-Name" for path "/server/ws"`, http.StatusBadRequest)
	}))
	defer oldServer.Close()

	cfg := DefaultClientConfig()
	cfg.RelayScheme = "http"
	cfg.RelayAddress = strings.TrimPrefix(oldServer.URL, "http://")
	cfg.DisableAuthForRemote = true

	wsr, err := newWSRelay(t.Context(), cfg, http.DefaultTransport)
	if err != nil {
		t.Fatalf("newWSRelay() failed: %v", err)
	}

	ts, connectedAt, err := wsr.connect(t.Context())
	if ts != nil {
		_ = ts.Close()
		t.Errorf("connect() returned non-nil session on handshake failure")
	}
	if !connectedAt.IsZero() {
		t.Errorf("connectedAt = %v, want zero time on handshake failure", connectedAt)
	}
	if err == nil {
		t.Fatal("connect() = nil, want handshake error")
	}

	var hsErr *wsHandshakeError
	if !errors.As(err, &hsErr) {
		t.Fatalf("error type = %T (%v), want *wsHandshakeError", err, err)
	}
	if hsErr.statusCode != http.StatusBadRequest {
		t.Errorf("hsErr.statusCode = %d, want %d", hsErr.statusCode, http.StatusBadRequest)
	}
	if !hsErr.isUnsupported() {
		t.Error("hsErr.isUnsupported() = false for 400 Bad Request, want true")
	}
	if !strings.Contains(err.Error(), "400") || !strings.Contains(err.Error(), "X-Server-Name") {
		t.Errorf("error = %q, want HTTP 400 status and server message", err.Error())
	}
}

func TestWSRelayExponentialBackoffOnUnsupportedServer(t *testing.T) {
	var attempts atomic.Int32
	oldServer := httptest.NewServer(http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
		attempts.Add(1)
		http.Error(w, "WebSocket relay disabled", http.StatusNotFound)
	}))
	defer oldServer.Close()

	cfg := DefaultClientConfig()
	cfg.RelayScheme = "http"
	cfg.RelayAddress = strings.TrimPrefix(oldServer.URL, "http://")
	cfg.DisableAuthForRemote = true

	wsr, err := newWSRelay(t.Context(), cfg, http.DefaultTransport)
	if err != nil {
		t.Fatalf("newWSRelay() failed: %v", err)
	}
	wsr.initialReconnectDelay = 20 * time.Millisecond
	wsr.maxReconnectDelay = 200 * time.Millisecond

	ctx, cancel := context.WithTimeout(t.Context(), 220*time.Millisecond)
	defer cancel()
	wsr.run(ctx)

	got := attempts.Load()
	// Without exponential backoff, a fixed 20ms retry loop would issue ~11 requests
	// in 220ms; with exponential backoff (20ms -> 40ms -> 80ms -> 160ms, +/-50%
	// jitter) we should only see a handful of attempts.
	if got < 2 || got > 7 {
		t.Errorf("attempts in 220ms = %d, want between 2 and 7 (exponential backoff)", got)
	}
}

func TestWSRelayObserveServerIDIgnoresStaleEpoch(t *testing.T) {
	wsr := newWSRelayWithClient(DefaultClientConfig(), http.DefaultClient, nil, http.DefaultTransport)

	wsr.setCurrent(&wsSession{serverID: "pod-a"})
	idA, epochA := wsr.currentServer()
	if idA != "pod-a" {
		t.Fatalf("currentServer() = %q, want %q", idA, "pod-a")
	}

	// Simulate shard move to pod-b.
	wsr.setCurrent(&wsSession{serverID: "pod-b"})
	idB, epochB := wsr.currentServer()
	if idB != "pod-b" || epochB == epochA {
		t.Fatalf("after setCurrent(pod-b): (%q, %d), want (pod-b, != %d)", idB, epochB, epochA)
	}

	// A late poll response captured at epochA from pod-a must NOT trigger migration.
	wsr.observeServerID(epochA, "pod-a")
	select {
	case <-wsr.migrateCh:
		t.Fatal("stale poll response from previous epoch triggered migration")
	default:
	}

	// A poll response captured at epochB from pod-c MUST trigger migration and
	// clear currentServer synchronously.
	wsr.observeServerID(epochB, "pod-c")
	select {
	case <-wsr.migrateCh:
	default:
		t.Fatal("mismatched server ID at current epoch did not trigger migration")
	}
	if got, _ := wsr.currentServer(); got != "" {
		t.Errorf("currentServer() after migration trigger = %q, want empty", got)
	}
}

func TestWSSessionDrainWaitsForActiveStream(t *testing.T) {
	c1, c2 := net.Pipe()
	clientSess, err := yamux.Client(c1, httprelay.YamuxConfig())
	if err != nil {
		t.Fatalf("yamux.Client() failed: %v", err)
	}
	defer clientSess.Close()
	serverSess, err := yamux.Server(c2, httprelay.YamuxConfig())
	if err != nil {
		t.Fatalf("yamux.Server() failed: %v", err)
	}
	defer serverSess.Close()

	ws := &wsSession{serverID: "pod-a", sess: serverSess}
	accepted := make(chan net.Conn, 1)
	go func() {
		conn, err := ws.Accept()
		if err == nil {
			accepted <- conn
		}
	}()

	peerStream, err := clientSess.Open()
	if err != nil {
		t.Fatalf("clientSess.Open() failed: %v", err)
	}
	defer peerStream.Close()
	srvConn := <-accepted

	// Draining while a stream is active sends GoAway but keeps the session open.
	ws.drain()
	select {
	case <-serverSess.CloseChan():
		t.Fatal("drain() closed session while stream was still active")
	default:
	}

	// Closing the last active stream closes the draining session automatically.
	if err := srvConn.Close(); err != nil {
		t.Fatalf("srvConn.Close() failed: %v", err)
	}
	select {
	case <-serverSess.CloseChan():
	case <-time.After(2 * time.Second):
		t.Fatal("draining session stayed open after last active stream closed")
	}
}
