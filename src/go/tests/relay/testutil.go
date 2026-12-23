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

package relay

import (
	"bytes"
	"context"
	"fmt"
	"io"
	"net"
	"net/http"
	"net/http/httptest"
	"runtime"
	"strings"
	"sync"
	"sync/atomic"
	"testing"
	"testing/synctest"
	"time"

	"github.com/googlecloudrobotics/core/src/go/cmd/http-relay-client/client"
	"github.com/googlecloudrobotics/core/src/go/cmd/http-relay-server/server"
)

// listenAndPort opens a TCP listener on a random free port on 127.0.0.1.
func listenAndPort(t testing.TB) (net.Listener, int) {
	t.Helper()
	ln, err := net.Listen("tcp", "127.0.0.1:0")
	if err != nil {
		t.Fatalf("failed to listen: %v", err)
	}
	return ln, ln.Addr().(*net.TCPAddr).Port
}

// waitForRelay waits for the relay server at the given port to become healthy.
func waitForRelay(t testing.TB, relayPort int) {
	t.Helper()
	deadline := time.Now().Add(10 * time.Second)
	for {
		if time.Now().After(deadline) {
			t.Fatal("timeout waiting for relay server healthz")
		}
		res, err := http.Get(fmt.Sprintf("http://127.0.0.1:%d/healthz", relayPort))
		if err == nil {
			res.Body.Close()
			if res.StatusCode == http.StatusOK {
				break
			}
		}
		time.Sleep(100 * time.Millisecond)
	}
}

// WaitForClient waits for the relay client to register with the relay server.
func WaitForClient(t testing.TB, relayPort int, serverName string) {
	t.Helper()
	relayAddress := fmt.Sprintf("http://127.0.0.1:%d/client/%s/", relayPort, serverName)
	deadline := time.Now().Add(10 * time.Second)
	for {
		if time.Now().After(deadline) {
			t.Fatal("timeout waiting for relay client registration")
		}
		res, err := http.Get(relayAddress)
		if err == nil {
			body, _ := io.ReadAll(res.Body)
			res.Body.Close()
			if res.StatusCode == http.StatusServiceUnavailable && bytes.Contains(body, []byte("unknown client")) {
				time.Sleep(100 * time.Millisecond)
				continue
			}
			break
		}
		time.Sleep(100 * time.Millisecond)
	}
}

// startRelay starts a relay server on the given listener and a relay client with the given configs.
func startRelay(t testing.TB, ctx context.Context, relayLn net.Listener, serverConfig server.Config, clientConfig client.ClientConfig) {
	t.Helper()
	relayServer := server.NewServer(serverConfig)
	go relayServer.StartOnListener(ctx, relayLn)

	relayClient := client.NewClient(clientConfig)
	go relayClient.Start(ctx)
}

// RelayEnv holds the configuration for a relay test environment.
type RelayEnv struct {
	RelayPort   int
	BackendPort int
}

// InMemoryRelayEnv holds an in-memory relay test environment backed by httptest.NewTestServer.
type InMemoryRelayEnv struct {
	Client      *http.Client
	RelayURL    string
	RelayServer *server.Server
}

type SetupRelayOptions struct {
	SetupHTTPClients func(relayHTTPClient, backendHTTPClient *http.Client)
	// EnableTunnel connects relay client and relay server over the WebSocket
	// tunnel as well. Tests that use it have to run in TunnelSyncTest.
	EnableTunnel bool
}

// TunnelSyncTest runs f inside a synctest bubble and clears yamux's global
// timerPool before and after.
//
// hashicorp/yamux keeps a package-level sync.Pool of time.Timer values. A timer
// created inside one synctest bubble belongs to that bubble; reusing it in
// another bubble or outside a bubble panics, and reusing a non-bubble timer
// inside a bubble uses the real clock instead of the fake clock. Two runtime.GC
// calls are needed to clear a sync.Pool because the first moves entries to the
// pool's victim cache and the second drops them.
//
// Callers must not use t.Parallel(), because the shared timerPool cannot be
// isolated between concurrent tests.
func TunnelSyncTest(t *testing.T, f func(t *testing.T)) {
	t.Helper()
	clearPool := func() {
		runtime.GC()
		runtime.GC()
	}
	clearPool()
	defer clearPool()
	synctest.Test(t, f)
}

// SetupInMemoryRelay creates an in-memory relay environment using httptest.NewTestServer,
// suitable for use with testing/synctest.
func SetupInMemoryRelay(t testing.TB, config client.ClientConfig, backendHandler http.Handler, opts SetupRelayOptions) *InMemoryRelayEnv {
	t.Helper()

	relayServer := server.NewServer(server.Config{
		BlockSize:    10 * 1024,
		EnableTunnel: opts.EnableTunnel,
	})
	relayTS := httptest.NewTestServer(t, relayServer.Handler())
	backendTS := httptest.NewTestServer(t, backendHandler)

	// Calling Client() initializes URL on the unstarted in-memory test servers.
	relayHTTPClient := relayTS.Client()
	backendHTTPClient := *backendTS.Client()
	backendHTTPClient.CheckRedirect = func(*http.Request, []*http.Request) error {
		return http.ErrUseLastResponse
	}
	if opts.SetupHTTPClients != nil {
		opts.SetupHTTPClients(relayHTTPClient, &backendHTTPClient)
	}

	if config.EnableTunnel && !opts.EnableTunnel {
		t.Fatal("SetupInMemoryRelay: set SetupRelayOptions.EnableTunnel instead of config.EnableTunnel")
	}
	config.EnableTunnel = opts.EnableTunnel
	if opts.EnableTunnel {
		config.RelayScheme = "http"
		config.RelayAddress = strings.TrimPrefix(relayTS.URL, "http://")
		config.BackendScheme = "http"
		config.BackendAddress = strings.TrimPrefix(backendTS.URL, "http://")
	}

	relayClient := client.NewClient(config)
	reaperCtx, cancelReaper := context.WithCancel(context.Background())
	var wg sync.WaitGroup
	wg.Go(func() {
		relayServer.StartReaper(reaperCtx)
	})
	wg.Go(func() {
		relayClient.StartWithClients(t.Context(), relayHTTPClient, &backendHTTPClient)
	})

	t.Cleanup(func() {
		synctest.Wait()
		cancelReaper()
		relayTS.CloseClientConnections()
		backendTS.CloseClientConnections()
		wg.Wait()
	})

	// Wait until the relay client goroutine has registered its pending request with the in-memory relay server.
	synctest.Wait()

	return &InMemoryRelayEnv{
		Client:      relayHTTPClient,
		RelayURL:    relayTS.URL,
		RelayServer: relayServer,
	}
}

// SetupRelay creates a new relay environment with a relay server and client.
// It returns the environment, a listener for the backend server, and a cleanup function.
func SetupRelay(t testing.TB, config client.ClientConfig) (*RelayEnv, net.Listener, func()) {
	t.Helper()
	return SetupRelayWithServerConfig(t, server.Config{BlockSize: 10 * 1024}, config)
}

// SetupRelayWithServerConfig creates a new relay environment with explicit
// server and client configurations.
func SetupRelayWithServerConfig(t testing.TB, serverConfig server.Config, config client.ClientConfig) (*RelayEnv, net.Listener, func()) {
	t.Helper()

	backendLn, backendPort := listenAndPort(t)
	relayLn, relayPort := listenAndPort(t)

	config.RelayAddress = fmt.Sprintf("127.0.0.1:%d", relayPort)
	config.BackendAddress = fmt.Sprintf("127.0.0.1:%d", backendPort)

	ctx, cancel := context.WithCancel(context.Background())
	startRelay(t, ctx, relayLn, serverConfig, config)
	waitForRelay(t, relayPort)

	cleanup := func() {
		cancel()
		backendLn.Close()
		// Do not close relayLn here; server.StartOnListener handles it via Shutdown.
	}

	return &RelayEnv{
		RelayPort:   relayPort,
		BackendPort: backendPort,
	}, backendLn, cleanup
}

// MockTransport wraps a `http.RoundTripper` with assertion.
// If the transport receives requests without an expectation, it will be reported as an error in the test.
type MockTransport struct {
	t          *testing.T
	impl       http.RoundTripper
	expectReqs []func(req *http.Request)
	m          sync.Mutex
}

func (m *MockTransport) RoundTrip(req *http.Request) (*http.Response, error) {
	m.m.Lock()
	if len(m.expectReqs) == 0 {
		m.m.Unlock()
		m.t.Errorf("unexpected request %s %s", req.Method, req.URL)
		return m.impl.RoundTrip(req)
	}
	expect := m.expectReqs[0]
	m.expectReqs = m.expectReqs[1:]
	m.m.Unlock()
	expect(req)
	return m.impl.RoundTrip(req)
}

func (m *MockTransport) ExpectRequest(expect func(req *http.Request)) {
	m.expectReqs = append(m.expectReqs, expect)
}

func NewMockTransport(t *testing.T, impl http.RoundTripper) *MockTransport {
	m := &MockTransport{t: t, impl: impl}
	t.Cleanup(func() {
		m.m.Lock()
		defer m.m.Unlock()
		if len(m.expectReqs) != 0 {
			t.Errorf("%d expected requests were not received", len(m.expectReqs))
		}
	})
	return m
}

// SwappableTransport is a concurrency-safe http.RoundTripper whose underlying
// transport can be replaced at runtime without mutating http.Client.Transport.
type SwappableTransport struct {
	current atomic.Pointer[http.RoundTripper]
}

func NewSwappableTransport(backend http.RoundTripper) *SwappableTransport {
	t := &SwappableTransport{}
	t.current.Store(&backend)
	return t
}

func (t *SwappableTransport) RoundTrip(req *http.Request) (*http.Response, error) {
	return (*t.current.Load()).RoundTrip(req)
}

func (t *SwappableTransport) SwapBackend(backend http.RoundTripper) {
	t.current.Store(&backend)
}
