package main

import (
	"bytes"
	"fmt"
	"io"
	"net/http"
	"strings"
	"sync"
	"testing"
	"testing/synctest"
	"time"

	"github.com/googlecloudrobotics/core/src/go/cmd/http-relay-client/client"
	rt "github.com/googlecloudrobotics/core/src/go/tests/relay"
)

func setupRelay(t *testing.T, serverName string, handler http.Handler) *rt.InMemoryRelayEnv {
	t.Helper()

	config := client.DefaultClientConfig()
	config.ServerName = serverName

	return rt.SetupInMemoryRelay(t, config, handler, rt.SetupRelayOptions{
		SetupHTTPClients: func(relayHTTPClient, backendHTTPClient *http.Client) {
			relayHTTPClient.Transport = rt.NewSwappableTransport(relayHTTPClient.Transport)
		},
	})
}

func expectServerRequest(t *testing.T, serverName string) func(req *http.Request) {
	return func(req *http.Request) {
		t.Helper()
		expectedPath := "/server/request"
		if expectedPath != req.URL.Path {
			t.Errorf("expected request to %q, but got %q", expectedPath, req.URL.Path)
		}
		if server := req.URL.Query().Get("server"); serverName != server {
			t.Errorf("expected server query to contain %q, but got %q", serverName, server)
		}
		if server := req.Header.Get("X-Server-Name"); serverName != server {
			t.Errorf("expected X-Server-Name header to be %q, but got %q", serverName, server)
		}
	}
}

func expectServerResponse(t *testing.T, serverName string) func(req *http.Request) {
	return func(req *http.Request) {
		t.Helper()
		expectedPath := "/server/response"
		if expectedPath != req.URL.Path {
			t.Errorf("expected request to %q, but got %q", expectedPath, req.URL.Path)
		}
		if req.Method != http.MethodPost {
			t.Errorf("expected request method to be %q, but got %q", http.MethodPost, req.Method)
		}
		if server := req.Header.Get("X-Server-Name"); serverName != server {
			t.Errorf("expected X-Server-Name header to be %q, but got %q", serverName, server)
		}
	}
}

// TestMoveRelayServer tests that when a scale up occurs and the reverse proxy moved an existing
// server to a new pod, new user clients can eventually reach the backend.
func TestMoveRelayServer(t *testing.T) {
	synctest.Test(t, func(t *testing.T) {
		expectedResp := []byte("serverA response")
		envA := setupRelay(t, "serverA", http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
			w.Write(expectedResp)
		}))

		envB := setupRelay(t, "serverB", http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
			w.Write([]byte("serverB response"))
		}))

		// simulate a scale up event and the server is moved to a new pod
		synctest.Wait()
		mockTransport := rt.NewMockTransport(t, envB.Client.Transport)
		envA.Client.Transport.(*rt.SwappableTransport).SwapBackend(mockTransport)

		// user clients should hit the new server, but receive 503 because relay client still on old server.
		mockTransport.ExpectRequest(func(req *http.Request) {
			expectedPath := "/client/serverA"
			if expectedPath != req.URL.Path {
				t.Errorf("expected request to %q, but got %q", expectedPath, req.URL.Path)
			}
		})
		mockTransport.ExpectRequest(expectServerRequest(t, "serverA"))

		resp, err := envA.Client.Get(fmt.Sprint(envA.RelayURL, "/client/serverA"))
		if err != nil {
			t.Fatal(err)
		}
		if resp.StatusCode != http.StatusServiceUnavailable {
			t.Errorf("expected status %d, but got %d", http.StatusServiceUnavailable, resp.StatusCode)
		}
		resp.Body.Close()

		// wait until the relay client times out and reconnect to the new server
		synctest.Sleep(30 * time.Second)

		clientRequestCount := 0
		serverRequestCount := 0
		serverResponseCount := 0
		expectServerOrClientRequest := func(req *http.Request) {
			if strings.HasPrefix(req.URL.Path, "/client") {
				clientRequestCount++
				expectedPath := "/client/serverA"
				if expectedPath != req.URL.Path {
					t.Errorf("expected request to %q, but got %q", expectedPath, req.URL.Path)
				}
			} else if strings.HasPrefix(req.URL.Path, "/server/request") {
				serverRequestCount++
				expectServerRequest(t, "serverA")(req)
			} else if strings.HasPrefix(req.URL.Path, "/server/response") {
				serverResponseCount++
				expectServerResponse(t, "serverA")(req)
			}
		}
		mockTransport.ExpectRequest(expectServerOrClientRequest)
		mockTransport.ExpectRequest(expectServerOrClientRequest)
		mockTransport.ExpectRequest(expectServerOrClientRequest)

		resp, err = envA.Client.Get(fmt.Sprint(envA.RelayURL, "/client/serverA"))
		if err != nil {
			t.Fatal(err)
		}
		if resp.StatusCode != http.StatusOK {
			t.Errorf("expected status %d, but got %d", http.StatusOK, resp.StatusCode)
		}
		body, err := io.ReadAll(resp.Body)
		resp.Body.Close()
		if err != nil {
			t.Fatal(err)
		}
		if !bytes.Equal(expectedResp, body) {
			t.Errorf("expected to receive %q, but got %q", expectedResp, body)
		}

		if clientRequestCount != 1 {
			t.Errorf("expected %d client requests, got %d", 1, clientRequestCount)
		}
		if serverRequestCount != 1 {
			t.Errorf("expected %d server requests, got %d", 1, serverRequestCount)
		}
		if serverResponseCount != 1 {
			t.Errorf("expected %d server responses, got %d", 1, serverResponseCount)
		}
	})
}

// TestMoveRelayServerDuringUserRequest tests that when a scale up occurs and the reverse proxy moved an existing
// server to a new pod, existing user clients can continue to receive data.
func TestMoveRelayServerDuringUserRequest(t *testing.T) {
	t.Skip("not supported")
	synctest.Test(t, func(t *testing.T) {
		sendChunks := make(chan []byte)
		defer close(sendChunks)
		envA := setupRelay(t, "serverA", http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
			rc := http.NewResponseController(w)
			w.WriteHeader(200)
			rc.Flush()
			for chunk := range sendChunks {
				if _, err := w.Write(chunk); err != nil {
					return
				}
				if err := rc.Flush(); err != nil {
					return
				}
			}
		}))

		envB := setupRelay(t, "serverB", http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
			w.Write([]byte("serverB response"))
		}))

		resp, err := envA.Client.Get(fmt.Sprint(envA.RelayURL, "/client/serverA"))
		if err != nil {
			t.Fatal(err)
		}
		type readResult struct {
			data []byte
			err  error
		}
		body := make(chan readResult)
		go func() {
			buf := make([]byte, 1024)
			defer close(body)
			defer resp.Body.Close()
			for {
				n, err := resp.Body.Read(buf)
				body <- readResult{data: bytes.Clone(buf[:n]), err: err}
				if err != nil {
					break
				}
			}
		}()
		defer func() {
			for range body {
			}
		}()

		data := []byte("chunk 1")
		sendChunks <- data
		select {
		case result := <-body:
			if result.err != nil {
				t.Fatal(result.err)
			}
			if !bytes.Equal(result.data, data) {
				t.Errorf("expected %q to contain %q", result.data, data)
			}
		case <-time.After(time.Second):
			t.Error("did not receive chunk 1")
		}

		// simulate a scale up event and the server is moved to a new pod
		synctest.Wait()
		mockTransport := rt.NewMockTransport(t, envB.Client.Transport)
		envA.Client.Transport.(*rt.SwappableTransport).SwapBackend(mockTransport)

		mockTransport.ExpectRequest(expectServerResponse(t, "serverA"))

		data = []byte("chunk 2")
		sendChunks <- data
		select {
		case result := <-body:
			if result.err != nil {
				t.Fatal(result.err)
			}
			if !bytes.Equal(result.data, data) {
				t.Errorf("expected %q to contain %q", result.data, data)
			}
		case <-time.After(time.Second):
			t.Error("did not receive chunk 2")
		}
	})
}

// mustGet returns status and body of a user-client request to the relay.
func mustGet(t *testing.T, env *rt.InMemoryRelayEnv, path string) (int, string) {
	t.Helper()
	resp, err := env.Client.Get(env.RelayURL + path)
	if err != nil {
		t.Fatalf("GET %q failed: %v", path, err)
	}
	defer resp.Body.Close()
	body, err := io.ReadAll(resp.Body)
	if err != nil {
		t.Fatalf("io.ReadAll() for GET %q failed: %v", path, err)
	}
	return resp.StatusCode, string(body)
}

// tunnelRecorder is a transport for a relay client that keeps the connections
// of the WebSocket tunnels that the relay client opens, so that a test can cut
// them.
type tunnelRecorder struct {
	http.RoundTripper
	mu      sync.Mutex
	tunnels []io.Closer
}

func (r *tunnelRecorder) RoundTrip(req *http.Request) (*http.Response, error) {
	resp, err := r.RoundTripper.RoundTrip(req)
	if err == nil && resp.StatusCode == http.StatusSwitchingProtocols {
		r.mu.Lock()
		r.tunnels = append(r.tunnels, resp.Body)
		r.mu.Unlock()
	}
	return resp, err
}

func (r *tunnelRecorder) cut() {
	r.mu.Lock()
	defer r.mu.Unlock()
	for _, tunnel := range r.tunnels {
		tunnel.Close()
	}
}

// TestTunnelLoss tests what happens when the connection of the tunnel is cut:
// requests that are open fail, which polling avoids by sending each part of a
// response again until it arrives. The relay client opens the tunnel again at
// once, and new requests use it.
func TestTunnelLoss(t *testing.T) {
	rt.TunnelSyncTest(t, func(t *testing.T) {
		tunnels := &tunnelRecorder{}
		env := rt.SetupInMemoryRelay(t, client.DefaultClientConfig(), http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
			w.Write([]byte("response"))
			if r.URL.Path == "/stream" {
				http.NewResponseController(w).Flush()
				<-r.Context().Done()
			}
		}), rt.SetupRelayOptions{
			EnableTunnel: true,
			SetupHTTPClients: func(relayHTTPClient, backendHTTPClient *http.Client) {
				tunnels.RoundTripper = relayHTTPClient.Transport
				relayHTTPClient.Transport = tunnels
			},
		})
		if !env.RelayServer.HasTunnel("server_name") {
			t.Fatal("HasTunnel(\"server_name\") = false, want true")
		}

		streamURL := env.RelayURL + "/client/server_name/stream"
		stream, err := env.Client.Get(streamURL)
		if err != nil {
			t.Fatalf("GET %q failed: %v", streamURL, err)
		}
		defer stream.Body.Close()
		if _, err := io.ReadFull(stream.Body, make([]byte, len("response"))); err != nil {
			t.Fatalf("io.ReadFull() for GET %q failed: %v", streamURL, err)
		}

		// Keep the tunnel open long enough that losing it triggers an
		// immediate reconnect rather than backoff.
		time.Sleep(time.Second)

		tunnels.cut()
		if rest, err := io.ReadAll(stream.Body); err == nil {
			t.Errorf("io.ReadAll() after tunnel cut = (%q, nil), want non-nil error", rest)
		}
		synctest.Wait()
		tunnels.mu.Lock()
		opened := len(tunnels.tunnels)
		tunnels.mu.Unlock()
		if opened != 2 {
			t.Errorf("opened tunnels = %d, want 2", opened)
		}
		if !env.RelayServer.HasTunnel("server_name") {
			t.Fatal("HasTunnel(\"server_name\") = false after reconnect, want true")
		}
		status, body := mustGet(t, env, "/client/server_name/")
		if status != http.StatusOK || body != "response" {
			t.Errorf("GET %q = (%d, %q), want (%d, %q)", "/client/server_name/", status, body, http.StatusOK, "response")
		}
	})
}
