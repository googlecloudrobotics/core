package main

import (
	"bytes"
	"fmt"
	"io"
	"net/http"
	"runtime"
	"strings"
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
		if server := req.URL.Query().Get("server"); serverName != server {
			t.Errorf("expected server query to be %q, but got %q", serverName, server)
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

func setupWSRelay(t *testing.T, serverName string, handler http.Handler) *rt.InMemoryRelayEnv {
	t.Helper()

	config := client.DefaultClientConfig()
	config.ServerName = serverName

	return rt.SetupInMemoryRelay(t, config, handler, rt.SetupRelayOptions{
		WSWire: true,
		SetupHTTPClients: func(relayHTTPClient, backendHTTPClient *http.Client) {
			relayHTTPClient.Transport = rt.NewSwappableTransport(relayHTTPClient.Transport)
		},
	})
}

// TestMoveRelayServerOverWebSocket tests that when consistent hashing moves a
// backend from one relay-server replica to another, the relay client migrates
// its WebSocket tunnel to the new replica and closes the old tunnel.
func TestMoveRelayServerOverWebSocket(t *testing.T) {
	// hashicorp/yamux pools time.Timers in a package-level sync.Pool; clear it
	// after the bubble exits so subsequent synctest bubbles do not reuse a
	// timer bound to this bubble.
	t.Cleanup(func() {
		runtime.GC()
		runtime.GC()
	})
	synctest.Test(t, func(t *testing.T) {
		expectedResp := []byte("serverA ws response")
		envA := setupWSRelay(t, "serverA", http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
			w.Write(expectedResp)
		}))
		envB := setupWSRelay(t, "serverB", http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
			w.Write([]byte("serverB ws response"))
		}))

		synctest.Wait()
		if !envA.RelayServer.HasWSSession("serverA") {
			t.Fatal("envA does not have WebSocket session for serverA before move")
		}
		if envB.RelayServer.HasWSSession("serverA") {
			t.Fatal("envB unexpectedly has WebSocket session for serverA before move")
		}

		// Simulate a scale-up event moving serverA's hash bucket to envB.
		envA.Client.Transport.(*rt.SwappableTransport).SwapBackend(envB.Client.Transport)

		// User clients hit envB immediately and get 503 until serverA's poll
		// times out on envA and hits envB.
		resp, err := envB.Client.Get(fmt.Sprint(envB.RelayURL, "/client/serverA"))
		if err != nil {
			t.Fatal(err)
		}
		resp.Body.Close()
		if resp.StatusCode != http.StatusServiceUnavailable {
			t.Errorf("expected status %d before migration, got %d", http.StatusServiceUnavailable, resp.StatusCode)
		}

		// Wait for the in-flight poll on envA to time out; the next poll hits
		// envB with envA's X-Relay-Server-Id, gets an immediate 408 with envB's
		// ID, and migrates /server/ws to envB.
		synctest.Sleep(30 * time.Second)
		synctest.Wait()

		if !envB.RelayServer.HasWSSession("serverA") {
			t.Fatal("envB does not have WebSocket session for serverA after shard move")
		}
		if envA.RelayServer.HasWSSession("serverA") {
			t.Fatal("envA still has stale WebSocket session for serverA after idle shard move")
		}

		// New user requests to envB should now flow over envB's WebSocket tunnel.
		resp, err = envB.Client.Get(fmt.Sprint(envB.RelayURL, "/client/serverA"))
		if err != nil {
			t.Fatal(err)
		}
		body, err := io.ReadAll(resp.Body)
		resp.Body.Close()
		if err != nil {
			t.Fatal(err)
		}
		if resp.StatusCode != http.StatusOK {
			t.Errorf("expected status %d after migration, got %d", http.StatusOK, resp.StatusCode)
		}
		if !bytes.Equal(expectedResp, body) {
			t.Errorf("expected %q, got %q", expectedResp, body)
		}
	})
}

// TestMoveRelayServerDuringUserRequestOverWebSocket tests that when consistent
// hashing moves a backend to a new replica while a streaming request is open on
// the old replica, the in-flight stream finishes cleanly on the draining tunnel
// while new requests are served over a fresh tunnel on the new replica.
func TestMoveRelayServerDuringUserRequestOverWebSocket(t *testing.T) {
	t.Cleanup(func() {
		runtime.GC()
		runtime.GC()
	})
	synctest.Test(t, func(t *testing.T) {
		sendChunks := make(chan []byte)
		envA := setupWSRelay(t, "serverA", http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
			if r.URL.Path == "/unary" {
				w.Write([]byte("unary after move"))
				return
			}
			rc := http.NewResponseController(w)
			w.WriteHeader(http.StatusOK)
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
		envB := setupWSRelay(t, "serverB", http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
			w.Write([]byte("serverB response"))
		}))

		synctest.Wait()
		if !envA.RelayServer.HasWSSession("serverA") {
			t.Fatal("envA does not have WebSocket session for serverA")
		}

		// Open a streaming request on envA before the shard move.
		streamResp, err := envA.Client.Get(fmt.Sprint(envA.RelayURL, "/client/serverA/stream"))
		if err != nil {
			t.Fatal(err)
		}
		type readResult struct {
			data []byte
			err  error
		}
		bodyCh := make(chan readResult)
		go func() {
			buf := make([]byte, 1024)
			defer close(bodyCh)
			defer streamResp.Body.Close()
			for {
				n, err := streamResp.Body.Read(buf)
				if n > 0 || err != nil {
					bodyCh <- readResult{data: bytes.Clone(buf[:n]), err: err}
				}
				if err != nil {
					return
				}
			}
		}()

		sendChunks <- []byte("chunk 1")
		if res := <-bodyCh; res.err != nil || string(res.data) != "chunk 1" {
			t.Fatalf("first chunk = (%q, %v), want (%q, nil)", res.data, res.err, "chunk 1")
		}

		// Simulate a scale-up moving serverA to envB while the stream is open.
		synctest.Wait()
		envA.Client.Transport.(*rt.SwappableTransport).SwapBackend(envB.Client.Transport)
		synctest.Sleep(30 * time.Second)
		synctest.Wait()

		if !envB.RelayServer.HasWSSession("serverA") {
			t.Fatal("envB does not have WebSocket session for serverA after shard move")
		}

		// New requests routed to envB succeed over the new WebSocket tunnel.
		unaryResp, err := envB.Client.Get(fmt.Sprint(envB.RelayURL, "/client/serverA/unary"))
		if err != nil {
			t.Fatal(err)
		}
		unaryBody, err := io.ReadAll(unaryResp.Body)
		unaryResp.Body.Close()
		if err != nil {
			t.Fatal(err)
		}
		if unaryResp.StatusCode != http.StatusOK || string(unaryBody) != "unary after move" {
			t.Errorf("unary after move = (%d, %q), want (200, %q)", unaryResp.StatusCode, unaryBody, "unary after move")
		}

		// The existing stream on envA still delivers subsequent chunks cleanly.
		sendChunks <- []byte("chunk 2")
		if res := <-bodyCh; res.err != nil || string(res.data) != "chunk 2" {
			t.Fatalf("second chunk after move = (%q, %v), want (%q, nil)", res.data, res.err, "chunk 2")
		}

		// Closing the stream finishes draining and cleans up envA's session.
		close(sendChunks)
		for res := range bodyCh {
			if res.err != nil && res.err != io.EOF {
				t.Fatalf("unexpected error closing draining stream: %v", res.err)
			}
		}
		synctest.Wait()
		if envA.RelayServer.HasWSSession("serverA") {
			t.Error("envA still has draining WebSocket session after active stream finished")
		}
	})
}
