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

// mustGet returns status and body of a user-client request to the relay.
func mustGet(t *testing.T, env *rt.InMemoryRelayEnv, path string) (int, string) {
	t.Helper()
	resp, err := env.Client.Get(env.RelayURL + path)
	if err != nil {
		t.Fatalf("GET %s failed: %v", path, err)
	}
	defer resp.Body.Close()
	body, err := io.ReadAll(resp.Body)
	if err != nil {
		t.Fatalf("GET %s: reading the body failed: %v", path, err)
	}
	return resp.StatusCode, string(body)
}

// moveDelay is how long it takes the relay client to follow a move to another
// relay-server instance: the poll that is open on the old instance ends after
// 30s, the next one reaches the new instance, and the tunnel is opened again
// after at most 1.5s.
const moveDelay = 32 * time.Second

// TestMoveRelayServerOverWebSocket tests that the tunnel follows when the
// reverse proxy moves a relay client to another relay-server instance.
func TestMoveRelayServerOverWebSocket(t *testing.T) {
	rt.WSSyncTest(t, func(t *testing.T) {
		envA := setupWSRelay(t, "serverA", http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
			w.Write([]byte("serverA response"))
		}))
		envB := setupWSRelay(t, "serverB", http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
			w.Write([]byte("serverB response"))
		}))
		if !envA.RelayServer.HasWSSession("serverA") || envB.RelayServer.HasWSSession("serverA") {
			t.Fatal("before the move, the tunnel of serverA is not on its own relay server only")
		}

		// simulate a scale up event and the server is moved to a new pod
		envA.Client.Transport.(*rt.SwappableTransport).SwapBackend(envB.Client.Transport)

		// As with polling, user clients get 503 until the relay client is
		// there as well.
		if status, _ := mustGet(t, envB, "/client/serverA"); status != http.StatusServiceUnavailable {
			t.Errorf("GET /client/serverA right after the move: status = %d, want %d", status, http.StatusServiceUnavailable)
		}

		synctest.Sleep(moveDelay)
		if !envB.RelayServer.HasWSSession("serverA") {
			t.Error("the new relay server has no tunnel after the move")
		}
		if envA.RelayServer.HasWSSession("serverA") {
			t.Error("the old relay server still has the idle tunnel after the move")
		}
		status, body := mustGet(t, envB, "/client/serverA")
		if want := "serverA response"; status != http.StatusOK || body != want {
			t.Errorf("GET /client/serverA after the move = %d %q, want %d %q", status, body, http.StatusOK, want)
		}
	})
}

// TestMoveRelayServerDuringUserRequestOverWebSocket tests that a request that
// is open during a move finishes on the old tunnel, which polling cannot do
// (see TestMoveRelayServerDuringUserRequest), and that the old tunnel is
// closed afterwards.
func TestMoveRelayServerDuringUserRequestOverWebSocket(t *testing.T) {
	rt.WSSyncTest(t, func(t *testing.T) {
		chunks := make(chan string)
		envA := setupWSRelay(t, "serverA", http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
			if r.URL.Path != "/stream" {
				w.Write([]byte("serverA response"))
				return
			}
			rc := http.NewResponseController(w)
			rc.Flush()
			for chunk := range chunks {
				w.Write([]byte(chunk))
				rc.Flush()
			}
		}))
		envB := setupWSRelay(t, "serverB", http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
			w.Write([]byte("serverB response"))
		}))

		stream, err := envA.Client.Get(envA.RelayURL + "/client/serverA/stream")
		if err != nil {
			t.Fatal(err)
		}
		defer stream.Body.Close()
		readChunk := func(want string) {
			t.Helper()
			chunks <- want
			got := make([]byte, len(want))
			if _, err := io.ReadFull(stream.Body, got); err != nil || string(got) != want {
				t.Fatalf("read chunk %q, %v from the open request, want %q", got, err, want)
			}
		}
		readChunk("chunk 1")

		// simulate a scale up event and the server is moved to a new pod
		envA.Client.Transport.(*rt.SwappableTransport).SwapBackend(envB.Client.Transport)
		synctest.Sleep(moveDelay)

		status, body := mustGet(t, envB, "/client/serverA")
		if want := "serverA response"; status != http.StatusOK || body != want {
			t.Errorf("GET /client/serverA after the move = %d %q, want %d %q", status, body, http.StatusOK, want)
		}
		readChunk("chunk 2")

		close(chunks)
		if rest, err := io.ReadAll(stream.Body); err != nil || len(rest) != 0 {
			t.Errorf("end of the open request = %q, %v, want a clean end", rest, err)
		}
		// The relay client looks every second whether the old tunnel is idle.
		synctest.Sleep(time.Second)
		if envA.RelayServer.HasWSSession("serverA") {
			t.Error("the old relay server still has the tunnel after its last request ended")
		}
	})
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
// response again until it arrives. New requests use polling until the relay
// client has opened the tunnel again.
func TestTunnelLoss(t *testing.T) {
	rt.WSSyncTest(t, func(t *testing.T) {
		tunnels := &tunnelRecorder{}
		env := rt.SetupInMemoryRelay(t, client.DefaultClientConfig(), http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
			w.Write([]byte("response"))
			if r.URL.Path == "/stream" {
				http.NewResponseController(w).Flush()
				<-r.Context().Done()
			}
		}), rt.SetupRelayOptions{
			WSWire: true,
			SetupHTTPClients: func(relayHTTPClient, backendHTTPClient *http.Client) {
				tunnels.RoundTripper = relayHTTPClient.Transport
				relayHTTPClient.Transport = tunnels
			},
		})
		if !env.RelayServer.HasWSSession("server_name") {
			t.Fatal("the relay server has no tunnel")
		}

		stream, err := env.Client.Get(env.RelayURL + "/client/server_name/stream")
		if err != nil {
			t.Fatal(err)
		}
		defer stream.Body.Close()
		if _, err := io.ReadFull(stream.Body, make([]byte, len("response"))); err != nil {
			t.Fatalf("reading the start of the open request failed: %v", err)
		}

		tunnels.cut()
		if rest, err := io.ReadAll(stream.Body); err == nil {
			t.Errorf("the open request ended cleanly with %q after the tunnel was cut, want an error", rest)
		}
		synctest.Wait()
		if env.RelayServer.HasWSSession("server_name") {
			t.Error("the relay server still has the tunnel that was cut")
		}
		status, body := mustGet(t, env, "/client/server_name/")
		if status != http.StatusOK || body != "response" {
			t.Errorf("GET over polling, without the tunnel = %d %q, want %d %q", status, body, http.StatusOK, "response")
		}

		// The relay client waits at most 1.5s before it opens the first new
		// tunnel.
		synctest.Sleep(2 * time.Second)
		if !env.RelayServer.HasWSSession("server_name") {
			t.Fatal("the relay server has no new tunnel 2s after the tunnel was cut")
		}
		status, body = mustGet(t, env, "/client/server_name/")
		if status != http.StatusOK || body != "response" {
			t.Errorf("GET over the new tunnel = %d %q, want %d %q", status, body, http.StatusOK, "response")
		}
	})
}
