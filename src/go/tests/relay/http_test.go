package main

import (
	"bytes"
	"fmt"
	"io"
	"net/http"
	"strings"
	"testing"
	"testing/synctest"
	"time"

	"github.com/googlecloudrobotics/core/src/go/cmd/http-relay-client/client"
	rt "github.com/googlecloudrobotics/core/src/go/tests/relay"
)

func setupRelay(t *testing.T, handler http.Handler) *rt.InMemoryRelayEnv {
	t.Helper()

	config := client.DefaultClientConfig()
	config.RelayScheme = "http"
	config.BackendScheme = "http"
	config.DisableAuthForRemote = true

	return rt.SetupInMemoryRelay(t, config, handler, rt.SetupRelayOptions{})
}

func TestHttpResponse(t *testing.T) {
	synctest.Test(t, func(t *testing.T) {
		expectedResponse := []byte("Unit test response.")

		env := setupRelay(t, http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
			w.Write(expectedResponse)
		}))

		// Invoke the backend function through the relay.
		relayAddress := fmt.Sprint(env.RelayURL, "/client/server_name/")
		res, err := env.Client.Get(relayAddress)
		if err != nil {
			t.Fatalf("Server responded with an error. Error %v", err)
		}
		defer res.Body.Close()
		observedResponse, err := io.ReadAll(res.Body)
		if !bytes.Equal(observedResponse, expectedResponse) {
			t.Errorf("Received wrong response.\n\tExpected: %s\n\tObserved: %s", expectedResponse, observedResponse)
		}
	})
}

func TestHttpTimeout(t *testing.T) {
	synctest.Test(t, func(t *testing.T) {
		// Setup a backend server which will create a timeout and result in a 503.
		handler := http.TimeoutHandler(http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
			time.Sleep(2 * time.Second)
		}), 1*time.Second, "Timeout")

		env := setupRelay(t, handler)

		// Hit the backend function through the relay and verify that the relay
		// forwards the 503 timeout.
		relayAddress := fmt.Sprint(env.RelayURL, "/client/server_name/")
		res, err := env.Client.Get(relayAddress)
		if err != nil {
			t.Errorf("Server responded with an error. Error: %+v", err)
			return
		}
		res.Body.Close()
		if res.StatusCode != 503 {
			t.Errorf("No timeout error received. Observed: %d", res.StatusCode)
		}
		// Advance fake time so the inner handler goroutine spawned by http.TimeoutHandler finishes its 2s sleep.
		time.Sleep(2 * time.Second)
	})
}

func TestHttpErrorPropagation(t *testing.T) {
	tests := []struct {
		name       string
		statusCode int
	}{
		{"Propagate http.StatusBadRequest", http.StatusBadRequest},                           // 400
		{"Propagate http.StatusUnauthorized", http.StatusUnauthorized},                       // 401
		{"Propagate http.StatusPaymentRequired", http.StatusPaymentRequired},                 // 402
		{"Propagate http.StatusForbidden", http.StatusForbidden},                             // 403
		{"Propagate http.StatusNotFound", http.StatusNotFound},                               // 404
		{"Propagate http.StatusMethodNotAllowed", http.StatusMethodNotAllowed},               // 405
		{"Propagate http.StatusInternalServerError", http.StatusInternalServerError},         // 500
		{"Propagate http.StatusNotImplemented", http.StatusNotImplemented},                   // 501
		{"Propagate http.StatusBadGateway", http.StatusBadGateway},                           // 502
		{"Propagate http.StatusServiceUnavailable", http.StatusServiceUnavailable},           // 503
		{"Propagate http.StatusGatewayTimeout", http.StatusGatewayTimeout},                   // 504
		{"Propagate http.StatusHTTPVersionNotSupported", http.StatusHTTPVersionNotSupported}, // 505
	}

	for _, test := range tests {
		// Invoke a sub-test
		t.Run(test.name, func(t *testing.T) {
			synctest.Test(t, func(t *testing.T) {
				env := setupRelay(t, http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
					w.WriteHeader(test.statusCode)
				}))

				// Invoke the backend function through the relay.
				relayAddress := fmt.Sprint(env.RelayURL, "/client/server_name/")
				res, err := env.Client.Get(relayAddress)
				if err != nil {
					t.Fatalf("Server responded with an error. Error %v", err)
				}
				defer res.Body.Close()
				if res.StatusCode != test.statusCode {
					t.Errorf("Server responded with an unexpected status code.\n\tExpected: %v\n\tObserved: %v", test.statusCode, res.StatusCode)
				}
			})
		})
	}
}

func TestHttpChunkedRequestBody(t *testing.T) {
	synctest.Test(t, func(t *testing.T) {
		expectedRequestBody := []byte("chunk1-chunk2-chunk3")
		expectedResponseBody := []byte("received: chunk1-chunk2-chunk3")

		env := setupRelay(t, http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
			if r.Method != http.MethodPost {
				http.Error(w, "expected POST method", http.StatusMethodNotAllowed)
				return
			}
			body, err := io.ReadAll(r.Body)
			if err != nil {
				http.Error(w, fmt.Sprintf("failed to read request body: %v", err), http.StatusInternalServerError)
				return
			}
			if !bytes.Equal(body, expectedRequestBody) {
				http.Error(w, fmt.Sprintf("unexpected body: got %q, want %q", body, expectedRequestBody), http.StatusBadRequest)
				return
			}
			w.WriteHeader(http.StatusOK)
			w.Write(append([]byte("received: "), body...))
		}))

		// Use an io.Pipe to stream chunks in the request body (Transfer-Encoding: chunked).
		pr, pw := io.Pipe()
		go func() {
			defer pw.Close()
			chunks := [][]byte{[]byte("chunk1-"), []byte("chunk2-"), []byte("chunk3")}
			for _, chunk := range chunks {
				if _, err := pw.Write(chunk); err != nil {
					t.Errorf("failed to write chunk to pipe: %v", err)
					return
				}
			}
		}()

		relayAddress := fmt.Sprint(env.RelayURL, "/client/server_name/upload")
		req, err := http.NewRequestWithContext(t.Context(), http.MethodPost, relayAddress, pr)
		if err != nil {
			t.Fatalf("failed to create request: %v", err)
		}
		req.ContentLength = -1 // Force Transfer-Encoding: chunked

		client := *env.Client
		client.Timeout = 5 * time.Second
		res, err := client.Do(req)
		if err != nil {
			t.Fatalf("request through relay failed: %v", err)
		}
		defer res.Body.Close()

		if res.StatusCode != http.StatusOK {
			respBody, _ := io.ReadAll(res.Body)
			t.Fatalf("unexpected status code %d: %s", res.StatusCode, respBody)
		}

		observedResponse, err := io.ReadAll(res.Body)
		if err != nil {
			t.Fatalf("failed to read response body: %v", err)
		}
		if !bytes.Equal(observedResponse, expectedResponseBody) {
			t.Errorf("received wrong response.\n\tExpected: %s\n\tObserved: %s", expectedResponseBody, observedResponse)
		}
	})
}

// setupTunnelRelay is setupRelay for a relay client that does not poll, so
// that requests can only use the WebSocket tunnel. Tests that use it have to
// run in rt.TunnelSyncTest.
func setupTunnelRelay(t *testing.T, handler http.Handler) *rt.InMemoryRelayEnv {
	t.Helper()

	config := client.DefaultClientConfig()
	config.NumPendingRequests = 0

	return rt.SetupInMemoryRelay(t, config, handler, rt.SetupRelayOptions{EnableTunnel: true})
}

func TestHTTPRequestBodyOverWebSocketTunnel(t *testing.T) {
	rt.TunnelSyncTest(t, func(t *testing.T) {
		env := setupTunnelRelay(t, http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
			body, err := io.ReadAll(r.Body)
			if err != nil {
				http.Error(w, err.Error(), http.StatusInternalServerError)
				return
			}
			// The backend still works on the request after reading the body.
			time.Sleep(time.Second)
			_, _ = fmt.Fprintf(w, "received: %s", body)
		}))

		targetURL := env.RelayURL + "/client/server_name/upload"
		req, err := http.NewRequestWithContext(t.Context(), http.MethodPost, targetURL, strings.NewReader("request body"))
		if err != nil {
			t.Fatalf("http.NewRequestWithContext(%q) failed: %v", targetURL, err)
		}
		req.Header.Set("Content-Type", "text/plain")
		res, err := env.Client.Do(req)
		if err != nil {
			t.Fatalf("POST %q failed: %v", targetURL, err)
		}
		defer res.Body.Close() // read-only response body
		got, err := io.ReadAll(res.Body)
		if err != nil {
			t.Fatalf("io.ReadAll(POST %q) failed: %v", targetURL, err)
		}
		if want := "received: request body"; res.StatusCode != http.StatusOK || string(got) != want {
			t.Errorf("POST %q = (%d, %q), want (%d, %q)", targetURL, res.StatusCode, got, http.StatusOK, want)
		}
	})
}

// TestHTTPUpgradeOverWebSocketTunnel tests a request that the backend answers
// with 101 Switching Protocols, like kubectl exec or a WebSocket.
func TestHTTPUpgradeOverWebSocketTunnel(t *testing.T) {
	rt.TunnelSyncTest(t, func(t *testing.T) {
		env := setupTunnelRelay(t, http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
			conn, rw, err := http.NewResponseController(w).Hijack()
			if err != nil {
				http.Error(w, err.Error(), http.StatusInternalServerError)
				return
			}
			defer func() { _ = conn.Close() }() // best-effort teardown
			if _, err := rw.WriteString("HTTP/1.1 101 Switching Protocols\r\nConnection: Upgrade\r\nUpgrade: echo\r\n\r\n"); err != nil {
				return
			}
			if err := rw.Flush(); err != nil {
				return
			}
			_, _ = io.Copy(conn, rw) // echo until the client closes the upgraded stream
		}))

		targetURL := env.RelayURL + "/client/server_name/echo"
		req, err := http.NewRequestWithContext(t.Context(), http.MethodGet, targetURL, nil)
		if err != nil {
			t.Fatalf("http.NewRequestWithContext(%q) failed: %v", targetURL, err)
		}
		req.Header.Set("Connection", "Upgrade")
		req.Header.Set("Upgrade", "echo")
		res, err := env.Client.Do(req)
		if err != nil {
			t.Fatalf("GET %q failed: %v", targetURL, err)
		}
		defer res.Body.Close() // upgraded stream closed on exit
		if res.StatusCode != http.StatusSwitchingProtocols {
			t.Fatalf("GET %q status = %d, want %d", targetURL, res.StatusCode, http.StatusSwitchingProtocols)
		}
		conn, ok := res.Body.(io.ReadWriter)
		if !ok {
			t.Fatalf("GET %q response body type = %T, want io.ReadWriter", targetURL, res.Body)
		}
		for _, want := range []string{"hello", "world"} {
			if _, err := io.WriteString(conn, want); err != nil {
				t.Fatalf("io.WriteString(conn, %q) failed: %v", want, err)
			}
			got := make([]byte, len(want))
			if _, err := io.ReadFull(conn, got); err != nil {
				t.Fatalf("io.ReadFull(conn) after writing %q failed: %v", want, err)
			}
			if string(got) != want {
				t.Errorf("io.ReadFull(conn) after writing %q = %q, want %q", want, got, want)
			}
		}
	})
}
