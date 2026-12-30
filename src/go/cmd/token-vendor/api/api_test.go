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

package api

import (
	"context"
	"errors"
	"net"
	"net/http"
	"sync"
	"testing"
	"time"
)

type closeNotifyListener struct {
	net.Listener
	once   sync.Once
	closed chan struct{}
}

func (l *closeNotifyListener) Close() error {
	err := l.Listener.Close()
	l.once.Do(func() { close(l.closed) })
	return err
}

type blockingServer struct {
	addr    string
	cancel  context.CancelFunc
	started chan struct{}
	release chan struct{}
	closed  chan struct{}
	done    chan error
}

func startBlockingServer(t *testing.T, shutdownTimeout time.Duration) blockingServer {
	t.Helper()
	raw, err := net.Listen("tcp", "127.0.0.1:0")
	if err != nil {
		t.Fatalf("listen: %v", err)
	}
	ln := &closeNotifyListener{Listener: raw, closed: make(chan struct{})}
	bs := blockingServer{
		addr:    raw.Addr().String(),
		started: make(chan struct{}),
		release: make(chan struct{}),
		closed:  ln.closed,
		done:    make(chan error, 1),
	}
	mux := http.NewServeMux()
	mux.HandleFunc("/slow", func(w http.ResponseWriter, r *http.Request) {
		close(bs.started)
		<-bs.release
		w.WriteHeader(http.StatusOK)
	})
	var ctx context.Context
	ctx, bs.cancel = context.WithCancel(t.Context())
	go func() {
		bs.done <- serve(ctx, ln, mux, shutdownTimeout)
	}()
	return bs
}

func TestSetupAndServeLifecycle(t *testing.T) {
	if err := SetupAndServe(t.Context(), "127.0.0.1:-1"); err == nil {
		t.Fatal("SetupAndServe with invalid port returned nil, want error")
	}
	ctx, cancel := context.WithCancel(t.Context())
	cancel()
	if err := SetupAndServe(ctx, "127.0.0.1:0"); err != nil {
		t.Fatalf("SetupAndServe with canceled context = %v, want nil", err)
	}
}

func TestServeReturnsListenerError(t *testing.T) {
	ln, err := net.Listen("tcp", "127.0.0.1:0")
	if err != nil {
		t.Fatalf("listen: %v", err)
	}
	_ = ln.Close()
	if err := serve(t.Context(), ln, http.NewServeMux(), time.Second); err == nil || errors.Is(err, http.ErrServerClosed) {
		t.Fatalf("serve on closed listener = %v, want non-ErrServerClosed error", err)
	}
}

func TestServeDrainsInFlightAndClosesKeepAlive(t *testing.T) {
	bs := startBlockingServer(t, time.Second)
	var releaseOnce sync.Once
	release := func() { releaseOnce.Do(func() { close(bs.release) }) }
	t.Cleanup(release)

	transport := &http.Transport{}
	t.Cleanup(transport.CloseIdleConnections)
	client := &http.Client{Transport: transport}

	type result struct {
		resp *http.Response
		err  error
	}
	respCh := make(chan result, 1)
	go func() {
		resp, err := client.Get("http://" + bs.addr + "/slow")
		respCh <- result{resp: resp, err: err}
	}()

	<-bs.started
	bs.cancel()

	// net/http sets inShutdown before closing listeners, so waiting here avoids a race on Connection: close.
	select {
	case <-bs.closed:
	case <-time.After(time.Second):
		t.Fatal("listener remained open after context cancellation")
	}

	select {
	case err := <-bs.done:
		t.Fatalf("serve returned before in-flight request completed: %v", err)
	default:
	}

	release()
	res := <-respCh
	if res.err != nil {
		t.Fatalf("in-flight request failed: %v", res.err)
	}
	_ = res.resp.Body.Close()
	if res.resp.StatusCode != http.StatusOK {
		t.Fatalf("status = %d, want %d", res.resp.StatusCode, http.StatusOK)
	}
	if !res.resp.Close {
		t.Fatal("expected Connection: close on response during shutdown")
	}
	if err := <-bs.done; err != nil {
		t.Fatalf("serve returned error on clean shutdown: %v", err)
	}
}

func TestServeShutdownTimeout(t *testing.T) {
	bs := startBlockingServer(t, 30*time.Millisecond)
	t.Cleanup(func() { close(bs.release) })

	transport := &http.Transport{}
	t.Cleanup(transport.CloseIdleConnections)
	getErr := make(chan error, 1)
	go func() {
		resp, err := (&http.Client{Transport: transport}).Get("http://" + bs.addr + "/slow")
		if err == nil {
			_ = resp.Body.Close()
		}
		getErr <- err
	}()

	<-bs.started
	bs.cancel()
	if err := <-bs.done; !errors.Is(err, context.DeadlineExceeded) {
		t.Fatalf("serve error = %v, want context.DeadlineExceeded", err)
	}
	select {
	case err := <-getErr:
		if err == nil {
			t.Fatal("in-flight client Get succeeded after shutdown timeout, want connection error")
		}
	case <-time.After(time.Second):
		t.Fatal("in-flight connection was not force-closed after shutdown timeout")
	}
}
