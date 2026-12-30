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
	"net"
	"sync"
	"testing"
	"time"

	authv3 "github.com/envoyproxy/go-control-plane/envoy/service/auth/v3"
	"google.golang.org/grpc"
	"google.golang.org/grpc/credentials/insecure"
)

type blockingAuthzServer struct {
	authv3.UnimplementedAuthorizationServer
	started chan struct{}
	release chan struct{}
}

func (s *blockingAuthzServer) Check(context.Context, *authv3.CheckRequest) (*authv3.CheckResponse, error) {
	close(s.started)
	<-s.release
	return &authv3.CheckResponse{}, nil
}

func TestServeAndDrainWaitsForBothServers(t *testing.T) {
	ln, err := net.Listen("tcp", "127.0.0.1:0")
	if err != nil {
		t.Fatalf("listen: %v", err)
	}
	authz := &blockingAuthzServer{
		started: make(chan struct{}),
		release: make(chan struct{}),
	}
	grpcServer := grpc.NewServer()
	authv3.RegisterAuthorizationServer(grpcServer, authz)

	httpDraining := make(chan struct{})
	httpRelease := make(chan struct{})
	var releaseOnce sync.Once
	releaseAll := func() {
		releaseOnce.Do(func() {
			select {
			case <-httpRelease:
			default:
				close(httpRelease)
			}
			select {
			case <-authz.release:
			default:
				close(authz.release)
			}
		})
	}
	t.Cleanup(releaseAll)

	ctx, cancel := context.WithCancel(t.Context())
	done := make(chan error, 1)
	go func() {
		done <- serveAndDrain(ctx, grpcServer, ln, func(runCtx context.Context) error {
			<-runCtx.Done()
			close(httpDraining)
			<-httpRelease
			return nil
		})
	}()

	conn, err := grpc.NewClient(ln.Addr().String(), grpc.WithTransportCredentials(insecure.NewCredentials()))
	if err != nil {
		t.Fatalf("dial grpc: %v", err)
	}
	t.Cleanup(func() { _ = conn.Close() })

	rpcErr := make(chan error, 1)
	go func() {
		_, err := authv3.NewAuthorizationClient(conn).Check(t.Context(), &authv3.CheckRequest{})
		rpcErr <- err
	}()

	<-authz.started
	cancel()
	<-httpDraining

	assertRunning := func(stage string) {
		t.Helper()
		select {
		case err := <-done:
			t.Fatalf("serveAndDrain returned early while %s: %v", stage, err)
		case <-time.After(25 * time.Millisecond):
		}
	}
	assertRunning("both servers are draining")

	close(httpRelease)
	assertRunning("gRPC RPC is still in flight")

	close(authz.release)
	if err := <-rpcErr; err != nil {
		t.Fatalf("in-flight gRPC Check failed: %v", err)
	}
	if err := <-done; err != nil {
		t.Fatalf("serveAndDrain returned error: %v", err)
	}
}

func TestServeAndDrainPropagatesErrors(t *testing.T) {
	t.Run("http error stops grpc and returns error", func(t *testing.T) {
		ln, err := net.Listen("tcp", "127.0.0.1:0")
		if err != nil {
			t.Fatalf("listen: %v", err)
		}
		sentinel := errors.New("http boom")
		err = serveAndDrain(t.Context(), grpc.NewServer(), ln, func(context.Context) error {
			return sentinel
		})
		if !errors.Is(err, sentinel) {
			t.Fatalf("serveAndDrain error = %v, want %v", err, sentinel)
		}
	})

	t.Run("grpc error cancels http and returns error", func(t *testing.T) {
		ln, err := net.Listen("tcp", "127.0.0.1:0")
		if err != nil {
			t.Fatalf("listen: %v", err)
		}
		_ = ln.Close()
		done := make(chan error, 1)
		go func() {
			done <- serveAndDrain(t.Context(), grpc.NewServer(), ln, func(runCtx context.Context) error {
				<-runCtx.Done()
				return nil
			})
		}()
		select {
		case err := <-done:
			if err == nil {
				t.Fatal("serveAndDrain error = nil, want gRPC serve error")
			}
		case <-time.After(time.Second):
			t.Fatal("serveAndDrain did not cancel HTTP after gRPC failure")
		}
	})
}
