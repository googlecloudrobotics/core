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

package main

import (
	"context"
	"fmt"
	"io"
	"log/slog"
	"net"
	"net/http"
	"strconv"
	"strings"
	"sync/atomic"
	"testing"
	"time"

	"github.com/googlecloudrobotics/core/src/go/cmd/http-relay-client/client"
	"github.com/googlecloudrobotics/core/src/go/cmd/http-relay-server/server"
	rt "github.com/googlecloudrobotics/core/src/go/tests/relay"
	"google.golang.org/grpc"
	"google.golang.org/grpc/credentials/insecure"
	"google.golang.org/grpc/metadata"
)

type zeroReader struct{}

func (r *zeroReader) Read(p []byte) (int, error) {
	for i := range p {
		p[i] = 0
	}
	return len(p), nil
}

func BenchmarkThroughput(b *testing.B) {
	sizes := []struct {
		name string
		size int64
	}{
		{"1KB", 1024},
		{"1MB", 1024 * 1024},
		{"10MB", 10 * 1024 * 1024},
		{"100MB", 100 * 1024 * 1024},
	}

	if !testing.Short() {
		sizes = append(sizes, struct {
			name string
			size int64
		}{"1GB", 1024 * 1024 * 1024})
	}

	blockSizes := []int{10 * 1024, 64 * 1024, 256 * 1024}
	maxChunkSizes := []int{50 * 1024, 256 * 1024, 1024 * 1024}

	for _, s := range sizes {
		for _, bs := range blockSizes {
			for _, mcs := range maxChunkSizes {
				b.Run(fmt.Sprintf("Size%s/Block%d/Chunk%d", s.name, bs, mcs), func(b *testing.B) {
					config := client.DefaultClientConfig()
					config.BlockSize = bs
					config.MaxChunkSize = mcs
					config.ServerName = "bench-server"
					config.DisableAuthForRemote = true
					config.RelayScheme = "http"
					config.BackendScheme = "http"

					env, backendLn, cleanup := rt.SetupRelay(b, config)
					defer cleanup()

					mux := http.NewServeMux()
					mux.HandleFunc("/", func(w http.ResponseWriter, r *http.Request) {
						w.Header().Set("Content-Type", "application/octet-stream")
						io.CopyN(w, &zeroReader{}, s.size)
					})
					backendServer := &http.Server{Handler: mux}
					go backendServer.Serve(backendLn)
					defer backendServer.Close()

					rt.WaitForClient(b, env.RelayPort, config.ServerName)

					relayURL := fmt.Sprintf("http://127.0.0.1:%d/client/%s/", env.RelayPort, config.ServerName)

					b.ResetTimer()
					for i := 0; i < b.N; i++ {
						resp, err := http.Get(relayURL)
						if err != nil {
							b.Fatal(err)
						}
						n, err := io.Copy(io.Discard, resp.Body)
						resp.Body.Close()
						if err != nil {
							b.Fatal(err)
						}
						if n != s.size {
							b.Fatalf("expected %d bytes, got %d", s.size, n)
						}
					}
					b.SetBytes(s.size)
				})
			}
		}
	}
}

const benchServerName = "bench-server"

func init() {
	// Info logs of the relay end up in the middle of the result lines, which
	// tools like benchstat can't parse then.
	slog.SetLogLoggerLevel(slog.LevelError)
}

// relayRTTs are the simulated round-trip times between relay client and relay
// server. On localhost the round trips of the relay protocol are almost free,
// while in production they dominate.
var relayRTTs = []time.Duration{0, 20 * time.Millisecond}

// benchRelay is a relay with latency between relay client and relay server.
type benchRelay struct {
	relayPort int
	backendLn net.Listener

	rtt     time.Duration
	handler http.Handler
	// relayRequests counts the requests of the relay client.
	relayRequests atomic.Int64
}

func (r *benchRelay) ServeHTTP(w http.ResponseWriter, req *http.Request) {
	if strings.HasPrefix(req.URL.Path, "/server/") {
		r.relayRequests.Add(1)
		// For the user client, delaying the request by a round trip is the
		// same as delaying request and response by half of it.
		time.Sleep(r.rtt)
	}
	r.handler.ServeHTTP(w, req)
}

func setupBenchRelay(b *testing.B, rtt time.Duration, config client.ClientConfig) *benchRelay {
	b.Helper()
	relayLn, err := net.Listen("tcp", "127.0.0.1:0")
	if err != nil {
		b.Fatal(err)
	}
	backendLn, err := net.Listen("tcp", "127.0.0.1:0")
	if err != nil {
		b.Fatal(err)
	}
	r := &benchRelay{
		relayPort: relayLn.Addr().(*net.TCPAddr).Port,
		backendLn: backendLn,
		rtt:       rtt,
		handler:   server.NewServer(server.Config{RequestBodyStreaming: true}).Handler(),
	}
	relayServer := &http.Server{Handler: r}
	go relayServer.Serve(relayLn)

	config.ServerName = benchServerName
	config.RequestBodyStreaming = true
	config.DisableAuthForRemote = true
	config.RelayScheme = "http"
	config.BackendScheme = "http"
	config.RelayAddress = relayLn.Addr().String()
	config.BackendAddress = backendLn.Addr().String()
	ctx, cancel := context.WithCancel(context.Background())
	go client.NewClient(config).Start(ctx)

	b.Cleanup(func() {
		cancel()
		relayServer.Close()
		backendLn.Close()
	})
	return r
}

// run benchmarks op and reports how many requests of the relay client it took.
func (r *benchRelay) run(b *testing.B, op func()) {
	b.Helper()
	b.ReportAllocs()
	start := r.relayRequests.Load()
	b.ResetTimer()
	for i := 0; i < b.N; i++ {
		op()
	}
	b.StopTimer()
	b.ReportMetric(float64(r.relayRequests.Load()-start)/float64(b.N), "relay-reqs/op")
}

func BenchmarkUpload(b *testing.B) {
	sizes := []struct {
		name string
		size int64
	}{
		{"1KB", 1024},
		{"1MB", 1024 * 1024},
		{"64MB", 64 * 1024 * 1024},
	}

	for _, s := range sizes {
		for _, rtt := range relayRTTs {
			b.Run(fmt.Sprintf("Size%s/RTT%s", s.name, rtt), func(b *testing.B) {
				relay := setupBenchRelay(b, rtt, client.DefaultClientConfig())

				backendServer := &http.Server{Handler: http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
					n, _ := io.Copy(io.Discard, r.Body)
					fmt.Fprint(w, n)
				})}
				go backendServer.Serve(relay.backendLn)
				defer backendServer.Close()

				rt.WaitForClient(b, relay.relayPort, benchServerName)

				relayURL := fmt.Sprintf("http://127.0.0.1:%d/client/%s/", relay.relayPort, benchServerName)
				want := strconv.FormatInt(s.size, 10)

				b.SetBytes(s.size)
				relay.run(b, func() {
					resp, err := http.Post(relayURL, "application/octet-stream", io.LimitReader(&zeroReader{}, s.size))
					if err != nil {
						b.Fatal(err)
					}
					got, err := io.ReadAll(resp.Body)
					resp.Body.Close()
					if err != nil {
						b.Fatal(err)
					}
					if string(got) != want {
						b.Fatalf("backend received %q bytes, want %q", got, want)
					}
				})
			})
		}
	}
}

type echoServer struct {
	rt.UnimplementedTestServiceServer
}

func (s *echoServer) Unary(ctx context.Context, req *rt.StringMessage) (*rt.StringMessage, error) {
	return req, nil
}

func (s *echoServer) BiDiStream(stream rt.TestService_BiDiStreamServer) error {
	for {
		in, err := stream.Recv()
		if err == io.EOF {
			return nil
		}
		if err != nil {
			return err
		}
		if err := stream.Send(in); err != nil {
			return err
		}
	}
}

// setupBenchGRPC starts an echo server behind a relay. The returned context
// routes calls to it.
func setupBenchGRPC(b *testing.B, rtt time.Duration) (*benchRelay, rt.TestServiceClient, context.Context) {
	b.Helper()
	config := client.DefaultClientConfig()
	config.ForceHttp2 = true
	relay := setupBenchRelay(b, rtt, config)

	grpcServer := grpc.NewServer()
	rt.RegisterTestServiceServer(grpcServer, &echoServer{})
	go grpcServer.Serve(relay.backendLn)
	b.Cleanup(grpcServer.Stop)

	rt.WaitForClient(b, relay.relayPort, benchServerName)

	conn, err := grpc.NewClient(fmt.Sprintf("127.0.0.1:%d", relay.relayPort), grpc.WithTransportCredentials(insecure.NewCredentials()))
	if err != nil {
		b.Fatal(err)
	}
	b.Cleanup(func() { conn.Close() })

	ctx := metadata.AppendToOutgoingContext(b.Context(), "x-server-name", benchServerName)
	return relay, rt.NewTestServiceClient(conn), ctx
}

func BenchmarkGRPCUnary(b *testing.B) {
	for _, rtt := range relayRTTs {
		b.Run(fmt.Sprintf("RTT%s", rtt), func(b *testing.B) {
			relay, grpcClient, ctx := setupBenchGRPC(b, rtt)
			msg := &rt.StringMessage{Value: "hello"}

			relay.run(b, func() {
				if _, err := grpcClient.Unary(ctx, msg); err != nil {
					b.Fatal(err)
				}
			})
		})
	}
}

// BenchmarkGRPCBiDiStream measures the round trip of a message on an open
// stream, for example a command and its status on a robot session.
func BenchmarkGRPCBiDiStream(b *testing.B) {
	for _, rtt := range relayRTTs {
		b.Run(fmt.Sprintf("RTT%s", rtt), func(b *testing.B) {
			relay, grpcClient, ctx := setupBenchGRPC(b, rtt)
			stream, err := grpcClient.BiDiStream(ctx)
			if err != nil {
				b.Fatal(err)
			}
			msg := &rt.StringMessage{Value: "hello"}

			relay.run(b, func() {
				if err := stream.Send(msg); err != nil {
					b.Fatal(err)
				}
				if _, err := stream.Recv(); err != nil {
					b.Fatal(err)
				}
			})

			stream.CloseSend()
			if _, err := stream.Recv(); err != io.EOF {
				b.Fatalf("stream ended with %v, want EOF", err)
			}
		})
	}
}
