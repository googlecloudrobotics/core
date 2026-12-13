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

// Package main runs a local HTTP relay client.
//
// See the documentation of ../http-relay-server/main.go for details about
// the system architecture. In a nutshell, this program pulls serialized HTTP
// requests from a remote relay server, redirects them to a local backend, and
// posts the serialized response to the relay server.
package main

import (
	"context"
	"flag"
	"fmt"
	"log/slog"
	"net/http"
	_ "net/http/pprof"
	"os"
	"os/signal"
	"syscall"

	"github.com/googlecloudrobotics/core/src/go/cmd/http-relay-client/client"
	"github.com/googlecloudrobotics/core/src/go/pkg/telemetry"
	"github.com/googlecloudrobotics/ilog"
)

var (
	config client.ClientConfig

	stackdriverProjectID string
	otlpEndpoint         string
	traceProbability     float64
	logLevel             int
	pprofPort            int
)

func init() {
	config = client.DefaultClientConfig()

	// We set the default values for all command line flags to be equal to the
	// values in the default client config to ensure consistency between the two.
	flag.StringVar(&config.BackendScheme, "backend_scheme", config.BackendScheme,
		"Connection scheme (http, https) for connection from relay "+
			"client to backend server")
	flag.StringVar(&config.BackendAddress, "backend_address", config.BackendAddress,
		"Hostname of the backend server as seen by the relay client")
	flag.StringVar(&config.BackendPath, "backend_path", config.BackendPath,
		"Path prefix for backend requests (default: none)")
	flag.BoolVar(&config.PreserveHost, "preserve_host", config.PreserveHost,
		"Preserve Host header of the original request for "+
			"compatibility with cross-origin request checks.")
	flag.StringVar(&config.RelayScheme, "relay_scheme", config.RelayScheme,
		"Connection scheme (http, https) for connection from relay "+
			"client to relay server")
	flag.StringVar(&config.RelayAddress, "relay_address", config.RelayAddress,
		"Hostname of the relay server as seen by the relay client")
	flag.StringVar(&config.RelayPrefix, "relay_prefix", config.RelayPrefix,
		"Path prefix for the relay server")
	flag.StringVar(&config.ServerName, "server_name", config.ServerName,
		"Fetch requests from the relay server for this server name")
	flag.StringVar(&config.AuthenticationTokenFile, "authentication_token_file", config.AuthenticationTokenFile,
		"File with authentication token for backend requests")
	flag.StringVar(&config.RootCAFile, "root_ca_file", config.RootCAFile,
		"File with root CA cert for SSL")
	flag.IntVar(&config.MaxChunkSize, "max_chunk_size", config.MaxChunkSize,
		"Max size of data in bytes to accumulate before sending to the peer")
	flag.IntVar(&config.BlockSize, "block_size", config.BlockSize,
		"Size of i/o buffer in bytes")
	flag.IntVar(&config.NumPendingRequests, "num_pending_requests", config.NumPendingRequests,
		"Number of pending http requests to the relay")
	flag.IntVar(&config.MaxIdleConnsPerHost, "max_idle_conns_per_host", config.MaxIdleConnsPerHost,
		"The maximum number of idle (keep-alive) connections to keep per-host")
	flag.BoolVar(&config.DisableHttp2, "disable_http2", config.DisableHttp2,
		"Disable http2 protocol usage (e.g. for channels that use special streaming protocols such as SPDY).")
	flag.BoolVar(&config.ForceHttp2, "force_http2", config.ForceHttp2,
		"Force enable http2 protocol usage through the use of go's http2 transport (e.g. when relaying grpc).")
	flag.BoolVar(&config.EnableTunnel, "enable_tunnel", config.EnableTunnel,
		"Keep a WebSocket tunnel to the relay server open alongside HTTP polling. A relay server that supports the tunnel uses it for requests instead of polling.")
	flag.BoolVar(&config.DisableAuthForRemote, "disable_auth_for_remote", config.DisableAuthForRemote,
		"Disable auth when talking to the relay server for local testing.")

	// Tracing flags are client-independent variables and initialized independently.
	flag.StringVar(&stackdriverProjectID, "trace-stackdriver-project-id", "",
		"If not empty, traces will be uploaded to this Google Cloud Project. Mutually exclusive with --trace-otlp-endpoint.")
	flag.StringVar(&otlpEndpoint, "trace-otlp-endpoint", "",
		"If not empty, traces will be exported over OTLP gRPC to this endpoint URL (http:// for plaintext, https:// for TLS, e.g. http://otel-collector:4317). Mutually exclusive with --trace-stackdriver-project-id.")
	flag.Float64Var(&traceProbability, "trace-probability", 1e-4,
		"Probability of sampling a root trace span (0.0 to 1.0).")
	flag.IntVar(&logLevel, "log_level", int(slog.LevelInfo),
		"the log message level required to be logged")
	flag.IntVar(&pprofPort, "pprof_port", 0, "If non-zero, serves pprof endpoints on this port.")
}

func setupTracing(ctx context.Context, stackdriverProjectID, otlpEndpoint string, traceProbability float64) (func(context.Context) error, error) {
	if stackdriverProjectID != "" && otlpEndpoint != "" {
		return nil, fmt.Errorf("--trace-stackdriver-project-id and --trace-otlp-endpoint are mutually exclusive")
	}
	if otlpEndpoint != "" {
		tp, err := telemetry.SetupOTLPTracing(ctx, otlpEndpoint, "http-relay-client", traceProbability)
		if err != nil {
			return nil, fmt.Errorf("setup OTLP tracing (endpoint %q): %w", otlpEndpoint, err)
		}
		return tp.Shutdown, nil
	}
	if stackdriverProjectID != "" {
		tp, err := telemetry.SetupCloudTracing(ctx, stackdriverProjectID, "http-relay-client", traceProbability)
		if err != nil {
			return nil, fmt.Errorf("setup Cloud Tracing (project %q): %w", stackdriverProjectID, err)
		}
		return tp.Shutdown, nil
	}
	return nil, nil
}

func main() {
	flag.Parse()
	if pprofPort != 0 {
		go func() {
			slog.Info("Starting pprof server", slog.Int("port", pprofPort))
			err := http.ListenAndServe(fmt.Sprintf(":%d", pprofPort), nil)
			slog.Error("pprof server failed", ilog.Err(err))
		}()
	}
	logHandler := ilog.NewLogHandler(slog.Level(logLevel), os.Stderr)
	slog.SetDefault(slog.New(logHandler))

	ctx, stop := signal.NotifyContext(context.Background(), os.Interrupt, syscall.SIGTERM)
	defer stop()

	shutdownTracing, err := setupTracing(ctx, stackdriverProjectID, otlpEndpoint, traceProbability)
	if err != nil {
		slog.Error("Failed to setup tracing", ilog.Err(err))
		os.Exit(1)
	}
	if shutdownTracing != nil {
		defer shutdownTracing(context.Background())
	}

	client := client.NewClient(config)
	client.Start(ctx)
}
