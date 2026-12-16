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

// Package main runs a multiplexing HTTP relay server.
//
// It exists to make HTTP endpoints on robots accessible without a public
// endpoint. It binds to a public endpoint accessible by both user-client and
// backend and works together with a relay-client that's colocated with the
// backend.
//
// For more details, see README.md.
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
	"time"

	"github.com/googlecloudrobotics/core/src/go/cmd/http-relay-server/server"
	"github.com/googlecloudrobotics/core/src/go/pkg/telemetry"
	"github.com/googlecloudrobotics/ilog"
	"github.com/prometheus/client_golang/prometheus"
	otelprom "go.opentelemetry.io/otel/exporters/prometheus"
	sdkmetric "go.opentelemetry.io/otel/sdk/metric"
	"go.opentelemetry.io/otel/semconv/v1.43.0/httpconv"
)

var (
	port      = flag.Int("port", server.DefaultPort, "Port number to listen on")
	blockSize = flag.Int("block_size", server.DefaultBlockSize,
		"Size of i/o buffer in bytes")
	stackdriverProjectID = flag.String("trace-stackdriver-project-id", "",
		"If not empty, traces will be uploaded to this Google Cloud Project.")
	traceProbability = flag.Float64("trace-probability", 1e-4,
		"Probability of sampling a root trace span (0.0 to 1.0).")
	logLevel = flag.Int("log_level", int(slog.LevelInfo),
		"the log message level required to be logged")
	inactiveRequestTimeout = flag.Duration("inactive_request_timeout", server.DefaultInactiveRequestTimeout,
		"Timeout for inactive requests. In particular, this sets a limit on how long the backend can wait before writing headers and the response status.")
	inactiveBackendTimeout = flag.Duration("inactive_backend_timeout", server.DefaultInactiveBackendTimeout,
		"Timeout for inactive backends. Backends (robots) that have not shown any activity for this duration will be cleaned up along with their metrics.")
	pprofPort     = flag.Int("pprof_port", 0, "If non-zero, serves pprof endpoints on this port.")
	shutdownDelay = flag.Duration("shutdown_delay", 2*time.Second,
		"How long to keep accepting HTTP requests after SIGTERM, so that load balancers can stop sending new ones. With --enable_tunnel, /server/ws returns 503 and relay clients are asked to reconnect meanwhile.")
	enableTunnel = flag.Bool("enable_tunnel", false, "Accept WebSocket yamux tunnels from relay clients. If false, relay clients fall back to HTTP polling.")
	tunnelMaxAge = flag.Duration("tunnel_max_age", time.Hour,
		"Hard maximum lifetime of a single WebSocket tunnel before forced close (<= 0 disables forced close and periodic rotation).")
	tunnelReconnectAge = flag.Duration("tunnel_reconnect_age", 50*time.Minute,
		"How long a WebSocket tunnel stays open before asking the relay client to open a replacement (jittered downward up to 10%; <= 0 disables periodic rotation; requires --tunnel_max_age > 0).")
	tunnelWaitTimeout = flag.Duration("tunnel_wait_timeout", 10*time.Second,
		"How long caller requests wait for a WebSocket tunnel to connect on relay-client startup or reconnect (<= 0 disables waiting).")
	tunnelStartupWaitWindow = flag.Duration("tunnel_startup_wait_window", 30*time.Second,
		"How long after server start a fresh server waits for never-seen relay clients when --tunnel_wait_timeout > 0 (<= 0 disables startup waiting).")
)

func main() {
	flag.Parse()
	if *pprofPort != 0 {
		go func() {
			slog.Info("Starting pprof server", slog.Int("port", *pprofPort))
			err := http.ListenAndServe(fmt.Sprintf(":%d", *pprofPort), nil)
			slog.Error("pprof server failed", ilog.Err(err))
		}()
	}
	logHandler := ilog.NewLogHandler(slog.Level(*logLevel), os.Stderr)
	slog.SetDefault(slog.New(logHandler))

	ctx, stop := signal.NotifyContext(context.Background(), os.Interrupt, syscall.SIGTERM)
	defer stop()

	if *stackdriverProjectID != "" {
		tp, err := telemetry.SetupCloudTracing(
			ctx,
			*stackdriverProjectID,
			"http-relay-server",
			*traceProbability,
		)
		if err != nil {
			slog.Error("Failed to setup Cloud Tracing", slog.String("Project", *stackdriverProjectID), ilog.Err(err))
			os.Exit(1)
		}
		defer tp.Shutdown(context.Background())
	}

	// Serve OpenTelemetry metrics on /metrics alongside the broker_* metrics
	// via the default Prometheus registry.
	mp, err := newMeterProvider(prometheus.DefaultRegisterer)
	if err != nil {
		slog.ErrorContext(ctx, "Failed to set up metrics", ilog.Err(err))
		os.Exit(1)
	}
	defer func() {
		shutdownCtx, cancel := context.WithTimeout(context.Background(), 5*time.Second)
		defer cancel()
		if err := mp.Shutdown(shutdownCtx); err != nil {
			slog.Warn("Failed to shut down meter provider", ilog.Err(err))
		}
	}()

	server := server.NewServer(server.Config{
		Port:                    *port,
		BlockSize:               *blockSize,
		InactiveRequestTimeout:  *inactiveRequestTimeout,
		InactiveBackendTimeout:  *inactiveBackendTimeout,
		ShutdownDelay:           *shutdownDelay,
		EnableTunnel:            *enableTunnel,
		TunnelMaxAge:            *tunnelMaxAge,
		TunnelReconnectAge:      *tunnelReconnectAge,
		TunnelWaitTimeout:       *tunnelWaitTimeout,
		TunnelStartupWaitWindow: *tunnelStartupWaitWindow,
		MeterProvider:           mp,
	})
	server.Start(ctx)
}

// Explicit body-size histogram boundaries (0 B .. 32 MiB) so HTTP body sizes
// are not capped at the OTel SDK's default 10 KiB upper bound.
var bodySizeBoundaries = []float64{0, 1024, 2048, 4096, 16384, 65536, 262144, 1048576, 4194304, 33554432}

func newMeterProvider(reg prometheus.Registerer) (*sdkmetric.MeterProvider, error) {
	exporter, err := otelprom.New(
		otelprom.WithRegisterer(reg),
		otelprom.WithoutScopeInfo(),
		otelprom.WithoutTargetInfo(),
	)
	if err != nil {
		return nil, err
	}
	return sdkmetric.NewMeterProvider(
		sdkmetric.WithReader(exporter),
		sdkmetric.WithView(
			sdkmetric.NewView(
				sdkmetric.Instrument{Name: httpconv.ServerRequestBodySize{}.Name()},
				sdkmetric.Stream{Aggregation: sdkmetric.AggregationExplicitBucketHistogram{Boundaries: bodySizeBoundaries}},
			),
			sdkmetric.NewView(
				sdkmetric.Instrument{Name: httpconv.ServerResponseBodySize{}.Name()},
				sdkmetric.Stream{Aggregation: sdkmetric.AggregationExplicitBucketHistogram{Boundaries: bodySizeBoundaries}},
			),
		),
	), nil
}
