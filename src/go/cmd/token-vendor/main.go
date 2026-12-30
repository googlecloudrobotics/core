// Copyright 2022 The Cloud Robotics Authors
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
	"flag"
	"fmt"
	"log/slog"
	"net"
	"net/http"
	"os"
	"os/signal"
	"path"
	"strings"
	"syscall"
	"time"

	authv3 "github.com/envoyproxy/go-control-plane/envoy/service/auth/v3"
	"go.opentelemetry.io/contrib/instrumentation/google.golang.org/grpc/otelgrpc"
	"go.opentelemetry.io/contrib/instrumentation/net/http/otelhttp"
	"google.golang.org/grpc"
	"k8s.io/client-go/kubernetes"
	_ "k8s.io/client-go/plugin/pkg/client/auth"
	"k8s.io/client-go/rest"

	"github.com/googlecloudrobotics/core/src/go/cmd/token-vendor/api"
	apiv1 "github.com/googlecloudrobotics/core/src/go/cmd/token-vendor/api/v1"
	"github.com/googlecloudrobotics/core/src/go/cmd/token-vendor/app"
	"github.com/googlecloudrobotics/core/src/go/cmd/token-vendor/oauth"
	"github.com/googlecloudrobotics/core/src/go/cmd/token-vendor/repository"
	"github.com/googlecloudrobotics/core/src/go/cmd/token-vendor/repository/k8s"
	"github.com/googlecloudrobotics/core/src/go/cmd/token-vendor/repository/memory"
	"github.com/googlecloudrobotics/core/src/go/cmd/token-vendor/tokensource"
	"github.com/googlecloudrobotics/core/src/go/pkg/client/versioned"
	"github.com/googlecloudrobotics/core/src/go/pkg/telemetry"
	"github.com/googlecloudrobotics/ilog"
)

type scopeFlags []string

func (i *scopeFlags) String() string {
	return strings.Join(*i, ",")
}

func (i *scopeFlags) Set(value string) error {
	*i = append(*i, value)
	return nil
}

type KeyStoreOpt string

const (
	Kubernetes = "KUBERNETES"
	Memory     = "IN_MEMORY"
)

// Supported public key backends.
var keyStoreOpts = []string{string(Kubernetes), string(Memory)}

var (
	verbose  = flag.Bool("verbose", false, "DEPRECTAED: Use log_level")
	logLevel = flag.Int("log-level", int(slog.LevelInfo), "the log message level required to be logged")
	// Backend options
	keyStore = flag.String(
		"key-store",
		string(Kubernetes),
		"Public key repository implementation to use. Options: "+strings.Join(keyStoreOpts, ","))
	k8sQPS   = flag.Int("k8s-qps", 100, "Limit of QPS to the Kubernetes API server.")
	k8sBurst = flag.Int("k8s-burst", 200, "Burst limit of QPS to the Kubernetes API server.")
	// API options
	bind     = flag.String("bind", "0.0.0.0", "Address to bind to")
	port     = flag.Int("port", 9090, "Port number to listen on")
	grpcPort = flag.Int("grpc-port", 9091, "Port number for gRPC ext_authz server")
	basePath = flag.String("base",
		"/apis/core.token-vendor",
		"Base path where the API will be mounted to.")

	// GCP Cloud options
	project          = flag.String("project", "", "The cloud project")
	traceProbability = flag.Float64("trace-probability", 0.0,
		"Probability of sampling a root trace span (0.0 to 1.0). When > 0, traces are uploaded to the configured --project.")

	// Kubernetes backend options
	namespace = flag.String("namespace", "default",
		"The namespace where to store the device keys. (Kubernetes)")
	migrateFromNamespace = flag.String("migrate-from-namespace", "app-token-vendor",
		"The namespace to migrate device keys from at startup, if set. (Kubernetes)")

	// Authentication / JWT options
	acceptedAudience = flag.String("accepted_audience",
		"", "Endpoint URL of the token vendor. Used for verification of JWTs send by robots.")
	scopes    = scopeFlags{}
	robotName = flag.String("service_account", "robot-service",
		"Name of the service account to generate cloud access tokens for (unless specified per on-prem robot).")
	allowAnyMethod = flag.Bool("allow_any_method", false,
		"If true, token verification endpoints (token.verify and jwt.verify) allow any HTTP method (GET, POST, etc.) for compatibility with Gateway API ext_authz.")
)

func main() {
	flag.Var(&scopes, "scope", "GCP scopes included in the token given out to robots.")
	flag.Parse()

	ll := slog.Level(*logLevel)
	if *verbose {
		ll = slog.LevelDebug
	}
	logHandler := ilog.NewLogHandler(ll, os.Stderr)
	slog.SetDefault(slog.New(logHandler))

	// init components
	shutdownTracer := func(context.Context) error { return nil }
	if *project != "" && *traceProbability > 0 {
		tp, err := telemetry.SetupCloudTracing(
			context.Background(),
			*project,
			"token-vendor",
			*traceProbability,
		)
		if err != nil {
			slog.Error("Failed to setup Cloud Tracing", slog.String("Project", *project), ilog.Err(err))
			os.Exit(1)
		}
		shutdownTracer = tp.Shutdown
	}

	// Keep informers and client dependencies alive until both servers finish draining.
	ctx, cancelDeps := context.WithCancel(context.Background())
	defer cancelDeps()

	var rep repository.PubKeyRepository
	var err error
	switch *keyStore {
	case Kubernetes:
		config, err := rest.InClusterConfig()
		if err != nil {
			slog.ErrorContext(ctx, "Failed to get config", ilog.Err(err))
			os.Exit(1)
		}
		config.QPS = float32(*k8sQPS)
		config.Burst = *k8sBurst
		cs, err := kubernetes.NewForConfig(config)
		if err != nil {
			slog.ErrorContext(ctx, "Failed to make clientset", ilog.Err(err))
			os.Exit(1)
		}
		crcl, err := versioned.NewForConfig(config)
		if err != nil {
			slog.ErrorContext(ctx, "Failed to make CRD clientset", ilog.Err(err))
			os.Exit(1)
		}
		if rep, err = k8s.NewK8sRepository(ctx, cs, crcl, *namespace, *migrateFromNamespace); err != nil {
			slog.ErrorContext(ctx, "Failed to make k8s repository client", ilog.Err(err))
			os.Exit(1)
		}
	case Memory:
		if rep, err = memory.NewMemoryRepository(ctx); err != nil {
			slog.Error("Failed to make in-memory repository", ilog.Err(err))
			os.Exit(1)
		}
	default:
		slog.Error("unsupported key store option", slog.String("Value", *keyStore))
		os.Exit(1)
	}
	slog.Info("Set up key store", slog.String("KeyStore", *keyStore))

	httpClient := &http.Client{
		Transport: otelhttp.NewTransport(
			http.DefaultTransport,
			otelhttp.WithPropagators(telemetry.HTTPPropagator),
		),
	}
	verifier, err := oauth.NewTokenVerifier(ctx, httpClient, *project)
	if err != nil {
		slog.Error("Failed to make verifier", ilog.Err(err))
		os.Exit(1)
	}
	ts, err := tokensource.NewGCPTokenSource(ctx, nil, scopes)
	if err != nil {
		slog.Error("Failed to make token source", ilog.Err(err))
		os.Exit(1)
	}
	saName := fmt.Sprintf("%s@%s.iam.gserviceaccount.com", *robotName, *project)
	tv, err := app.NewTokenVendor(ctx, rep, verifier, ts, *acceptedAudience, saName)
	if err != nil {
		slog.Error("Failed to make token vendor", ilog.Err(err))
		os.Exit(1)
	}

	// register API endpoints
	if err := api.Register(); err != nil {
		slog.Error("Failed to register root endpoints", ilog.Err(err))
		os.Exit(1)
	}
	if err := apiv1.Register(tv, path.Join(*basePath, "v1"), &apiv1.Options{AllowAnyMethod: *allowAnyMethod}); err != nil {
		slog.Error("Failed to register v1 endpoints", ilog.Err(err))
		os.Exit(1)
	}

	// start gRPC ext_authz server
	grpcAddr := fmt.Sprintf("%s:%d", *bind, *grpcPort)
	grpcListener, err := net.Listen("tcp", grpcAddr)
	if err != nil {
		slog.Error("Failed to listen for gRPC", slog.String("Address", grpcAddr), ilog.Err(err))
		os.Exit(1)
	}
	grpcServer := grpc.NewServer(
		grpc.StatsHandler(otelgrpc.NewServerHandler(
			otelgrpc.WithPropagators(telemetry.GRPCPropagator),
		)),
	)
	authv3.RegisterAuthorizationServer(grpcServer, apiv1.NewExtAuthzServer(tv))

	sigCtx, stop := signal.NotifyContext(context.Background(), os.Interrupt, syscall.SIGTERM)
	defer stop()

	addr := fmt.Sprintf("%s:%d", *bind, *port)
	serveErr := serveAndDrain(sigCtx, grpcServer, grpcListener, func(ctx context.Context) error {
		return api.SetupAndServe(ctx, addr)
	})

	cancelDeps()
	const traceShutdownTimeout = 5 * time.Second
	traceCtx, cancelTrace := context.WithTimeout(context.Background(), traceShutdownTimeout)
	if err := shutdownTracer(traceCtx); err != nil {
		slog.Error("Failed to shut down Cloud Tracing", ilog.Err(err))
	}
	cancelTrace()
	if serveErr != nil {
		slog.Error("Server failed", slog.String("IP", addr), ilog.Err(serveErr))
		os.Exit(1)
	}
}

func serveAndDrain(ctx context.Context, grpcServer *grpc.Server, grpcListener net.Listener, serveHTTP func(context.Context) error) error {
	runCtx, cancelRun := context.WithCancel(ctx)
	defer cancelRun()

	grpcDone := make(chan error, 1)
	go func() {
		slog.Info("gRPC ext_authz listening", slog.String("Address", grpcListener.Addr().String()))
		err := grpcServer.Serve(grpcListener)
		if err != nil && !errors.Is(err, grpc.ErrServerStopped) {
			slog.Error("gRPC server failed", ilog.Err(err))
			cancelRun()
			grpcDone <- err
		}
		close(grpcDone)
	}()

	stopDone := make(chan struct{})
	go func() {
		defer close(stopDone)
		<-runCtx.Done()
		timer := time.AfterFunc(api.ShutdownTimeout, grpcServer.Stop)
		defer timer.Stop()
		grpcServer.GracefulStop()
	}()

	httpErr := serveHTTP(runCtx)
	cancelRun()
	<-stopDone
	return errors.Join(httpErr, <-grpcDone)
}
