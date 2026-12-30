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

package api

import (
	"context"
	"errors"
	"log/slog"
	"net"
	"net/http"
	"time"

	"github.com/googlecloudrobotics/core/src/go/pkg/telemetry"
	"github.com/prometheus/client_golang/prometheus/promhttp"
	"go.opentelemetry.io/contrib/instrumentation/net/http/otelhttp"
)

const (
	httpTimeoutRead    = 10 * time.Second
	httpTimeoutWrite   = 10 * time.Second
	httpTimeoutHandler = 10 * time.Second
	// SIGTERM arrives after a 10s preStop; 12s drain + 5s trace flush stay under the 30s grace period.
	ShutdownTimeout = 12 * time.Second
)

type constHandler []byte

func (ch constHandler) ServeHTTP(w http.ResponseWriter, r *http.Request) {
	w.Header().Set("Metadata-Flavor", "Google")
	w.Header().Set("Content-Type", "application/text")
	w.WriteHeader(http.StatusOK)
	w.Write(ch)
}

// Register generic API API handlers functions to the default http.DefaultServeMux
func Register() error {
	http.Handle("/healthz", constHandler("ok"))
	http.Handle("/metrics", promhttp.Handler())
	return nil
}

// SetupAndServe serves the default HTTP mux until ctx is canceled, then drains
// in-flight requests up to ShutdownTimeout. Register handlers before calling.
func SetupAndServe(ctx context.Context, addr string) error {
	ln, err := net.Listen("tcp", addr)
	if err != nil {
		return err
	}
	return serve(ctx, ln, http.DefaultServeMux, ShutdownTimeout)
}

func serve(ctx context.Context, ln net.Listener, handler http.Handler, shutdownTimeout time.Duration) error {
	wrapped := otelhttp.NewHandler(
		http.TimeoutHandler(LoggingMiddleware(handler), httpTimeoutHandler, "handler timeout"),
		"",
		otelhttp.WithPropagators(telemetry.HTTPPropagator),
		otelhttp.WithFilter(telemetry.IgnoreHealthAndMetrics),
		otelhttp.WithSpanNameFormatter(func(_ string, r *http.Request) string {
			return r.URL.Path
		}),
	)
	srv := &http.Server{
		ReadTimeout:  httpTimeoutRead,
		WriteTimeout: httpTimeoutWrite,
		Handler:      wrapped,
	}
	slog.Info("API listening", slog.String("Address", ln.Addr().String()))

	serveErr := make(chan error, 1)
	go func() {
		err := srv.Serve(ln)
		if err != nil && !errors.Is(err, http.ErrServerClosed) {
			serveErr <- err
		}
		close(serveErr)
	}()

	select {
	case err := <-serveErr:
		return err
	case <-ctx.Done():
	}

	shutdownCtx, cancel := context.WithTimeout(context.Background(), shutdownTimeout)
	defer cancel()
	shutdownErr := srv.Shutdown(shutdownCtx)
	if shutdownErr != nil {
		shutdownErr = errors.Join(shutdownErr, srv.Close())
	}
	if err := <-serveErr; err != nil {
		return err
	}
	return shutdownErr
}

func LoggingMiddleware(handler http.Handler) http.Handler {
	return http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
		xFwd := r.Header.Get("X-Forwarded-For")
		slog.Debug("Forwarding request",
			slog.String("RemoteAddr", r.RemoteAddr),
			slog.String("For", xFwd),
			slog.String("Method", r.Method),
			slog.String("URL", r.URL.String()))
		handler.ServeHTTP(w, r)
	})
}

// ErrResponse reports the statusCode and message as a http response and also
// logs it together with the given details.
func ErrResponse(ctx context.Context, w http.ResponseWriter, statusCode int, message string, details ...slog.Attr) {
	finalAttrs := append([]slog.Attr{slog.Group("error",
		slog.Int("code", statusCode),
		slog.String("message", message),
	)}, details...)
	slog.LogAttrs(ctx, slog.LevelWarn, "Error response", finalAttrs...)
	w.WriteHeader(statusCode)
	w.Write([]byte(message))
}
