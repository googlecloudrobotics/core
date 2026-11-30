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

// Package httprelay holds what http-relay-server and http-relay-client share
// for the WebSocket tunnel between them.
package httprelay

import (
	"context"
	"fmt"
	"log/slog"
	"strings"
	"time"

	"github.com/hashicorp/yamux"
)

// ServerIDHeader names a relay-server instance. The relay server sets it on
// the responses of /server/ws and /server/request, and the relay client sends
// the instance of its tunnel with each /server/request. When a load balancer
// starts to send a relay client to another instance, both see that the tunnel
// is on the wrong one, and the relay client opens it again.
const ServerIDHeader = "X-Relay-Server-Id"

// WSPath is the path on the relay server where the relay client opens the
// tunnel. It is below /server like the paths for polling, so that ingresses
// route it to the relay server without changes.
const WSPath = "/server/ws"

const (
	// yamuxKeepAliveInterval sends yamux PING frames below common 30s L7 proxy
	// and tunnel idle timeouts.
	yamuxKeepAliveInterval = 20 * time.Second
	// yamuxMaxStreamWindowSize raises the per-stream flow control window from
	// yamux's 256 KiB default to sustain high throughput over WAN RTTs.
	yamuxMaxStreamWindowSize = 4 << 20
)

// YamuxConfig returns the shared yamux session configuration used by both
// http-relay-server and http-relay-client.
func YamuxConfig() *yamux.Config {
	cfg := yamux.DefaultConfig()
	cfg.KeepAliveInterval = yamuxKeepAliveInterval
	cfg.MaxStreamWindowSize = yamuxMaxStreamWindowSize
	cfg.LogOutput = nil
	cfg.Logger = yamuxLogger{}
	return cfg
}

// yamuxLogger forwards yamux log lines to slog. Lines yamux tags as errors,
// such as a failed keepalive that tears down the session and all its streams,
// are logged as warnings; everything else is debug output.
type yamuxLogger struct{}

func (yamuxLogger) Print(v ...any) {
	logYamux(fmt.Sprint(v...))
}

func (yamuxLogger) Printf(format string, v ...any) {
	logYamux(fmt.Sprintf(format, v...))
}

func (yamuxLogger) Println(v ...any) {
	logYamux(fmt.Sprint(v...))
}

func logYamux(msg string) {
	level := slog.LevelDebug
	if strings.HasPrefix(msg, "[ERR]") {
		level = slog.LevelWarn
	}
	slog.Log(context.Background(), level, msg)
}
