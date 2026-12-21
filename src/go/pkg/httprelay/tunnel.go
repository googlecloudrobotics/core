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

// Package httprelay provides shared helpers for the WebSocket tunnel between relay-client and relay-server.
package httprelay

import (
	"log/slog"

	"github.com/hashicorp/yamux"
)

const (
	// TunnelPath is the path on the relay server where the relay client opens the
	// tunnel.
	TunnelPath = "/server/ws"

	// TunnelMaxAgeHeader is the response header on the /server/ws handshake in
	// which the relay server advertises its maximum tunnel age as a Go duration
	// string (for example "1h0m0s"). When absent, invalid, or non-positive, the
	// relay client does not rotate tunnels proactively.
	TunnelMaxAgeHeader = "X-Relay-Tunnel-Max-Age"
)

// yamuxMaxStreamWindowSize raises the max per-stream flow control window from
// yamux's 256 KiB default to sustain high throughput over WAN RTTs.
const yamuxMaxStreamWindowSize = 4 << 20

// YamuxConfig returns the shared yamux session configuration used by both
// http-relay-server and http-relay-client.
func YamuxConfig() *yamux.Config {
	cfg := yamux.DefaultConfig()
	cfg.MaxStreamWindowSize = yamuxMaxStreamWindowSize
	cfg.LogOutput = nil
	cfg.Logger = slog.NewLogLogger(slog.Default().Handler(), slog.LevelDebug)
	return cfg
}
