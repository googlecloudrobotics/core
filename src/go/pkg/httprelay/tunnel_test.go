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

package httprelay

import (
	"io"
	"net/http"
	"net/http/httptest"
	"strings"
	"testing"

	"github.com/coder/websocket"
	"github.com/hashicorp/yamux"
)

func TestYamuxConfigValid(t *testing.T) {
	if err := yamux.VerifyConfig(YamuxConfig()); err != nil {
		t.Errorf("yamux.VerifyConfig(YamuxConfig()) = %v, want nil", err)
	}
}

func TestYamuxOverCoderWebSocketNetConn(t *testing.T) {
	ctx := t.Context()
	serverErr := make(chan error, 1)

	srv := httptest.NewTestServer(t, http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
		ws, err := websocket.Accept(w, r, nil)
		if err != nil {
			serverErr <- err
			return
		}
		sess, err := yamux.Server(websocket.NetConn(ctx, ws, websocket.MessageBinary), YamuxConfig())
		if err != nil {
			serverErr <- err
			return
		}
		defer sess.Close()

		stream, err := sess.Accept()
		if err != nil {
			serverErr <- err
			return
		}
		defer stream.Close()

		if _, err := io.Copy(stream, stream); err != nil {
			serverErr <- err
			return
		}
		serverErr <- nil
	}))

	httpClient := srv.Client()
	wsURL := "ws" + strings.TrimPrefix(srv.URL, "http")
	ws, _, err := websocket.Dial(ctx, wsURL, &websocket.DialOptions{HTTPClient: httpClient})
	if err != nil {
		t.Fatalf("websocket.Dial(%q) failed: %v", wsURL, err)
	}
	sess, err := yamux.Client(websocket.NetConn(ctx, ws, websocket.MessageBinary), YamuxConfig())
	if err != nil {
		t.Fatalf("yamux.Client() failed: %v", err)
	}
	defer sess.Close()

	stream, err := sess.OpenStream()
	if err != nil {
		t.Fatalf("sess.OpenStream() failed: %v", err)
	}

	payload := strings.Repeat("hello-yamux-websocket-", 4096)
	writeErr := make(chan error, 1)
	go func() {
		_, err := io.WriteString(stream, payload)
		writeErr <- err
	}()

	got := make([]byte, len(payload))
	if _, err := io.ReadFull(stream, got); err != nil {
		t.Fatalf("io.ReadFull(stream) failed: %v", err)
	}
	if err := <-writeErr; err != nil {
		t.Fatalf("io.WriteString(stream) failed: %v", err)
	}
	if string(got) != payload {
		t.Error("the echoed payload differs from the payload that was sent")
	}
	if err := stream.Close(); err != nil {
		t.Fatalf("stream.Close() failed: %v", err)
	}

	if err := <-serverErr; err != nil {
		t.Fatalf("server handler failed: %v", err)
	}
}
