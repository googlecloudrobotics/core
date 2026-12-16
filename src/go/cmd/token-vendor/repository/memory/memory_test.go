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

package memory

import (
	"errors"
	"testing"

	"github.com/googlecloudrobotics/core/src/go/cmd/token-vendor/repository"
)

// Test publish and lookup key
func TestPublishAndLookup(t *testing.T) {
	ctx := t.Context()
	m, err := NewMemoryRepository(ctx)
	if err != nil {
		t.Fatal(err)
	}
	if err := m.PublishKey(ctx, "a", "akey", repository.PublishOptions{}); err != nil {
		t.Fatal(err)
	}
	if err := m.PublishKey(ctx, "b", "bkey", repository.PublishOptions{}); err != nil {
		t.Fatal(err)
	}
	k, err := m.LookupKey(ctx, "a")
	if err != nil {
		t.Fatal(err)
	}
	if k.PublicKey != "akey" {
		t.Fatalf("Key for a: got %q, want %q", k, "akey")
	}
	k, err = m.LookupKey(ctx, "b")
	if err != nil {
		t.Fatal(err)
	}
	if k.PublicKey != "bkey" {
		t.Fatalf("Key for b: got %q, want %q", k, "bkey")
	}
}

func TestLookupNotFound(t *testing.T) {
	ctx := t.Context()
	m, err := NewMemoryRepository(ctx)
	if err != nil {
		t.Fatal(err)
	}
	k, err := m.LookupKey(ctx, "a")
	if !errors.Is(err, repository.ErrNotFound) {
		t.Fatalf("LookupKey produced wrong error: got %v, want %v", err, repository.ErrNotFound)
	}
	if k != nil {
		t.Fatalf("LookupKey: got %q, expected empty response", k)
	}
}

func TestConfigure(t *testing.T) {
	ctx := t.Context()
	m, err := NewMemoryRepository(ctx)
	if err != nil {
		t.Fatal(err)
	}
	if err := m.PublishKey(ctx, "a", "akey", repository.PublishOptions{}); err != nil {
		t.Fatal(err)
	}
	opts := repository.KeyOptions{"svc@example.com", ""}
	if err := m.ConfigureKey(ctx, "a", opts); err != nil {
		t.Fatal(err)
	}
	k, err := m.LookupKey(ctx, "a")
	if err != nil {
		t.Fatal(err)
	}
	if k.SAName != "svc@example.com" {
		t.Fatalf("LookupKey: got %q, expected %q", k.SAName, "svc@example.com")
	}
}

func TestPublishWithKeyOptions(t *testing.T) {
	ctx := t.Context()
	m, err := NewMemoryRepository(ctx)
	if err != nil {
		t.Fatal(err)
	}
	if err := m.PublishKey(ctx, "a", "akey", repository.PublishOptions{
		KeyOptions: &repository.KeyOptions{
			ServiceAccount:         "svc@example.com",
			ServiceAccountDelegate: "del@example.com",
		},
	}); err != nil {
		t.Fatal(err)
	}
	k, err := m.LookupKey(ctx, "a")
	if err != nil {
		t.Fatal(err)
	}
	if k.PublicKey != "akey" || k.SAName != "svc@example.com" || k.SADelegateName != "del@example.com" {
		t.Fatalf("LookupKey() = %+v, want PublicKey=akey SAName=svc@example.com SADelegateName=del@example.com", k)
	}

	// Updating only the key with nil KeyOptions preserves existing SA settings.
	if err := m.PublishKey(ctx, "a", "akey2", repository.PublishOptions{}); err != nil {
		t.Fatal(err)
	}
	k, err = m.LookupKey(ctx, "a")
	if err != nil {
		t.Fatal(err)
	}
	if k.PublicKey != "akey2" || k.SAName != "svc@example.com" || k.SADelegateName != "del@example.com" {
		t.Fatalf("after nil-opts update: LookupKey() = %+v, want SA settings preserved", k)
	}

	// Supplying KeyOptions replaces the key's options (mirroring ConfigureKey).
	if err := m.PublishKey(ctx, "a", "akey3", repository.PublishOptions{
		KeyOptions: &repository.KeyOptions{
			ServiceAccount: "svc@example.com",
		},
	}); err != nil {
		t.Fatal(err)
	}
	k, err = m.LookupKey(ctx, "a")
	if err != nil {
		t.Fatal(err)
	}
	if k.PublicKey != "akey3" || k.SAName != "svc@example.com" || k.SADelegateName != "" {
		t.Fatalf("after delegate clear: LookupKey() = %+v, want SAName=svc@example.com SADelegateName=\"\"", k)
	}
}
