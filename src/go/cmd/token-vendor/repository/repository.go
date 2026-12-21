// Copyright 2024 The Cloud Robotics Authors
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

// Package repository defines the api for the pub key stores
package repository

import (
	"context"
	"errors"
)

var (
	// ErrNotFound indicates that the requested key is not known.
	ErrNotFound = errors.New("key not found")
	// ErrConflict indicates that a resource with the same device identifier
	// already exists and is not managed by the token vendor.
	ErrConflict = errors.New("device id conflicts with an unmanaged resource")
)

// Key holds data + metadata of a public key entry
type Key struct {
	// PublicKey contains the public key data
	PublicKey string
	// SAName is the optional GCP IAM service-account that has been associated.
	SAName string
	// SADelegateName is the optional GCP IAM service-account to act as an intermediate delegate
	SADelegateName string
}

// KeyOptions contain optional settings for a key
type KeyOptions struct {
	ServiceAccount         string `json:"service-account"`
	ServiceAccountDelegate string `json:"service-account-delegate"`
}

// PublishOptions contain optional settings for publishing a key
type PublishOptions struct {
	// RobotName is the name of the Robot CR that owns the key, so that the key
	// is deleted together with the Robot. If empty, the Robot's name is
	// derived from the device identifier (robot-<robot-name>).
	RobotName string
	// KeyOptions optionally configures the key's service account settings,
	// mirroring ConfigureKey. When nil, existing key options are preserved when
	// updating an existing key.
	KeyOptions *KeyOptions
}

// PubKeyRepository defines the api for the pub key stores
type PubKeyRepository interface {
	// LookupKey retrieves the public key of a device from the repository.
	// An empty string return indicates that no key exists for the given identifier or
	// that the device is blocked.
	LookupKey(ctx context.Context, deviceID string) (*Key, error)
	// PublishKey adds or updates the public key of a device.
	PublishKey(ctx context.Context, deviceID, publicKey string, opts PublishOptions) error
	// ConfigureKey applies the given opts to the key store.
	ConfigureKey(ctx context.Context, deviceID string, opts KeyOptions) error
}
