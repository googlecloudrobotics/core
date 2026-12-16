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

package app

import (
	"context"
	"errors"
	"fmt"
	"log/slog"
	"net/mail"
	"regexp"
	"strings"
	"time"

	"github.com/prometheus/client_golang/prometheus"
	"github.com/prometheus/client_golang/prometheus/promauto"
	"go.opentelemetry.io/otel"
	"go.opentelemetry.io/otel/attribute"
	"go.opentelemetry.io/otel/codes"
	"go.opentelemetry.io/otel/trace"

	"github.com/googlecloudrobotics/core/src/go/cmd/token-vendor/oauth"
	"github.com/googlecloudrobotics/core/src/go/cmd/token-vendor/oauth/jwt"
	"github.com/googlecloudrobotics/core/src/go/cmd/token-vendor/repository"
	"github.com/googlecloudrobotics/core/src/go/cmd/token-vendor/tokensource"
	"github.com/googlecloudrobotics/ilog"
)

var (
	tracer = otel.Tracer("github.com/googlecloudrobotics/core/src/go/cmd/token-vendor/app")

	// ErrInvalidKeyOptions indicates that service account options supplied for a key are invalid.
	ErrInvalidKeyOptions = errors.New("invalid key options")
)

type TokenVendor struct {
	repo          repository.PubKeyRepository
	v             *oauth.TokenVerifier
	ts            *tokensource.GCPTokenSource
	accAud        string
	defaultSAName string
}

func NewTokenVendor(ctx context.Context, repo repository.PubKeyRepository, v *oauth.TokenVerifier, ts *tokensource.GCPTokenSource, acceptedAudience, defaultSAName string) (*TokenVendor, error) {
	if acceptedAudience == "" {
		return nil, errors.New("accepted audience must not be empty")
	}
	return &TokenVendor{repo: repo, v: v, ts: ts, accAud: acceptedAudience, defaultSAName: defaultSAName}, nil
}

func (tv *TokenVendor) PublishPublicKey(ctx context.Context, deviceID, publicKey string, opts repository.PublishOptions) error {
	attrs := []attribute.KeyValue{
		attribute.String("device.id", deviceID),
		attribute.String("robot.name", opts.RobotName),
	}
	if opts.KeyOptions != nil {
		attrs = append(attrs,
			attribute.String("service_account", opts.KeyOptions.ServiceAccount),
			attribute.String("service_account_delegate", opts.KeyOptions.ServiceAccountDelegate),
		)
	}
	ctx, span := tracer.Start(ctx, "PublishPublicKey",
		trace.WithAttributes(attrs...),
	)
	defer span.End()
	if opts.KeyOptions != nil {
		if err := validateKeyOptions(*opts.KeyOptions); err != nil {
			slog.Error("Publishing public Key", ilog.Err(err))
			span.RecordError(err)
			span.SetStatus(codes.Error, err.Error())
			return err
		}
	}
	slog.Info("Publishing public Key", slog.String("DeviceID", deviceID), slog.String("RobotName", opts.RobotName))
	if err := tv.repo.PublishKey(ctx, deviceID, publicKey, opts); err != nil {
		span.RecordError(err)
		span.SetStatus(codes.Error, err.Error())
		return err
	}
	return nil
}

func (tv *TokenVendor) ReadPublicKey(ctx context.Context, deviceID string) (string, error) {
	ctx, span := tracer.Start(ctx, "ReadPublicKey",
		trace.WithAttributes(attribute.String("device.id", deviceID)),
	)
	defer span.End()
	slog.Debug("Returning public Key", slog.String("DeviceID", deviceID))
	key, err := tv.repo.LookupKey(ctx, deviceID)
	if err != nil {
		span.RecordError(err)
		span.SetStatus(codes.Error, err.Error())
		return "", err
	}
	if key != nil {
		return key.PublicKey, nil
	}
	return "", nil
}

func (tv *TokenVendor) ConfigurePublicKey(ctx context.Context, deviceID string, opts repository.KeyOptions) error {
	ctx, span := tracer.Start(ctx, "ConfigurePublicKey",
		trace.WithAttributes(
			attribute.String("device.id", deviceID),
			attribute.String("service_account", opts.ServiceAccount),
		),
	)
	defer span.End()
	if err := validateKeyOptions(opts); err != nil {
		slog.Error("Configuring public Key", ilog.Err(err))
		span.RecordError(err)
		span.SetStatus(codes.Error, err.Error())
		return err
	}
	slog.Debug("Configuring public Key", slog.String("DeviceID", deviceID))
	if err := tv.repo.ConfigureKey(ctx, deviceID, opts); err != nil {
		span.RecordError(err)
		span.SetStatus(codes.Error, err.Error())
		return err
	}
	return nil
}

func validateKeyOptions(opts repository.KeyOptions) error {
	// Sanity check for the config values
	if opts.ServiceAccount != "" {
		if err := validateEmail(opts.ServiceAccount); err != nil {
			return fmt.Errorf("%w: field ServiceAccount does not contain a valid email address: %v", ErrInvalidKeyOptions, err)
		}
	}
	if opts.ServiceAccountDelegate != "" {
		if err := validateEmail(opts.ServiceAccountDelegate); err != nil {
			return fmt.Errorf("%w: field ServiceAccountDelegate does not contain a valid email address: %v", ErrInvalidKeyOptions, err)
		}
	}
	return nil
}

func validateEmail(e string) error {
	_, err := mail.ParseAddress(e)
	return err
}

var (
	tokensRequested = promauto.NewCounterVec(
		prometheus.CounterOpts{
			Name: "tokens_requested",
			Help: "Number of tokens requested",
		},
		[]string{"result"},
	)
	tokensRequestedDurations = promauto.NewHistogramVec(
		prometheus.HistogramOpts{
			Name: "tokens_requested_durations",
			Help: "Time it took to retrieve a token or fail in ms",
		},
		[]string{"result"},
	)
)

func (tv *TokenVendor) GetOAuth2Token(ctx context.Context, jwtk string) (*tokensource.TokenResponse, error) {
	ts := time.Now()
	r, err := tv.getOAuth2Token(ctx, jwtk)
	var state string
	if err != nil {
		state = "failed"
	} else {
		state = "success"
	}
	tokensRequested.WithLabelValues(state).Inc()
	tokensRequestedDurations.WithLabelValues(state).Observe(float64(time.Since(ts).Milliseconds()))
	return r, err
}

// DeviceAuth contains authorization information for device with DeviceID.
// Information is extracted from request's OAuth2 JWT Payload
type DeviceAuth struct {
	DeviceID string
	Key      *repository.Key

	// ServiceAcc represents IAM service account (subject) this device auth
	// is requesting to impersonate. Empty value indicates request was made
	// to base SA associated with this device and no impersonation is requested.
	ServiceAcc string
}

// used for testing
var jwtVerifySignature = jwt.VerifySignature

func (tv *TokenVendor) ValidateJWT(ctx context.Context, jwtk string) (auth *DeviceAuth, err error) {
	ctx, span := tracer.Start(ctx, "ValidateJWT")
	defer func() {
		if err != nil {
			span.RecordError(err)
			span.SetStatus(codes.Error, err.Error())
		}
		span.End()
	}()
	p, err := jwt.PayloadUnsafe(jwtk)
	if err != nil {
		return nil, fmt.Errorf("failed to extract JWT payload: %w", err)
	}
	exp := time.Unix(p.Exp, 0)
	if exp.Before(time.Now()) {
		return nil, fmt.Errorf("JWT has expired %v, %v ago (iss: %q)",
			exp, time.Since(exp), p.Iss)
	}
	if err := acceptedAudience(p.Aud, tv.accAud); err != nil {
		return nil, fmt.Errorf("validation of JWT audience failed (iss: %q): %w", p.Iss, err)
	}
	if !IsValidDeviceID(p.Iss) {
		return nil, fmt.Errorf("missing or invalid device identifier (`iss`: %q)", p.Iss)
	}
	deviceID := p.Iss
	span.SetAttributes(attribute.String("device.id", deviceID))
	k, err := tv.repo.LookupKey(ctx, deviceID)
	if err != nil {
		return nil, fmt.Errorf("failed to retrieve public Key for device %q: %w", deviceID, err)
	}
	if k.PublicKey == "" {
		return nil, fmt.Errorf("no public Key found for device %q", deviceID)
	}
	err = jwtVerifySignature(jwtk, k.PublicKey)
	if err != nil {
		return nil, fmt.Errorf("failed to verify signature for device %q: %w", deviceID, err)
	}

	effectiveSub := p.Sub
	if validateEmail(p.Sub) != nil || !strings.HasSuffix(p.Sub, ".iam.gserviceaccount.com") {
		// To support legacy systems we are going to ignore subjects,
		// which cannot represent service accounts.
		effectiveSub = ""
	}
	if effectiveSub != "" {
		span.SetAttributes(attribute.String("service_account", effectiveSub))
	}

	return &DeviceAuth{
		DeviceID:   deviceID,
		Key:        k,
		ServiceAcc: effectiveSub,
	}, nil
}

func (tv *TokenVendor) getOAuth2Token(ctx context.Context, jwtk string) (resp *tokensource.TokenResponse, err error) {
	ctx, span := tracer.Start(ctx, "GetOAuth2Token")
	defer func() {
		if err != nil {
			span.RecordError(err)
			span.SetStatus(codes.Error, err.Error())
		}
		span.End()
	}()
	authInfo, err := tv.ValidateJWT(ctx, jwtk)
	if err != nil {
		return nil, err
	}
	saName := authInfo.Key.SAName
	delegate := ""
	if saName == "" {
		saName = tv.defaultSAName
	}
	if authInfo.ServiceAcc != "" && saName != authInfo.ServiceAcc {
		// Device requested to impersonate a service account for this
		// key. We are going to check if we recognize this service account.
		// If no, we reject the request. If yes, we will request a token
		// impersonating given account.
		// There are two lines of defense here:
		// 1. Device cannot request random SA, only one which TV is aware of.
		// 2. GCP IAM must have given impersonation chain set, in order to return valid token.
		slog.Info("Device requested to impersonate other service account", slog.String("ActAs", authInfo.ServiceAcc))
		if authInfo.ServiceAcc != authInfo.Key.SADelegateName {
			slog.Warn("Device requested to impersonate unknown service account", slog.String("ActAs", authInfo.ServiceAcc),
				slog.String("Allowed", authInfo.Key.SADelegateName))
			return nil, fmt.Errorf("device %q requested to impersonate unknown delegate %q", authInfo.DeviceID, authInfo.ServiceAcc)
		}
		delegate = saName
		saName = authInfo.ServiceAcc
	}
	span.SetAttributes(
		attribute.String("device.id", authInfo.DeviceID),
		attribute.String("service_account", saName),
	)
	cloudToken, err := tv.ts.Token(ctx, saName, delegate)
	if err != nil {
		return nil, fmt.Errorf("failed to retrieve a cloud token for device %q: %w", authInfo.DeviceID, err)
	}
	slog.Info("Handing out cloud token", slog.String("DeviceID", authInfo.DeviceID), slog.String("ServiceAccount", saName),
		slog.String("ActAs", authInfo.ServiceAcc))
	return cloudToken, nil
}

// acceptedAudience validates JWT audience as defined by the token vendor
//
// `aud` is the value of the audience Key from the JWT and `accAud` the configured
// accepted audience of the token vendor.
func acceptedAudience(aud, accAud string) error {
	qualified := accAud + "?token_type=access_token"
	auds := strings.Split(aud, " ")
	if !contains(auds, accAud) && !contains(auds, qualified) {
		return fmt.Errorf("audience must contain %q or %q", accAud, qualified)
	}
	return nil
}

func contains(s []string, str string) bool {
	for _, v := range s {
		if v == str {
			return true
		}
	}
	return false
}

var (
	tokensVerified = promauto.NewCounterVec(
		prometheus.CounterOpts{
			Name: "tokens_verified",
			Help: "Number of tokens verified",
		},
		[]string{"acl", "result"},
	)
	tokensVerifiedDurations = promauto.NewHistogramVec(
		prometheus.HistogramOpts{
			Name: "tokens_verified_durations",
			Help: "Time it took to check a token in ms",
		},
		[]string{"acl", "result"},
	)
)

func init() {
	// pre-register label values we know
	for _, acl := range []string{"robot-service", "human-acl"} {
		for _, result := range []string{"success", "failed"} {
			tokensVerified.WithLabelValues(acl, result)
			tokensVerifiedDurations.WithLabelValues(acl, result)
		}
	}
	for _, result := range []string{"success", "failed"} {
		tokensRequested.WithLabelValues(result)
		tokensRequestedDurations.WithLabelValues(result)
	}
}

func (tv *TokenVendor) VerifyToken(ctx context.Context, token oauth.Token, robots bool) error {
	var acl string
	if robots {
		acl = "robot-service"
	} else {
		acl = "human-acl"
	}
	ctx, span := tracer.Start(ctx, "VerifyToken",
		trace.WithAttributes(attribute.String("acl", acl)),
	)
	defer span.End()
	slog.Debug("Verifying token", slog.String("ACL", acl))
	ts := time.Now()
	err := tv.v.Verify(ctx, token, acl)
	var state string
	if err != nil {
		state = "failed"
		span.RecordError(err)
		span.SetStatus(codes.Error, err.Error())
	} else {
		state = "success"
	}
	tokensVerified.WithLabelValues(acl, state).Inc()
	tokensVerifiedDurations.WithLabelValues(acl, state).Observe(float64(time.Since(ts).Milliseconds()))
	return err
}

// Regex for RFC 1123 subdomain format
// The device identifier is used as name for the Kubernetes configmap and thus is validated
// using the same regex as it is used by the Kubernetes API.
// https://kubernetes.io/docs/concepts/overview/working-with-objects/names/#dns-label-names
// https://github.com/kubernetes/kubernetes/blob/976a940f4a4e84fe814583848f97b9aafcdb083f/staging/src/k8s.io/apimachinery/pkg/util/validation/validation.go#L209
var isValidDeviceIDRegex = regexp.MustCompile(`^[a-z0-9]([-a-z0-9]*[a-z0-9])?(\.[a-z0-9]([-a-z0-9]*[a-z0-9])?)*$`).MatchString

// IsValidDeviceID validates the given identifier for string length and characters used
//
// Validation is based on the RFC952 for hostnames.
func IsValidDeviceID(ID string) bool {
	const minLen, maxLen = 3, 255
	l := len(ID)
	if l < minLen || l > maxLen {
		return false
	}
	if !isValidDeviceIDRegex(ID) {
		return false
	}
	return true
}

// IsValidRobotName validates the name of a Robot CR.
//
// Like device identifiers, Robot names are RFC 1123 subdomains. They are also
// stored as a label value on the key's configmap, which limits their length.
func IsValidRobotName(name string) bool {
	const minLen, maxLen = 1, 63
	l := len(name)
	if l < minLen || l > maxLen {
		return false
	}
	return isValidDeviceIDRegex(name)
}
