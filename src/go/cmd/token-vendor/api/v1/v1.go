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

package v1

import (
	"bytes"
	"encoding/json"
	"encoding/pem"
	"errors"
	"fmt"
	"io"
	"log/slog"
	"mime"
	"net/http"
	"net/url"
	"path"
	"regexp"
	"strings"

	"github.com/googlecloudrobotics/core/src/go/cmd/token-vendor/api"
	"github.com/googlecloudrobotics/core/src/go/cmd/token-vendor/app"
	"github.com/googlecloudrobotics/core/src/go/cmd/token-vendor/oauth"
	"github.com/googlecloudrobotics/core/src/go/cmd/token-vendor/repository"
	"github.com/googlecloudrobotics/ilog"
)

const (
	headerRobots   = "x-crc-tv-robots"
	paramDeviceID  = "device-id"
	paramRobotName = "robot-name"
	contentType    = "content-type"
	pemFile        = "application/x-pem-file"
	jsonType       = "application/json"
)

// PublishKeyRequest is the JSON request body accepted by public-key.publish
// when Content-Type is application/json.
type PublishKeyRequest struct {
	PublicKey string                 `json:"public-key"`
	Options   *repository.KeyOptions `json:"options,omitempty"`
}

// Options configures the behavior of the API V1 handlers.
type Options struct {
	// AllowAnyMethod permits any HTTP method on read-only verification handlers when true.
	AllowAnyMethod bool
}

// HandlerContext holds dependencies and configuration for API V1 handlers.
type HandlerContext struct {
	tv             *app.TokenVendor
	allowAnyMethod bool
}

// NewHandlerContext creates a HandlerContext initialized with the given TokenVendor and optional API options.
func NewHandlerContext(tv *app.TokenVendor, opts *Options) *HandlerContext {
	allowAnyMethod := false
	if opts != nil {
		allowAnyMethod = opts.AllowAnyMethod
	}
	return &HandlerContext{
		tv:             tv,
		allowAnyMethod: allowAnyMethod,
	}
}

// getQueryParam extracts a query parameter from the request URL.
//
// Multiple parameters with the same key are considered undefined and will result in error
func getQueryParam(u *url.URL, param string) (string, error) {
	values, ok := u.Query()[param]
	if !ok || len(values) != 1 {
		err := fmt.Errorf("missing or multiple query parameter %s", param)
		return "", err
	}
	return values[0], nil
}

// getOptionalQueryParam extracts an optional query parameter from the request URL.
//
// Returns "" if the parameter is missing. Multiple parameters with the same key
// are considered undefined and will result in error.
func getOptionalQueryParam(u *url.URL, param string) (string, error) {
	values := u.Query()[param]
	switch len(values) {
	case 0:
		return "", nil
	case 1:
		return values[0], nil
	default:
		return "", fmt.Errorf("multiple query parameter %s", param)
	}
}

// Handle requests to configure optional properties of the device registration.
//
// Method: POST
// URL parameter: device-id, the string identifier of the device
//
//	Body: json {
//	 service-account: str, defaults to robot-service@<gcp-project>.iam.gserviceaccount.com"
//	 service-account-delegate: str, optional intermediate delegate
//	}
//
// Response code: only http status code
func (h *HandlerContext) publicKeyConfigureHandler(w http.ResponseWriter, r *http.Request) {
	// validate request and parameters
	if r.Method != http.MethodPost {
		api.ErrResponse(r.Context(), w, http.StatusBadRequest,
			fmt.Sprintf("method %s not allowed, only %s", r.Method, http.MethodPost))
		return
	}
	deviceID, err := getQueryParam(r.URL, paramDeviceID)
	if err != nil {
		api.ErrResponse(r.Context(), w, http.StatusBadRequest, err.Error())
		return
	}
	if !app.IsValidDeviceID(deviceID) {
		api.ErrResponse(r.Context(), w, http.StatusBadRequest, "invalid device id", slog.String("DeviceID", deviceID))
		return
	}

	// Limit the size here.
	// The size should be dominated by the public key.
	// Even if we consider extension for PQC algorithms, the key sizes should be <8KiB
	// 64KiB gives us plenty of headroom to grow / encode inefficiently
	body := http.MaxBytesReader(w, r.Body, 64*1024)
	var opts repository.KeyOptions
	if err := json.NewDecoder(body).Decode(&opts); err != nil {
		api.ErrResponse(r.Context(), w, http.StatusBadRequest, "invalid body", ilog.Err(err), slog.String("DeviceID", deviceID))
		return
	}

	if err := h.tv.ConfigurePublicKey(r.Context(), deviceID, opts); err != nil {
		switch {
		case errors.Is(err, app.ErrInvalidKeyOptions):
			api.ErrResponse(r.Context(), w, http.StatusBadRequest, "invalid key options", ilog.Err(err), slog.String("DeviceID", deviceID))
		case errors.Is(err, repository.ErrNotFound):
			api.ErrResponse(r.Context(), w, http.StatusNotFound, "request to repository failed", ilog.Err(err), slog.String("DeviceID", deviceID))
		default:
			api.ErrResponse(r.Context(), w, http.StatusInternalServerError, "request to repository failed", ilog.Err(err), slog.String("DeviceID", deviceID))
		}
	}
}

// Handle requests to read a device's public key by device identifier.
//
// Method: GET
// URL parameter: device-id, the string identifier of the device
//
// Response code: 200 if key has been found
// Response body: A single public key or "" on error.
func (h *HandlerContext) publicKeyReadHandler(w http.ResponseWriter, r *http.Request) {
	// validate request and parameters
	if r.Method != http.MethodGet {
		api.ErrResponse(r.Context(), w, http.StatusBadRequest,
			fmt.Sprintf("method %s not allowed, only %s", r.Method, http.MethodGet))
		return
	}
	deviceID, err := getQueryParam(r.URL, paramDeviceID)
	if err != nil {
		api.ErrResponse(r.Context(), w, http.StatusBadRequest, err.Error())
		return
	}
	if !app.IsValidDeviceID(deviceID) {
		api.ErrResponse(r.Context(), w, http.StatusBadRequest, "invalid device id", slog.String("DeviceID", deviceID))
		return
	}
	// retrieve public key from key repository
	publicKey, err := h.tv.ReadPublicKey(r.Context(), deviceID)
	if err != nil {
		if errors.Is(err, repository.ErrNotFound) {
			api.ErrResponse(r.Context(), w, http.StatusNotFound, "request to repository failed", ilog.Err(err), slog.String("DeviceID", deviceID))
		} else {
			api.ErrResponse(r.Context(), w, http.StatusInternalServerError, "request to repository failed", ilog.Err(err), slog.String("DeviceID", deviceID))
		}
		return
	}
	// for missing public keys (publicKey == "") we return 200 with
	// empty body for conformance with the original token vendor API.
	w.Header().Add(contentType, pemFile)
	w.Write([]byte(publicKey))
}

// Handle requests to publish the public key of a given device identifier.
//
// Method: POST
// URL parameter: device-id, the identifier of the device
// URL parameter (optional): robot-name, the name of the Robot CR that owns the
// key, so that the key is deleted along with the Robot. Defaults to device-id
// without the "robot-" prefix.
// Request body:
//
//   - By default (empty or non-JSON Content-Type, e.g. application/x-pem-file):
//     a single PEM-encoded public key.
//
//   - When Content-Type is application/json:
//
//     Body: json {
//     public-key: str, PEM-encoded public key (required)
//     options: optional KeyOptions object matching public-key.configure {
//     service-account: str, defaults to robot-service@<gcp-project>.iam.gserviceaccount.com
//     service-account-delegate: str, optional intermediate delegate
//     }
//     }
//
//     When options is omitted or null, existing key options are preserved on update.
//
// Response code: 200 if publish succeeded
func (h *HandlerContext) publicKeyPublishHandler(w http.ResponseWriter, r *http.Request) {
	// validate request and parameters
	if r.Method != http.MethodPost {
		api.ErrResponse(r.Context(), w, http.StatusBadRequest,
			fmt.Sprintf("method %s not allowed, only %s", r.Method, http.MethodPost))
		return
	}
	deviceID, err := getQueryParam(r.URL, paramDeviceID)
	if err != nil {
		api.ErrResponse(r.Context(), w, http.StatusBadRequest, err.Error())
		return
	}
	if !app.IsValidDeviceID(deviceID) {
		api.ErrResponse(r.Context(), w, http.StatusBadRequest, "invalid device id", slog.String("DeviceID", deviceID))
		return
	}
	robotName, err := getOptionalQueryParam(r.URL, paramRobotName)
	if err != nil {
		api.ErrResponse(r.Context(), w, http.StatusBadRequest, err.Error(), slog.String("DeviceID", deviceID))
		return
	}
	if robotName != "" && !app.IsValidRobotName(robotName) {
		api.ErrResponse(r.Context(), w, http.StatusBadRequest, "invalid robot name", slog.String("DeviceID", deviceID), slog.String("RobotName", robotName))
		return
	}
	isJSON := false
	if ct := r.Header.Get(contentType); ct != "" {
		mediaType, _, err := mime.ParseMediaType(ct)
		if err != nil {
			api.ErrResponse(r.Context(), w, http.StatusBadRequest, "invalid content-type header", ilog.Err(err), slog.String("DeviceID", deviceID))
			return
		}
		isJSON = mediaType == jsonType
	}
	body, err := io.ReadAll(r.Body)
	if err != nil {
		api.ErrResponse(r.Context(), w, http.StatusInternalServerError, "failed to read request body", ilog.Err(err), slog.String("DeviceID", deviceID))
		return
	}
	var (
		publicKey   string
		publishOpts = repository.PublishOptions{RobotName: robotName}
	)
	if isJSON {
		var req PublishKeyRequest
		dec := json.NewDecoder(bytes.NewReader(body))
		dec.DisallowUnknownFields()
		if err := dec.Decode(&req); err != nil {
			api.ErrResponse(r.Context(), w, http.StatusBadRequest, "invalid json body", ilog.Err(err), slog.String("DeviceID", deviceID))
			return
		}
		publicKey = req.PublicKey
		publishOpts.KeyOptions = req.Options
	} else {
		publicKey = string(body)
	}
	if _, err = isValidPublicKey([]byte(publicKey)); err != nil {
		api.ErrResponse(r.Context(), w, http.StatusBadRequest, "public key format error", ilog.Err(err), slog.String("DeviceID", deviceID))
		return
	}
	// publish the key
	if err := h.tv.PublishPublicKey(r.Context(), deviceID, publicKey, publishOpts); err != nil {
		switch {
		case errors.Is(err, app.ErrInvalidKeyOptions):
			api.ErrResponse(r.Context(), w, http.StatusBadRequest, "invalid key options", ilog.Err(err), slog.String("DeviceID", deviceID))
		case errors.Is(err, repository.ErrConflict):
			api.ErrResponse(r.Context(), w, http.StatusConflict, "publish key conflict", ilog.Err(err), slog.String("DeviceID", deviceID))
		default:
			api.ErrResponse(r.Context(), w, http.StatusInternalServerError, "publish key failed", ilog.Err(err), slog.String("DeviceID", deviceID))
		}
		return
	}
}

// isValidPublicKeyFormat validates the given public key in PEM format.
//
// The returned error provides details on why the validation failed.
func isValidPublicKey(pk []byte) (bool, error) {
	const minSize, maxSize = 100, 18000 // educated guesses, technically unlimited
	if len(pk) < minSize || len(pk) > maxSize {
		return false, fmt.Errorf("invalid key size, assert %d <= %d <= %d", minSize, len(pk), maxSize)
	}
	pk = bytes.TrimSpace(pk)
	var pkStart = []byte("-----BEGIN ")
	if !bytes.HasPrefix(pk, pkStart) {
		return false, fmt.Errorf("public key suffix %q missing", pk)
	}
	block, extraData := pem.Decode(pk)
	if len(extraData) > 0 {
		return false, fmt.Errorf("public key contains extra data (%d Bytes)", len(extraData))
	}
	if block == nil || block.Type != "PUBLIC KEY" {
		return false, fmt.Errorf("failed to decode PEM block expecting public key")
	}
	return true, nil
}

// Handle requests to retrieve a GCP access token for access to cloud resources.
//
// The robot identifies itself using its private key to sign a JWT. The JWT is
// verified by the token vendor using the public key from the key repository and
// the device identifier from the `iss` key from the JWT's payload section.
// After successful verification, the token vendor uses its own IAM identity to
// generate an access token for the `robot-service` service account and returns
// the access token to the robot. We only accept RSA as signing algorithm right
// now. This is the default used by the metadata server's oauth package [1].
//
// [1] https://github.com/golang/oauth2/blob/f21342109be17cd214ecfcd33065b79cd571673e/jwt/jwt.go#L29
//
// Method: POST
// The body is formatted like an URL query with two parameters:
//   - grant_type=urn:ietf:params:oauth:grant-type:jwt-bearer
//   - assertion=<jwt signed by robots private key>
//
// Signed JWT expected header:
// “`json
// {
//
//	"alg": "RS256",
//	"typ": "JWT"
//
// }
// “`
// The JWT body is expected to look like this:
// “`json
// {
//
//	"aud": "<accepted audience>" or "<accepted audience>?token_type=access_token", // has to match the one specified in the token vendor config
//	"iss": "<device identifier>",
//	"exp": <expiration timestamp>,
//	"scopes": "...",  // unused
//	"claims": "..." // unused
//
// }
// The response body will look like this:
// "`json
// {
//
//	"access_token":"foo", // the cloud access token
//	"expires_in":3600, // the cloud access token expiration in seconds from now
//	"scope":"http://example1.com http://example2.com", // GCP API scope URLs from token vendor config
//	"token_type":"Bearer" // static
//
// }
// “`
func (h *HandlerContext) tokenOAuth2Handler(w http.ResponseWriter, r *http.Request) {
	if r.Method != http.MethodPost {
		api.ErrResponse(r.Context(), w, http.StatusBadRequest,
			fmt.Sprintf("method %s not allowed, only %s", r.Method, http.MethodPost))
		return
	}
	body, err := io.ReadAll(r.Body)
	if err != nil {
		api.ErrResponse(r.Context(), w, http.StatusInternalServerError, "error reading request body", ilog.Err(err))
		return
	}
	values, err := url.ParseQuery(string(body))
	if err != nil {
		api.ErrResponse(r.Context(), w, http.StatusBadRequest, err.Error())
		return
	}
	const paramGrant = "grant_type"
	const jwtGrant = "urn:ietf:params:oauth:grant-type:jwt-bearer"
	grant := values.Get(paramGrant)
	if grant != jwtGrant {
		api.ErrResponse(r.Context(), w, http.StatusBadRequest,
			fmt.Sprintf(`expected "%s=%s" in body`, paramGrant, jwtGrant))
		return
	}
	const paramAssert = "assertion"
	assertion := values.Get(paramAssert)
	if _, err := isValidJWT(assertion); err != nil {
		api.ErrResponse(r.Context(), w, http.StatusBadRequest,
			fmt.Sprintf(`expected "%s=<jwt>" in body, invalid token format: %v`, paramAssert, err))
		return
	}
	token, err := h.tv.GetOAuth2Token(r.Context(), assertion)
	if err != nil {
		api.ErrResponse(r.Context(), w, http.StatusForbidden, "unable to retrieve cloud access token with given JWT", ilog.Err(err))
		return
	}
	tokenBytes, err := json.Marshal(token)
	if err != nil {
		api.ErrResponse(r.Context(), w, http.StatusInternalServerError, "failed to marshal upstream response", ilog.Err(err))
		return
	}
	w.Header().Add(contentType, "application/json")
	w.Write(tokenBytes)
}

// Robots sign JWTs with their local private keys. These get verified against the
// public keys from the keystore. If the key is present and enabled, the token
// vendor will return status code 200.
// This endpoint allows 3rd parties to do a check against the token-vendor before
// the client reached the token vendor to retrieve an OAuth token.
// It only validates whether the robot is known to the token vendor, there is no
// further authentication or authorization done with this endpoint.
//
// URL: /apis/core.token-vendor/v1/jwt.verify
// Method: GET
// Headers:
// - Authorization: JWT that allows authorization
// Response: only http status code
func (h *HandlerContext) verifyJWTHandler(w http.ResponseWriter, r *http.Request) {

	authHeader, ok := r.Header["Authorization"]
	if !ok {
		api.ErrResponse(r.Context(), w, http.StatusUnauthorized,
			"request did not provide Authorization header")
		return
	}

	if len(authHeader) != 1 {
		api.ErrResponse(r.Context(), w, http.StatusBadRequest,
			fmt.Sprintf("%q auth headers provided. Only 1 allowed", len(authHeader)))
		return
	}

	// Be slightly permissive here. Allow both forms
	// Authorization: Bearer ...
	// Authorization: ...
	jwtString := strings.TrimPrefix(authHeader[0], "Bearer ")

	if _, err := h.tv.ValidateJWT(r.Context(), jwtString); err != nil {
		api.ErrResponse(r.Context(), w, http.StatusForbidden, "JWT not valid", ilog.Err(err))
		return
	}
}

// Handle requests to verify if a given token has cloud access.
//
// The token is verified by testing if the token has `iam.serviceAccounts.actAs`
// authorization on either the `humanacl` or `robot-service` account by
// calling the GCP testIamPermissions API. This permission can be granted through e.g. the
// Service Account User (roles/iam.serviceAccountUser) role.
//
// Method: GET
// URL Parameters:
// - robots (optional): "true" to verify against `robot-service` role, else `humanacl`
// - token (optional): access token, if not given via header
// Headers (optional): X-CRC-TV-ROBOTS, X_FORWARDED_ACCESS_TOKEN or AUTHORIZATION
// See function `tokenFromRequest` for details on how to supply the token.
func (h *HandlerContext) verifyTokenHandler(w http.ResponseWriter, r *http.Request) {
	robots, err := testForRobotACL(r.URL, &r.Header)
	if err != nil {
		api.ErrResponse(r.Context(), w, http.StatusBadRequest, err.Error())
		return
	}
	token, err := tokenFromRequest(r.URL, &r.Header)
	if err != nil {
		api.ErrResponse(r.Context(), w, http.StatusBadRequest, err.Error())
		return
	}
	err = h.tv.VerifyToken(r.Context(), oauth.Token(token), robots)
	if err != nil {
		api.ErrResponse(r.Context(), w, http.StatusForbidden, "unable to verify token", ilog.Err(err))
		return
	}
	w.Write([]byte("OK"))
}

// testForRobotACL determines if the "robots" parameter or "X-CRC-TV-ROBOTS" header is set.
// If both are present, an error is returned because setting both is not allowed.
func testForRobotACL(u *url.URL, h *http.Header) (bool, error) {
	headerVal := h.Get(headerRobots)
	hasHeader := headerVal != ""
	robotsQuery, errQuery := getQueryParam(u, "robots")
	hasQuery := errQuery == nil

	if hasHeader && hasQuery {
		return false, fmt.Errorf("request cannot set both %s header and robots query parameter", headerRobots)
	}
	if hasHeader {
		return strings.ToLower(headerVal) == "true", nil
	}
	if hasQuery {
		return robotsQuery == "true", nil
	}
	return false, nil
}

// tokenFromRequest extracts the access token from the request.
//
// The access token can be supplied in one of the following ways, checked in the
// give order. This is based on the specification of the original java token vendor.
// 1. Header `X-Forwarded-Access-Token`: Token without prefix
// 2. Header `Authorization`: Token with "Bearer " prefix
// 3. URL Parameter `token`
func tokenFromRequest(u *url.URL, h *http.Header) (string, error) {
	const fwdToken = "X-Forwarded-Access-Token"
	if t := h.Get(fwdToken); t != "" {
		if _, err := isValidToken(t); err != nil {
			return "", err
		}
		return t, nil
	}
	const authHeader, authPrefix = "Authorization", "Bearer "
	if t := h.Get(authHeader); t != "" {
		if !strings.HasPrefix(t, authPrefix) {
			return "", fmt.Errorf("token in header %q has no prefix %q",
				authHeader, authPrefix)
		}
		t = strings.TrimPrefix(t, authPrefix)
		if _, err := isValidToken(t); err != nil {
			return "", err
		}
		return t, nil
	}
	const paramToken = "token"
	t, err := getQueryParam(u, paramToken)
	if err != nil {
		return "", fmt.Errorf("no token in headers %q or %q and unable to get token from URL param %q: %v",
			fwdToken, authHeader, paramToken, err)
	}
	_, err = isValidToken(t)
	if err != nil {
		return "", err
	}
	return t, nil
}

const tokenRegex = `^ya29\.[a-zA-Z0-9\.\-_]+$`

var tokenMatch = regexp.MustCompile(tokenRegex).MatchString

// isValidToken verifies the format of the token string.
//
// The returned error provides details on why the validation failed.
func isValidToken(token string) (bool, error) {
	// Minimum length is dummy, maximum from documentation
	// Source: https://cloud.google.com/iam/docs/reference/sts/rest/v1/TopLevel/token#response-body
	const minSize, maxSize = 100, 12288
	if len(token) < minSize || len(token) > maxSize {
		return false, fmt.Errorf("invalid token size, assert %d <= %d <= %d",
			minSize, len(token), maxSize)
	}
	if !tokenMatch(token) {
		return false, fmt.Errorf("token failed validation against %q", tokenRegex)
	}
	return true, nil
}

const jwtRegex = `^[a-zA-Z0-9\.\-_]+\.[a-zA-Z0-9\.\-_]+\.[a-zA-Z0-9\.\-_]+$`

var jwtMatch = regexp.MustCompile(jwtRegex).MatchString

// isValidJWT verifies the format of an encoded JWT.
//
// The returned error provides details on why the validation failed.
func isValidJWT(jwt string) (bool, error) {
	const minSize, maxSize = 100, 5000 // guess
	if len(jwt) < minSize || len(jwt) > maxSize {
		return false, fmt.Errorf("invalid size, assert %d <= %d <= %d",
			minSize, len(jwt), maxSize)
	}
	if !jwtMatch(jwt) {
		return false, fmt.Errorf("jwt failed validation against %q", jwtRegex)
	}
	return true, nil
}

// Register the API V1 API handler functions to the default http.DefaultServeMux
func Register(tv *app.TokenVendor, prefix string, opts *Options) error {

	slog.Debug("mounting API V1", slog.String("Prefix", prefix))

	h := NewHandlerContext(tv, opts)

	http.HandleFunc(path.Join(prefix, "public-key.configure"), h.publicKeyConfigureHandler)
	http.HandleFunc(path.Join(prefix, "public-key.read"), h.publicKeyReadHandler)
	http.HandleFunc(path.Join(prefix, "public-key.publish"), h.publicKeyPublishHandler)
	http.HandleFunc(path.Join(prefix, "token.oauth2"), h.tokenOAuth2Handler)

	verifyPrefix := ""
	if !h.allowAnyMethod {
		verifyPrefix = "GET "
	}
	http.HandleFunc(verifyPrefix+path.Join(prefix, "token.verify"), h.verifyTokenHandler)
	http.HandleFunc(verifyPrefix+path.Join(prefix, "jwt.verify"), h.verifyJWTHandler)

	return nil
}
