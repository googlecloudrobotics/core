// Copyright 2019 The Cloud Robotics Authors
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

package chartassignment

import (
	"bytes"
	"context"
	"encoding/base64"
	"errors"
	"fmt"
	"io"
	"log/slog"
	"net/http"
	"os"
	"path/filepath"
	"strings"
	"sync"
	"time"

	"go.opentelemetry.io/otel"
	"go.opentelemetry.io/otel/codes"
	"go.opentelemetry.io/otel/propagation"
	"go.opentelemetry.io/otel/trace"
	"helm.sh/helm/v3/pkg/action"
	"helm.sh/helm/v3/pkg/chart"
	"helm.sh/helm/v3/pkg/chart/loader"
	"helm.sh/helm/v3/pkg/chartutil"
	"helm.sh/helm/v3/pkg/downloader"
	"helm.sh/helm/v3/pkg/engine"
	"helm.sh/helm/v3/pkg/getter"
	"helm.sh/helm/v3/pkg/registry"
	"helm.sh/helm/v3/pkg/repo"
	"oras.land/oras-go/v2/errdef"
	"oras.land/oras-go/v2/registry/remote/errcode"
	core "k8s.io/api/core/v1"
	"k8s.io/apimachinery/pkg/apis/meta/v1/unstructured"
	"k8s.io/cli-runtime/pkg/resource"
	"k8s.io/client-go/rest"
	"k8s.io/client-go/tools/record"

	apps "github.com/googlecloudrobotics/core/src/go/pkg/apis/apps/v1alpha1"
	"github.com/googlecloudrobotics/core/src/go/pkg/synk"
	"github.com/googlecloudrobotics/ilog"
)

var tracer = otel.Tracer("github.com/googlecloudrobotics/core/src/go/pkg/controller/chartassignment")

// extractParentSpanContext extracts a parent trace context from ChartAssignment annotations,
// preferring standard W3C traceparent headers and falling back to deprecated cloudrobotics.com/trace-id.
func extractParentSpanContext(ctx context.Context, as *apps.ChartAssignment) context.Context {
	annotations := as.GetAnnotations()
	if len(annotations) == 0 {
		return ctx
	}
	extracted := (propagation.TraceContext{}).Extract(ctx, propagation.MapCarrier(annotations))
	if trace.SpanContextFromContext(extracted).IsValid() {
		return extracted
	}
	if tid, found := annotations["cloudrobotics.com/trace-id"]; found && tid != "" && tid != "00000000000000000000000000000000" {
		slog.Warn("cloudrobotics.com/trace-id annotation is deprecated; use W3C traceparent instead",
			slog.String("Name", as.GetName()),
			slog.String("TraceID", tid))
		traceID, err := trace.TraceIDFromHex(tid)
		if err != nil {
			slog.Error("decoding TraceID", slog.String("TraceID", tid), ilog.Err(err))
		} else {
			// OpenTelemetry requires both a non-zero TraceID and a non-zero SpanID for
			// SpanContext.IsValid() (otherwise tracer.Start ignores the parent and generates
			// a new random TraceID), and ParentBased sampling requires FlagsSampled.
			return trace.ContextWithRemoteSpanContext(ctx, trace.NewSpanContext(trace.SpanContextConfig{
				TraceID:    traceID,
				SpanID:     trace.SpanID{1},
				TraceFlags: trace.FlagsSampled,
				Remote:     true,
			}))
		}
	}
	return ctx
}

// releases is a cache of releases currently handled.
type releases struct {
	ctx      context.Context
	recorder record.EventRecorder
	synk     synk.Interface

	mtx sync.Mutex
	m   map[string]*release
}

func newReleases(ctx context.Context, cfg *rest.Config, rec record.EventRecorder) (*releases, error) {
	synk, err := synk.NewForConfig(cfg)
	if err != nil {
		return nil, err
	}
	return &releases{
		ctx:      ctx,
		recorder: rec,
		m:        map[string]*release{},
		synk:     synk,
	}, nil
}

// release is a cache object which acts as a proxy for Synk ResourceSets.
type release struct {
	ctx      context.Context
	name     string
	synk     synk.Interface
	recorder record.EventRecorder
	actorc   chan func()
	gen      int64 // last deployed generation.

	mtx    sync.Mutex
	status releaseStatus
}

type releaseStatus struct {
	phase apps.ChartAssignmentPhase
	err   error // last encountered error
	retry bool  // whether deployment should be retried.
}

// status returns the current phase and error of the release. ok is false
// if the release does not exist in the cache.
func (rs *releases) status(name string) (releaseStatus, bool) {
	rs.mtx.Lock()
	r, ok := rs.m[name]
	rs.mtx.Unlock()
	if !ok {
		return releaseStatus{}, false
	}
	r.mtx.Lock()
	defer r.mtx.Unlock()
	return r.status, true
}

// add a release to the cache with an initial phase.
func (rs *releases) add(name string) *release {
	rs.mtx.Lock()
	defer rs.mtx.Unlock()

	r, ok := rs.m[name]
	if ok {
		return r
	}
	r = &release{
		ctx:      rs.ctx,
		name:     name,
		synk:     rs.synk,
		recorder: rs.recorder,
		actorc:   make(chan func()),
	}
	r.status.phase = apps.ChartAssignmentPhaseAccepted
	rs.m[name] = r
	// Start applying updates in the background.
	go r.run()
	return r
}

// ensureUpdated ensures that the ChartAssignment is installed as a Synk
// ResourceSet.
// It returns true if it could initiate an update successfully.
func (rs *releases) ensureUpdated(as *apps.ChartAssignment) bool {
	r := rs.add(as.Name)
	asCopy := as.DeepCopy()

	r.mtx.Lock()
	defer r.mtx.Unlock()

	// If the last generation we deployed matches the provided one, there's
	// nothing to do. Unless the previous update set the retry flag due to
	// a transient error.
	// For a fresh release object, a first update will always happen as
	// r.gen is 0 and resource generations start at 1.
	if r.gen == as.Generation && !r.status.retry {
		return true
	}
	if !r.start(func() { r.update(asCopy) }) {
		return false
	}
	// update() starts by loading the chart. Set this under the lock so the
	// caller sees the right phase. Preserve any error when retrying the same
	// generation so transient errors remain visible in ChartAssignment status.
	if r.gen != as.Generation {
		r.status.err = nil
	}
	r.status.phase = apps.ChartAssignmentPhaseLoadingChart
	r.status.retry = false
	r.gen = as.Generation
	return true
}

// ensureDeleted ensures that deletion of the release is run.
// It returns true if it could initiate deletion successfully.
func (rs *releases) ensureDeleted(as *apps.ChartAssignment) bool {
	r := rs.add(as.Name)
	asCopy := as.DeepCopy()
	return r.start(func() { r.delete(asCopy) })
}

func (r *release) run() {
	for {
		select {
		case f, ok := <-r.actorc:
			if !ok {
				return
			}
			f()
		case <-r.ctx.Done():
			return
		}
	}
}

// start tries to launch f on the worker goroutine.
// If there's already a function running, it immediately returns false.
func (r *release) start(f func()) bool {
	select {
	case r.actorc <- f:
		return true
	case <-r.ctx.Done():
		return false
	default:
	}
	return false
}

func (r *release) setPhase(p apps.ChartAssignmentPhase) {
	r.mtx.Lock()
	r.status.phase = p
	r.status.err = nil
	r.status.retry = false
	r.mtx.Unlock()
}

func (r *release) generation() int64 {
	r.mtx.Lock()
	defer r.mtx.Unlock()
	return r.gen
}

func (r *release) setGeneration(generation int64) {
	r.mtx.Lock()
	r.gen = generation
	r.mtx.Unlock()
}

func (r *release) setFailed(err error, retry bool) {
	r.mtx.Lock()
	if !retry {
		slog.Warn("chart failed", slog.Any("phase", r.status.phase), ilog.Err(err))
		// We only update the phase for non-retriable errors. This mitigates a
		// race condition between ensureUpdated, which sets phase=Updating when
		// retrying, and setStatus, which reads either the old phase or Updating
		// and copies it to the chartassignment status.
		r.status.phase = apps.ChartAssignmentPhaseFailed
	} else {
		slog.Warn("chart failed (retrying)", slog.Any("phase", r.status.phase), ilog.Err(err))
	}
	r.status.err = err
	r.status.retry = retry
	r.mtx.Unlock()
}

func (r *release) delete(as *apps.ChartAssignment) {
	r.mtx.Lock()
	currentPhase := r.status.phase
	r.mtx.Unlock()
	if currentPhase == apps.ChartAssignmentPhaseDeleted {
		return
	}

	r.setPhase(apps.ChartAssignmentPhaseDeleting)
	r.recorder.Event(as, core.EventTypeNormal, "DeleteChart", "deleting chart")

	ctx, span := tracer.Start(extractParentSpanContext(r.ctx, as), "Delete "+as.Name)
	err := r.synk.Delete(ctx, as.Name)
	if err != nil {
		span.RecordError(err)
		span.SetStatus(codes.Error, err.Error())
		span.End()
		r.recorder.Event(as, core.EventTypeWarning, "Failure", err.Error())
		r.setFailed(fmt.Errorf("delete release: %w", err), synk.IsTransientErr(err))
	} else {
		span.End()
	}
	r.recorder.Event(as, core.EventTypeNormal, "Success", "chart deleted successfully")
	r.setPhase(apps.ChartAssignmentPhaseDeleted)
	// Reset last deployed generation to 0 as the ChartAssignment will be deleted
	// and its generation start at 1 again if it is re-created.
	r.setGeneration(0)
}

func (r *release) update(as *apps.ChartAssignment) {
	resources, err := loadAndExpandChart(as)
	if err != nil {
		r.recorder.Event(as, core.EventTypeWarning, "Failure", err.Error())
		r.setFailed(err, isTransientChartErr(err))
		return
	}

	r.setPhase(apps.ChartAssignmentPhaseUpdating)
	r.recorder.Event(as, core.EventTypeNormal, "UpdateChart", "update chart")

	opts := &synk.ApplyOptions{
		Namespace:        as.Spec.NamespaceName,
		EnforceNamespace: true,
		Log: func(r *unstructured.Unstructured, action apps.ResourceAction, status, msg string) {
			if status == synk.StatusSuccess {
				return
			}
			// Resource is meant to be human-readable
			// We should not use 'Message' as key to prevent collisions between the
			// log message and its arguments.
			slog.Warn("Error applying resource",
				slog.String("Status", strings.ToUpper(status)),
				slog.String("Action", string(action)),
				slog.String("Resource", fmt.Sprintf("%s/%s %s", r.GetAPIVersion(), r.GetKind(), r.GetName())),
				slog.String("Note", msg))
		},
	}
	ctx, span := tracer.Start(extractParentSpanContext(r.ctx, as), "Apply "+as.Name)
	_, err = r.synk.Apply(ctx, as.Name, opts, resources...)
	if err != nil {
		span.RecordError(err)
		span.SetStatus(codes.Error, err.Error())
		span.End()
		r.recorder.Event(as, core.EventTypeWarning, "Failure", err.Error())
		r.setFailed(err, synk.IsTransientErr(err))
		return
	}
	span.End()
	r.recorder.Event(as, core.EventTypeNormal, "Success", "chart updated successfully")
	r.setPhase(apps.ChartAssignmentPhaseSettled)
}

func loadAndExpandChart(as *apps.ChartAssignment) ([]*unstructured.Unstructured, error) {
	c, values, err := loadChart(&as.Spec.Chart)
	if err != nil {
		return nil, err
	}

	values, err = chartutil.ToRenderValues(c, values, chartutil.ReleaseOptions{
		Name:      as.Name,
		Namespace: as.Spec.NamespaceName,
		IsInstall: true,
	}, chartutil.DefaultCapabilities)
	if err != nil {
		return nil, fmt.Errorf("prepare render values: %w", err)
	}

	// Expand chart.
	manifests, err := engine.Render(c, values)
	if err != nil {
		return nil, fmt.Errorf("render chart: %w", err)
	}
	// TODO(ensonic): consider giving the synk package first-class support for raw manifests
	// so that their decoding errors are fully surfaced in the ResourceSet. Otherwise,
	// common YAML errors will only be surfaced one-by-one, which is tedious to handle.
	res, err := decodeManifests(manifests)
	if err != nil {
		return nil, err
	}
	return res, nil
}

// loadChart loads an assigned chart.
// Returns the chart and user values from the chart assignment.
func loadChart(cspec *apps.AssignedChart) (*chart.Chart, chartutil.Values, error) {
	var archive io.Reader
	var err error

	if cspec.Inline != "" {
		archive = base64.NewDecoder(base64.StdEncoding, strings.NewReader(cspec.Inline))
	} else {
		archive, err = fetchChartTar(cspec.Repository, cspec.Name, cspec.Version)
		if err != nil {
			return nil, nil, fmt.Errorf("retrieve chart: %w", err)
		}
	}
	// loader.LoadArchive supports both apiVersion: v1 (Helm 2, including requirements.yaml)
	// and apiVersion: v2 (Helm 3, including Chart.yaml dependencies and crds/).
	c, err := loader.LoadArchive(archive)
	if err != nil {
		return nil, nil, fmt.Errorf("load chart archive: %w", err)
	}

	if req := c.Metadata.Dependencies; req != nil {
		if err := action.CheckDependencies(c, req); err != nil {
			return nil, nil, fmt.Errorf("check chart dependencies: %w", err)
		}
	}

	// CoalesceTables gives higher precedence to the first argument (dst).
	// DeepCopy cspec.Values and c.Values to avoid mutating inputs.
	userVals := map[string]any(cspec.Values.DeepCopy())
	if userVals == nil {
		userVals = map[string]any{}
	}

	// Evaluate subchart `condition`/`tags` (disabled subcharts are removed
	// from c) and apply `import-values` (merged into c.Values). Same as what
	// `helm install` does (pkg/action/install.go).
	if err := chartutil.ProcessDependenciesWithMerge(c, userVals); err != nil {
		return nil, nil, fmt.Errorf("process chart dependencies: %w", err)
	}

	return c, userVals, nil
}

// httpStatusError records a non-200 HTTP response from a chart repository.
type httpStatusError struct {
	url        string
	statusCode int
	status     string
}

// Error implements the error interface.
func (e *httpStatusError) Error() string {
	return fmt.Sprintf("failed to fetch %s : %s", e.url, e.status)
}

// isTransientStatusCode reports whether an HTTP status code may succeed on
// retry (408, 429, 500, 502, 503, 504).
func isTransientStatusCode(code int) bool {
	switch code {
	case http.StatusRequestTimeout,
		http.StatusTooManyRequests,
		http.StatusInternalServerError,
		http.StatusBadGateway,
		http.StatusServiceUnavailable,
		http.StatusGatewayTimeout:
		return true
	default:
		return false
	}
}

// isTransient reports whether the HTTP status code may succeed on retry.
func (e *httpStatusError) isTransient() bool {
	return isTransientStatusCode(e.statusCode)
}

// httpGetter implements Helm's getter.Getter using net/http and returns a
// typed httpStatusError on non-200 responses so callers can distinguish
// permanent HTTP errors from transient failures.
type httpGetter struct {
	client *http.Client
}

// newHTTPGetter constructs an httpGetter for Helm's getter.Providers.
// Options are ignored for the same reason as in httpGetter.Get.
func newHTTPGetter(_ ...getter.Option) (getter.Getter, error) {
	// Disable transparent gzip decompression (matching Helm's HTTPGetter) so
	// .tgz chart archives served with Content-Encoding: gzip stay compressed
	// for loader.LoadArchive.
	var tr *http.Transport
	if base, ok := http.DefaultTransport.(*http.Transport); ok {
		tr = base.Clone()
	} else {
		tr = &http.Transport{Proxy: http.ProxyFromEnvironment}
	}
	tr.DisableCompression = true
	return &httpGetter{
		client: &http.Client{
			Transport: tr,
			Timeout:   getter.DefaultHTTPTimeout * time.Second,
		},
	}, nil
}

// Get implements Helm's getter.Getter by performing an HTTP GET for href and
// returning the response body, or an *httpStatusError on non-200 responses.
//
// getter.Option arguments are intentionally ignored: Helm's getter.options
// struct is unexported so external Getter implementations cannot inspect them,
// and fetchChartTar only performs unauthenticated HTTP(S) fetches without
// custom TLS or credential options.
func (g *httpGetter) Get(href string, _ ...getter.Option) (*bytes.Buffer, error) {
	req, err := http.NewRequest(http.MethodGet, href, nil)
	if err != nil {
		return nil, err
	}
	resp, err := g.client.Do(req)
	if err != nil {
		return nil, err
	}
	defer resp.Body.Close()
	if resp.StatusCode != http.StatusOK {
		return nil, &httpStatusError{
			url:        href,
			statusCode: resp.StatusCode,
			status:     resp.Status,
		}
	}
	buf := bytes.NewBuffer(nil)
	if _, err := io.Copy(buf, resp.Body); err != nil {
		return nil, err
	}
	return buf, nil
}

// transientError wraps an error that may resolve on retry.
type transientError struct {
	err error
}

// Error implements the error interface.
func (e *transientError) Error() string { return e.err.Error() }

// Unwrap returns the underlying error for errors.Is and errors.As.
func (e *transientError) Unwrap() error { return e.err }

// isTransientChartErr reports whether an error from loading or expanding a
// chart may resolve on retry.
func isTransientChartErr(err error) bool {
	var t *transientError
	return errors.As(err, &t)
}

// isTransientFetchErr reports whether a download error may resolve on retry
// (transient HTTP/OCI status codes or non-HTTP network/I/O errors).
func isTransientFetchErr(err error) bool {
	var statusErr *httpStatusError
	if errors.As(err, &statusErr) {
		return statusErr.isTransient()
	}
	var ociErr *errcode.ErrorResponse
	if errors.As(err, &ociErr) {
		return isTransientStatusCode(ociErr.StatusCode)
	}
	if errors.Is(err, errdef.ErrNotFound) ||
		errors.Is(err, errdef.ErrInvalidReference) ||
		errors.Is(err, errdef.ErrUnsupported) {
		return false
	}
	// Fail open to transient for non-HTTP errors (e.g. DNS, connection, TLS,
	// timeout, or mid-stream I/O failures) so temporarily offline clusters
	// recover automatically rather than risking a permanent failure on an
	// unrecognized wrapped transport error.
	return true
}

// newRegistryClient constructs a Helm OCI registry client. Overridden in tests
// to talk to an in-process httptest TLS server.
var newRegistryClient = func() (*registry.Client, error) {
	return registry.NewClient()
}

func fetchChartTar(repoURL, name, version string) (io.Reader, error) {
	if registry.IsOCI(repoURL) {
		client, err := newRegistryClient()
		if err != nil {
			return nil, err
		}
		sep := ":"
		if strings.HasPrefix(version, "sha256:") {
			sep = "@"
		}
		ref := fmt.Sprintf("%s/%s%s%s", strings.TrimRight(repoURL, "/"), name, sep, version)
		result, err := client.Pull(ref)
		if err != nil {
			if isTransientFetchErr(err) {
				return nil, &transientError{err: err}
			}
			return nil, err
		}
		return bytes.NewReader(result.Chart.Data), nil
	}

	c := downloader.ChartDownloader{
		Getters: getter.Providers{
			{Schemes: []string{"http", "https"}, New: newHTTPGetter},
		},
		Out:     os.Stderr,
		Keyring: os.ExpandEnv("$HOME/.gnupg/pubring.gpg"),
		Verify:  downloader.VerifyIfPossible,
	}

	dir, err := os.MkdirTemp("", "chart-*")
	if err != nil {
		return nil, &transientError{err: err}
	}
	defer os.RemoveAll(dir)

	chartURL, err := findChartURL(repoURL, name, version, filepath.Join(dir, "cache"), c.Getters)
	if err != nil {
		return nil, err
	}
	// NOTE(fabxc): Since we provide a full chartURL, DownloadTo will pull from exactly
	// that URL. It will however check for repos in $HOME/.helm to determine
	// whether it should do this with special certificates for that domain.
	// (The same cert files we left blank above.)
	// We might just want to implement this ourselves once we know what auth
	// strategies we want to support and how users can configure them.
	filename, _, err := c.DownloadTo(chartURL, version, dir)
	if err != nil {
		if isTransientFetchErr(err) {
			return nil, &transientError{err: err}
		}
		return nil, err
	}
	b, err := os.ReadFile(filename)
	if err != nil {
		return nil, &transientError{err: err}
	}
	return bytes.NewReader(b), nil
}

// findChartURL downloads the repository index and returns the absolute download
// URL for the requested chart name and version.
func findChartURL(repoURL, name, version, cachePath string, getters getter.Providers) (string, error) {
	r, err := repo.NewChartRepository(&repo.Entry{
		Name: "repo",
		URL:  repoURL,
	}, getters)
	if err != nil {
		return "", err
	}
	r.CachePath = cachePath

	idx, err := r.DownloadIndexFile()
	if err != nil {
		if isTransientFetchErr(err) {
			err = &transientError{err: err}
		}
		return "", fmt.Errorf("looks like %q is not a valid chart repository or cannot be reached: %w", repoURL, err)
	}

	repoIndex, err := repo.LoadIndexFile(idx)
	if err != nil {
		return "", err
	}

	errMsg := fmt.Sprintf("chart %q", name)
	if version != "" {
		errMsg = fmt.Sprintf("%s version %q", errMsg, version)
	}
	cv, err := repoIndex.Get(name, version)
	if err != nil {
		return "", fmt.Errorf("%s not found in %s repository: %w", errMsg, repoURL, err)
	}
	if len(cv.URLs) == 0 {
		return "", fmt.Errorf("%s has no downloadable URLs", errMsg)
	}
	chartURL, err := repo.ResolveReferenceURL(repoURL, cv.URLs[0])
	if err != nil {
		return "", fmt.Errorf("failed to make chart URL absolute: %w", err)
	}
	return chartURL, nil
}

func decodeManifests(manifests map[string]string) ([]*unstructured.Unstructured, error) {
	var resources []*unstructured.Unstructured
	for k, v := range manifests {
		// Sometimes README.md or NOTES.txt files make it into the template directory.
		// Filter files by extension.
		switch filepath.Ext(k) {
		case ".json", ".yml", ".yaml":
		default:
			continue
		}
		result := resource.NewLocalBuilder().
			ContinueOnError().
			Unstructured().
			Stream(bytes.NewBufferString(v), k).
			Flatten().
			Do()
		if result.Err() != nil {
			return nil, fmt.Errorf("get manifest: %w", result.Err())
		}
		infos, err := result.Infos()
		if err != nil {
			return nil, fmt.Errorf("get file information: %w", err)
		}
		for _, i := range infos {
			resources = append(resources, i.Object.(*unstructured.Unstructured))
		}
	}
	return resources, nil
}
