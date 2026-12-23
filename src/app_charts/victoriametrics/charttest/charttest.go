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

// Package charttest renders Helm charts in Bazel tests and decodes the output
// into structured Kubernetes unstructured objects for field-level assertions.
package charttest

import (
	"bufio"
	"bytes"
	"errors"
	"io"
	"os"
	"os/exec"
	"path/filepath"
	"regexp"
	"strings"
	"testing"

	"k8s.io/apimachinery/pkg/apis/meta/v1/unstructured"
	utilyaml "k8s.io/apimachinery/pkg/util/yaml"
	"sigs.k8s.io/yaml"
)

var leakedPlaceholderRE = regexp.MustCompile(`\$CR_[A-Z0-9_]+|\$\{[A-Z0-9_]+\}|REMOVE_ME|HELM-NAMESPACE|%!(\w?\(|\(EXTRA)`)

// Chart identifies a packaged Helm chart under Bazel runfiles.
type Chart struct {
	Release   string
	Namespace string
	RelPath   string
}

func runfilePath(t *testing.T, rel string) string {
	t.Helper()
	srcdir := os.Getenv("TEST_SRCDIR")
	if srcdir == "" {
		t.Fatal("TEST_SRCDIR is not set")
	}
	workspace := os.Getenv("TEST_WORKSPACE")
	if workspace == "" {
		workspace = "_main"
	}
	p := filepath.Join(srcdir, workspace, rel)
	if _, err := os.Stat(p); err != nil {
		t.Fatalf("locate runfile %q at %q: %v", rel, p, err)
	}
	return p
}

func (c Chart) runHelmTemplate(t *testing.T, valuesYAML string) ([]byte, []byte, error) {
	t.Helper()
	helmBin := runfilePath(t, "bazel/helm")
	chartPath := runfilePath(t, c.RelPath)

	valuesFile := filepath.Join(t.TempDir(), "values.yaml")
	if err := os.WriteFile(valuesFile, []byte(valuesYAML), 0o600); err != nil {
		t.Fatalf("write values file: %v", err)
	}

	cmd := exec.Command(helmBin, "template", c.Release, chartPath, "--namespace", c.Namespace, "-f", valuesFile)
	var stdout, stderr bytes.Buffer
	cmd.Stdout = &stdout
	cmd.Stderr = &stderr
	err := cmd.Run()
	return stdout.Bytes(), stderr.Bytes(), err
}

// RenderOK renders the chart, asserts no leaked placeholders, and parses every
// non-empty YAML document into an unstructured Kubernetes object.
func (c Chart) RenderOK(t *testing.T, valuesYAML string) []*unstructured.Unstructured {
	t.Helper()
	stdout, stderr, err := c.runHelmTemplate(t, valuesYAML)
	if err != nil {
		t.Fatalf("helm template unexpectedly failed: %v\nstderr:\n%s", err, stderr)
	}
	if match := leakedPlaceholderRE.Find(stdout); match != nil {
		t.Fatalf("leaked placeholder or format error %q in rendered YAML", string(match))
	}

	reader := utilyaml.NewYAMLReader(bufio.NewReader(bytes.NewReader(stdout)))
	var docs []*unstructured.Unstructured
	for {
		rawDoc, err := reader.Read()
		if errors.Is(err, io.EOF) {
			break
		}
		if err != nil {
			t.Fatalf("split rendered YAML stream: %v", err)
		}
		jsonBytes, err := yaml.YAMLToJSON(rawDoc)
		if err != nil {
			t.Fatalf("convert rendered YAML document to JSON: %v\ndoc:\n%s", err, rawDoc)
		}
		trimmed := bytes.TrimSpace(jsonBytes)
		if len(trimmed) == 0 || bytes.Equal(trimmed, []byte("null")) {
			continue
		}
		var obj unstructured.Unstructured
		if err := obj.UnmarshalJSON(trimmed); err != nil {
			t.Fatalf("decode Kubernetes object: %v\njson:\n%s", err, trimmed)
		}
		docs = append(docs, &obj)
	}
	return docs
}

// RenderFail renders the chart and asserts that helm template fails with stderr
// containing wantErr.
func (c Chart) RenderFail(t *testing.T, valuesYAML, wantErr string) {
	t.Helper()
	_, stderr, err := c.runHelmTemplate(t, valuesYAML)
	if err == nil {
		t.Fatalf("expected helm template to fail with %q, but it succeeded", wantErr)
	}
	if !strings.Contains(string(stderr), wantErr) {
		t.Fatalf("expected stderr containing %q, got:\n%s", wantErr, stderr)
	}
}

// FindDoc returns the single rendered object matching kind and metadata.name.
func FindDoc(t *testing.T, docs []*unstructured.Unstructured, kind, name string) *unstructured.Unstructured {
	t.Helper()
	var matches []*unstructured.Unstructured
	for _, doc := range docs {
		if doc.GetKind() == kind && doc.GetName() == name {
			matches = append(matches, doc)
		}
	}
	if len(matches) != 1 {
		t.Fatalf("expected 1 %s/%s document, found %d", kind, name, len(matches))
	}
	return matches[0]
}

// AssertNoDoc fails if any rendered object matches kind and metadata.name.
func AssertNoDoc(t *testing.T, docs []*unstructured.Unstructured, kind, name string) {
	t.Helper()
	for _, doc := range docs {
		if doc.GetKind() == kind && doc.GetName() == name {
			t.Fatalf("unexpected %s/%s document in rendered output", kind, name)
		}
	}
}

// AssertNoKind fails if any rendered object has the given kind.
func AssertNoKind(t *testing.T, docs []*unstructured.Unstructured, kind string) {
	t.Helper()
	for _, doc := range docs {
		if doc.GetKind() == kind {
			t.Fatalf("unexpected %s/%s document in rendered output", kind, doc.GetName())
		}
	}
}

// MustString returns a required nested string field or fails the test.
func MustString(t *testing.T, obj map[string]any, fields ...string) string {
	t.Helper()
	val, found, err := unstructured.NestedString(obj, fields...)
	if err != nil || !found {
		t.Fatalf("field %s: found=%v err=%v", strings.Join(fields, "."), found, err)
	}
	return val
}

// MustInt64 returns a required nested int64 field or fails the test.
func MustInt64(t *testing.T, obj map[string]any, fields ...string) int64 {
	t.Helper()
	val, found, err := unstructured.NestedInt64(obj, fields...)
	if err != nil || !found {
		t.Fatalf("field %s: found=%v err=%v", strings.Join(fields, "."), found, err)
	}
	return val
}

// MustBool returns a required nested bool field or fails the test.
func MustBool(t *testing.T, obj map[string]any, fields ...string) bool {
	t.Helper()
	val, found, err := unstructured.NestedBool(obj, fields...)
	if err != nil || !found {
		t.Fatalf("field %s: found=%v err=%v", strings.Join(fields, "."), found, err)
	}
	return val
}

// MustStringMap returns a required nested string map or fails the test.
func MustStringMap(t *testing.T, obj map[string]any, fields ...string) map[string]string {
	t.Helper()
	val, found, err := unstructured.NestedStringMap(obj, fields...)
	if err != nil || !found {
		t.Fatalf("field %s: found=%v err=%v", strings.Join(fields, "."), found, err)
	}
	return val
}

// MustSlice returns a required nested slice or fails the test.
func MustSlice(t *testing.T, obj map[string]any, fields ...string) []any {
	t.Helper()
	val, found, err := unstructured.NestedSlice(obj, fields...)
	if err != nil || !found {
		t.Fatalf("field %s: found=%v err=%v", strings.Join(fields, "."), found, err)
	}
	return val
}

// AssertNotFound fails if the nested field path exists on obj.
func AssertNotFound(t *testing.T, obj map[string]any, fields ...string) {
	t.Helper()
	val, found, err := unstructured.NestedFieldNoCopy(obj, fields...)
	if err != nil {
		t.Fatalf("check absence of %s: %v", strings.Join(fields, "."), err)
	}
	if found {
		t.Fatalf("expected field %s to be absent, got %#v", strings.Join(fields, "."), val)
	}
}
