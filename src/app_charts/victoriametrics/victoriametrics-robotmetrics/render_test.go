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

package robotmetrics_test

import (
	"slices"
	"testing"

	"github.com/googlecloudrobotics/core/src/app_charts/victoriametrics/charttest"
)

var robotChart = charttest.Chart{
	Release:   "vmr",
	Namespace: "app-victoriametrics-robotmetrics",
	RelPath:   "src/app_charts/victoriametrics/victoriametrics-robotmetrics/victoriametrics-robotmetrics-robot.tgz",
}

func metricsServerContainerArgs(t *testing.T, dep map[string]any) (string, []string) {
	t.Helper()
	containers := charttest.MustSlice(t, dep, "spec", "template", "spec", "containers")
	c0, ok := containers[0].(map[string]any)
	if !ok {
		t.Fatalf("metrics-server container[0] unexpected type %T", containers[0])
	}
	image := charttest.MustString(t, c0, "image")
	var args []string
	for _, a := range charttest.MustSlice(t, c0, "args") {
		if s, ok := a.(string); ok {
			args = append(args, s)
		}
	}
	return image, args
}

func TestDefaultRobotRender(t *testing.T) {
	t.Parallel()
	docs := robotChart.RenderOK(t, `
robot:
  name: robot-alpha
vmagent:
  spec:
    remoteWrite:
      - url: https://www.endpoints.test-proj.cloud.goog/victoriametrics-robotmetrics-write/api/v1/write
    inlineRelabelConfig:
      - action: drop
        sourceLabels: [__name__]
        regex: "debug_.*"
`)

	vmagent := charttest.FindDoc(t, docs, "VMAgent", "vmr")
	extLabels := charttest.MustStringMap(t, vmagent.Object, "spec", "externalLabels")
	if got, want := extLabels["robot"], "robot-alpha"; got != want {
		t.Errorf("externalLabels[robot] = %q, want %q", got, want)
	}
	if got, want := extLabels["cluster"], "robot-alpha"; got != want {
		t.Errorf("externalLabels[cluster] = %q, want %q", got, want)
	}

	relabel := charttest.MustSlice(t, vmagent.Object, "spec", "inlineRelabelConfig")
	relabel0, ok := relabel[0].(map[string]any)
	if !ok {
		t.Fatalf("inlineRelabelConfig[0] unexpected type %T", relabel[0])
	}
	if got, want := charttest.MustString(t, relabel0, "regex"), "debug_.*"; got != want {
		t.Errorf("inlineRelabelConfig[0].regex = %q, want %q", got, want)
	}

	rws := charttest.MustSlice(t, vmagent.Object, "spec", "remoteWrite")
	rw0, ok := rws[0].(map[string]any)
	if !ok {
		t.Fatalf("remoteWrite[0] unexpected type %T", rws[0])
	}
	wantURL := "https://www.endpoints.test-proj.cloud.goog/victoriametrics-robotmetrics-write/api/v1/write"
	if got := charttest.MustString(t, rw0, "url"); got != wantURL {
		t.Errorf("remoteWrite[0].url = %q, want %q", got, wantURL)
	}

	charttest.FindDoc(t, docs, "APIService", "v1beta1.metrics.k8s.io")
	dep := charttest.FindDoc(t, docs, "Deployment", "metrics-server")
	image, args := metricsServerContainerArgs(t, dep.Object)
	if want := "registry.k8s.io/metrics-server/metrics-server:v0.9.1"; image != want {
		t.Errorf("metrics-server image = %q, want %q", image, want)
	}
	if !slices.Contains(args, "--kubelet-insecure-tls") {
		t.Errorf("metrics-server args = %v, want --kubelet-insecure-tls", args)
	}
	rb := charttest.FindDoc(t, docs, "RoleBinding", "metrics-server-auth-reader")
	if got, want := rb.GetNamespace(), "kube-system"; got != want {
		t.Errorf("RoleBinding/metrics-server-auth-reader namespace = %q, want %q", got, want)
	}
}

func TestMetricsServerOptions(t *testing.T) {
	t.Parallel()

	t.Run("disabled", func(t *testing.T) {
		t.Parallel()
		docs := robotChart.RenderOK(t, `
robot:
  name: robot-gke-sim
metricsServer:
  enabled: false
`)
		charttest.AssertNoDoc(t, docs, "APIService", "v1beta1.metrics.k8s.io")
		charttest.AssertNoDoc(t, docs, "Deployment", "metrics-server")
	})

	t.Run("strict_tls", func(t *testing.T) {
		t.Parallel()
		docs := robotChart.RenderOK(t, `
robot:
  name: robot-tls
metricsServer:
  kubeletInsecureTls: false
`)
		charttest.FindDoc(t, docs, "APIService", "v1beta1.metrics.k8s.io")
		dep := charttest.FindDoc(t, docs, "Deployment", "metrics-server")
		_, args := metricsServerContainerArgs(t, dep.Object)
		if slices.Contains(args, "--kubelet-insecure-tls") {
			t.Errorf("metrics-server strict TLS unexpectedly includes --kubelet-insecure-tls: %v", args)
		}
	})
}

func TestRobotHPA(t *testing.T) {
	t.Parallel()

	t.Run("explicit_min_replicas", func(t *testing.T) {
		t.Parallel()
		docs := robotChart.RenderOK(t, `
robot:
  name: robot-hpa
vmagent:
  spec:
    hpa:
      minReplicas: 1
      maxReplicas: 4
      metrics:
        - type: Resource
          resource:
            name: cpu
            target:
              type: Utilization
              averageUtilization: 75
`)
		vmagent := charttest.FindDoc(t, docs, "VMAgent", "vmr")
		if got := charttest.MustInt64(t, vmagent.Object, "spec", "shardCount"); got != 1 {
			t.Errorf("VMAgent/vmr shardCount = %d, want 1", got)
		}
		if got := charttest.MustInt64(t, vmagent.Object, "spec", "hpa", "maxReplicas"); got != 4 {
			t.Errorf("VMAgent/vmr hpa.maxReplicas = %d, want 4", got)
		}
		if got, want := charttest.MustString(t, vmagent.Object, "spec", "resources", "requests", "cpu"), "100m"; got != want {
			t.Errorf("VMAgent/vmr cpu request = %q, want %q", got, want)
		}
	})

	t.Run("omitted_min_replicas_defaults_shard_count", func(t *testing.T) {
		t.Parallel()
		docs := robotChart.RenderOK(t, `
robot: {name: r1}
vmagent:
  spec:
    hpa:
      maxReplicas: 4
`)
		vmagent := charttest.FindDoc(t, docs, "VMAgent", "vmr")
		if got := charttest.MustInt64(t, vmagent.Object, "spec", "shardCount"); got != 1 {
			t.Errorf("VMAgent/vmr shardCount = %d, want 1", got)
		}
	})
}

func TestRobotStreamAggr(t *testing.T) {
	t.Parallel()

	t.Run("hpa_with_shard_by_labels", func(t *testing.T) {
		t.Parallel()
		docs := robotChart.RenderOK(t, `
robot:
  name: robot-aggr
vmagent:
  spec:
    hpa:
      minReplicas: 1
      maxReplicas: 4
      metrics:
        - type: Resource
          resource:
            name: cpu
            target:
              type: Utilization
              averageUtilization: 75
    extraArgs:
      promscrape.cluster.shardByLabels: "job,namespace,node"
    streamAggrConfig:
      dropInput: false
      keepInput: false
      enableWindows: true
      rules:
        - match: 'grpc_io_server_completed_rpcs'
          interval: 30s
          without: [pod, instance]
          outputs: [total_prometheus]
          keep_metric_names: true
`)
		vmagent := charttest.FindDoc(t, docs, "VMAgent", "vmr")
		extraArgs := charttest.MustStringMap(t, vmagent.Object, "spec", "extraArgs")
		if got, want := extraArgs["promscrape.cluster.shardByLabels"], "job,namespace,node"; got != want {
			t.Errorf("VMAgent/vmr shardByLabels = %q, want %q", got, want)
		}
		if got := charttest.MustBool(t, vmagent.Object, "spec", "streamAggrConfig", "enableWindows"); !got {
			t.Errorf("VMAgent/vmr streamAggrConfig.enableWindows = %v, want true", got)
		}
		rules := charttest.MustSlice(t, vmagent.Object, "spec", "streamAggrConfig", "rules")
		rule0, ok := rules[0].(map[string]any)
		if !ok {
			t.Fatalf("streamAggrConfig.rules[0] unexpected type %T", rules[0])
		}
		var outputs []string
		for _, o := range charttest.MustSlice(t, rule0, "outputs") {
			if s, ok := o.(string); ok {
				outputs = append(outputs, s)
			}
		}
		if !slices.Contains(outputs, "total_prometheus") {
			t.Errorf("VMAgent/vmr streamAggrConfig.rules[0].outputs = %v, want total_prometheus", outputs)
		}
	})

	t.Run("single_shard_without_shard_by_labels", func(t *testing.T) {
		t.Parallel()
		docs := robotChart.RenderOK(t, `
robot:
  name: robot-single
vmagent:
  spec:
    streamAggrConfig:
      dropInput: false
      keepInput: false
      rules:
        - match: 'grpc_io_server_completed_rpcs'
          interval: 30s
          without: [pod, instance]
          outputs: [total_prometheus]
`)
		vmagent := charttest.FindDoc(t, docs, "VMAgent", "vmr")
		rules := charttest.MustSlice(t, vmagent.Object, "spec", "streamAggrConfig", "rules")
		if len(rules) != 1 {
			t.Errorf("VMAgent/vmr streamAggrConfig.rules len = %d, want 1", len(rules))
		}
	})
}

func TestValidationGuardrails(t *testing.T) {
	t.Parallel()
	cases := []struct {
		name    string
		values  string
		wantErr string
	}{
		{
			name: "bad-hpa-pdb",
			values: `
robot: {name: r1}
vmagent:
  spec:
    hpa:
      minReplicas: 1
      maxReplicas: 4
    podDisruptionBudget:
      minAvailable: 1
`,
			wantErr: "vmagent.spec.podDisruptionBudget cannot be used on sharded/HPA vmagent-vmr",
		},
		{
			name: "bad-pdb-maxunavail-0",
			values: `
robot: {name: r1}
vmagent:
  spec:
    replicaCount: 2
    podDisruptionBudget:
      maxUnavailable: 0
`,
			wantErr: "vmagent.spec.podDisruptionBudget.maxUnavailable (0) must be > 0",
		},
		{
			name: "bad-pdb-maxunavail-0pct",
			values: `
robot: {name: r1}
vmagent:
  spec:
    replicaCount: 2
    podDisruptionBudget:
      maxUnavailable: "0%"
`,
			wantErr: "vmagent.spec.podDisruptionBudget.maxUnavailable (0%) must be > 0",
		},
		{
			name: "bad-pdb-minavail-unsharded",
			values: `
robot: {name: r1}
vmagent:
  spec:
    podDisruptionBudget:
      minAvailable: 1
`,
			wantErr: "vmagent.spec.podDisruptionBudget.minAvailable (1) must be < replicaCount (1)",
		},
		{
			name: "bad-replicas-0",
			values: `
robot: {name: r1}
vmagent:
  spec:
    replicaCount: 0
`,
			wantErr: "vmagent.spec.replicaCount must be >= 1",
		},
		{
			name: "bad-shards-0",
			values: `
robot: {name: r1}
vmagent:
  spec:
    shardCount: 0
`,
			wantErr: "vmagent.spec.shardCount must be >= 1",
		},
		{
			name: "bad-hpa-and-shards",
			values: `
robot: {name: r1}
vmagent:
  spec:
    shardCount: 2
    hpa:
      minReplicas: 1
      maxReplicas: 4
`,
			wantErr: "do not set both vmagent.spec.hpa and vmagent.spec.shardCount",
		},
		{
			name: "bad-hpa-bounds",
			values: `
robot: {name: r1}
vmagent:
  spec:
    hpa:
      minReplicas: 4
      maxReplicas: 2
`,
			wantErr: "maxReplicas (2) must be >= minReplicas (4)",
		},
		{
			name: "bad-hpa-min0",
			values: `
robot: {name: r1}
vmagent:
  spec:
    hpa:
      minReplicas: 0
      maxReplicas: 4
`,
			wantErr: "vmagent.spec.hpa.minReplicas must be >= 1, got 0.",
		},
		{
			name: "bad-hpa-stream-spec",
			values: `
robot: {name: r1}
vmagent:
  spec:
    hpa:
      minReplicas: 1
      maxReplicas: 4
    streamAggrConfig:
      rules:
        - match: 'foo'
          interval: 30s
          outputs: [total_prometheus]
`,
			wantErr: `requires vmagent.spec.extraArgs["promscrape.cluster.shardByLabels"]`,
		},
		{
			name: "bad-hpa-stream-arg",
			values: `
robot: {name: r1}
vmagent:
  spec:
    hpa:
      minReplicas: 1
      maxReplicas: 4
    extraArgs:
      remoteWrite.streamAggr.config: /etc/aggr.yaml
`,
			wantErr: `requires vmagent.spec.extraArgs["promscrape.cluster.shardByLabels"]`,
		},
		{
			name: "bad-hpa-stream-rw",
			values: `
robot: {name: r1}
vmagent:
  spec:
    hpa:
      minReplicas: 1
      maxReplicas: 4
    remoteWrite:
      - url: https://example.com/write
        streamAggrConfig:
          rules:
            - match: 'foo'
              interval: 30s
              outputs: [total_prometheus]
`,
			wantErr: `requires vmagent.spec.extraArgs["promscrape.cluster.shardByLabels"]`,
		},
		{
			name: "bad-hpa-stream-additional-rw",
			values: `
robot: {name: r1}
vmagent:
  spec:
    hpa:
      minReplicas: 1
      maxReplicas: 4
  additionalRemoteWrites:
    - url: https://example.com/write
      streamAggrConfig:
        rules:
          - match: 'foo'
            interval: 30s
            outputs: [total_prometheus]
`,
			wantErr: `requires vmagent.spec.extraArgs["promscrape.cluster.shardByLabels"]`,
		},
		{
			name: "bad-shards-stream-no-shard-by",
			values: `
robot: {name: r1}
vmagent:
  spec:
    shardCount: 2
    streamAggrConfig:
      rules:
        - match: 'foo'
          interval: 30s
          outputs: [total_prometheus]
`,
			wantErr: `requires vmagent.spec.extraArgs["promscrape.cluster.shardByLabels"]`,
		},
		{
			name: "bad-hpa-stream-whitespace-shard-by",
			values: `
robot: {name: r1}
vmagent:
  spec:
    hpa:
      minReplicas: 1
      maxReplicas: 4
    extraArgs:
      promscrape.cluster.shardByLabels: "   "
    streamAggrConfig:
      rules:
        - match: 'foo'
          interval: 30s
          outputs: [total_prometheus]
`,
			wantErr: `requires vmagent.spec.extraArgs["promscrape.cluster.shardByLabels"]`,
		},
		{
			name: "bad-replicas-stream",
			values: `
robot: {name: r1}
vmagent:
  spec:
    replicaCount: 2
    streamAggrConfig:
      rules:
        - match: 'foo'
          interval: 30s
          outputs: [total_prometheus]
`,
			wantErr: "vmagent stream aggregation cannot be used with vmagent.spec.replicaCount > 1",
		},
	}

	for _, tc := range cases {
		t.Run(tc.name, func(t *testing.T) {
			t.Parallel()
			robotChart.RenderFail(t, tc.values, tc.wantErr)
		})
	}
}
