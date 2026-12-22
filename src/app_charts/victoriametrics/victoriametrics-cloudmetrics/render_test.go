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

package cloudmetrics_test

import (
	"slices"
	"strings"
	"testing"

	"github.com/googlecloudrobotics/core/src/app_charts/victoriametrics/charttest"
)

var cloudChart = charttest.Chart{
	Release:   "vmc",
	Namespace: "app-victoriametrics-cloudmetrics",
	RelPath:   "src/app_charts/victoriametrics/victoriametrics-cloudmetrics/victoriametrics-cloudmetrics-cloud.tgz",
}

func TestDefaultRender(t *testing.T) {
	t.Parallel()
	docs := cloudChart.RenderOK(t, `
domain: example.com
project: test-project
`)

	charttest.FindDoc(t, docs, "VMAgent", "central")
	charttest.FindDoc(t, docs, "StorageClass", "victoriametrics-cloudmetrics-cloud-ssd")

	vmc := charttest.FindDoc(t, docs, "VMCluster", "vmc")
	if got, want := charttest.MustString(t, vmc.Object, "spec", "vmstorage", "storage", "volumeClaimTemplate", "spec", "storageClassName"), "victoriametrics-cloudmetrics-cloud-ssd"; got != want {
		t.Errorf("VMCluster/vmc storageClassName = %q, want %q", got, want)
	}

	writeRoute := charttest.FindDoc(t, docs, "HTTPRoute", "victoriametrics-cloudmetrics-write")
	rules := charttest.MustSlice(t, writeRoute.Object, "spec", "rules")
	rule0, ok := rules[0].(map[string]any)
	if !ok {
		t.Fatalf("HTTPRoute rules[0] unexpected type %T", rules[0])
	}
	filters := charttest.MustSlice(t, rule0, "filters")
	filter0, ok := filters[0].(map[string]any)
	if !ok {
		t.Fatalf("HTTPRoute filters[0] unexpected type %T", filters[0])
	}
	if got, want := charttest.MustString(t, filter0, "urlRewrite", "path", "replacePrefixMatch"), "/victoriametrics/cloud/vmagent-central/"; got != want {
		t.Errorf("write HTTPRoute replacePrefixMatch = %q, want %q", got, want)
	}

	ing := charttest.FindDoc(t, docs, "Ingress", "victoriametrics-cloudmetrics")
	snippet := charttest.MustString(t, ing.Object, "metadata", "annotations", "nginx.ingress.kubernetes.io/configuration-snippet")
	wantRewrite := "rewrite ^/victoriametrics/robots/vmagent(/.*)?$ /victoriametrics/cloud/vmagent-central$1 redirect;"
	if !strings.Contains(snippet, wantRewrite) {
		t.Errorf("Ingress configuration-snippet missing %q:\n%s", wantRewrite, snippet)
	}

	vmagentVMC := charttest.FindDoc(t, docs, "VMAgent", "vmc")
	rws := charttest.MustSlice(t, vmagentVMC.Object, "spec", "remoteWrite")
	rw0, ok := rws[0].(map[string]any)
	if !ok {
		t.Fatalf("VMAgent/vmc remoteWrite[0] unexpected type %T", rws[0])
	}
	wantURL := "http://vmagent-central.app-victoriametrics-cloudmetrics.svc.cluster.local:8429/victoriametrics/cloud/vmagent-central/api/v1/write"
	if got := charttest.MustString(t, rw0, "url"); got != wantURL {
		t.Errorf("VMAgent/vmc remoteWrite[0].url = %q, want %q", got, wantURL)
	}
	charttest.AssertNoKind(t, docs, "ServiceExport")
	extLabels := charttest.MustStringMap(t, vmagentVMC.Object, "spec", "externalLabels")
	if _, exists := extLabels["cluster"]; exists {
		t.Errorf("single-cluster default unexpectedly injected cluster label: %v", extLabels)
	}
}

func TestCentralDisabled(t *testing.T) {
	t.Parallel()
	docs := cloudChart.RenderOK(t, `
domain: example.com
project: test-project
vmagentCentral:
  enabled: false
vmcluster:
  spec:
    vminsert:
      port: ""
`)

	charttest.AssertNoDoc(t, docs, "VMAgent", "central")
	charttest.AssertNoDoc(t, docs, "ServiceAccount", "vmagent-central")

	writeRoute := charttest.FindDoc(t, docs, "HTTPRoute", "victoriametrics-cloudmetrics-write")
	rules := charttest.MustSlice(t, writeRoute.Object, "spec", "rules")
	rule0, ok := rules[0].(map[string]any)
	if !ok {
		t.Fatalf("HTTPRoute rules[0] unexpected type %T", rules[0])
	}
	filters := charttest.MustSlice(t, rule0, "filters")
	filter0, ok := filters[0].(map[string]any)
	if !ok {
		t.Fatalf("HTTPRoute filters[0] unexpected type %T", filters[0])
	}
	if got, want := charttest.MustString(t, filter0, "urlRewrite", "path", "replacePrefixMatch"), "/insert/0/prometheus/"; got != want {
		t.Errorf("write HTTPRoute replacePrefixMatch = %q, want %q", got, want)
	}
	backends := charttest.MustSlice(t, rule0, "backendRefs")
	backend0, ok := backends[0].(map[string]any)
	if !ok {
		t.Fatalf("HTTPRoute backendRefs[0] unexpected type %T", backends[0])
	}
	if got, want := charttest.MustString(t, backend0, "name"), "vminsert-vmc"; got != want {
		t.Errorf("write HTTPRoute backend name = %q, want %q", got, want)
	}
	if got, want := charttest.MustInt64(t, backend0, "port"), int64(8480); got != want {
		t.Errorf("write HTTPRoute backend port = %d, want %d", got, want)
	}
}

func TestExternalRemoteWrites(t *testing.T) {
	t.Parallel()
	docs := cloudChart.RenderOK(t, `
domain: example.com
project: test-project
vmagentCentral:
  externalLabels:
    project_id: test-project
  inlineRelabelConfig:
    - action: drop
      sourceLabels: [__name__]
      regex: "central_drop_.*"
  initContainers:
    - name: token-init
      image: example/syncer:v1
  streamAggrConfig:
    rules:
      - match: 'http_requests_total'
        interval: 1m
        outputs: [total]
  externalRemoteWrites:
    - url: https://mimir.example.com/api/v1/push
      tenant: 1234567
      bearerTokenFile: /etc/tokens/mimir
    - url: https://other.example.com/api/v1/push
      headers:
        - "X-Custom: val"
`)

	central := charttest.FindDoc(t, docs, "VMAgent", "central")
	rws := charttest.MustSlice(t, central.Object, "spec", "remoteWrite")
	if len(rws) != 3 {
		t.Fatalf("VMAgent/central remoteWrite len = %d, want 3", len(rws))
	}
	mimirRW, ok := rws[1].(map[string]any)
	if !ok {
		t.Fatalf("remoteWrite[1] unexpected type %T", rws[1])
	}
	var mimirHeaders []string
	for _, h := range charttest.MustSlice(t, mimirRW, "headers") {
		if s, ok := h.(string); ok {
			mimirHeaders = append(mimirHeaders, s)
		}
	}
	if !slices.Contains(mimirHeaders, "X-Scope-OrgID: 1234567") {
		t.Errorf("mimir remoteWrite headers = %v, want X-Scope-OrgID: 1234567", mimirHeaders)
	}

	extraArgs := charttest.MustStringMap(t, central.Object, "spec", "extraArgs")
	if got, want := extraArgs["remoteWrite.bearerTokenFile"], ",/etc/tokens/mimir,"; got != want {
		t.Errorf("remoteWrite.bearerTokenFile = %q, want %q", got, want)
	}
	if got := charttest.MustBool(t, central.Object, "spec", "streamAggrConfig", "keepInput"); !got {
		t.Errorf("streamAggrConfig.keepInput = %v, want true", got)
	}

	relabel := charttest.MustSlice(t, central.Object, "spec", "inlineRelabelConfig")
	relabel0, ok := relabel[0].(map[string]any)
	if !ok {
		t.Fatalf("inlineRelabelConfig[0] unexpected type %T", relabel[0])
	}
	if got, want := charttest.MustString(t, relabel0, "regex"), "central_drop_.*"; got != want {
		t.Errorf("inlineRelabelConfig[0].regex = %q, want %q", got, want)
	}

	initContainers := charttest.MustSlice(t, central.Object, "spec", "initContainers")
	ic0, ok := initContainers[0].(map[string]any)
	if !ok {
		t.Fatalf("initContainers[0] unexpected type %T", initContainers[0])
	}
	if got, want := charttest.MustString(t, ic0, "name"), "token-init"; got != want {
		t.Errorf("initContainers[0].name = %q, want %q", got, want)
	}

	rwLabels := charttest.MustStringMap(t, central.Object, "spec", "remoteWriteSettings", "label")
	if got, want := rwLabels["project_id"], "test-project"; got != want {
		t.Errorf("remoteWriteSettings.label[project_id] = %q, want %q", got, want)
	}
}

func TestStreamAggrKeepAndDropInput(t *testing.T) {
	t.Parallel()

	t.Run("explicit_keep_input_false", func(t *testing.T) {
		t.Parallel()
		docs := cloudChart.RenderOK(t, `
domain: example.com
project: test-project
vmagentCentral:
  streamAggrConfig:
    keepInput: false
    rules:
      - match: 'foo'
        interval: 1m
        outputs: [total]
`)
		central := charttest.FindDoc(t, docs, "VMAgent", "central")
		if got := charttest.MustBool(t, central.Object, "spec", "streamAggrConfig", "keepInput"); got {
			t.Errorf("streamAggrConfig.keepInput = %v, want false", got)
		}
	})

	t.Run("explicit_drop_input_true", func(t *testing.T) {
		t.Parallel()
		docs := cloudChart.RenderOK(t, `
domain: example.com
project: test-project
vmagentCentral:
  streamAggrConfig:
    dropInput: true
    rules:
      - match: 'foo'
        interval: 1m
        outputs: [total]
`)
		central := charttest.FindDoc(t, docs, "VMAgent", "central")
		if got := charttest.MustBool(t, central.Object, "spec", "streamAggrConfig", "dropInput"); !got {
			t.Errorf("streamAggrConfig.dropInput = %v, want true", got)
		}
		charttest.AssertNotFound(t, central.Object, "spec", "streamAggrConfig", "keepInput")
	})
}

func TestHPAAndPDBAll(t *testing.T) {
	t.Parallel()
	docs := cloudChart.RenderOK(t, `
domain: example.com
project: test-project
vmcluster:
  spec:
    vminsert:
      hpa:
        minReplicas: 2
        maxReplicas: 10
        metrics:
          - type: Resource
            resource:
              name: cpu
              target:
                type: Utilization
                averageUtilization: 70
      podDisruptionBudget:
        minAvailable: 1
    vmselect:
      hpa:
        minReplicas: 3
        maxReplicas: 8
        metrics:
          - type: Resource
            resource:
              name: cpu
              target:
                type: Utilization
                averageUtilization: 70
      podDisruptionBudget:
        minAvailable: 2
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
vmagentCentral:
  statefulMode: false
  hpa:
    minReplicas: 4
    maxReplicas: 12
    metrics:
      - type: Resource
        resource:
          name: cpu
          target:
            type: Utilization
            averageUtilization: 70
  podDisruptionBudget:
    minAvailable: 3
`)

	vmc := charttest.FindDoc(t, docs, "VMCluster", "vmc")
	if got := charttest.MustInt64(t, vmc.Object, "spec", "vminsert", "hpa", "maxReplicas"); got != 10 {
		t.Errorf("vminsert.hpa.maxReplicas = %d, want 10", got)
	}
	if got := charttest.MustInt64(t, vmc.Object, "spec", "vminsert", "podDisruptionBudget", "minAvailable"); got != 1 {
		t.Errorf("vminsert.podDisruptionBudget.minAvailable = %d, want 1", got)
	}
	charttest.AssertNotFound(t, vmc.Object, "spec", "vminsert", "replicaCount")

	if got := charttest.MustInt64(t, vmc.Object, "spec", "vmselect", "hpa", "maxReplicas"); got != 8 {
		t.Errorf("vmselect.hpa.maxReplicas = %d, want 8", got)
	}
	if got := charttest.MustInt64(t, vmc.Object, "spec", "vmselect", "podDisruptionBudget", "minAvailable"); got != 2 {
		t.Errorf("vmselect.podDisruptionBudget.minAvailable = %d, want 2", got)
	}
	charttest.AssertNotFound(t, vmc.Object, "spec", "vmselect", "replicaCount")

	if got := charttest.MustInt64(t, vmc.Object, "spec", "vmstorage", "replicaCount"); got != 2 {
		t.Errorf("vmstorage.replicaCount = %d, want 2", got)
	}

	vmagentVMC := charttest.FindDoc(t, docs, "VMAgent", "vmc")
	if got := charttest.MustInt64(t, vmagentVMC.Object, "spec", "hpa", "maxReplicas"); got != 4 {
		t.Errorf("VMAgent/vmc hpa.maxReplicas = %d, want 4", got)
	}
	if got := charttest.MustInt64(t, vmagentVMC.Object, "spec", "shardCount"); got != 1 {
		t.Errorf("VMAgent/vmc shardCount = %d, want 1", got)
	}

	central := charttest.FindDoc(t, docs, "VMAgent", "central")
	if got := charttest.MustInt64(t, central.Object, "spec", "hpa", "maxReplicas"); got != 12 {
		t.Errorf("VMAgent/central hpa.maxReplicas = %d, want 12", got)
	}
	if got := charttest.MustInt64(t, central.Object, "spec", "shardCount"); got != 4 {
		t.Errorf("VMAgent/central shardCount = %d, want 4", got)
	}
	if got := charttest.MustBool(t, central.Object, "spec", "statefulMode"); got {
		t.Errorf("VMAgent/central statefulMode = %v, want false", got)
	}
	if got := charttest.MustInt64(t, central.Object, "spec", "terminationGracePeriodSeconds"); got != 60 {
		t.Errorf("VMAgent/central terminationGracePeriodSeconds = %d, want 60", got)
	}
	charttest.AssertNotFound(t, central.Object, "spec", "podDisruptionBudget")
	charttest.AssertNotFound(t, central.Object, "spec", "statefulStorage")

	centralPDB := charttest.FindDoc(t, docs, "PodDisruptionBudget", "vmagent-central")
	if got := charttest.MustInt64(t, centralPDB.Object, "spec", "minAvailable"); got != 3 {
		t.Errorf("PodDisruptionBudget/vmagent-central minAvailable = %d, want 3", got)
	}
	matchLabels := charttest.MustStringMap(t, centralPDB.Object, "spec", "selector", "matchLabels")
	if got, want := matchLabels["app.kubernetes.io/instance"], "central"; got != want {
		t.Errorf("central PDB matchLabels[app.kubernetes.io/instance] = %q, want %q", got, want)
	}
	if _, exists := matchLabels["shard-num"]; exists {
		t.Errorf("central PDB selector unexpectedly contains shard-num: %v", matchLabels)
	}
}

func TestHPAOmittedMinReplicas(t *testing.T) {
	t.Parallel()
	docs := cloudChart.RenderOK(t, `
domain: example.com
project: test-project
vmcluster:
  spec:
    vminsert:
      hpa:
        maxReplicas: 4
    vmselect:
      hpa:
        minReplicas: null
        maxReplicas: 4
vmagent:
  spec:
    hpa:
      maxReplicas: 4
vmagentCentral:
  statefulMode: false
  hpa:
    maxReplicas: 4
`)

	vmc := charttest.FindDoc(t, docs, "VMCluster", "vmc")
	charttest.AssertNotFound(t, vmc.Object, "spec", "vminsert", "replicaCount")
	charttest.AssertNotFound(t, vmc.Object, "spec", "vmselect", "replicaCount")

	vmagentVMC := charttest.FindDoc(t, docs, "VMAgent", "vmc")
	if got := charttest.MustInt64(t, vmagentVMC.Object, "spec", "shardCount"); got != 1 {
		t.Errorf("VMAgent/vmc shardCount = %d, want 1", got)
	}
	central := charttest.FindDoc(t, docs, "VMAgent", "central")
	if got := charttest.MustInt64(t, central.Object, "spec", "shardCount"); got != 1 {
		t.Errorf("VMAgent/central shardCount = %d, want 1", got)
	}
}

func TestCentralUnshardedPDBMaxUnavailable(t *testing.T) {
	t.Parallel()
	docs := cloudChart.RenderOK(t, `
domain: example.com
project: test-project
vmagentCentral:
  podDisruptionBudget:
    maxUnavailable: 1
`)
	central := charttest.FindDoc(t, docs, "VMAgent", "central")
	if got := charttest.MustInt64(t, central.Object, "spec", "podDisruptionBudget", "maxUnavailable"); got != 1 {
		t.Errorf("VMAgent/central spec.podDisruptionBudget.maxUnavailable = %d, want 1", got)
	}
	charttest.AssertNoDoc(t, docs, "PodDisruptionBudget", "vmagent-central")
}

func TestVmagentStreamAggr(t *testing.T) {
	t.Parallel()

	t.Run("hpa_with_shard_by_labels", func(t *testing.T) {
		t.Parallel()
		docs := cloudChart.RenderOK(t, `
domain: example.com
project: test-project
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
    inlineRelabelConfig:
      - sourceLabels: [__name__]
        regex: "prober_probe_.*"
        action: drop
    streamAggrConfig:
      dropInput: false
      keepInput: false
      enableWindows: true
      rules:
        - match: 'envoy_cluster_upstream_rq_total'
          interval: 30s
          without: [pod, instance]
          outputs: [total_prometheus]
          keep_metric_names: true
`)
		vmagent := charttest.FindDoc(t, docs, "VMAgent", "vmc")
		extraArgs := charttest.MustStringMap(t, vmagent.Object, "spec", "extraArgs")
		if got, want := extraArgs["promscrape.cluster.shardByLabels"], "job,namespace,node"; got != want {
			t.Errorf("VMAgent/vmc shardByLabels = %q, want %q", got, want)
		}
		relabel := charttest.MustSlice(t, vmagent.Object, "spec", "inlineRelabelConfig")
		relabel0, ok := relabel[0].(map[string]any)
		if !ok {
			t.Fatalf("inlineRelabelConfig[0] unexpected type %T", relabel[0])
		}
		if got, want := charttest.MustString(t, relabel0, "regex"), "prober_probe_.*"; got != want {
			t.Errorf("VMAgent/vmc inlineRelabelConfig[0].regex = %q, want %q", got, want)
		}
		if got := charttest.MustBool(t, vmagent.Object, "spec", "streamAggrConfig", "enableWindows"); !got {
			t.Errorf("VMAgent/vmc streamAggrConfig.enableWindows = %v, want true", got)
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
			t.Errorf("VMAgent/vmc streamAggrConfig.rules[0].outputs = %v, want total_prometheus", outputs)
		}
	})

	t.Run("single_shard_without_shard_by_labels", func(t *testing.T) {
		t.Parallel()
		docs := cloudChart.RenderOK(t, `
domain: example.com
project: test-project
vmagent:
  spec:
    streamAggrConfig:
      dropInput: false
      keepInput: false
      rules:
        - match: 'envoy_cluster_upstream_rq_total'
          interval: 30s
          without: [pod, instance]
          outputs: [total_prometheus]
`)
		vmagent := charttest.FindDoc(t, docs, "VMAgent", "vmc")
		rules := charttest.MustSlice(t, vmagent.Object, "spec", "streamAggrConfig", "rules")
		if len(rules) != 1 {
			t.Errorf("VMAgent/vmc streamAggrConfig.rules len = %d, want 1", len(rules))
		}
	})
}

func TestMultiRegion(t *testing.T) {
	t.Parallel()

	t.Run("primary_with_additional_regions", func(t *testing.T) {
		t.Parallel()
		docs := cloudChart.RenderOK(t, `
domain: portal-dev.intrinsic.ai
project: intrinsic-portal-dev
region: us-central1
is_primary_region: true
has_additional_regions: true
vmagent:
  spec:
    externalLabels:
      project_id: intrinsic-portal-dev
`)
		se := charttest.FindDoc(t, docs, "ServiceExport", "vmagent-central")
		if got, want := se.GetAPIVersion(), "net.gke.io/v1"; got != want {
			t.Errorf("ServiceExport/vmagent-central apiVersion = %q, want %q", got, want)
		}
		if got, want := se.GetNamespace(), "app-victoriametrics-cloudmetrics"; got != want {
			t.Errorf("ServiceExport/vmagent-central namespace = %q, want %q", got, want)
		}
		vmagent := charttest.FindDoc(t, docs, "VMAgent", "vmc")
		extLabels := charttest.MustStringMap(t, vmagent.Object, "spec", "externalLabels")
		if got, want := extLabels["cluster"], "cloud"; got != want {
			t.Errorf("VMAgent/vmc externalLabels[cluster] = %q, want %q", got, want)
		}
		if got, want := extLabels["region"], "us-central1"; got != want {
			t.Errorf("VMAgent/vmc externalLabels[region] = %q, want %q", got, want)
		}
		rws := charttest.MustSlice(t, vmagent.Object, "spec", "remoteWrite")
		rw0, ok := rws[0].(map[string]any)
		if !ok {
			t.Fatalf("remoteWrite[0] unexpected type %T", rws[0])
		}
		wantURL := "http://vmagent-central.app-victoriametrics-cloudmetrics.svc.cluster.local:8429/victoriametrics/cloud/vmagent-central/api/v1/write"
		if got := charttest.MustString(t, rw0, "url"); got != wantURL {
			t.Errorf("multi-region primary remoteWrite[0].url = %q, want %q", got, wantURL)
		}
	})

	t.Run("primary_no_central_exports_vminsert", func(t *testing.T) {
		t.Parallel()
		docs := cloudChart.RenderOK(t, `
domain: portal-dev.intrinsic.ai
project: intrinsic-portal-dev
region: us-central1
is_primary_region: true
has_additional_regions: true
vmagentCentral:
  enabled: false
`)
		se := charttest.FindDoc(t, docs, "ServiceExport", "vminsert-vmc")
		if got, want := se.GetNamespace(), "app-victoriametrics-cloudmetrics"; got != want {
			t.Errorf("ServiceExport/vminsert-vmc namespace = %q, want %q", got, want)
		}
	})

	t.Run("secondary_region", func(t *testing.T) {
		t.Parallel()
		docs := cloudChart.RenderOK(t, `
domain: europe-west1.portal-dev.intrinsic.ai
project: intrinsic-portal-dev
region: europe-west1
is_primary_region: false
has_additional_regions: true
vmagentCentral:
  enabled: true
  statefulMode: false
  hpa:
    minReplicas: 2
    maxReplicas: 10
vmagent:
  spec:
    externalLabels:
      project_id: intrinsic-portal-dev
`)
		vmagent := charttest.FindDoc(t, docs, "VMAgent", "vmc")
		rws := charttest.MustSlice(t, vmagent.Object, "spec", "remoteWrite")
		rw0, ok := rws[0].(map[string]any)
		if !ok {
			t.Fatalf("remoteWrite[0] unexpected type %T", rws[0])
		}
		wantURL := "http://vmagent-central.app-victoriametrics-cloudmetrics.svc.clusterset.local:8429/victoriametrics/cloud/vmagent-central/api/v1/write"
		if got := charttest.MustString(t, rw0, "url"); got != wantURL {
			t.Errorf("secondary remoteWrite[0].url = %q, want %q", got, wantURL)
		}
		extLabels := charttest.MustStringMap(t, vmagent.Object, "spec", "externalLabels")
		if got, want := extLabels["cluster"], "cloud-europe-west1"; got != want {
			t.Errorf("secondary externalLabels[cluster] = %q, want %q", got, want)
		}
		if got, want := extLabels["region"], "europe-west1"; got != want {
			t.Errorf("secondary externalLabels[region] = %q, want %q", got, want)
		}
		charttest.FindDoc(t, docs, "Deployment", "vmc-kube-state-metrics")
		charttest.FindDoc(t, docs, "DaemonSet", "vmc-prometheus-node-exporter")
		charttest.AssertNoDoc(t, docs, "VMAgent", "central")
		for _, kind := range []string{"VMCluster", "VMAlert", "StorageClass", "PrometheusRule", "Ingress", "HTTPRoute", "SecurityPolicy", "ServiceExport"} {
			charttest.AssertNoKind(t, docs, kind)
		}
		for _, doc := range docs {
			if strings.Contains(doc.GetName(), "sync-job") {
				t.Errorf("secondary region unexpectedly emitted sync-job %s/%s", doc.GetKind(), doc.GetName())
			}
		}
	})

	t.Run("secondary_region_no_central", func(t *testing.T) {
		t.Parallel()
		docs := cloudChart.RenderOK(t, `
domain: europe-west1.portal-dev.intrinsic.ai
project: intrinsic-portal-dev
region: europe-west1
is_primary_region: false
has_additional_regions: true
vmagentCentral:
  enabled: false
`)
		vmagent := charttest.FindDoc(t, docs, "VMAgent", "vmc")
		rws := charttest.MustSlice(t, vmagent.Object, "spec", "remoteWrite")
		rw0, ok := rws[0].(map[string]any)
		if !ok {
			t.Fatalf("remoteWrite[0] unexpected type %T", rws[0])
		}
		wantURL := "http://vminsert-vmc.app-victoriametrics-cloudmetrics.svc.clusterset.local:8480/insert/0/prometheus/api/v1/write"
		if got := charttest.MustString(t, rw0, "url"); got != wantURL {
			t.Errorf("secondary no-central remoteWrite[0].url = %q, want %q", got, wantURL)
		}
	})

	t.Run("secondary_extra_objects", func(t *testing.T) {
		t.Parallel()
		docs := cloudChart.RenderOK(t, `
domain: europe-west1.portal-dev.intrinsic.ai
project: intrinsic-portal-dev
region: europe-west1
is_primary_region: false
has_additional_regions: true
victoriametrics_cloudmetrics_remote_write_url: "http://custom-central.app-victoriametrics-cloudmetrics.svc.clusterset.local:8429/victoriametrics/cloud/vmagent-central/api/v1/write"
extraObjects:
  - apiVersion: v1
    kind: ConfigMap
    metadata:
      name: primary-only-extra
secondaryExtraObjects:
  - apiVersion: v1
    kind: ConfigMap
    metadata:
      name: secondary-only-extra
`)
		vmagent := charttest.FindDoc(t, docs, "VMAgent", "vmc")
		rws := charttest.MustSlice(t, vmagent.Object, "spec", "remoteWrite")
		rw0, ok := rws[0].(map[string]any)
		if !ok {
			t.Fatalf("remoteWrite[0] unexpected type %T", rws[0])
		}
		wantURL := "http://custom-central.app-victoriametrics-cloudmetrics.svc.clusterset.local:8429/victoriametrics/cloud/vmagent-central/api/v1/write"
		if got := charttest.MustString(t, rw0, "url"); got != wantURL {
			t.Errorf("secondary override remoteWrite[0].url = %q, want %q", got, wantURL)
		}
		charttest.FindDoc(t, docs, "ConfigMap", "secondary-only-extra")
		charttest.AssertNoDoc(t, docs, "ConfigMap", "primary-only-extra")
	})

	t.Run("primary_extra_objects", func(t *testing.T) {
		t.Parallel()
		docs := cloudChart.RenderOK(t, `
domain: portal-dev.intrinsic.ai
project: intrinsic-portal-dev
region: us-central1
is_primary_region: true
has_additional_regions: true
extraObjects:
  - apiVersion: v1
    kind: ConfigMap
    metadata:
      name: primary-only-extra
secondaryExtraObjects:
  - apiVersion: v1
    kind: ConfigMap
    metadata:
      name: secondary-only-extra
`)
		charttest.FindDoc(t, docs, "ConfigMap", "primary-only-extra")
		charttest.AssertNoDoc(t, docs, "ConfigMap", "secondary-only-extra")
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
			name: "bad-vmstorage-hpa",
			values: `
domain: example.com
project: test-project
vmcluster:
  spec:
    vmstorage:
      hpa:
        minReplicas: 2
        maxReplicas: 4
`,
			wantErr: "vmcluster.spec.vmstorage.hpa is not supported",
		},
		{
			name: "bad-vmalert-hpa",
			values: `
domain: example.com
project: test-project
vmalert:
  spec:
    hpa:
      minReplicas: 1
      maxReplicas: 2
`,
			wantErr: "vmalert.spec.hpa is not supported",
		},
		{
			name: "bad-vminsert-hpa-bounds",
			values: `
domain: example.com
project: test-project
vmcluster:
  spec:
    vminsert:
      hpa:
        minReplicas: 4
        maxReplicas: 2
`,
			wantErr: "maxReplicas (2) must be >= minReplicas (4)",
		},
		{
			name: "bad-vmagent-hpa-bounds",
			values: `
domain: example.com
project: test-project
vmagent:
  spec:
    hpa:
      minReplicas: 4
      maxReplicas: 2
`,
			wantErr: "vmagent.spec.hpa.maxReplicas (2) must be >= minReplicas (4)",
		},
		{
			name: "bad-vmagent-shards-0",
			values: `
domain: example.com
project: test-project
vmagent:
  spec:
    shardCount: 0
`,
			wantErr: "vmagent.spec.shardCount must be >= 1, got 0",
		},
		{
			name: "bad-vmagent-replicas-0",
			values: `
domain: example.com
project: test-project
vmagent:
  spec:
    replicaCount: 0
`,
			wantErr: "vmagent.spec.replicaCount must be >= 1, got 0",
		},
		{
			name: "bad-central-hpa-bounds",
			values: `
domain: example.com
project: test-project
vmagentCentral:
  statefulMode: false
  hpa:
    minReplicas: 4
    maxReplicas: 2
`,
			wantErr: "vmagentCentral.hpa.maxReplicas (2) must be >= minReplicas (4)",
		},
		{
			name: "bad-central-shard-count-0",
			values: `
domain: example.com
project: test-project
vmagentCentral:
  shardCount: 0
`,
			wantErr: "vmagentCentral.shardCount must be >= 1, got 0",
		},
		{
			name: "bad-vminsert-pdb-min-hpa",
			values: `
domain: example.com
project: test-project
vmcluster:
  spec:
    vminsert:
      hpa:
        minReplicas: 2
        maxReplicas: 6
      podDisruptionBudget:
        minAvailable: 2
`,
			wantErr: "vmcluster.spec.vminsert.podDisruptionBudget.minAvailable (2) must be < hpa.minReplicas (2)",
		},
		{
			name: "bad-vminsert-pdb-min-static",
			values: `
domain: example.com
project: test-project
vmcluster:
  spec:
    vminsert:
      replicaCount: 2
      podDisruptionBudget:
        minAvailable: 2
`,
			wantErr: "vmcluster.spec.vminsert.podDisruptionBudget.minAvailable (2) must be < replicaCount (2)",
		},
		{
			name: "bad-vmselect-pdb-maxunavail-0",
			values: `
domain: example.com
project: test-project
vmcluster:
  spec:
    vmselect:
      podDisruptionBudget:
        maxUnavailable: 0
`,
			wantErr: "vmcluster.spec.vmselect.podDisruptionBudget.maxUnavailable (0) must be > 0",
		},
		{
			name: "bad-vmselect-pdb-maxunavail-0pct",
			values: `
domain: example.com
project: test-project
vmcluster:
  spec:
    vmselect:
      podDisruptionBudget:
        maxUnavailable: "0%"
`,
			wantErr: "vmcluster.spec.vmselect.podDisruptionBudget.maxUnavailable (0%) must be > 0",
		},
		{
			name: "bad-vmagent-pdb-maxunavail-0",
			values: `
domain: example.com
project: test-project
vmagent:
  spec:
    replicaCount: 2
    podDisruptionBudget:
      maxUnavailable: 0
`,
			wantErr: "vmagent.spec.podDisruptionBudget.maxUnavailable (0) must be > 0",
		},
		{
			name: "bad-central-pdb-maxunavail-0",
			values: `
domain: example.com
project: test-project
vmagentCentral:
  statefulMode: false
  hpa:
    minReplicas: 2
    maxReplicas: 4
  podDisruptionBudget:
    maxUnavailable: 0
`,
			wantErr: "vmagentCentral.podDisruptionBudget.maxUnavailable (0) must be > 0",
		},
		{
			name: "bad-vminsert-hpa-min0",
			values: `
domain: example.com
project: test-project
vmcluster:
  spec:
    vminsert:
      hpa:
        minReplicas: 0
        maxReplicas: 4
`,
			wantErr: "vmcluster.spec.vminsert.hpa.minReplicas must be >= 1, got 0",
		},
		{
			name: "bad-vmselect-hpa-min0",
			values: `
domain: example.com
project: test-project
vmcluster:
  spec:
    vmselect:
      hpa:
        minReplicas: 0
        maxReplicas: 4
`,
			wantErr: "vmcluster.spec.vmselect.hpa.minReplicas must be >= 1, got 0",
		},
		{
			name: "bad-vmagent-hpa-min0",
			values: `
domain: example.com
project: test-project
vmagent:
  spec:
    hpa:
      minReplicas: 0
      maxReplicas: 4
`,
			wantErr: "vmagent.spec.hpa.minReplicas must be >= 1, got 0",
		},
		{
			name: "bad-central-hpa-min0",
			values: `
domain: example.com
project: test-project
vmagentCentral:
  statefulMode: false
  hpa:
    minReplicas: 0
    maxReplicas: 4
`,
			wantErr: "vmagentCentral.hpa.minReplicas must be >= 1, got 0",
		},
		{
			name: "bad-vmagent-hpa-and-shards",
			values: `
domain: example.com
project: test-project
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
			name: "bad-vmagent-hpa-pdb",
			values: `
domain: example.com
project: test-project
vmagent:
  spec:
    hpa:
      minReplicas: 1
      maxReplicas: 4
    podDisruptionBudget:
      minAvailable: 1
`,
			wantErr: "vmagent.spec.podDisruptionBudget cannot be used on sharded/HPA vmagent-vmc",
		},
		{
			name: "bad-vmagent-hpa-stream-no-shard-by",
			values: `
domain: example.com
project: test-project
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
			name: "bad-vmagent-hpa-stream-arg",
			values: `
domain: example.com
project: test-project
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
			name: "bad-vmagent-hpa-stream-rw",
			values: `
domain: example.com
project: test-project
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
			name: "bad-vmagent-hpa-stream-additional-rw",
			values: `
domain: example.com
project: test-project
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
			name: "bad-vmagent-shards-stream-no-shard-by",
			values: `
domain: example.com
project: test-project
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
			name: "bad-vmagent-replicas-stream",
			values: `
domain: example.com
project: test-project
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
		{
			name: "bad-central-hpa-pdb-min1",
			values: `
domain: example.com
project: test-project
vmagentCentral:
  statefulMode: false
  hpa:
    minReplicas: 1
    maxReplicas: 4
  podDisruptionBudget:
    minAvailable: 1
`,
			wantErr: "minAvailable (1) must be < initial shard count (1)",
		},
		{
			name: "bad-central-unsharded-pdb-min1",
			values: `
domain: example.com
project: test-project
vmagentCentral:
  podDisruptionBudget:
    minAvailable: 1
`,
			wantErr: "minAvailable (1) must be < replicaCount (1)",
		},
		{
			name: "bad-central-hpa-stateful",
			values: `
domain: example.com
project: test-project
vmagentCentral:
  hpa:
    minReplicas: 2
    maxReplicas: 4
`,
			wantErr: "vmagentCentral.hpa requires vmagentCentral.statefulMode: false",
		},
		{
			name: "bad-central-hpa-stream-aggr",
			values: `
domain: example.com
project: test-project
vmagentCentral:
  statefulMode: false
  hpa:
    minReplicas: 2
    maxReplicas: 4
  streamAggrConfig:
    rules:
      - match: 'foo'
        interval: 1m
        outputs: [total]
`,
			wantErr: "vmagentCentral.streamAggrConfig cannot be used when vmagent-central scales horizontally",
		},
		{
			name: "bad-central-shards-stream-aggr",
			values: `
domain: example.com
project: test-project
vmagentCentral:
  shardCount: 2
  streamAggrConfig:
    rules:
      - match: 'foo'
        interval: 1m
        outputs: [total]
`,
			wantErr: "vmagentCentral.streamAggrConfig cannot be used when vmagent-central scales horizontally",
		},
		{
			name: "bad-central-hpa-stream-arg",
			values: `
domain: example.com
project: test-project
vmagentCentral:
  statefulMode: false
  hpa:
    minReplicas: 2
    maxReplicas: 4
  extraArgs:
    remoteWrite.streamAggr.config: /etc/aggr.yaml
`,
			wantErr: "vmagentCentral.extraArgs.remoteWrite.streamAggr.config cannot be used when vmagent-central scales horizontally",
		},
		{
			name: "bad-central-hpa-external-stream-aggr",
			values: `
domain: example.com
project: test-project
vmagentCentral:
  statefulMode: false
  hpa:
    minReplicas: 2
    maxReplicas: 4
  externalRemoteWrites:
    - url: https://mimir.example.com/api/v1/push
      streamAggrConfig:
        rules:
          - match: 'foo'
            interval: 1m
            outputs: [total]
`,
			wantErr: "vmagentCentral.externalRemoteWrites[0].streamAggrConfig cannot be used when vmagent-central scales horizontally",
		},
		{
			name: "bad-central-replica-count",
			values: `
domain: example.com
project: test-project
vmagentCentral:
  replicaCount: 2
`,
			wantErr: "vmagentCentral.replicaCount is not supported",
		},
		{
			name: "bad-central-hpa-and-replica-count",
			values: `
domain: example.com
project: test-project
vmagentCentral:
  statefulMode: false
  replicaCount: 2
  hpa:
    minReplicas: 2
    maxReplicas: 4
  podDisruptionBudget:
    minAvailable: 1
`,
			wantErr: "vmagentCentral.replicaCount is not supported",
		},
		{
			name: "bad-central-hpa-and-shards",
			values: `
domain: example.com
project: test-project
vmagentCentral:
  statefulMode: false
  shardCount: 2
  hpa:
    minReplicas: 2
    maxReplicas: 4
`,
			wantErr: "do not set both vmagentCentral.hpa and vmagentCentral.shardCount",
		},
		{
			name: "bad-unknown-key",
			values: `
domain: example.com
project: test-project
vmagentCentral:
  externalRemoteWrites:
    - url: https://mimir.example.com/api/v1/push
      inlineRelabelConfig: []
`,
			wantErr: "unsupported key",
		},
		{
			name: "bad-extra-tokenfile",
			values: `
domain: example.com
project: test-project
vmagentCentral:
  extraArgs:
    remoteWrite.bearerTokenFile: ",/etc/tokens/mimir"
`,
			wantErr: "do not set vmagentCentral.extraArgs.remoteWrite.bearerTokenFile",
		},
		{
			name: "bad-mixed-auth",
			values: `
domain: example.com
project: test-project
vmagentCentral:
  externalRemoteWrites:
    - url: https://mimir.example.com/api/v1/push
      basicAuth:
        username: {name: s, key: u}
      bearerTokenSecret:
        name: s
        key: t
`,
			wantErr: "set only one of bearerTokenFile, bearerTokenSecret, basicAuth or oauth2",
		},
		{
			name: "bad-secondary-no-region",
			values: `
domain: europe-west1.portal-dev.intrinsic.ai
project: intrinsic-portal-dev
region: ""
is_primary_region: false
`,
			wantErr: "secondary region requires region or vmagent.spec.externalLabels.cluster",
		},
		{
			name: "bad-secondary-local-remote-write",
			values: `
domain: europe-west1.portal-dev.intrinsic.ai
project: intrinsic-portal-dev
region: europe-west1
is_primary_region: false
victoriametrics_cloudmetrics_remote_write_url: "http://vminsert-vmc.app-victoriametrics-cloudmetrics.svc.cluster.local:8480/insert/0/prometheus/api/v1/write"
`,
			wantErr: "cannot be used on secondary regions",
		},
		{
			name: "bad-secondary-trailing-dot-remote-write",
			values: `
domain: europe-west1.portal-dev.intrinsic.ai
project: intrinsic-portal-dev
region: europe-west1
is_primary_region: false
victoriametrics_cloudmetrics_remote_write_url: "http://vminsert-vmc.app-victoriametrics-cloudmetrics.svc.cluster.local.:8480/insert/0/prometheus/api/v1/write"
`,
			wantErr: "targets a cluster-local Service host",
		},
		{
			name: "bad-secondary-svc-remote-write",
			values: `
domain: europe-west1.portal-dev.intrinsic.ai
project: intrinsic-portal-dev
region: europe-west1
is_primary_region: false
victoriametrics_cloudmetrics_remote_write_url: "http://vminsert-vmc.app-victoriametrics-cloudmetrics.svc:8480/insert/0/prometheus/api/v1/write"
`,
			wantErr: "targets a cluster-local Service host",
		},
		{
			name: "bad-secondary-bare-host-remote-write",
			values: `
domain: europe-west1.portal-dev.intrinsic.ai
project: intrinsic-portal-dev
region: europe-west1
is_primary_region: false
victoriametrics_cloudmetrics_remote_write_url: "http://vminsert-vmc:8480/insert/0/prometheus/api/v1/write"
`,
			wantErr: "targets a cluster-local Service host",
		},
	}

	for _, tc := range cases {
		t.Run(tc.name, func(t *testing.T) {
			t.Parallel()
			cloudChart.RenderFail(t, tc.values, tc.wantErr)
		})
	}
}
