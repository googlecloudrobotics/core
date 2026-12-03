#!/usr/bin/env bash
#
# Copyright 2026 The Cloud Robotics Authors
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#      http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

set -euo pipefail

HELM="${TEST_SRCDIR}/_main/bazel/helm"
if [[ ! -x "${HELM}" ]]; then
  echo >&2 "Failed to locate helm in ${TEST_SRCDIR}."
  exit 1
fi

CHART="${TEST_SRCDIR}/_main/src/app_charts/victoriametrics/victoriametrics-cloudmetrics/victoriametrics-cloudmetrics-cloud.tgz"
TMPDIR_TEST="$(mktemp -d)"
trap 'rm -rf "${TMPDIR_TEST}"' EXIT

fail() {
  echo >&2 "TEST FAILED: $1"
  exit 1
}

render_ok() {
  local name="$1"
  local values_file="$2"
  local out="${TMPDIR_TEST}/${name}.rendered.yaml"
  if ! "${HELM}" template vmc "${CHART}" --namespace app-victoriametrics-cloudmetrics -f "${values_file}" > "${out}"; then
    fail "${name}: helm template unexpectedly failed"
  fi
  if grep -qE '(\$CR_[A-Z0-9_]+|\$\{[A-Z0-9_]+\}|REMOVE_ME|HELM-NAMESPACE|%!s\()' "${out}"; then
    grep -nE '(\$CR_[A-Z0-9_]+|\$\{[A-Z0-9_]+\}|REMOVE_ME|HELM-NAMESPACE|%!s\()' "${out}" >&2
    fail "${name}: leaked placeholder or format error in rendered YAML"
  fi
  echo "${out}"
}

render_fail() {
  local name="$1"
  local values_file="$2"
  local expected_err="$3"
  local err="${TMPDIR_TEST}/${name}.err"
  if "${HELM}" template vmc "${CHART}" --namespace app-victoriametrics-cloudmetrics -f "${values_file}" > /dev/null 2> "${err}"; then
    fail "${name}: expected helm template to fail, but it succeeded"
  fi
  if ! grep -qF "${expected_err}" "${err}"; then
    cat "${err}" >&2
    fail "${name}: expected error containing '${expected_err}'"
  fi
  echo "PASS: ${name} (rejected as expected)"
}

assert_contains() {
  local file="$1"
  local pattern="$2"
  local desc="$3"
  if ! grep -qF -- "${pattern}" "${file}"; then
    fail "${desc}: missing '${pattern}'"
  fi
}

assert_not_contains() {
  local file="$1"
  local pattern="$2"
  local desc="$3"
  if grep -qF -- "${pattern}" "${file}"; then
    fail "${desc}: unexpected '${pattern}'"
  fi
}

# 1. Default topology: stateless horizontally autoscaled vmagent-central (native VMAgent HPA 2..10 + PDB),
#    no vmagent-router, no central-a/central-b, no custom HPA/VPA/PDB manifests.
cat > "${TMPDIR_TEST}/default.yaml" <<'EOF'
domain: example.com
project: test-project
EOF
out="$(render_ok default "${TMPDIR_TEST}/default.yaml")"
assert_contains "${out}" "name: central" "default single VMAgent/central"
assert_contains "${out}" "statefulMode: false" "default central is stateless"
assert_contains "${out}" "shardCount: 2" "default central initializes shardCount to hpa.minReplicas"
assert_contains "${out}" "averageUtilization: 70" "default central native VMAgent spec.hpa"
assert_contains "${out}" "minAvailable: 1" "default central native VMAgent spec.podDisruptionBudget"
assert_contains "${out}" "maxSurge: 100%" "default central fast rollingUpdate"
assert_contains "${out}" "remoteWrite.maxDiskUsagePerURL: 500MB" "default central bounded ephemeral queue"
assert_contains "${out}" "forceVMProto: true" "default internal writes use VMProto"
assert_contains "${out}" "name: POD_NAME" "default POD_NAME downward API env"
assert_contains "${out}" "terminationGracePeriodSeconds: 60" "default central terminationGracePeriodSeconds"
assert_contains "${out}" "dedup.minScrapeInterval: 1ms" "default vmcluster dedup"
assert_contains "${out}" "name: victoriametrics-cloudmetrics-write" "default write HTTPRoute"
assert_contains "${out}" "replacePrefixMatch: /victoriametrics/cloud/vmagent-central/" "default write httproute targets vmagent-central"
assert_contains "${out}" "value: /victoriametrics/cloud/vmagent-central" "default read httproute exposes vmagent-central UI"
assert_contains "${out}" "storageClassName: victoriametrics-cloudmetrics-cloud-ssd" "default vmstorage storageClassName"
assert_contains "${out}" "rewrite ^/victoriametrics/robots/vmagent(/.*)?\$ /victoriametrics/cloud/vmagent-central\$1 redirect;" "default ingress regex"
assert_contains "${out}" "http://vmagent-central.app-victoriametrics-cloudmetrics.svc.cluster.local:8429/victoriametrics/cloud/vmagent-central/api/v1/write" "default vmagent-vmc target"
assert_not_contains "${out}" "name: router" "no vmagent-router VMAgent"
assert_not_contains "${out}" "/victoriametrics/cloud/vmagent-router" "no vmagent-router HTTP routes"
assert_not_contains "${out}" "name: central-a" "no central-a HA StatefulSet"
assert_not_contains "${out}" "name: central-b" "no central-b HA StatefulSet"
assert_not_contains "${out}" "kind: HorizontalPodAutoscaler" "no standalone HPA manifests"
assert_not_contains "${out}" "kind: VerticalPodAutoscaler" "no standalone VPA manifests"
assert_not_contains "${out}" "kind: PodDisruptionBudget" "no standalone PDB manifests"
assert_not_contains "${out}" "action: hashmod" "no hashmod routing"
assert_not_contains "${out}" "remoteWrite.shardByURL" "no remoteWrite.shardByURL routing"
echo "PASS: default (stateless HPA vmagent-central)"

# 2. Scrape-time stream aggregation on horizontally autoscaled vmagent-vmc using -promscrape.cluster.shardByLabels
#    + stateless vmagent-central fan-out to vminsert-vmc and externalRemoteWrites (Mimir).
cat > "${TMPDIR_TEST}/scraper-aggr-and-external-rw.yaml" <<'EOF'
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
      behaviour:
        scaleUp:
          stabilizationWindowSeconds: 60
        scaleDown:
          stabilizationWindowSeconds: 1800
    extraArgs:
      promscrape.cluster.shardByLabels: "namespace,job"
    inlineRelabelConfig:
      - action: replace
        sourceLabels: [__name__, backend]
        regex: "broker_.*;(vmp-[^-]*-.+)"
        targetLabel: backend_worker
        replacement: "$1"
      - action: replace
        sourceLabels: [__name__, backend]
        regex: "broker_.*;(vmp-[^-]*)-.*"
        targetLabel: backend
        replacement: "$1"
    streamAggrConfig:
      keepInput: false
      enableWindows: true
      ignoreFirstIntervals: 1
      rules:
        - match:
            - '{__name__=~"broker_(responses|backend_responses|overhead)_durations_bucket"}'
          interval: 1m
          without: [pod, instance, backend_worker]
          outputs: [rate_sum]
        - match:
            - '{__name__=~"broker_(requests|responses|(responses|backend_responses|overhead)_durations_(sum|count))"}'
          interval: 1m
          without: [pod, instance, backend_worker]
          outputs: [increase]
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
  externalRemoteWrites:
    - url: https://mimir.example.com/api/v1/push
      tenant: 1234567
      bearerTokenFile: /etc/tokens/mimir
      forcePromProto: true
    - url: https://other.example.com/api/v1/push
      headers:
        - "X-Custom: val"
EOF
out="$(render_ok scraper-aggr-and-external-rw "${TMPDIR_TEST}/scraper-aggr-and-external-rw.yaml")"
assert_contains "${out}" "averageUtilization: 75" "vmagent-vmc native HPA"
assert_contains "${out}" "shardCount: 1" "vmagent-vmc initializes shardCount for HPA /scale subresource"
assert_contains "${out}" "stabilizationWindowSeconds: 1800" "vmagent-vmc conservative scaleDown stabilization"
assert_contains "${out}" "promscrape.cluster.shardByLabels: namespace,job" "vmagent-vmc shardByLabels"
assert_contains "${out}" "targetLabel: backend_worker" "vmagent-vmc inlineRelabelConfig"
assert_contains "${out}" "keepInput: false" "vmagent-vmc streamAggrConfig keepInput: false"
assert_contains "${out}" "ignoreOldSamples: true" "vmagent-vmc streamAggrConfig defaults ignoreOldSamples: true"
assert_contains "${out}" "enableWindows: true" "vmagent-vmc streamAggrConfig enableWindows"
assert_contains "${out}" "ignoreFirstIntervals: 1" "vmagent-vmc streamAggrConfig ignoreFirstIntervals"
assert_contains "${out}" "X-Scope-OrgID: 1234567" "vmagent-central numeric tenant"
assert_contains "${out}" "remoteWrite.bearerTokenFile: ',/etc/tokens/mimir,'" "vmagent-central bearerTokenFile CSV"
assert_contains "${out}" "forcePromProto: true" "Mimir forcePromProto"
assert_contains "${out}" "regex: central_drop_.*" "central inlineRelabelConfig"
assert_contains "${out}" "name: token-init" "initContainers passthrough"
assert_contains "${out}" "project_id: test-project" "externalLabels via remoteWriteSettings"
echo "PASS: scraper-aggr-and-external-rw"

# 3. Single-shard vmagent-vmc streamAggrConfig defaults (keepInput=true, ignoreOldSamples=true; dropInput=true).
cat > "${TMPDIR_TEST}/scraper-aggr-defaults.yaml" <<'EOF'
domain: example.com
project: test-project
vmagent:
  spec:
    streamAggrConfig:
      rules:
        - match: 'http_requests_total'
          interval: 1m
          outputs: [total]
EOF
out="$(render_ok scraper-aggr-defaults "${TMPDIR_TEST}/scraper-aggr-defaults.yaml")"
assert_contains "${out}" "keepInput: true" "scraper streamAggr default keepInput"
assert_contains "${out}" "ignoreOldSamples: true" "scraper streamAggr default ignoreOldSamples"
echo "PASS: scraper-aggr-defaults"

cat > "${TMPDIR_TEST}/scraper-aggr-drop-input.yaml" <<'EOF'
domain: example.com
project: test-project
vmagent:
  spec:
    streamAggrConfig:
      dropInput: true
      rules:
        - match: 'http_requests_total'
          interval: 1m
          outputs: [total]
EOF
out="$(render_ok scraper-aggr-drop-input "${TMPDIR_TEST}/scraper-aggr-drop-input.yaml")"
assert_contains "${out}" "dropInput: true" "scraper streamAggr explicit dropInput"
assert_not_contains "${out}" "keepInput: true" "scraper dropInput must not inject keepInput"
assert_contains "${out}" "ignoreOldSamples: true" "scraper dropInput still defaults ignoreOldSamples"
echo "PASS: scraper-aggr-drop-input"

# 4. Single-replica stateful vmagent-central opt-out (hpa: null, replicaCount: 1, statefulMode: true, streamAggrConfig).
cat > "${TMPDIR_TEST}/central-single-replica.yaml" <<'EOF'
domain: example.com
project: test-project
vmagentCentral:
  hpa: null
  replicaCount: 1
  statefulMode: true
  streamAggrConfig:
    rules:
      - match: 'foo'
        interval: 1m
        outputs: [total]
EOF
out="$(render_ok central-single-replica "${TMPDIR_TEST}/central-single-replica.yaml")"
assert_contains "${out}" "statefulMode: true" "single-replica statefulMode"
assert_contains "${out}" "replicaCount: 1" "single-replica replicaCount"
assert_contains "${out}" "keepInput: true" "central single-replica streamAggr default keepInput"
assert_contains "${out}" "ignoreOldSamples: true" "central single-replica streamAggr default ignoreOldSamples"
assert_not_contains "${out}" "averageUtilization: 70" "single-replica disables central HPA"
echo "PASS: central-single-replica"

cat > "${TMPDIR_TEST}/central-keep-input-false.yaml" <<'EOF'
domain: example.com
project: test-project
vmagentCentral:
  hpa: null
  replicaCount: 1
  streamAggrConfig:
    keepInput: false
    ignoreOldSamples: false
    rules:
      - match: 'foo'
        interval: 1m
        outputs: [total]
EOF
out="$(render_ok central-keep-input-false "${TMPDIR_TEST}/central-keep-input-false.yaml")"
assert_contains "${out}" "keepInput: false" "explicit keepInput false"
assert_contains "${out}" "ignoreOldSamples: false" "explicit ignoreOldSamples false"
echo "PASS: central-keep-input-false"

cat > "${TMPDIR_TEST}/central-drop-input-true.yaml" <<'EOF'
domain: example.com
project: test-project
vmagentCentral:
  hpa: null
  replicaCount: 1
  streamAggrConfig:
    dropInput: true
    rules:
      - match: 'foo'
        interval: 1m
        outputs: [total]
EOF
out="$(render_ok central-drop-input-true "${TMPDIR_TEST}/central-drop-input-true.yaml")"
assert_contains "${out}" "dropInput: true" "explicit dropInput true"
assert_not_contains "${out}" "keepInput: true" "dropInput must not inject keepInput"
assert_contains "${out}" "ignoreOldSamples: true" "dropInput still defaults ignoreOldSamples"
echo "PASS: central-drop-input-true"

# 5. vmagentCentral.enabled: false with empty vminsert.port falls back to vminsert-vmc:8480.
cat > "${TMPDIR_TEST}/central-disabled.yaml" <<'EOF'
domain: example.com
project: test-project
vmagentCentral:
  enabled: false
vmcluster:
  spec:
    vminsert:
      port: ""
EOF
out="$(render_ok central-disabled "${TMPDIR_TEST}/central-disabled.yaml")"
assert_not_contains "${out}" "name: central" "central-disabled omits VMAgent/central"
assert_contains "${out}" "replacePrefixMatch: /insert/0/prometheus/" "central-disabled write httproute"
assert_contains "${out}" "port: 8480" "central-disabled vminsert fallback port"
echo "PASS: central-disabled"

# 6. Native operator autoscaling on VMCluster (vminsert/vmselect HPA, vmstorage VPA) & VMAlert (VPA + resources + replicaCount).
cat > "${TMPDIR_TEST}/vmcluster-vmalert-autoscaling.yaml" <<'EOF'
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
        behaviour:
          scaleDown:
            stabilizationWindowSeconds: 300
      podDisruptionBudget:
        minAvailable: 1
    vmselect:
      hpa:
        minReplicas: 2
        maxReplicas: 8
        metrics:
          - type: Resource
            resource:
              name: cpu
              target:
                type: Utilization
                averageUtilization: 70
      podDisruptionBudget:
        minAvailable: 1
    vmstorage:
      replicaCount: 2
      podDisruptionBudget:
        maxUnavailable: 1
      vpa:
        updatePolicy:
          updateMode: "Auto"
        resourcePolicy:
          containerPolicies:
            - containerName: "vmstorage"
              mode: "Auto"
              minAllowed:
                cpu: "1000m"
                memory: "4Gi"
              maxAllowed:
                cpu: "8000m"
                memory: "64Gi"
vmalert:
  spec:
    replicaCount: 2
    podDisruptionBudget:
      minAvailable: 1
    resources:
      requests:
        cpu: "100m"
        memory: "256Mi"
      limits:
        cpu: "500m"
        memory: "1Gi"
    vpa:
      updatePolicy:
        updateMode: "Auto"
      resourcePolicy:
        containerPolicies:
          - containerName: "*"
            mode: "Off"
          - containerName: "vmalert"
            mode: "Auto"
            minAllowed:
              cpu: "50m"
              memory: "128Mi"
            maxAllowed:
              cpu: "1000m"
              memory: "2Gi"
EOF
out="$(render_ok vmcluster-vmalert-autoscaling "${TMPDIR_TEST}/vmcluster-vmalert-autoscaling.yaml")"
assert_contains "${out}" "maxReplicas: 10" "vminsert native HPA"
assert_contains "${out}" "maxReplicas: 8" "vmselect native HPA"
assert_contains "${out}" "containerName: vmstorage" "vmstorage native VPA"
assert_contains "${out}" "containerName: vmalert" "vmalert native VPA"
assert_contains "${out}" "memory: 64Gi" "vmstorage VPA maxAllowed"
assert_contains "${out}" "memory: 256Mi" "vmalert resources"
if awk '/kind: VMCluster/,0' "${out}" | awk '/  vminsert:/,/  vmselect:/' | grep -q 'replicaCount:'; then
  fail "vmcluster-vmalert-autoscaling: vminsert must omit replicaCount when hpa is set"
fi
if awk '/kind: VMCluster/,0' "${out}" | awk '/  vmselect:/,/  vmstorage:/' | grep -q 'replicaCount:'; then
  fail "vmcluster-vmalert-autoscaling: vmselect must omit replicaCount when hpa is set"
fi
echo "PASS: vmcluster-vmalert-autoscaling"

# 7. Negative guardrails.
cat > "${TMPDIR_TEST}/bad-router-removed.yaml" <<'EOF'
domain: example.com
project: test-project
vmagentRouter:
  enabled: true
EOF
render_fail bad-router-removed "${TMPDIR_TEST}/bad-router-removed.yaml" "vmagentRouter has been removed"

cat > "${TMPDIR_TEST}/bad-central-legacy-ha.yaml" <<'EOF'
domain: example.com
project: test-project
vmagentCentral:
  haReplicas: 2
EOF
render_fail bad-central-legacy-ha "${TMPDIR_TEST}/bad-central-legacy-ha.yaml" "vmagentCentral.haReplicas is no longer supported"

cat > "${TMPDIR_TEST}/bad-central-legacy-shards.yaml" <<'EOF'
domain: example.com
project: test-project
vmagentCentral:
  shards: 2
EOF
render_fail bad-central-legacy-shards "${TMPDIR_TEST}/bad-central-legacy-shards.yaml" "vmagentCentral.shards is no longer supported"

cat > "${TMPDIR_TEST}/bad-central-legacy-vpa.yaml" <<'EOF'
domain: example.com
project: test-project
vmagentCentral:
  vpa:
    enabled: true
EOF
render_fail bad-central-legacy-vpa "${TMPDIR_TEST}/bad-central-legacy-vpa.yaml" "vmagentCentral.vpa is no longer supported"

cat > "${TMPDIR_TEST}/bad-central-legacy-autoscaling.yaml" <<'EOF'
domain: example.com
project: test-project
vmagentCentral:
  autoscaling:
    enabled: true
EOF
render_fail bad-central-legacy-autoscaling "${TMPDIR_TEST}/bad-central-legacy-autoscaling.yaml" "vmagentCentral.autoscaling is no longer supported"

cat > "${TMPDIR_TEST}/bad-central-hpa-and-shards.yaml" <<'EOF'
domain: example.com
project: test-project
vmagentCentral:
  shardCount: 2
EOF
render_fail bad-central-hpa-and-shards "${TMPDIR_TEST}/bad-central-hpa-and-shards.yaml" "do not set both vmagentCentral.hpa and vmagentCentral.shardCount"

cat > "${TMPDIR_TEST}/bad-central-aggr-with-hpa.yaml" <<'EOF'
domain: example.com
project: test-project
vmagentCentral:
  streamAggrConfig:
    rules:
      - match: 'foo'
        interval: 1m
        outputs: [total]
EOF
render_fail bad-central-aggr-with-hpa "${TMPDIR_TEST}/bad-central-aggr-with-hpa.yaml" "vmagentCentral.streamAggrConfig cannot be used when vmagent-central scales horizontally"

cat > "${TMPDIR_TEST}/bad-central-aggr-arg-with-hpa.yaml" <<'EOF'
domain: example.com
project: test-project
vmagentCentral:
  extraArgs:
    remoteWrite.streamAggr.config: /etc/aggr.yaml
EOF
render_fail bad-central-aggr-arg-with-hpa "${TMPDIR_TEST}/bad-central-aggr-arg-with-hpa.yaml" "cannot be used when vmagent-central scales horizontally"

cat > "${TMPDIR_TEST}/bad-central-aggr-rw-with-hpa.yaml" <<'EOF'
domain: example.com
project: test-project
vmagentCentral:
  externalRemoteWrites:
    - url: https://mimir.example.com/api/v1/push
      streamAggrConfig:
        rules:
          - match: 'foo'
            interval: 1m
            outputs: [total]
EOF
render_fail bad-central-aggr-rw-with-hpa "${TMPDIR_TEST}/bad-central-aggr-rw-with-hpa.yaml" "cannot be used when vmagent-central scales horizontally"

cat > "${TMPDIR_TEST}/bad-central-aggr-with-replicas-2.yaml" <<'EOF'
domain: example.com
project: test-project
vmagentCentral:
  hpa: null
  replicaCount: 2
  streamAggrConfig:
    rules:
      - match: 'foo'
        interval: 1m
        outputs: [total]
EOF
render_fail bad-central-aggr-with-replicas-2 "${TMPDIR_TEST}/bad-central-aggr-with-replicas-2.yaml" "vmagentCentral.streamAggrConfig cannot be used when vmagent-central scales horizontally"

cat > "${TMPDIR_TEST}/bad-vmagent-aggr-hpa-no-shardbylabels.yaml" <<'EOF'
domain: example.com
project: test-project
vmagent:
  spec:
    hpa:
      minReplicas: 1
      maxReplicas: 4
    streamAggrConfig:
      rules:
        - match: 'broker_requests'
          interval: 1m
          without: [pod, instance]
          outputs: [increase]
EOF
render_fail bad-vmagent-aggr-hpa-no-shardbylabels "${TMPDIR_TEST}/bad-vmagent-aggr-hpa-no-shardbylabels.yaml" "requires vmagent.spec.extraArgs.\"promscrape.cluster.shardByLabels\""

cat > "${TMPDIR_TEST}/bad-vmagent-aggr-shards-no-shardbylabels.yaml" <<'EOF'
domain: example.com
project: test-project
vmagent:
  spec:
    shardCount: 2
    streamAggrConfig:
      rules:
        - match: 'broker_requests'
          interval: 1m
          without: [pod, instance]
          outputs: [increase]
EOF
render_fail bad-vmagent-aggr-shards-no-shardbylabels "${TMPDIR_TEST}/bad-vmagent-aggr-shards-no-shardbylabels.yaml" "requires vmagent.spec.extraArgs.\"promscrape.cluster.shardByLabels\""

cat > "${TMPDIR_TEST}/bad-vmagent-hpa-and-shards.yaml" <<'EOF'
domain: example.com
project: test-project
vmagent:
  spec:
    shardCount: 2
    hpa:
      minReplicas: 1
      maxReplicas: 4
EOF
render_fail bad-vmagent-hpa-and-shards "${TMPDIR_TEST}/bad-vmagent-hpa-and-shards.yaml" "do not set both vmagent.spec.hpa and vmagent.spec.shardCount"

cat > "${TMPDIR_TEST}/bad-unknown-key.yaml" <<'EOF'
domain: example.com
project: test-project
vmagentCentral:
  externalRemoteWrites:
    - url: https://mimir.example.com/api/v1/push
      inlineRelabelConfig: []
EOF
render_fail bad-unknown-key "${TMPDIR_TEST}/bad-unknown-key.yaml" "unsupported key"

cat > "${TMPDIR_TEST}/bad-extra-tokenfile.yaml" <<'EOF'
domain: example.com
project: test-project
vmagentCentral:
  extraArgs:
    remoteWrite.bearerTokenFile: ",/etc/tokens/mimir"
EOF
render_fail bad-extra-tokenfile "${TMPDIR_TEST}/bad-extra-tokenfile.yaml" "do not set vmagentCentral.extraArgs.remoteWrite.bearerTokenFile"

cat > "${TMPDIR_TEST}/bad-mixed-auth.yaml" <<'EOF'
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
EOF
render_fail bad-mixed-auth "${TMPDIR_TEST}/bad-mixed-auth.yaml" "set only one of bearerTokenFile, bearerTokenSecret, basicAuth or oauth2"

cat > "${TMPDIR_TEST}/bad-mixed-proto.yaml" <<'EOF'
domain: example.com
project: test-project
vmagentCentral:
  externalRemoteWrites:
    - url: https://mimir.example.com/api/v1/push
      forcePromProto: true
      forceVMProto: true
EOF
render_fail bad-mixed-proto "${TMPDIR_TEST}/bad-mixed-proto.yaml" "set at most one of forcePromProto or forceVMProto"

cat > "${TMPDIR_TEST}/bad-vmstorage-hpa.yaml" <<'EOF'
domain: example.com
project: test-project
vmcluster:
  spec:
    vmstorage:
      hpa:
        minReplicas: 2
        maxReplicas: 4
EOF
render_fail bad-vmstorage-hpa "${TMPDIR_TEST}/bad-vmstorage-hpa.yaml" "vmcluster.spec.vmstorage.hpa is not supported"

cat > "${TMPDIR_TEST}/bad-vmalert-hpa.yaml" <<'EOF'
domain: example.com
project: test-project
vmalert:
  spec:
    hpa:
      minReplicas: 1
      maxReplicas: 3
EOF
render_fail bad-vmalert-hpa "${TMPDIR_TEST}/bad-vmalert-hpa.yaml" "vmalert.spec.hpa is not supported"

echo "ALL CLOUDMETRICS RENDER TESTS PASSED"
