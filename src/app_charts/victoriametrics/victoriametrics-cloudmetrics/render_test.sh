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

# 1. Default two-layer topology: vmagent-router (HPA) + HA central-a/central-b (shards=1, no custom syncer) + vmcluster dedup.
cat > "${TMPDIR_TEST}/default.yaml" <<'EOF'
domain: example.com
project: test-project
EOF
out="$(render_ok default "${TMPDIR_TEST}/default.yaml")"
assert_contains "${out}" "name: central-a" "default central-a VMAgent"
assert_contains "${out}" "name: central-b" "default central-b VMAgent"
assert_contains "${out}" "name: vmagent-central-a-headless" "default central-a headless serviceSpec"
assert_contains "${out}" "name: vmagent-central-b-headless" "default central-b headless serviceSpec"
assert_contains "${out}" "clusterIP: None" "default headless clusterIP"
assert_contains "${out}" "name: router" "default direct VMAgent/router"
assert_contains "${out}" "vmagent-central-a-0.vmagent-central-a-headless.app-victoriametrics-cloudmetrics.svc.cluster.local:8429/victoriametrics/cloud/vmagent-central/api/v1/write" "default router target a-0"
assert_contains "${out}" "vmagent-central-b-0.vmagent-central-b-headless.app-victoriametrics-cloudmetrics.svc.cluster.local:8429/victoriametrics/cloud/vmagent-central/api/v1/write" "default router target b-0"
assert_not_contains "${out}" "name: vmagent-router-syncer" "default has no custom syncer deployment"
assert_not_contains "${out}" "name: vmagent-router-config" "default has no router ConfigMap"
assert_not_contains "${out}" "kind: VerticalPodAutoscaler" "default VPA is opt-in"
assert_not_contains "${out}" "action: hashmod" "default shards=1 needs no hashmod"
assert_not_contains "${out}" "remoteWrite.shardByURL" "default shards=1 needs no shardByURL"
assert_contains "${out}" "kind: HorizontalPodAutoscaler" "default router HPA"
assert_contains "${out}" "name: vmagent-router" "default router HPA/Service"
assert_contains "${out}" "dedup.minScrapeInterval: 1ms" "default vmcluster dedup"
assert_contains "${out}" "name: victoriametrics-cloudmetrics-write" "default write HTTPRoute"
assert_contains "${out}" "replacePrefixMatch: /victoriametrics/cloud/vmagent-router/" "default write httproute targets router"
assert_contains "${out}" "value: /victoriametrics/cloud/vmagent-router" "default read httproute exposes router UI"
assert_contains "${out}" "storageClassName: victoriametrics-cloudmetrics-cloud-ssd" "default storageClassName"
assert_contains "${out}" "rewrite ^/victoriametrics/robots/vmagent(/.*)?\$ /victoriametrics/cloud/vmagent-central\$1 redirect;" "default ingress regex"
assert_contains "${out}" "http://vmagent-router.app-victoriametrics-cloudmetrics.svc.cluster.local:8429/victoriametrics/cloud/vmagent-router/api/v1/write" "default vmagent-vmc target"
assert_contains "${out}" "name: POD_NAME" "default POD_NAME downward API env"
assert_contains "${out}" "terminationGracePeriodSeconds: 60" "default central terminationGracePeriodSeconds"
assert_contains "${out}" "maxSurge: 100%" "default router fast rollingUpdate"
echo "PASS: default (two-layer router + HA central)"

# 2a. Native consistent-hash sharding (haReplicas=1, shards=3) using -remoteWrite.shardByURL.labels.
cat > "${TMPDIR_TEST}/native-shard-labels.yaml" <<'EOF'
domain: example.com
project: test-project
vmagentRouter:
  shardByLabels:
    - __name__
    - job
    - robot
vmagentCentral:
  haReplicas: 1
  shards: 3
  vpa:
    enabled: true
EOF
out="$(render_ok native-shard-labels "${TMPDIR_TEST}/native-shard-labels.yaml")"
assert_contains "${out}" "name: router" "native-shard direct VMAgent/router"
assert_contains "${out}" "remoteWrite.shardByURL: \"true\"" "native shardByURL enabled"
assert_contains "${out}" "remoteWrite.shardByURL.labels: __name__,job,robot" "native shardByURL.labels"
assert_not_contains "${out}" "action: hashmod" "native shardByURL does not use hashmod"
assert_contains "${out}" "vmagent-central-a-0.vmagent-central-a-headless.app-victoriametrics-cloudmetrics.svc.cluster.local:8429/victoriametrics/cloud/vmagent-central/api/v1/write" "native shard target a-0"
assert_contains "${out}" "vmagent-central-a-2.vmagent-central-a-headless.app-victoriametrics-cloudmetrics.svc.cluster.local:8429/victoriametrics/cloud/vmagent-central/api/v1/write" "native shard target a-2"
assert_not_contains "${out}" "name: central-b" "haReplicas=1 omits central-b"
assert_contains "${out}" "kind: VerticalPodAutoscaler" "VPA enabled for central-a"
assert_contains "${out}" "name: vmagent-central-a" "VPA targets StatefulSet/vmagent-central-a"
assert_contains "${out}" "containerName: '*'" "VPA ignores sidecars via wildcard Off"
assert_contains "${out}" "containerName: vmagent" "VPA manages vmagent container"
echo "PASS: native-shard-labels (haReplicas=1, shards=3, VPA)"

# 2b. Native consistent-hash sharding (haReplicas=1, shards=2) using -remoteWrite.shardByURL.ignoreLabels.
cat > "${TMPDIR_TEST}/native-shard-ignore.yaml" <<'EOF'
domain: example.com
project: test-project
vmagentRouter:
  shardByLabels: []
  shardByIgnoreLabels:
    - pod
    - instance
    - backend_worker
vmagentCentral:
  haReplicas: 1
  shards: 2
EOF
out="$(render_ok native-shard-ignore "${TMPDIR_TEST}/native-shard-ignore.yaml")"
assert_contains "${out}" "remoteWrite.shardByURL: \"true\"" "native shardByURL enabled for ignoreLabels"
assert_contains "${out}" "remoteWrite.shardByURL.ignoreLabels: pod,instance,backend_worker" "native shardByURL.ignoreLabels"
assert_not_contains "${out}" "remoteWrite.shardByURL.labels" "ignoreLabels does not emit shardByURL.labels"
echo "PASS: native-shard-ignore"

# 2c. Disjoint HA sharded mode (haReplicas=2, shards=3) + VPA on both HA legs + static router replicas.
cat > "${TMPDIR_TEST}/ha-sharded.yaml" <<'EOF'
domain: example.com
project: test-project
vmagentRouter:
  shardByLabels:
    - __name__
    - job
    - robot
  autoscaling:
    enabled: false
  replicaCount: 3
vmagentCentral:
  haReplicas: 2
  shards: 3
  vpa:
    enabled: true
    updateMode: "Auto"
    minAllowed:
      cpu: "500m"
      memory: "1Gi"
    maxAllowed:
      cpu: "4000m"
      memory: "16Gi"
EOF
out="$(render_ok ha-sharded "${TMPDIR_TEST}/ha-sharded.yaml")"
assert_not_contains "${out}" "name: vmagent-router-syncer" "ha-sharded has no syncer"
assert_not_contains "${out}" "kind: HorizontalPodAutoscaler" "ha-sharded static router has no HPA"
assert_contains "${out}" "name: router" "ha-sharded direct VMAgent/router"
assert_contains "${out}" "action: hashmod" "ha-sharded disjoint pairs hashmod"
assert_contains "${out}" "modulus: 3" "ha-sharded modulus 3"
assert_contains "${out}" "vmagent-central-a-0.vmagent-central-a-headless.app-victoriametrics-cloudmetrics.svc.cluster.local:8429/victoriametrics/cloud/vmagent-central/api/v1/write" "ha-sharded target a-0"
assert_contains "${out}" "vmagent-central-b-2.vmagent-central-b-headless.app-victoriametrics-cloudmetrics.svc.cluster.local:8429/victoriametrics/cloud/vmagent-central/api/v1/write" "ha-sharded target b-2"
assert_contains "${out}" "action: labeldrop" "ha-sharded tmp shard labeldrop"
assert_contains "${out}" "kind: VerticalPodAutoscaler" "ha-sharded VPA"
assert_contains "${out}" "name: vmagent-central-a" "ha-sharded VPA central-a"
assert_contains "${out}" "name: vmagent-central-b" "ha-sharded VPA central-b"
echo "PASS: ha-sharded (haReplicas=2, shards=3, VPA)"

# 3. Single-replica fallback opt-out: vmagentRouter.enabled: false with haReplicas: 1 and optional VPA.
cat > "${TMPDIR_TEST}/single-replica-optout.yaml" <<'EOF'
domain: example.com
project: test-project
vmagentRouter:
  enabled: false
vmagentCentral:
  haReplicas: 1
  shards: 1
  vpa:
    enabled: true
EOF
out="$(render_ok single-replica-optout "${TMPDIR_TEST}/single-replica-optout.yaml")"
assert_contains "${out}" "name: central" "opt-out single central"
assert_not_contains "${out}" "name: central-a" "opt-out no central-a"
assert_not_contains "${out}" "name: vmagent-router-syncer" "opt-out no syncer"
assert_contains "${out}" "kind: VerticalPodAutoscaler" "opt-out supports VPA"
assert_contains "${out}" "name: vmagent-central" "opt-out VPA targets StatefulSet/vmagent-central"
assert_contains "${out}" "replacePrefixMatch: /victoriametrics/cloud/vmagent-central/" "opt-out write httproute targets central"
assert_contains "${out}" "http://vmagent-central.app-victoriametrics-cloudmetrics.svc.cluster.local:8429/victoriametrics/cloud/vmagent-central/api/v1/write" "opt-out vmagent-vmc targets central"
echo "PASS: single-replica-optout"

# 4. vmagentCentral.enabled: false with empty vminsert.port falls back to vminsert-vmc:8480.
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
assert_not_contains "${out}" "name: central-a" "central-disabled no central-a"
assert_not_contains "${out}" "name: vmagent-router-syncer" "central-disabled no syncer"
assert_contains "${out}" "replacePrefixMatch: /insert/0/prometheus/" "central-disabled write httproute"
assert_contains "${out}" "port: 8480" "central-disabled vminsert fallback port"
echo "PASS: central-disabled"

# 5. externalRemoteWrites (Mimir forcePromProto, bearerTokenFile CSV, streamAggr ignoreOldSamples default) + vmagent-vmc HPA.
cat > "${TMPDIR_TEST}/external-rw.yaml" <<'EOF'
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
      forcePromProto: true
      streamAggrConfig:
        rules:
          - match: 'broker_requests'
            interval: 1m
            without: [pod, instance]
            outputs: [increase]
    - url: https://other.example.com/api/v1/push
      headers:
        - "X-Custom: val"
EOF
out="$(render_ok external-rw "${TMPDIR_TEST}/external-rw.yaml")"
assert_contains "${out}" "X-Scope-OrgID: 1234567" "numeric tenant"
assert_contains "${out}" "remoteWrite.bearerTokenFile: ',/etc/tokens/mimir,'" "bearerTokenFile CSV"
assert_contains "${out}" "forcePromProto: true" "Mimir forcePromProto"
assert_contains "${out}" "keepInput: true" "streamAggr default keepInput"
assert_contains "${out}" "ignoreOldSamples: true" "streamAggr default ignoreOldSamples"
assert_contains "${out}" "regex: central_drop_.*" "central inlineRelabelConfig"
assert_contains "${out}" "name: token-init" "initContainers passthrough"
assert_contains "${out}" "project_id: test-project" "externalLabels via remoteWriteSettings"
assert_contains "${out}" "averageUtilization: 75" "vmagent-vmc native HPA"
assert_contains "${out}" "shardCount: 1" "vmagent-vmc initializes shardCount for HPA /scale subresource"
echo "PASS: external-rw"

# 6. Explicit keepInput: false, ignoreOldSamples: false, and dropInput: true are preserved without conflict.
cat > "${TMPDIR_TEST}/keep-input-false.yaml" <<'EOF'
domain: example.com
project: test-project
vmagentCentral:
  streamAggrConfig:
    keepInput: false
    ignoreOldSamples: false
    rules:
      - match: 'foo'
        interval: 1m
        outputs: [total]
EOF
out="$(render_ok keep-input-false "${TMPDIR_TEST}/keep-input-false.yaml")"
assert_contains "${out}" "keepInput: false" "explicit keepInput false"
assert_contains "${out}" "ignoreOldSamples: false" "explicit ignoreOldSamples false"
echo "PASS: keep-input-false"

cat > "${TMPDIR_TEST}/drop-input-true.yaml" <<'EOF'
domain: example.com
project: test-project
vmagentCentral:
  streamAggrConfig:
    dropInput: true
    rules:
      - match: 'foo'
        interval: 1m
        outputs: [total]
EOF
out="$(render_ok drop-input-true "${TMPDIR_TEST}/drop-input-true.yaml")"
assert_contains "${out}" "dropInput: true" "explicit dropInput true"
assert_not_contains "${out}" "keepInput: true" "dropInput must not inject keepInput"
assert_contains "${out}" "ignoreOldSamples: true" "dropInput still defaults ignoreOldSamples"
echo "PASS: drop-input-true"

# 7. Negative guardrails.
cat > "${TMPDIR_TEST}/bad-central-replicas-with-router.yaml" <<'EOF'
domain: example.com
project: test-project
vmagentCentral:
  replicaCount: 2
EOF
render_fail bad-central-replicas-with-router "${TMPDIR_TEST}/bad-central-replicas-with-router.yaml" "do not set vmagentCentral.replicaCount"

cat > "${TMPDIR_TEST}/bad-central-scaling-no-router.yaml" <<'EOF'
domain: example.com
project: test-project
vmagentRouter:
  enabled: false
vmagentCentral:
  haReplicas: 2
EOF
render_fail bad-central-scaling-no-router "${TMPDIR_TEST}/bad-central-scaling-no-router.yaml" "requires vmagentRouter.enabled=true"

cat > "${TMPDIR_TEST}/bad-central-hpa.yaml" <<'EOF'
domain: example.com
project: test-project
vmagentCentral:
  autoscaling:
    enabled: true
EOF
render_fail bad-central-hpa "${TMPDIR_TEST}/bad-central-hpa.yaml" "vmagentCentral.autoscaling (HPA on stateful stream aggregators) is not supported"

cat > "${TMPDIR_TEST}/bad-shards.yaml" <<'EOF'
domain: example.com
project: test-project
vmagentCentral:
  shardCount: 2
EOF
render_fail bad-shards "${TMPDIR_TEST}/bad-shards.yaml" "do not set vmagentCentral.shardCount"

cat > "${TMPDIR_TEST}/bad-empty-shard-labels.yaml" <<'EOF'
domain: example.com
project: test-project
vmagentRouter:
  shardByLabels: []
vmagentCentral:
  shards: 2
EOF
render_fail bad-empty-shard-labels "${TMPDIR_TEST}/bad-empty-shard-labels.yaml" "requires a non-empty vmagentRouter.shardByLabels"

cat > "${TMPDIR_TEST}/bad-both-shard-labels.yaml" <<'EOF'
domain: example.com
project: test-project
vmagentRouter:
  shardByLabels: [__name__]
  shardByIgnoreLabels: [pod]
vmagentCentral:
  haReplicas: 1
  shards: 2
EOF
render_fail bad-both-shard-labels "${TMPDIR_TEST}/bad-both-shard-labels.yaml" "mutually exclusive"

cat > "${TMPDIR_TEST}/bad-ha-ignore-labels.yaml" <<'EOF'
domain: example.com
project: test-project
vmagentRouter:
  shardByLabels: []
  shardByIgnoreLabels: [pod]
vmagentCentral:
  haReplicas: 2
  shards: 2
EOF
render_fail bad-ha-ignore-labels "${TMPDIR_TEST}/bad-ha-ignore-labels.yaml" "only supported with vmagentCentral.haReplicas=1"

cat > "${TMPDIR_TEST}/bad-manual-shardbyurl.yaml" <<'EOF'
domain: example.com
project: test-project
vmagentRouter:
  extraArgs:
    remoteWrite.shardByURL: "true"
EOF
render_fail bad-manual-shardbyurl "${TMPDIR_TEST}/bad-manual-shardbyurl.yaml" "do not set vmagentRouter.extraArgs.remoteWrite.shardByURL manually"

cat > "${TMPDIR_TEST}/bad-vpa-mode.yaml" <<'EOF'
domain: example.com
project: test-project
vmagentCentral:
  vpa:
    enabled: true
    updateMode: "Invalid"
EOF
render_fail bad-vpa-mode "${TMPDIR_TEST}/bad-vpa-mode.yaml" "vmagentCentral.vpa.updateMode must be one of"

cat > "${TMPDIR_TEST}/bad-ha-replicas.yaml" <<'EOF'
domain: example.com
project: test-project
vmagentCentral:
  haReplicas: 3
EOF
render_fail bad-ha-replicas "${TMPDIR_TEST}/bad-ha-replicas.yaml" "haReplicas must be 1 or 2"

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

echo "ALL CLOUDMETRICS RENDER TESTS PASSED"
