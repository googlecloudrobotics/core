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

# 1. Default values: vmagent-central enabled, write HTTPRoute targets vmagent-central.
cat > "${TMPDIR_TEST}/default.yaml" <<'EOF'
domain: example.com
project: test-project
EOF
out="$(render_ok default "${TMPDIR_TEST}/default.yaml")"
assert_contains "${out}" "name: central" "default"
assert_contains "${out}" "name: victoriametrics-cloudmetrics-write" "default"
assert_contains "${out}" "replacePrefixMatch: /victoriametrics/cloud/vmagent-central/" "default write httproute"
assert_contains "${out}" "storageClassName: victoriametrics-cloudmetrics-cloud-ssd" "default storageClassName"
assert_contains "${out}" "rewrite ^/victoriametrics/robots/vmagent(/.*)?\$ /victoriametrics/cloud/vmagent-central\$1 redirect;" "default ingress regex"
assert_contains "${out}" "http://vmagent-central.app-victoriametrics-cloudmetrics.svc.cluster.local:8429/victoriametrics/cloud/vmagent-central/api/v1/write" "default vmagent-vmc target"
echo "PASS: default"

# 2. vmagentCentral.enabled: false with empty vminsert.port falls back to vminsert-vmc:8480.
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
assert_not_contains "${out}" "name: central" "central-disabled"
assert_contains "${out}" "replacePrefixMatch: /insert/0/prometheus/" "central-disabled write httproute"
assert_contains "${out}" "port: 8480" "central-disabled vminsert fallback port"
echo "PASS: central-disabled"

# 3. externalRemoteWrites: numeric tenant, bearerTokenFile CSV alignment, initContainers, inlineRelabelConfig, streamAggr keepInput default.
cat > "${TMPDIR_TEST}/external-rw.yaml" <<'EOF'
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
EOF
out="$(render_ok external-rw "${TMPDIR_TEST}/external-rw.yaml")"
assert_contains "${out}" "X-Scope-OrgID: 1234567" "numeric tenant"
assert_contains "${out}" "remoteWrite.bearerTokenFile: ',/etc/tokens/mimir,'" "bearerTokenFile CSV"
assert_contains "${out}" "keepInput: true" "streamAggr default keepInput"
assert_contains "${out}" "regex: central_drop_.*" "central inlineRelabelConfig"
assert_contains "${out}" "name: token-init" "initContainers passthrough"
assert_contains "${out}" "project_id: test-project" "externalLabels via remoteWriteSettings"
echo "PASS: external-rw"

# 4. Explicit keepInput: false and dropInput: true are preserved without conflict.
cat > "${TMPDIR_TEST}/keep-input-false.yaml" <<'EOF'
domain: example.com
project: test-project
vmagentCentral:
  streamAggrConfig:
    keepInput: false
    rules:
      - match: 'foo'
        interval: 1m
        outputs: [total]
EOF
out="$(render_ok keep-input-false "${TMPDIR_TEST}/keep-input-false.yaml")"
assert_contains "${out}" "keepInput: false" "explicit keepInput false"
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
echo "PASS: drop-input-true"

# 5. Native Operator HPA & PDB across vminsert, vmselect, vmagent-vmc, and vmagent-central.
cat > "${TMPDIR_TEST}/hpa-all.yaml" <<'EOF'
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
EOF
out="$(render_ok hpa-all "${TMPDIR_TEST}/hpa-all.yaml")"
assert_contains "${out}" "maxReplicas: 10" "vminsert hpa"
assert_contains "${out}" "maxReplicas: 8" "vmselect hpa"
assert_contains "${out}" "maxReplicas: 4" "vmagent-vmc hpa"
assert_contains "${out}" "maxReplicas: 12" "vmagent-central hpa"
assert_contains "${out}" "shardCount: 1" "vmagent-vmc init shardCount"
assert_contains "${out}" "shardCount: 4" "vmagent-central init shardCount"
assert_contains "${out}" "statefulMode: false" "vmagent-central stateless HPA"
assert_contains "${out}" "terminationGracePeriodSeconds: 60" "vmagent-central default drain grace period"
assert_contains "${out}" "minAvailable: 1" "vminsert PDB"
assert_contains "${out}" "minAvailable: 2" "vmselect PDB"
assert_contains "${out}" "minAvailable: 3" "vmagent-central PDB"
assert_contains "${out}" "kind: PodDisruptionBudget" "cross-shard central PDB emitted"
assert_contains "${out}" "name: vmagent-central" "cross-shard central PDB name"
assert_contains "${out}" "app.kubernetes.io/instance: central" "cross-shard central PDB selector"
assert_not_contains "${out}" "shard-num:" "cross-shard central PDB omits shard-num"
assert_not_contains "${out}" "statefulStorage:" "stateless central omits statefulStorage"
# Verify VMCluster injects vminsert/vmselect HPA & PDB and strips static replicaCount while keeping vmstorage.replicaCount.
awk '
  /^---[[:space:]]*$/ { in_vmc = 0; sec = "" }
  /^kind: VMCluster[[:space:]]*$/ { in_vmc = 1; found_vmc = 1; sec = ""; next }
  in_vmc && /^  (vminsert|vmselect|vmstorage):[[:space:]]*$/ { sec = $1; sub(/:$/, "", sec); next }
  in_vmc && /^  [a-zA-Z0-9_-]+:/ { sec = ""; next }
  in_vmc && sec == "vminsert" {
    if ($0 ~ /^    replicaCount:/) bad_ins_rc = 1
    if ($0 ~ /^      maxReplicas: 10[[:space:]]*$/) ins_hpa = 1
    if ($0 ~ /^      minAvailable: 1[[:space:]]*$/) ins_pdb = 1
  }
  in_vmc && sec == "vmselect" {
    if ($0 ~ /^    replicaCount:/) bad_sel_rc = 1
    if ($0 ~ /^      maxReplicas: 8[[:space:]]*$/) sel_hpa = 1
    if ($0 ~ /^      minAvailable: 2[[:space:]]*$/) sel_pdb = 1
  }
  in_vmc && sec == "vmstorage" {
    if ($0 ~ /^    replicaCount: 2[[:space:]]*$/) sto_rc = 1
  }
  END {
    exit !(found_vmc && ins_hpa && ins_pdb && !bad_ins_rc && sel_hpa && sel_pdb && !bad_sel_rc && sto_rc)
  }
' "${out}" || fail "hpa-all: expected VMCluster vminsert/vmselect HPA+PDB without replicaCount and vmstorage.replicaCount=2"
# Verify VMAgent/central and PodDisruptionBudget/vmagent-central are separate YAML docs and VMAgent/central omits spec.podDisruptionBudget.
awk 'BEGIN{RS="\n---"} /kind: VMAgent/ && /name: central/ {found_vmagent=1; if (/podDisruptionBudget:/) bad_pdb=1; if (/maxReplicas: 12/) central_hpa=1; if (/shardCount: 4/) central_shards=1} /kind: PodDisruptionBudget/ && /name: vmagent-central/ {found_pdb=1; if (/minAvailable: 3/) central_pdb=1} END{exit !(found_vmagent && central_hpa && central_shards && found_pdb && central_pdb && !bad_pdb)}' "${out}" \
  || fail "hpa-all: expected separate VMAgent/central (without spec.podDisruptionBudget) and PodDisruptionBudget/vmagent-central docs"
echo "PASS: hpa-all"

# 6. Negative guardrails.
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
      maxReplicas: 2
EOF
render_fail bad-vmalert-hpa "${TMPDIR_TEST}/bad-vmalert-hpa.yaml" "vmalert.spec.hpa is not supported"

cat > "${TMPDIR_TEST}/bad-vminsert-hpa-bounds.yaml" <<'EOF'
domain: example.com
project: test-project
vmcluster:
  spec:
    vminsert:
      hpa:
        minReplicas: 4
        maxReplicas: 2
EOF
render_fail bad-vminsert-hpa-bounds "${TMPDIR_TEST}/bad-vminsert-hpa-bounds.yaml" "maxReplicas (2) must be >= minReplicas (4)"

cat > "${TMPDIR_TEST}/bad-vmagent-hpa-bounds.yaml" <<'EOF'
domain: example.com
project: test-project
vmagent:
  spec:
    hpa:
      minReplicas: 4
      maxReplicas: 2
EOF
render_fail bad-vmagent-hpa-bounds "${TMPDIR_TEST}/bad-vmagent-hpa-bounds.yaml" "vmagent.spec.hpa.maxReplicas (2) must be >= minReplicas (4)"

cat > "${TMPDIR_TEST}/bad-central-hpa-bounds.yaml" <<'EOF'
domain: example.com
project: test-project
vmagentCentral:
  statefulMode: false
  hpa:
    minReplicas: 4
    maxReplicas: 2
EOF
render_fail bad-central-hpa-bounds "${TMPDIR_TEST}/bad-central-hpa-bounds.yaml" "vmagentCentral.hpa.maxReplicas (2) must be >= minReplicas (4)"

cat > "${TMPDIR_TEST}/bad-central-shard-count-0.yaml" <<'EOF'
domain: example.com
project: test-project
vmagentCentral:
  shardCount: 0
EOF
render_fail bad-central-shard-count-0 "${TMPDIR_TEST}/bad-central-shard-count-0.yaml" "vmagentCentral.shardCount must be >= 1, got 0"

cat > "${TMPDIR_TEST}/bad-vminsert-pdb-min-hpa.yaml" <<'EOF'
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
EOF
render_fail bad-vminsert-pdb-min-hpa "${TMPDIR_TEST}/bad-vminsert-pdb-min-hpa.yaml" "vmcluster.spec.vminsert.podDisruptionBudget.minAvailable (2) must be < hpa.minReplicas (2)"

cat > "${TMPDIR_TEST}/bad-vminsert-pdb-min-static.yaml" <<'EOF'
domain: example.com
project: test-project
vmcluster:
  spec:
    vminsert:
      replicaCount: 2
      podDisruptionBudget:
        minAvailable: 2
EOF
render_fail bad-vminsert-pdb-min-static "${TMPDIR_TEST}/bad-vminsert-pdb-min-static.yaml" "vmcluster.spec.vminsert.podDisruptionBudget.minAvailable (2) must be < replicaCount (2)"

cat > "${TMPDIR_TEST}/bad-vmselect-pdb-maxunavail-0.yaml" <<'EOF'
domain: example.com
project: test-project
vmcluster:
  spec:
    vmselect:
      podDisruptionBudget:
        maxUnavailable: 0
EOF
render_fail bad-vmselect-pdb-maxunavail-0 "${TMPDIR_TEST}/bad-vmselect-pdb-maxunavail-0.yaml" "vmcluster.spec.vmselect.podDisruptionBudget.maxUnavailable (0) must be > 0"

cat > "${TMPDIR_TEST}/bad-vmselect-pdb-maxunavail-0pct.yaml" <<'EOF'
domain: example.com
project: test-project
vmcluster:
  spec:
    vmselect:
      podDisruptionBudget:
        maxUnavailable: "0%"
EOF
render_fail bad-vmselect-pdb-maxunavail-0pct "${TMPDIR_TEST}/bad-vmselect-pdb-maxunavail-0pct.yaml" "vmcluster.spec.vmselect.podDisruptionBudget.maxUnavailable (0%) must be > 0"

cat > "${TMPDIR_TEST}/bad-vmagent-pdb-maxunavail-0.yaml" <<'EOF'
domain: example.com
project: test-project
vmagent:
  spec:
    replicaCount: 2
    podDisruptionBudget:
      maxUnavailable: 0
EOF
render_fail bad-vmagent-pdb-maxunavail-0 "${TMPDIR_TEST}/bad-vmagent-pdb-maxunavail-0.yaml" "vmagent.spec.podDisruptionBudget.maxUnavailable (0) must be > 0"

cat > "${TMPDIR_TEST}/bad-central-pdb-maxunavail-0.yaml" <<'EOF'
domain: example.com
project: test-project
vmagentCentral:
  statefulMode: false
  hpa:
    minReplicas: 2
    maxReplicas: 4
  podDisruptionBudget:
    maxUnavailable: 0
EOF
render_fail bad-central-pdb-maxunavail-0 "${TMPDIR_TEST}/bad-central-pdb-maxunavail-0.yaml" "vmagentCentral.podDisruptionBudget.maxUnavailable (0) must be > 0"

cat > "${TMPDIR_TEST}/bad-vminsert-hpa-min0.yaml" <<'EOF'
domain: example.com
project: test-project
vmcluster:
  spec:
    vminsert:
      hpa:
        minReplicas: 0
        maxReplicas: 4
EOF
render_fail bad-vminsert-hpa-min0 "${TMPDIR_TEST}/bad-vminsert-hpa-min0.yaml" "vmcluster.spec.vminsert.hpa.minReplicas must be >= 1, got 0"

cat > "${TMPDIR_TEST}/bad-vmselect-hpa-min0.yaml" <<'EOF'
domain: example.com
project: test-project
vmcluster:
  spec:
    vmselect:
      hpa:
        minReplicas: 0
        maxReplicas: 4
EOF
render_fail bad-vmselect-hpa-min0 "${TMPDIR_TEST}/bad-vmselect-hpa-min0.yaml" "vmcluster.spec.vmselect.hpa.minReplicas must be >= 1, got 0"

cat > "${TMPDIR_TEST}/bad-vmagent-hpa-min0.yaml" <<'EOF'
domain: example.com
project: test-project
vmagent:
  spec:
    hpa:
      minReplicas: 0
      maxReplicas: 4
EOF
render_fail bad-vmagent-hpa-min0 "${TMPDIR_TEST}/bad-vmagent-hpa-min0.yaml" "vmagent.spec.hpa.minReplicas must be >= 1, got 0"

cat > "${TMPDIR_TEST}/bad-central-hpa-min0.yaml" <<'EOF'
domain: example.com
project: test-project
vmagentCentral:
  statefulMode: false
  hpa:
    minReplicas: 0
    maxReplicas: 4
EOF
render_fail bad-central-hpa-min0 "${TMPDIR_TEST}/bad-central-hpa-min0.yaml" "vmagentCentral.hpa.minReplicas must be >= 1, got 0"

cat > "${TMPDIR_TEST}/hpa-omitted-min.yaml" <<'EOF'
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
EOF
out="$(render_ok hpa-omitted-min "${TMPDIR_TEST}/hpa-omitted-min.yaml")"
assert_contains "${out}" "shardCount: 1" "omitted minReplicas defaults shardCount to 1"
echo "PASS: hpa-omitted-min"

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

cat > "${TMPDIR_TEST}/bad-vmagent-hpa-pdb.yaml" <<'EOF'
domain: example.com
project: test-project
vmagent:
  spec:
    hpa:
      minReplicas: 1
      maxReplicas: 4
    podDisruptionBudget:
      minAvailable: 1
EOF
render_fail bad-vmagent-hpa-pdb "${TMPDIR_TEST}/bad-vmagent-hpa-pdb.yaml" "vmagent.spec.podDisruptionBudget cannot be used on sharded/HPA vmagent-vmc"

cat > "${TMPDIR_TEST}/bad-central-hpa-pdb-min1.yaml" <<'EOF'
domain: example.com
project: test-project
vmagentCentral:
  statefulMode: false
  hpa:
    minReplicas: 1
    maxReplicas: 4
  podDisruptionBudget:
    minAvailable: 1
EOF
render_fail bad-central-hpa-pdb-min1 "${TMPDIR_TEST}/bad-central-hpa-pdb-min1.yaml" "minAvailable (1) must be < initial shard count (1)"

cat > "${TMPDIR_TEST}/bad-central-hpa-stateful.yaml" <<'EOF'
domain: example.com
project: test-project
vmagentCentral:
  hpa:
    minReplicas: 2
    maxReplicas: 4
EOF
render_fail bad-central-hpa-stateful "${TMPDIR_TEST}/bad-central-hpa-stateful.yaml" "vmagentCentral.hpa requires vmagentCentral.statefulMode: false"

cat > "${TMPDIR_TEST}/bad-central-hpa-stream-aggr.yaml" <<'EOF'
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
EOF
render_fail bad-central-hpa-stream-aggr "${TMPDIR_TEST}/bad-central-hpa-stream-aggr.yaml" "vmagentCentral.streamAggrConfig cannot be used when vmagent-central scales horizontally"

cat > "${TMPDIR_TEST}/bad-central-shards-stream-aggr.yaml" <<'EOF'
domain: example.com
project: test-project
vmagentCentral:
  shardCount: 2
  streamAggrConfig:
    rules:
      - match: 'foo'
        interval: 1m
        outputs: [total]
EOF
render_fail bad-central-shards-stream-aggr "${TMPDIR_TEST}/bad-central-shards-stream-aggr.yaml" "vmagentCentral.streamAggrConfig cannot be used when vmagent-central scales horizontally"

cat > "${TMPDIR_TEST}/bad-central-hpa-stream-arg.yaml" <<'EOF'
domain: example.com
project: test-project
vmagentCentral:
  statefulMode: false
  hpa:
    minReplicas: 2
    maxReplicas: 4
  extraArgs:
    remoteWrite.streamAggr.config: /etc/aggr.yaml
EOF
render_fail bad-central-hpa-stream-arg "${TMPDIR_TEST}/bad-central-hpa-stream-arg.yaml" "vmagentCentral.extraArgs.remoteWrite.streamAggr.config cannot be used when vmagent-central scales horizontally"

cat > "${TMPDIR_TEST}/bad-central-hpa-external-stream-aggr.yaml" <<'EOF'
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
EOF
render_fail bad-central-hpa-external-stream-aggr "${TMPDIR_TEST}/bad-central-hpa-external-stream-aggr.yaml" "vmagentCentral.externalRemoteWrites[0].streamAggrConfig cannot be used when vmagent-central scales horizontally"

cat > "${TMPDIR_TEST}/bad-central-replica-count.yaml" <<'EOF'
domain: example.com
project: test-project
vmagentCentral:
  replicaCount: 2
EOF
render_fail bad-central-replica-count "${TMPDIR_TEST}/bad-central-replica-count.yaml" "vmagentCentral.replicaCount is not supported"

cat > "${TMPDIR_TEST}/bad-central-hpa-and-replica-count.yaml" <<'EOF'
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
EOF
render_fail bad-central-hpa-and-replica-count "${TMPDIR_TEST}/bad-central-hpa-and-replica-count.yaml" "vmagentCentral.replicaCount is not supported"

cat > "${TMPDIR_TEST}/bad-central-hpa-and-shards.yaml" <<'EOF'
domain: example.com
project: test-project
vmagentCentral:
  statefulMode: false
  shardCount: 2
  hpa:
    minReplicas: 2
    maxReplicas: 4
EOF
render_fail bad-central-hpa-and-shards "${TMPDIR_TEST}/bad-central-hpa-and-shards.yaml" "do not set both vmagentCentral.hpa and vmagentCentral.shardCount"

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

echo "ALL CLOUDMETRICS RENDER TESTS PASSED"
