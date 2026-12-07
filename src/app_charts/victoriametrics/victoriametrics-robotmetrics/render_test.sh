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

CHART="${TEST_SRCDIR}/_main/src/app_charts/victoriametrics/victoriametrics-robotmetrics/victoriametrics-robotmetrics-robot.tgz"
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
  if ! "${HELM}" template vmr "${CHART}" --namespace app-victoriametrics-robotmetrics -f "${values_file}" > "${out}"; then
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
  if "${HELM}" template vmr "${CHART}" --namespace app-victoriametrics-robotmetrics -f "${values_file}" > /dev/null 2> "${err}"; then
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

# 1. Default robot render + inlineRelabelConfig + remoteWrite + native VMAgent HPA + shardByLabels.
cat > "${TMPDIR_TEST}/robot-ok.yaml" <<'EOF'
robot:
  name: robot-alpha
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
      promscrape.cluster.shardByLabels: "namespace,job"
    remoteWrite:
      - url: https://www.endpoints.test-proj.cloud.goog/victoriametrics-robotmetrics-write/api/v1/write
    inlineRelabelConfig:
      - action: drop
        sourceLabels: [__name__]
        regex: "debug_.*"
EOF
out="$(render_ok robot-ok "${TMPDIR_TEST}/robot-ok.yaml")"
assert_contains "${out}" "robot: robot-alpha" "robot externalLabels"
assert_contains "${out}" "cluster: robot-alpha" "cluster externalLabels"
assert_contains "${out}" "regex: debug_.*" "inlineRelabelConfig"
assert_contains "${out}" "averageUtilization: 75" "native VMAgent HPA"
assert_contains "${out}" "shardCount: 1" "robot vmagent initializes shardCount for HPA /scale subresource"
assert_contains "${out}" "promscrape.cluster.shardByLabels: namespace,job" "robot shardByLabels"
assert_contains "${out}" "cpu: 100m" "robot vmagent default CPU request for HPA"
assert_contains "${out}" "https://www.endpoints.test-proj.cloud.goog/victoriametrics-robotmetrics-write/api/v1/write" "remoteWrite"
echo "PASS: robot-ok"

# 2. Explicit static shardCount + replicaCount on robot scraper.
cat > "${TMPDIR_TEST}/robot-sharded.yaml" <<'EOF'
robot:
  name: robot-beta
vmagent:
  spec:
    shardCount: 2
    replicaCount: 1
    remoteWrite:
      - url: https://www.endpoints.test-proj.cloud.goog/victoriametrics-robotmetrics-write/api/v1/write
EOF
out="$(render_ok robot-sharded "${TMPDIR_TEST}/robot-sharded.yaml")"
assert_contains "${out}" "shardCount: 2" "explicit shardCount"
assert_contains "${out}" "replicaCount: 1" "explicit replicaCount"
assert_not_contains "${out}" "hpa:" "no hpa when unset"
echo "PASS: robot-sharded"

# 3. Scrape-time streamAggrConfig on HPA-autoscaled robot scraper with promscrape.cluster.shardByLabels.
cat > "${TMPDIR_TEST}/robot-stream-aggr-ok.yaml" <<'EOF'
robot:
  name: robot-gamma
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
      promscrape.cluster.shardByLabels: "namespace,job"
    streamAggrConfig:
      enableWindows: true
      ignoreFirstIntervals: 1
      rules:
        - match: 'robot_requests_total'
          interval: 1m
          without: [pod, instance]
          outputs: [increase]
    remoteWrite:
      - url: https://www.endpoints.test-proj.cloud.goog/victoriametrics-robotmetrics-write/api/v1/write
EOF
out="$(render_ok robot-stream-aggr-ok "${TMPDIR_TEST}/robot-stream-aggr-ok.yaml")"
assert_contains "${out}" "promscrape.cluster.shardByLabels: namespace,job" "robot streamAggr shardByLabels"
assert_contains "${out}" "keepInput: true" "robot streamAggr default keepInput"
assert_contains "${out}" "ignoreOldSamples: true" "robot streamAggr default ignoreOldSamples"
assert_contains "${out}" "ignoreFirstIntervals: 1" "robot streamAggr ignoreFirstIntervals"
echo "PASS: robot-stream-aggr-ok"

# 4. Negative guardrails: invalid counts, HPA+shardCount conflict, streamAggr without shardByLabels when sharded/HPA.
cat > "${TMPDIR_TEST}/bad-replicas-0.yaml" <<'EOF'
robot: {name: r1}
vmagent:
  spec:
    replicaCount: 0
EOF
render_fail bad-replicas-0 "${TMPDIR_TEST}/bad-replicas-0.yaml" "replicaCount must be >= 1"

cat > "${TMPDIR_TEST}/bad-shards-0.yaml" <<'EOF'
robot: {name: r1}
vmagent:
  spec:
    shardCount: 0
EOF
render_fail bad-shards-0 "${TMPDIR_TEST}/bad-shards-0.yaml" "shardCount must be >= 1"

cat > "${TMPDIR_TEST}/bad-hpa-and-shards.yaml" <<'EOF'
robot: {name: r1}
vmagent:
  spec:
    shardCount: 2
    hpa:
      minReplicas: 1
      maxReplicas: 4
EOF
render_fail bad-hpa-and-shards "${TMPDIR_TEST}/bad-hpa-and-shards.yaml" "do not set both vmagent.spec.hpa and vmagent.spec.shardCount"

cat > "${TMPDIR_TEST}/bad-stream-hpa-no-shardbylabels.yaml" <<'EOF'
robot: {name: r1}
vmagent:
  spec:
    hpa:
      minReplicas: 1
      maxReplicas: 4
    streamAggrConfig:
      rules:
        - match: 'robot_requests_total'
          interval: 1m
          without: [pod, instance]
          outputs: [increase]
EOF
render_fail bad-stream-hpa-no-shardbylabels "${TMPDIR_TEST}/bad-stream-hpa-no-shardbylabels.yaml" "requires vmagent.spec.extraArgs.\"promscrape.cluster.shardByLabels\""

cat > "${TMPDIR_TEST}/bad-stream-arg-no-shardbylabels.yaml" <<'EOF'
robot: {name: r1}
vmagent:
  spec:
    shardCount: 2
    extraArgs:
      remoteWrite.streamAggr.config: /etc/aggr.yaml
EOF
render_fail bad-stream-arg-no-shardbylabels "${TMPDIR_TEST}/bad-stream-arg-no-shardbylabels.yaml" "requires vmagent.spec.extraArgs.\"promscrape.cluster.shardByLabels\""

cat > "${TMPDIR_TEST}/bad-stream-rw-no-shardbylabels.yaml" <<'EOF'
robot: {name: r1}
vmagent:
  spec:
    hpa:
      minReplicas: 1
      maxReplicas: 2
    remoteWrite:
      - url: https://example.com/write
        streamAggrConfig:
          rules:
            - match: 'robot_requests_total'
              interval: 1m
              outputs: [increase]
EOF
render_fail bad-stream-rw-no-shardbylabels "${TMPDIR_TEST}/bad-stream-rw-no-shardbylabels.yaml" "requires vmagent.spec.extraArgs.\"promscrape.cluster.shardByLabels\""

echo "ALL ROBOTMETRICS RENDER TESTS PASSED"
