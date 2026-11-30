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

# 1. Default robot render + inlineRelabelConfig + remoteWrite.
cat > "${TMPDIR_TEST}/robot-ok.yaml" <<'EOF'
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
EOF
out="$(render_ok robot-ok "${TMPDIR_TEST}/robot-ok.yaml")"
assert_contains "${out}" "robot: robot-alpha" "robot externalLabels"
assert_contains "${out}" "cluster: robot-alpha" "cluster externalLabels"
assert_contains "${out}" "regex: debug_.*" "inlineRelabelConfig"
assert_contains "${out}" "https://www.endpoints.test-proj.cloud.goog/victoriametrics-robotmetrics-write/api/v1/write" "remoteWrite"
echo "PASS: robot-ok"

# 2. Negative guardrails: replicaCount 0 and 2, shardCount, streamAggr variants.
cat > "${TMPDIR_TEST}/bad-replicas-0.yaml" <<'EOF'
robot: {name: r1}
vmagent:
  spec:
    replicaCount: 0
EOF
render_fail bad-replicas-0 "${TMPDIR_TEST}/bad-replicas-0.yaml" "unset vmagent.spec.replicaCount"

cat > "${TMPDIR_TEST}/bad-replicas-2.yaml" <<'EOF'
robot: {name: r1}
vmagent:
  spec:
    replicaCount: 2
EOF
render_fail bad-replicas-2 "${TMPDIR_TEST}/bad-replicas-2.yaml" "unset vmagent.spec.replicaCount"

cat > "${TMPDIR_TEST}/bad-shards.yaml" <<'EOF'
robot: {name: r1}
vmagent:
  spec:
    shardCount: 2
EOF
render_fail bad-shards "${TMPDIR_TEST}/bad-shards.yaml" "vmagent.spec.shardCount is not supported"

cat > "${TMPDIR_TEST}/bad-stream-spec.yaml" <<'EOF'
robot: {name: r1}
vmagent:
  spec:
    streamAggrConfig:
      rules: []
EOF
render_fail bad-stream-spec "${TMPDIR_TEST}/bad-stream-spec.yaml" "stream aggregation runs on the central cloud vmagent"

cat > "${TMPDIR_TEST}/bad-stream-arg.yaml" <<'EOF'
robot: {name: r1}
vmagent:
  spec:
    extraArgs:
      remoteWrite.streamAggr.config: /etc/aggr.yaml
EOF
render_fail bad-stream-arg "${TMPDIR_TEST}/bad-stream-arg.yaml" "not allowed on robots"

cat > "${TMPDIR_TEST}/bad-stream-rw.yaml" <<'EOF'
robot: {name: r1}
vmagent:
  spec:
    remoteWrite:
      - url: https://example.com/write
        streamAggrConfig:
          rules: []
EOF
render_fail bad-stream-rw "${TMPDIR_TEST}/bad-stream-rw.yaml" "remoteWrite[0].streamAggrConfig is not allowed on robots"

echo "ALL ROBOTMETRICS RENDER TESTS PASSED"
