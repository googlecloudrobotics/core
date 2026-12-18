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
    fail "${desc}: unexpectedly found '${pattern}'"
  fi
}

# 1. Default robot render + inlineRelabelConfig + remoteWrite + metrics-server.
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
assert_contains "${out}" "name: v1beta1.metrics.k8s.io" "metrics-server APIService"
assert_contains "${out}" "image: \"registry.k8s.io/metrics-server/metrics-server:v0.9.1\"" "metrics-server image"
assert_contains "${out}" "--kubelet-insecure-tls" "metrics-server kubelet-insecure-tls"
assert_contains "${out}" "name: metrics-server-auth-reader" "metrics-server kube-system RoleBinding"
echo "PASS: robot-ok"

# 1b. metrics-server opt-out and TLS toggle.
cat > "${TMPDIR_TEST}/robot-no-metrics-server.yaml" <<'EOF'
robot:
  name: robot-gke-sim
metricsServer:
  enabled: false
EOF
out="$(render_ok robot-no-metrics-server "${TMPDIR_TEST}/robot-no-metrics-server.yaml")"
assert_not_contains "${out}" "v1beta1.metrics.k8s.io" "metrics-server disabled APIService"
assert_not_contains "${out}" "name: metrics-server" "metrics-server disabled Deployment"
echo "PASS: robot-no-metrics-server"

cat > "${TMPDIR_TEST}/robot-metrics-server-strict-tls.yaml" <<'EOF'
robot:
  name: robot-tls
metricsServer:
  kubeletInsecureTls: false
EOF
out="$(render_ok robot-metrics-server-strict-tls "${TMPDIR_TEST}/robot-metrics-server-strict-tls.yaml")"
assert_contains "${out}" "name: v1beta1.metrics.k8s.io" "metrics-server strict TLS APIService"
assert_not_contains "${out}" "--kubelet-insecure-tls" "metrics-server strict TLS omits insecure flag"
echo "PASS: robot-metrics-server-strict-tls"

# 2. Native VMAgent HPA.
cat > "${TMPDIR_TEST}/robot-hpa.yaml" <<'EOF'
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
EOF
out="$(render_ok robot-hpa "${TMPDIR_TEST}/robot-hpa.yaml")"
assert_contains "${out}" "shardCount: 1" "robot hpa init shardCount"
assert_contains "${out}" "maxReplicas: 4" "robot hpa maxReplicas"
assert_contains "${out}" "cpu: 100m" "robot default cpu request for HPA"
echo "PASS: robot-hpa"

# 2b. Native VMAgent HPA + collector-side streamAggrConfig with shardByLabels.
cat > "${TMPDIR_TEST}/robot-hpa-stream-aggr.yaml" <<'EOF'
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
EOF
out="$(render_ok robot-hpa-stream-aggr "${TMPDIR_TEST}/robot-hpa-stream-aggr.yaml")"
assert_contains "${out}" "promscrape.cluster.shardByLabels: job,namespace,node" "robot shardByLabels"
assert_contains "${out}" "streamAggrConfig:" "robot streamAggrConfig"
assert_contains "${out}" "total_prometheus" "robot streamAggr output"
assert_contains "${out}" "enableWindows: true" "robot streamAggr enableWindows"
echo "PASS: robot-hpa-stream-aggr"

# 2c. Single-shard robot streamAggrConfig works without shardByLabels.
cat > "${TMPDIR_TEST}/robot-single-stream-aggr.yaml" <<'EOF'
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
EOF
out="$(render_ok robot-single-stream-aggr "${TMPDIR_TEST}/robot-single-stream-aggr.yaml")"
assert_contains "${out}" "streamAggrConfig:" "robot single-shard streamAggrConfig"
echo "PASS: robot-single-stream-aggr"

# 3. Negative guardrails: invalid replicaCount/shardCount, hpa conflicts, streamAggr sharding guardrails.
cat > "${TMPDIR_TEST}/bad-hpa-pdb.yaml" <<'EOF'
robot: {name: r1}
vmagent:
  spec:
    hpa:
      minReplicas: 1
      maxReplicas: 4
    podDisruptionBudget:
      minAvailable: 1
EOF
render_fail bad-hpa-pdb "${TMPDIR_TEST}/bad-hpa-pdb.yaml" "vmagent.spec.podDisruptionBudget cannot be used on sharded/HPA vmagent-vmr"
cat > "${TMPDIR_TEST}/bad-replicas-0.yaml" <<'EOF'
robot: {name: r1}
vmagent:
  spec:
    replicaCount: 0
EOF
render_fail bad-replicas-0 "${TMPDIR_TEST}/bad-replicas-0.yaml" "vmagent.spec.replicaCount must be >= 1"

cat > "${TMPDIR_TEST}/bad-shards-0.yaml" <<'EOF'
robot: {name: r1}
vmagent:
  spec:
    shardCount: 0
EOF
render_fail bad-shards-0 "${TMPDIR_TEST}/bad-shards-0.yaml" "vmagent.spec.shardCount must be >= 1"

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

cat > "${TMPDIR_TEST}/bad-hpa-bounds.yaml" <<'EOF'
robot: {name: r1}
vmagent:
  spec:
    hpa:
      minReplicas: 4
      maxReplicas: 2
EOF
render_fail bad-hpa-bounds "${TMPDIR_TEST}/bad-hpa-bounds.yaml" "maxReplicas (2) must be >= minReplicas (4)"

cat > "${TMPDIR_TEST}/bad-hpa-stream-spec.yaml" <<'EOF'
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
EOF
render_fail bad-hpa-stream-spec "${TMPDIR_TEST}/bad-hpa-stream-spec.yaml" 'requires vmagent.spec.extraArgs["promscrape.cluster.shardByLabels"]'

cat > "${TMPDIR_TEST}/bad-hpa-stream-arg.yaml" <<'EOF'
robot: {name: r1}
vmagent:
  spec:
    hpa:
      minReplicas: 1
      maxReplicas: 4
    extraArgs:
      remoteWrite.streamAggr.config: /etc/aggr.yaml
EOF
render_fail bad-hpa-stream-arg "${TMPDIR_TEST}/bad-hpa-stream-arg.yaml" 'requires vmagent.spec.extraArgs["promscrape.cluster.shardByLabels"]'

cat > "${TMPDIR_TEST}/bad-hpa-stream-rw.yaml" <<'EOF'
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
EOF
render_fail bad-hpa-stream-rw "${TMPDIR_TEST}/bad-hpa-stream-rw.yaml" 'requires vmagent.spec.extraArgs["promscrape.cluster.shardByLabels"]'

cat > "${TMPDIR_TEST}/bad-replicas-stream.yaml" <<'EOF'
robot: {name: r1}
vmagent:
  spec:
    replicaCount: 2
    streamAggrConfig:
      rules:
        - match: 'foo'
          interval: 30s
          outputs: [total_prometheus]
EOF
render_fail bad-replicas-stream "${TMPDIR_TEST}/bad-replicas-stream.yaml" "vmagent stream aggregation cannot be used with vmagent.spec.replicaCount > 1"

echo "ALL ROBOTMETRICS RENDER TESTS PASSED"
