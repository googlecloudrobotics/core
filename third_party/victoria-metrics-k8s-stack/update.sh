#!/bin/bash
# Fetches the victoria-metrics-k8s-stack chart for the version in BUILD.bazel,
# replacing the previously vendored chart and regenerating 00-crds.yaml from
# the chart's bundled victoria-metrics-operator CRDs.
#
# Usage: third_party/victoria-metrics-k8s-stack/update.sh [VERSION]
#
# If VERSION is given, VICTORIA_METRICS_K8S_STACK_VERSION in BUILD.bazel is
# updated first. Renovate updates BUILD.bazel itself and then runs this script
# without arguments, see .github/ci/renovate-config.js.

set -euo pipefail

DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=third_party/helm_common.sh
source "${DIR}/../helm_common.sh"

extract_crds() {
  local tgz="$1"
  local out_dir="$2"

  # Extract charts/victoria-metrics-operator/crd.yaml (which uses
  # x-kubernetes-preserve-unknown-fields: true on spec to stay within
  # ChartAssignment size limits) into 00-crds.yaml.
  tar -xzOf "${tgz}" victoria-metrics-k8s-stack/charts/victoria-metrics-operator/crd.yaml \
    > "${out_dir}/00-crds.yaml"
}

helm_update_chart \
  --dir "${DIR}" \
  --version-var VICTORIA_METRICS_K8S_STACK_VERSION \
  --chart victoria-metrics-k8s-stack \
  --repo https://victoriametrics.github.io/helm-charts \
  --post-pull extract_crds \
  -- "$@"
