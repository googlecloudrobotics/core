#!/bin/bash
# Fetches the kube-prometheus-stack chart for the version in BUILD.bazel,
# replacing the previously vendored chart and regenerating 00-crds.yaml and
# 01-crds.yaml from the chart's bundled CRDs.
#
# Usage: third_party/kube-prometheus-stack/update.sh [VERSION]
#
# If VERSION is given, KUBE_PROMETHEUS_STACK_VERSION in BUILD.bazel is updated
# first. Renovate updates BUILD.bazel itself and then runs this script without
# arguments, see .github/ci/renovate-config.js.

set -euo pipefail

DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=third_party/helm_common.sh
source "${DIR}/../helm_common.sh"

extract_crds() {
  local tgz="$1"
  local out_dir="$2"

  extract_crd() {
    local crd="$1"
    tar -xzOf "${tgz}" "kube-prometheus-stack/charts/crds/crds/crd-${crd}.yaml" \
      | sed '1{/^# https:\/\/raw\.githubusercontent\.com\//d;}'
  }

  extract_crd probes > "${out_dir}/00-crds.yaml"

  {
    echo '{{ if eq .Values.app_management "true" }}'
    for crd in alertmanagerconfigs alertmanagers prometheuses prometheusrules podmonitors scrapeconfigs servicemonitors thanosrulers; do
      extract_crd "${crd}"
    done
    echo '{{ end }}'
  } > "${out_dir}/01-crds.yaml"
}

helm_update_chart \
  --dir "${DIR}" \
  --version-var KUBE_PROMETHEUS_STACK_VERSION \
  --chart kube-prometheus-stack \
  --repo https://prometheus-community.github.io/helm-charts \
  --post-pull extract_crds \
  -- "$@"
