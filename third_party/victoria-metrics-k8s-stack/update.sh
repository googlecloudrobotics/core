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
BUILD="${DIR}/BUILD.bazel"

if [[ $# -gt 1 ]]; then
  echo "Usage: $0 [VERSION]" >&2
  exit 1
elif [[ $# -eq 1 ]]; then
  if [[ -z "$1" ]]; then
    echo "VERSION must not be empty" >&2
    exit 1
  fi
  sed -i "s/^VICTORIA_METRICS_K8S_STACK_VERSION = \".*\"$/VICTORIA_METRICS_K8S_STACK_VERSION = \"$1\"/" "${BUILD}"
fi

version="$(sed -n 's/^VICTORIA_METRICS_K8S_STACK_VERSION = "\(.*\)"$/\1/p' "${BUILD}")"
if [[ -z "${version}" ]]; then
  echo "VICTORIA_METRICS_K8S_STACK_VERSION not found in ${BUILD}" >&2
  exit 1
fi

tmpdir="$(mktemp -d)"
trap 'rm -rf "${tmpdir}"' EXIT

helm pull victoria-metrics-k8s-stack \
  --repo https://victoriametrics.github.io/helm-charts \
  --version "${version}" \
  -d "${tmpdir}"

tgz="${tmpdir}/victoria-metrics-k8s-stack-${version}.tgz"
if [[ ! -f "${tgz}" ]]; then
  echo "Expected chart archive not found: ${tgz}" >&2
  exit 1
fi

# Extract charts/victoria-metrics-operator/crd.yaml (which uses
# x-kubernetes-preserve-unknown-fields: true on spec to stay within
# ChartAssignment size limits) into 00-crds.yaml.
tar -xzOf "${tgz}" victoria-metrics-k8s-stack/charts/victoria-metrics-operator/crd.yaml \
  > "${tmpdir}/00-crds.yaml"

rm -f "${DIR}"/victoria-metrics-k8s-stack-*.tgz
mv "${tgz}" "${DIR}/victoria-metrics-k8s-stack-${version}.tgz"
mv "${tmpdir}/00-crds.yaml" "${DIR}/00-crds.yaml"
