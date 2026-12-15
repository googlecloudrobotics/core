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
BUILD="${DIR}/BUILD.bazel"

if [[ $# -gt 1 ]]; then
  echo "Usage: $0 [VERSION]" >&2
  exit 1
elif [[ $# -eq 1 ]]; then
  if [[ -z "$1" ]]; then
    echo "VERSION must not be empty" >&2
    exit 1
  fi
  sed -i "s/^KUBE_PROMETHEUS_STACK_VERSION = \".*\"$/KUBE_PROMETHEUS_STACK_VERSION = \"$1\"/" "${BUILD}"
fi

version="$(sed -n 's/^KUBE_PROMETHEUS_STACK_VERSION = "\(.*\)"$/\1/p' "${BUILD}")"
if [[ -z "${version}" ]]; then
  echo "KUBE_PROMETHEUS_STACK_VERSION not found in ${BUILD}" >&2
  exit 1
fi

tmpdir="$(mktemp -d)"
trap 'rm -rf "${tmpdir}"' EXIT

helm pull kube-prometheus-stack \
  --repo https://prometheus-community.github.io/helm-charts \
  --version "${version}" \
  -d "${tmpdir}"

tgz="${tmpdir}/kube-prometheus-stack-${version}.tgz"
if [[ ! -f "${tgz}" ]]; then
  echo "Expected chart archive not found: ${tgz}" >&2
  exit 1
fi

extract_crd() {
  local crd="$1"
  tar -xzOf "${tgz}" "kube-prometheus-stack/charts/crds/crds/crd-${crd}.yaml" \
    | sed '1{/^# https:\/\/raw\.githubusercontent\.com\//d;}'
}

extract_crd probes > "${tmpdir}/00-crds.yaml"

{
  echo '{{ if eq .Values.app_management "true" }}'
  for crd in alertmanagerconfigs alertmanagers prometheuses prometheusrules podmonitors scrapeconfigs servicemonitors thanosrulers; do
    extract_crd "${crd}"
  done
  echo '{{ end }}'
} > "${tmpdir}/01-crds.yaml"

rm -f "${DIR}"/kube-prometheus-stack-*.tgz
mv "${tgz}" "${DIR}/kube-prometheus-stack-${version}.tgz"
mv "${tmpdir}/00-crds.yaml" "${DIR}/00-crds.yaml"
mv "${tmpdir}/01-crds.yaml" "${DIR}/01-crds.yaml"
