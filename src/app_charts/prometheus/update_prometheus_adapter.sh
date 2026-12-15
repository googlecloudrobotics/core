#!/bin/bash
# Downloads upstream kubernetes-sigs/prometheus-adapter manifests and renders
# them into robot/prometheus-adapter.yaml.
#
# Usage: src/app_charts/prometheus/update_prometheus_adapter.sh [VERSION]
#
# If VERSION is given (e.g. v0.12.0), PROMETHEUS_ADAPTER_VERSION below is
# updated on success. Renovate updates PROMETHEUS_ADAPTER_VERSION itself and
# then runs this script without arguments, see .github/ci/renovate-config.js.

set -euo pipefail

DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SCRIPT="${DIR}/$(basename "${BASH_SOURCE[0]}")"
OUT="${DIR}/robot/prometheus-adapter.yaml"

# Updated by Renovate (see .github/ci/renovate-config.js). To update manually, run:
#   src/app_charts/prometheus/update_prometheus_adapter.sh <version>
PROMETHEUS_ADAPTER_VERSION="v0.12.0"

version="${PROMETHEUS_ADAPTER_VERSION}"
update_script="false"
if [[ $# -gt 1 ]]; then
  echo "Usage: $0 [VERSION]" >&2
  exit 1
elif [[ $# -eq 1 ]]; then
  if [[ -z "$1" ]]; then
    echo "VERSION must not be empty" >&2
    exit 1
  fi
  version="$1"
  update_script="true"
fi

if [[ ! "${version}" =~ ^v[A-Za-z0-9.+_-]+$ ]]; then
  echo "Invalid version (expected tag like v0.12.0): ${version}" >&2
  exit 1
fi

tmpdir="$(mktemp -d)"
trap 'rm -rf "${tmpdir}"' EXIT

curl -fsSL \
  "https://github.com/kubernetes-sigs/prometheus-adapter/archive/refs/tags/${version}.tar.gz" \
  | tar -xz -C "${tmpdir}"

manifests_dir="${tmpdir}/prometheus-adapter-${version#v}/deploy/manifests"
if [[ ! -d "${manifests_dir}" ]]; then
  echo "Expected manifests directory not found: ${manifests_dir}" >&2
  exit 1
fi

export LC_ALL=C
shopt -s nullglob
manifest_files=("${manifests_dir}"/*.yaml)
shopt -u nullglob
if [[ ${#manifest_files[@]} -eq 0 ]]; then
  echo "No YAML manifests found in ${manifests_dir}" >&2
  exit 1
fi

tmpfile="${tmpdir}/prometheus-adapter.yaml"
awk 'FNR==1 && NR>1 {print "---"}{print}' "${manifest_files[@]}" > "${tmpfile}"
sed -i 's#replicas: 2#replicas: 1#g' "${tmpfile}"
sed -i 's#namespace: monitoring#namespace: {{ .Release.Namespace }}#g' "${tmpfile}"
sed -i 's#https://prometheus.monitoring.svc#http://kube-prometheus.{{ .Release.Namespace }}.svc#g' "${tmpfile}"

if [[ "${update_script}" == "true" ]]; then
  sed -i "s/^PROMETHEUS_ADAPTER_VERSION=\".*\"\$/PROMETHEUS_ADAPTER_VERSION=\"${version}\"/" "${SCRIPT}"
fi

mv "${tmpfile}" "${OUT}"
