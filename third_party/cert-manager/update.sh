#!/bin/bash
# Fetches the cert-manager chart for the version in BUILD.bazel, replacing the
# previously vendored chart.
#
# Usage: third_party/cert-manager/update.sh [VERSION]
#
# If VERSION is given, CERT_MANAGER_VERSION in BUILD.bazel is updated first.
# Renovate updates BUILD.bazel itself and then runs this script without
# arguments, see .github/ci/renovate-config.js.

set -euo pipefail

DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=third_party/helm_common.sh
source "${DIR}/../helm_common.sh"

helm_update_chart \
  --dir "${DIR}" \
  --version-var CERT_MANAGER_VERSION \
  --chart cert-manager \
  --repo https://charts.jetstack.io \
  -- "$@"
