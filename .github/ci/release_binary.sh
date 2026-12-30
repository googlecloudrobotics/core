#!/bin/bash

set -euo pipefail

DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" && pwd )"
# shellcheck source=ci/common.sh
source "${DIR}/common.sh"

gcloud auth configure-docker --quiet

# Set defaults used for the release, they can only be overriden when testing
# manually.
GCP_BUCKET=${GCP_BUCKET:-"cloud-robotics-releases"}
VERSION=${VERSION:-"0.1.0"}
SHA=$(git rev-parse --short "$FULL_SHA")
RELEASE_NAME="v$VERSION-$SHA"
# TAG is a global variable that is used in the container push rules.
export TAG="crc-${VERSION}-${SHA}"
LABELS=${LABELS:-"latest crc-${VERSION}/crc-${VERSION}+latest"}

# Get the last release. We only create a new release if the main branch has moved since
# as trying to re-create an existing release is an error.
output=$(curl --fail-with-body -sS \
  -H "Accept: application/vnd.github+json" \
  -H "Authorization: token $GITHUB_TOKEN" \
  https://api.github.com/repos/$REPO/releases/latest)
PREVIOUS_RELEASE_NAME="$(jq -r '.tag_name'   <<< $output)"

if [ "$RELEASE_NAME" = "$PREVIOUS_RELEASE_NAME" ]; then
    echo "Release $RELEASE_NAME already exists. Nothing more to do."
    exit 0
else
    echo "Previous release is $PREVIOUS_RELEASE_NAME"
fi

if curl --fail -sS -o /dev/null \
  -H "Accept: application/vnd.github+json" \
  -H "Authorization: token $GITHUB_TOKEN" \
  "https://api.github.com/repos/$REPO/releases/tags/$RELEASE_NAME"; then
    echo >&2 "Release $RELEASE_NAME already exists (latest is $PREVIOUS_RELEASE_NAME). Refusing to re-release an old commit."
    exit 1
fi

CLOUD_ROBOTICS_CONTAINER_REGISTRY="gcr.io/cloud-robotics-releases"
# DOCKER_TAG is a global variable that is used in release_binary.
DOCKER_TAG=${DOCKER_TAG:-"crc-${VERSION}-${SHA}"}
# BUILD_VERSION is used by `bazel --stamp` (workspace-status.sh) for both
# remote App CRs bundled in crc-binary and the Helm charts pushed to GAR.
export BUILD_VERSION="${VERSION}-g${SHA}"

release_binary "${GCP_BUCKET}" "crc-${VERSION}/crc-${VERSION}+${SHA}" ${LABELS}

# Push Helm charts (chart-assignment-controller and any remote-hosted app charts) to GAR.
# HELM_* are used by the push-chart scripts to auth to GAR.
echo "Pushing Helm charts to GAR..."
export HELM_REGISTRY_USERNAME="oauth2accesstoken"
export HELM_REGISTRY_PASSWORD=$(gcloud auth print-access-token)
bazel_ci run //src/app_charts:push-charts

# Generate release notes comparing against the previous release.
output=$(curl --fail-with-body -sS \
  -X POST \
  -H "Accept: application/vnd.github+json" \
  -H "Authorization: token $GITHUB_TOKEN" \
  https://api.github.com/repos/$REPO/releases/generate-notes \
  -d '{"tag_name":"'$RELEASE_NAME'","previous_tag_name":"'$PREVIOUS_RELEASE_NAME'"}')
# Code newlines as literal \n and escape double quotes to generate valid JSON.
BODY="$(jq -r '.body'   <<< $output | awk '{printf "%s\\n", $0}' | sed 's/"/\\"/g')"
echo "Generated release notes for $RELEASE_NAME"

# Create the release on GitHub.
curl --fail-with-body -sS \
  -X POST \
  -H "Accept: application/vnd.github+json" \
  -H "Authorization: token $GITHUB_TOKEN" \
  https://api.github.com/repos/$REPO/releases \
  --data-binary @- << EOF
{
  "tag_name": "$RELEASE_NAME",
  "name": "$RELEASE_NAME",
  "body": "$BODY"
}
EOF

# Record container image sizes in BigQuery (non-fatal so telemetry issues do not
# fail a completed release).
publish_release_size_metrics "${CLOUD_ROBOTICS_CONTAINER_REGISTRY}" "${DOCKER_TAG}" \
  || echo >&2 "Warning: Failed to publish release size metrics for ${DOCKER_TAG}"
