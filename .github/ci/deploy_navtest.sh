#!/bin/bash

DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" && pwd )"
source "${DIR}/common.sh"
# shellcheck source=/dev/null
source <(gcloud storage cat "gs://robco-navtest-cloud-robotics-config/config.sh")

# TODO(skopecki) These variables should be declared in the run-install.sh and removed from this script.
export BUCKET_URI="gs://robco-ci-binary-builds"
export SOURCE_CONTAINER_REGISTRY="gcr.io/robco-team"

# Deploy the binary release that was pushed by the last successful integration test.
gcloud storage cat "${BUCKET_URI}/run-install.sh" \
    | bash -x -s -- ${GCP_PROJECT_ID}

