#!/bin/bash
#
# Copyright 2019 The Cloud Robotics Authors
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

{ # this ensures the entire script is downloaded #

set -o pipefail -o errexit

DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" && pwd )"
BUCKET_URI=${BUCKET_URI:-"https://storage.googleapis.com/cloud-robotics-releases"}
GCP_PROJECT_ID="$1"

function fetch_from_bucket {
  local uri="$1"
  if [[ "${uri}" == gs://* ]]; then
    gcloud storage cat "${uri}"
  else
    curl --silent --show-error --fail "${uri}"
  fi
}

if [[ -z "${GCP_PROJECT_ID}" || "${GCP_PROJECT_ID}" == -* ]]; then
  echo "Usage: $0 <project id> [<version-file>|<tarball>] [<command>] [deploy-args...]"
  echo "Supported commands:"
  echo "  --set-config    Updates the cloud config interactively."
  echo "  --set-oauth     Enables and configures OAuth interactively."
  echo "  --delete        Deletes Cloud Robotics from the cloud project."
  echo "  --terraform     Apply only terraform changes."
  echo "  --fast-push     Only deploy charts, skip terraform."
  echo "  (default)       Install the specified version."
  exit 1
fi

shift

TARGET="latest"
if [[ $# -gt 0 && -n "$1" && "$1" != -* ]]; then
  TARGET="$1"
  shift
fi

COMMAND=""
if [[ $# -gt 0 && "$1" =~ ^(--set-config|--set-oauth|--delete|--terraform|--fast-push)$ ]]; then
  COMMAND="$1"
  shift
fi

if [[ ! "${TARGET}" = *.tar.gz ]]; then
  echo "Downloading version file ${BUCKET_URI}/${TARGET}"
  TARGET=$( fetch_uri "${BUCKET_URI}/${TARGET}" )
fi

echo "Downloading tarball ${BUCKET_URI}/${TARGET}"
TMPDIR="$( mktemp -d )"
fetch_uri "${BUCKET_URI}/${TARGET}" | tar xz -C "${TMPDIR}"
cd ${TMPDIR}/cloud-robotics-core

# Pass xtrace on to subshells if set for this shell.
BASH=bash
if [[ $SHELLOPTS =~ xtrace ]] ; then
  BASH="bash -o xtrace"
fi

case "${COMMAND}" in
  --set-config)
    $BASH scripts/set-config.sh "${GCP_PROJECT_ID}" "$@"
    ;;
  --set-oauth)
    $BASH scripts/set-config.sh "${GCP_PROJECT_ID}" --edit-oauth "$@"
    ;;
  --fast-push)
    $BASH ./deploy.sh fast_push "${GCP_PROJECT_ID}" "$@"
    ;;
  --delete)
    $BASH ./deploy.sh delete "${GCP_PROJECT_ID}" "$@"
    ;;
  *)
    # We tag the setup-robot files with this information to be able to check if
    # cloud and robot-installations are in sync
    export TARGET
    $BASH scripts/set-config.sh "${GCP_PROJECT_ID}" --ensure-config
    if [[ "${COMMAND}" = "--terraform" ]]; then
      $BASH ./deploy.sh update_infra "${GCP_PROJECT_ID}" "$@"
    else
      $BASH ./deploy.sh create "${GCP_PROJECT_ID}" "$@"
    fi
    ;;
esac

cd ${DIR}
rm -rf ${TMPDIR}

} # this ensures the entire script is downloaded #
