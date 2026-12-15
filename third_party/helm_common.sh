#!/bin/bash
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
#
# Shared helper for third_party/*/update.sh scripts that vendor a Helm chart
# .tgz (and optionally extract files such as CRDs from it).

_HELM_COMMON_TMPDIRS=()

_helm_common_cleanup() {
  local d
  for d in "${_HELM_COMMON_TMPDIRS[@]+"${_HELM_COMMON_TMPDIRS[@]}"}"; do
    rm -rf "${d}"
  done
}
trap _helm_common_cleanup EXIT

# Pulls a vendored Helm chart matching the version pinned in BUILD.bazel (or an
# explicit VERSION argument), optionally runs a post-pull hook to extract extra
# files (e.g. CRDs), and atomically replaces the vendored artifacts.
#
# Usage:
#   helm_update_chart \
#     --dir <chart_dir> \
#     --version-var <BUILD_VAR> \
#     --chart <chart_name> \
#     --repo <helm_repo_url> \
#     [--post-pull <hook_fn>] \
#     -- [VERSION]
#
# When --post-pull is given, <hook_fn> is invoked as:
#   <hook_fn> <downloaded_tgz_path> <staging_out_dir>
# Any files written into <staging_out_dir> are moved into <chart_dir> once the
# pull and hook succeed.
helm_update_chart() {
  local dir=""
  local version_var=""
  local chart=""
  local repo=""
  local post_pull=""

  while [[ $# -gt 0 ]]; do
    case "$1" in
      --dir)
        dir="$2"
        shift 2
        ;;
      --version-var)
        version_var="$2"
        shift 2
        ;;
      --chart)
        chart="$2"
        shift 2
        ;;
      --repo)
        repo="$2"
        shift 2
        ;;
      --post-pull)
        post_pull="$2"
        shift 2
        ;;
      --)
        shift
        break
        ;;
      *)
        echo "helm_update_chart: unknown option: $1" >&2
        return 1
        ;;
    esac
  done

  if [[ -z "${dir}" || -z "${version_var}" || -z "${chart}" || -z "${repo}" ]]; then
    echo "helm_update_chart: --dir, --version-var, --chart, and --repo are required" >&2
    return 1
  fi

  local build="${dir}/BUILD.bazel"
  local current_version
  current_version="$(sed -n "s/^${version_var} = \"\(.*\)\"\$/\1/p" "${build}")"
  if [[ -z "${current_version}" ]]; then
    echo "${version_var} not found in ${build}" >&2
    return 1
  fi

  local version="${current_version}"
  local update_build="false"
  if [[ $# -gt 1 ]]; then
    echo "Usage: $0 [VERSION]" >&2
    return 1
  elif [[ $# -eq 1 ]]; then
    if [[ -z "$1" ]]; then
      echo "VERSION must not be empty" >&2
      return 1
    fi
    version="$1"
    update_build="true"
  fi

  if [[ ! "${version}" =~ ^[A-Za-z0-9.+_-]+$ ]]; then
    echo "Invalid version: ${version}" >&2
    return 1
  fi

  local tmpdir
  tmpdir="$(mktemp -d)"
  _HELM_COMMON_TMPDIRS+=("${tmpdir}")

  local out_dir="${tmpdir}/out"
  mkdir -p "${out_dir}"

  helm pull "${chart}" \
    --repo "${repo}" \
    --version "${version}" \
    -d "${tmpdir}"

  local tgz="${tmpdir}/${chart}-${version}.tgz"
  if [[ ! -f "${tgz}" ]]; then
    echo "Expected chart archive not found: ${tgz}" >&2
    return 1
  fi

  if [[ -n "${post_pull}" ]]; then
    "${post_pull}" "${tgz}" "${out_dir}"
  fi

  if [[ "${update_build}" == "true" ]]; then
    sed -i "s/^${version_var} = \".*\"\$/${version_var} = \"${version}\"/" "${build}"
  fi

  rm -f "${dir}/${chart}"-*.tgz
  mv "${tgz}" "${dir}/${chart}-${version}.tgz"

  local out_files=()
  shopt -s nullglob
  out_files=("${out_dir}"/*)
  shopt -u nullglob
  if [[ ${#out_files[@]} -gt 0 ]]; then
    mv "${out_files[@]}" "${dir}/"
  fi
}
