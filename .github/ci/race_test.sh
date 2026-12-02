#!/bin/bash
#
# Runs Go tests with the race detector enabled on a GitHub Actions runner.

DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" && pwd )"

# shellcheck source=ci/common.sh
source "${DIR}/common.sh"

echo "Timestamp: race test started"
bazel_ci test \
  --config=race \
  --test_arg=-test.shuffle=on \
  --test_output=errors \
  //src/go/...
echo "Timestamp: race test done"
