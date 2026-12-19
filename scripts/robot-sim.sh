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

# Manage simulated robots
#
# Simulated robots are implemented as a separate cluster, running the same
# components like a physical robot in addition to the robot simulator.

DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" && pwd )"
source "${DIR}/common.sh"
source "${DIR}/include-config.sh"

set -o pipefail -o errexit

function set_defaults {
  local GCP_PROJECT_ID="$1"
  include_config "${GCP_PROJECT_ID}"

  if [[ -z "${ROBOT_LABELS}" ]]; then
    ROBOT_LABELS="simulated=true"
  fi
}

CLEANUP_KUBE_CONTEXT=""

function cleanup_setup_robot_rbac {
  if [[ -n "${CLEANUP_KUBE_CONTEXT}" ]]; then
    local ctx="${CLEANUP_KUBE_CONTEXT}"
    CLEANUP_KUBE_CONTEXT=""
    kubectl --context="${ctx}" delete clusterrolebinding \
      robot-sim-setup-robot --ignore-not-found >/dev/null 2>&1 || true
  fi
}

function configure_rbac {
  local KUBE_CONTEXT="$1"

  # On-prem robots configure their own RBAC, whereas a GKE simulated robot
  # created with --no-enable-legacy-authorization starts without RBAC bindings
  # for workloads that run under the default ServiceAccount (cr-syncer,
  # metadata-server, and kubernetes-relay-client).
  kubectl --context="${KUBE_CONTEXT}" apply -f - <<'EOF'
apiVersion: rbac.authorization.k8s.io/v1
kind: ClusterRole
metadata:
  name: robot-sim-cr-syncer
rules:
- apiGroups:
  - apiextensions.k8s.io
  resources:
  - customresourcedefinitions
  verbs:
  - get
  - list
  - watch
- apiGroups:
  - registry.cloudrobotics.com
  resources:
  - robots
  - robots/status
  - robottypes
  verbs:
  - get
  - list
  - watch
  - create
  - update
  - delete
- apiGroups:
  - apps.cloudrobotics.com
  resources:
  - chartassignments
  - chartassignments/status
  verbs:
  - get
  - list
  - watch
  - create
  - update
  - delete
- apiGroups:
  - mission.cloudrobotics.com
  resources:
  - missions
  - missions/status
  verbs:
  - get
  - list
  - watch
  - create
  - update
  - delete
- apiGroups:
  - ""
  resources:
  - namespaces
  verbs:
  - list
- apiGroups:
  - ""
  resources:
  - pods
  verbs:
  - get
  - list
---
apiVersion: rbac.authorization.k8s.io/v1
kind: ClusterRoleBinding
metadata:
  name: robot-sim-cr-syncer
roleRef:
  apiGroup: rbac.authorization.k8s.io
  kind: ClusterRole
  name: robot-sim-cr-syncer
subjects:
- kind: ServiceAccount
  name: default
  namespace: default
---
# kubernetes-relay-client proxies authenticated kubectl requests from the cloud
# to the simulated robot API server using its own ServiceAccount token.
apiVersion: rbac.authorization.k8s.io/v1
kind: ClusterRoleBinding
metadata:
  name: robot-sim-k8s-relay
roleRef:
  apiGroup: rbac.authorization.k8s.io
  kind: ClusterRole
  name: cluster-admin
subjects:
- kind: ServiceAccount
  name: default
  namespace: app-k8s-relay
EOF
}

function configure_critical_pods_quota {
  local KUBE_CONTEXT="$1"

  # GKE enforces LimitPriorityClassConsumptionByDefault, blocking
  # system-cluster-critical pods (such as metadata-server) outside kube-system
  # unless the namespace has a ResourceQuota covering critical PriorityClasses.
  kubectl --context="${KUBE_CONTEXT}" apply -f - <<'EOF'
apiVersion: v1
kind: ResourceQuota
metadata:
  name: robot-sim-critical-pods
  namespace: default
spec:
  hard:
    pods: "10"
  scopeSelector:
    matchExpressions:
    - operator: In
      scopeName: PriorityClass
      values:
      - system-node-critical
      - system-cluster-critical
EOF
}

function create {
  local GCP_PROJECT_ID="$1"
  local ROBOT_NAME="$2"
  local ROBOT_TYPE="${3:-mir-100}"

  set_defaults "${GCP_PROJECT_ID}"

  local GKE_SIM_CONTEXT="gke_${GCP_PROJECT_ID}_${GCP_ZONE}_${ROBOT_NAME}"

  # Create cloud cluster for robot simulation unless already exists.
  # To more accurately simulate a robot cluster, this uses the
  # robot-service@ service account instead of enabling Workload Identity, as we
  # don't have any on-prem/robot equivalent to that.
  gcloud >/dev/null 2>&1 container clusters describe "${ROBOT_NAME}" \
    --zone=${GCP_ZONE} --project=${GCP_PROJECT_ID} || \
  gcloud container clusters create "${ROBOT_NAME}" \
    --no-enable-legacy-authorization \
    --machine-type="e2-standard-2" \
    --num-nodes=1 \
    --max-nodes=2 \
    --enable-ip-alias \
    --no-issue-client-certificate \
    --no-enable-basic-auth \
    --metadata disable-legacy-endpoints=true \
    --scopes gke-default,cloud-platform \
    --service-account "robot-service@${GCP_PROJECT_ID}.iam.gserviceaccount.com" \
    --zone=${GCP_ZONE} \
    --project=${GCP_PROJECT_ID}

  gke_get_credentials "${GCP_PROJECT_ID}" "${ROBOT_NAME}" "${GCP_REGION}" "${GCP_ZONE}"

  configure_rbac "${GKE_SIM_CONTEXT}"
  configure_critical_pods_quota "${GKE_SIM_CONTEXT}"

  # Grant default:default temporary cluster-admin only while setup_robot.sh
  # bootstraps the cluster via synk, then remove the binding on exit.
  CLEANUP_KUBE_CONTEXT="${GKE_SIM_CONTEXT}"
  trap cleanup_setup_robot_rbac EXIT
  kubectl --context="${GKE_SIM_CONTEXT}" apply -f - <<'EOF'
apiVersion: rbac.authorization.k8s.io/v1
kind: ClusterRoleBinding
metadata:
  name: robot-sim-setup-robot
roleRef:
  apiGroup: rbac.authorization.k8s.io
  kind: ClusterRole
  name: cluster-admin
subjects:
- kind: ServiceAccount
  name: default
  namespace: default
EOF

  POD_CIDR=$(gcloud container clusters describe "${ROBOT_NAME}" \
    --project=${GCP_PROJECT_ID} \
    --zone=${GCP_ZONE} \
    | grep podIpv4CidrBlock | awk '{print $2;}')

  # shellcheck disable=2097 disable=2098
  KUBE_CONTEXT=${GKE_SIM_CONTEXT} \
  HOST_HOSTNAME="nic0.${ROBOT_NAME}${GCP_ZONE}.c.${GCP_PROJECT_ID}.internal.gcpnode.com" \
  ACCESS_TOKEN=$(gcloud auth application-default print-access-token) \
    $DIR/../src/bootstrap/robot/setup_robot.sh \
    ${ROBOT_NAME} \
    --project ${GCP_PROJECT_ID} \
    --robot-type "${ROBOT_TYPE}" \
    --fluentbit=false \
    --running-on-gke=true \
    --pod-cidr "${POD_CIDR}" \
    --labels "${ROBOT_LABELS}"

  cleanup_setup_robot_rbac
}

function delete {
  local GCP_PROJECT_ID="$1"
  local ROBOT_NAME="$2"

  set_defaults "${GCP_PROJECT_ID}"

  kubectl --context=${CLOUD_ROBOTICS_CTX} delete robots.registry.cloudrobotics.com "${ROBOT_NAME}" || true
  gcloud container clusters delete "${ROBOT_NAME}" \
    --zone=${GCP_ZONE} --project=${GCP_PROJECT_ID}
}

# Alias for create.
function update {
  create "$@"
}

# main

if [[ "$#" -lt 3 ]]; then
  die "Usage: $0 {create|delete|update} <project-id> <robot-name> [<robot-type>]"
fi

# call arguments verbatim:
"$@"
