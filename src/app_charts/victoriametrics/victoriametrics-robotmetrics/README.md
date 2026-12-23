# VictoriaMetrics - Robot Metrics (`victoriametrics-robotmetrics`)

## Overview

`victoriametrics-robotmetrics` is a **robot-only** app. It deploys `vmagent-vmr` on each robot (horizontally autoscalable via native `VMAgent` `spec.hpa` / `spec.shardCount`), plus `metrics-server` (`v1beta1.metrics.k8s.io` for HPA / `kubectl top`), `kube-state-metrics`, `prometheus-node-exporter` and `smartctl-exporter`.

`vmagent-vmr` scrapes every ServiceMonitor/PodMonitor on the robot, buffers on disk (`vmagent.max_disk_usage`), and remote-writes over TLS to the project's write route `/victoriametrics-robotmetrics-write`. That route, and everything behind it, belongs to [`victoriametrics-cloudmetrics`](../victoriametrics-cloudmetrics/README.md):

```mermaid
flowchart LR
    subgraph Robot[Robot - this chart]
        RA[vmagent-vmr] -->|Scrapes| RT[Robot local targets]
    end
    subgraph Cloud[Cloud - victoriametrics-cloudmetrics]
        ING[Write route - token-vendor auth] --> CEN[vmagent-central - ingest fan-out]
        CEN --> VMC[vmcluster vmc]
        CEN -.-> EXT[External remote-write endpoints, e.g. Mimir]
    end
    RA -->|TLS remoteWrite| ING
```

Robot metrics are queried in the cloudmetrics vmcluster, filtered by the `robot` label (e.g. `up{robot="my-robot"}`): `https://<domain>/victoriametrics/cloud/select/0/prometheus/vmui/`.

## Robot Values (`values-robot.yaml`, set under AppRollout `spec.robots[].values`)

* `vmagent.spec.remoteWrite` (or `victoriametrics_robotmetrics_remote_write_url`): the cloud write route, e.g. `https://www.endpoints.<project>.cloud.goog/victoriametrics-robotmetrics-write/api/v1/write`, plus the auth sidecars and volumes (`vmagent.spec.containers`, `initContainers`, `volumes`, `volumeMounts`).
* `vmagent.spec.inlineRelabelConfig`: baseline relabeling applied to everything the robot sends (`-remoteWrite.relabelConfig`).
* `vmagent.spec.streamAggrConfig`: optional intra-robot collector-side stream aggregation (`-remoteWrite.streamAggr.config`). Because `vm-operator` writes `externalLabels` (`prometheus`, `robot`, `cluster`, `project_id`) into `promscrape` `global.external_labels`, they are stamped *before* stream aggregation runs; rules must use `without:` or include `robot`, `cluster`, `project_id` (and `prometheus`) in `by:` so each robot keeps its identity without cross-robot collisions.
* `vmagent.spec.externalLabels`: `robot` and `cluster` are set from `robot.name`.
* Scrape selectors, `extraArgs`, `resources`, `hpa`, `podDisruptionBudget`, `nodeSelector`, `tolerations`, `prometheus-node-exporter.*`, and `metricsServer.*` (`enabled` defaults to `true`; `kubeletInsecureTls` defaults to `true` because robot kubelets use self-signed serving certs without `serverTLSBootstrap`). Because `metrics-server` registers the cluster-scoped `APIService/v1beta1.metrics.k8s.io`, set `metricsServer.enabled: false` during any overlap with legacy `prometheus-adapter` or an existing cluster metrics server.

The chart refuses to render:

* both `vmagent.spec.hpa` and `vmagent.spec.shardCount` together, or invalid replica/shard/HPA bounds;
* `vmagent.spec.podDisruptionBudget` on sharded or HPA-enabled `vmagent-vmr` when `replicaCount < 2` (per-shard PDBs leave `disruptionsAllowed=0`), or any PDB with `maxUnavailable: 0` / `"0%"` or integer `minAvailable >= replicaCount`;
* `vmagent.spec.streamAggrConfig` (or `streamAggr*` flags / per-`remoteWrite` / `additionalRemoteWrites` `streamAggrConfig`) with `replicaCount > 1`, or with sharding/HPA (`maxReplicas > 1` or `shardCount > 1`) unless `vmagent.spec.extraArgs["promscrape.cluster.shardByLabels"]` is set (e.g. `"job,namespace,node"`; aggregation rules must also keep shard-key labels in output).

## Build

```bash
bazel build src/app_charts/victoriametrics/victoriametrics-robotmetrics:victoriametrics-robotmetrics-chart.robot
```

The robot target uses the same two-phase rendering as the other VictoriaMetrics charts. See the [App Chart Variable Substitution Guide](../../app_charts_variable_substitution.md).
