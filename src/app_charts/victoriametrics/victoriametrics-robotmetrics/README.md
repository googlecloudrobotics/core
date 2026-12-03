# VictoriaMetrics - Robot Metrics (`victoriametrics-robotmetrics`)

## Overview

`victoriametrics-robotmetrics` is a **robot-only** app. It deploys a horizontally autoscalable `vmagent` scraper (`vmagent-vmr`) on each robot, plus `kube-state-metrics`, `prometheus-node-exporter`, and `smartctl-exporter`.

`vmagent-vmr` scrapes every `ServiceMonitor`/`PodMonitor` on the robot, buffers on disk (`vmagent.max_disk_usage`), and remote-writes zstd-compressed payloads over TLS to the project's single stable cloud write route `/victoriametrics-robotmetrics-write` (backed by stateless, HPA-autoscaled `vmagent-central` in [`victoriametrics-cloudmetrics`](../victoriametrics-cloudmetrics/README.md)):

```mermaid
flowchart LR
    subgraph Robot[Robot - this chart]
        RA["vmagent-vmr (VMAgent HPA 1..4 -> shardCount, shardByLabels)"] -->|Scrapes| RT[Robot local targets]
    end
    subgraph Cloud[Cloud - victoriametrics-cloudmetrics]
        ING[Write route - token-vendor auth] --> CEN["vmagent-central (stateless fan-out, VMAgent HPA 2..10)"]
        CEN --> VMC[vmcluster vmc]
        CEN -.-> EXT["External remote-write (e.g. Mimir)"]
    end
    RA -->|TLS zstd remoteWrite| ING
```

`vmagent-vmr` autoscales via native `VMAgent` `spec.hpa` (`spec.shardCount`). Because `vmagent` `v1.146.0+` supports `-promscrape.cluster.shardByLabels` (e.g. `namespace,job`), optional scrape-time `streamAggrConfig` can run safely on autoscaled robot scrapers as long as every label in `promscrape.cluster.shardByLabels` is preserved by the aggregation rules.

Robot metrics are queried in the cloudmetrics `vmcluster`, filtered by the `robot` label (e.g. `up{robot="my-robot"}`): `https://<domain>/victoriametrics/cloud/select/0/prometheus/vmui/`.

## Robot Values (`values-robot.yaml`, set under AppRollout `spec.robots[].values`)

* `vmagent.spec.hpa`: native `VMAgent` HPA (`EmbeddedHPA`) that scales `spec.shardCount` across local scrape targets without duplicate scrapes (mutually exclusive with static `vmagent.spec.shardCount`).
* `vmagent.spec.shardCount` / `vmagent.spec.replicaCount` / `vmagent.spec.podDisruptionBudget`: optional explicit scaling and disruption settings.
* `vmagent.spec.remoteWrite` (or `victoriametrics_robotmetrics_remote_write_url`): the cloud write route, e.g. `https://www.endpoints.<project>.cloud.goog/victoriametrics-robotmetrics-write/api/v1/write`, plus the auth sidecars and volumes (`vmagent.spec.containers`, `initContainers`, `volumes`, `volumeMounts`).
* `vmagent.spec.inlineRelabelConfig`: baseline relabeling applied to everything the robot sends (`-remoteWrite.relabelConfig`).
* `vmagent.spec.streamAggrConfig`: optional scrape-time stream aggregation (`keepInput` defaults to `true` unless set or `dropInput: true`; `ignoreOldSamples` defaults to `true`). Requires `vmagent.spec.extraArgs."promscrape.cluster.shardByLabels"` whenever combined with `hpa` (`maxReplicas > 1`) or `shardCount > 1`.
* `vmagent.spec.externalLabels`: `robot` and `cluster` are set from `robot.name`.
* Scrape selectors, `extraArgs`, `resources`, `nodeSelector`, `tolerations`, and `prometheus-node-exporter.*`.

The chart refuses to render:

* both `vmagent.spec.hpa` and `vmagent.spec.shardCount` together, or counts `< 1`;
* stream aggregation (`vmagent.spec.streamAggrConfig`, `streamAggr*` extraArgs, or per-URL `streamAggrConfig`) combined with sharding or HPA (`maxReplicas > 1` / `shardCount > 1`) without `vmagent.spec.extraArgs."promscrape.cluster.shardByLabels"`.

## Build & Test

```bash
bazel build //src/app_charts/victoriametrics/victoriametrics-robotmetrics/...
bazel test //src/app_charts/victoriametrics/victoriametrics-robotmetrics:render_test
```

The robot target uses the same two-phase rendering as the other VictoriaMetrics charts. See the [App Chart Variable Substitution Guide](../../app_charts_variable_substitution.md).
