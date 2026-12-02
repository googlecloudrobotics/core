# VictoriaMetrics - Robot Metrics (`victoriametrics-robotmetrics`)

## Overview

`victoriametrics-robotmetrics` is a **robot-only** app. It deploys a stateless, horizontally autoscalable `vmagent` scraper (`vmagent-vmr`) on each robot, plus `kube-state-metrics`, `prometheus-node-exporter`, and `smartctl-exporter`.

`vmagent-vmr` scrapes every `ServiceMonitor`/`PodMonitor` on the robot, buffers on disk (`vmagent.max_disk_usage`), and remote-writes zstd-compressed payloads over TLS to the project's single stable cloud write route `/victoriametrics-robotmetrics-write` (backed by `vmagent-router` in [`victoriametrics-cloudmetrics`](../victoriametrics-cloudmetrics/README.md)):

```mermaid
flowchart LR
    subgraph Robot[Robot - this chart]
        RA["vmagent-vmr (stateless, VMAgent HPA -> shardCount)"] -->|Scrapes| RT[Robot local targets]
    end
    subgraph Cloud[Cloud - victoriametrics-cloudmetrics]
        ING[Write route - token-vendor auth] --> RTR["vmagent-router (HPA)"]
        RTR -->|"shard i -> HA pair"| CEN["vmagent-central-{a,b} (VPA + stream aggregation)"]
        CEN --> VMC[vmcluster vmc]
        CEN -.-> EXT["External remote-write (e.g. Mimir)"]
    end
    RA -->|TLS zstd remoteWrite| ING
```

Because all stream aggregation is centralized in the cloud, `vmagent-vmr` carries **zero sharding or aggregation state** and can autoscale freely via `VMAgent` `spec.hpa` (`spec.shardCount`) while resizing the cloud aggregator fleet never requires reconfiguring robots.

Robot metrics are queried in the cloudmetrics `vmcluster`, filtered by the `robot` label (e.g. `up{robot="my-robot"}`): `https://<domain>/victoriametrics/cloud/select/0/prometheus/vmui/`.

## Robot Values (`values-robot.yaml`, set under AppRollout `spec.robots[].values`)

* `vmagent.spec.hpa`: native `VMAgent` HPA (`EmbeddedHPA`) that scales `spec.shardCount` across local scrape targets without duplicate scrapes (mutually exclusive with static `vmagent.spec.shardCount`).
* `vmagent.spec.shardCount` / `vmagent.spec.replicaCount` / `vmagent.spec.podDisruptionBudget`: optional explicit scaling and disruption settings.
* `vmagent.spec.remoteWrite` (or `victoriametrics_robotmetrics_remote_write_url`): the cloud write route, e.g. `https://www.endpoints.<project>.cloud.goog/victoriametrics-robotmetrics-write/api/v1/write`, plus the auth sidecars and volumes (`vmagent.spec.containers`, `initContainers`, `volumes`, `volumeMounts`).
* `vmagent.spec.inlineRelabelConfig`: baseline relabeling applied to everything the robot sends (`-remoteWrite.relabelConfig`).
* `vmagent.spec.externalLabels`: `robot` and `cluster` are set from `robot.name`.
* Scrape selectors, `extraArgs`, `resources`, `nodeSelector`, `tolerations`, and `prometheus-node-exporter.*`.

The chart refuses to render:

* both `vmagent.spec.hpa` and `vmagent.spec.shardCount` together, or counts `< 1`;
* stream aggregation on the robot (`vmagent.spec.streamAggrConfig`, `streamAggr*` extraArgs, or `streamAggrConfig` on any `vmagent.spec.remoteWrite[]` / `vmagent.additionalRemoteWrites[]` entry). Stream aggregation runs exclusively on `vmagent-central` in the cloud.

## Build & Test

```bash
bazel build //src/app_charts/victoriametrics/victoriametrics-robotmetrics/...
bazel test //src/app_charts/victoriametrics/victoriametrics-robotmetrics:render_test
```

The robot target uses the same two-phase rendering as the other VictoriaMetrics charts. See the [App Chart Variable Substitution Guide](../../app_charts_variable_substitution.md).
