# VictoriaMetrics - Cloud Metrics (`victoriametrics-cloudmetrics`)

## Overview

`victoriametrics-cloudmetrics` is the metrics backend of a project. It separates scrape-time aggregation from stateless fan-out so every tier autoscales using native VictoriaMetrics Operator primitives with zero custom controllers:

* **`vmagent-vmc`**: scrapes cloud services, `kube-state-metrics`, node exporters, and the Kubernetes control plane. Scales horizontally via native `VMAgent` `spec.hpa` (`spec.shardCount`) and supports scrape-time relabeling (`inlineRelabelConfig`) and stream aggregation (`streamAggrConfig`). When combining `streamAggrConfig` with HPA or `shardCount > 1`, `-promscrape.cluster.shardByLabels` (e.g. `namespace,job`) is enforced so all pods of an aggregated service land on the exact same shard.
* **`vmagent-central`**: stateless, horizontally autoscaled fan-out tier (`VMAgent/central`, `ingestOnlyMode: true`, `statefulMode: false`, native `spec.hpa` scaling `2..10` shards + native `spec.podDisruptionBudget`). Receives:
  * robot vmagents (`vmagent-vmr`, from `victoriametrics-robotmetrics`) through `/victoriametrics-robotmetrics-write` (HTTPRoute `victoriametrics-cloudmetrics-write` + SecurityPolicy `victoriametrics-cloudmetrics-write-auth`);
  * `vmagent-vmc`;
  * in-cluster Prometheus remote write, at `http://vmagent-central.<namespace>.svc.cluster.local:8429/victoriametrics/cloud/vmagent-central/api/v1/write`.

  It stamps `project_id` (`-remoteWrite.label`) and fans out to `vminsert-vmc` (zstd VMProto) and every entry in `vmagentCentral.externalRemoteWrites` (e.g. central Grafana Mimir over IAP).
* **The single vmcluster** (`vminsert-vmc`, `vmstorage-vmc`, `vmselect-vmc`, with `dedup.minScrapeInterval: 1ms` defaulted whenever `replicationFactor > 1`) and **`vmalert-vmc`**, which evaluates all cloud and robot rules.

See the [architecture diagram](../README.md#unified-architecture-diagram) for the data flow.

---

### Cloud scraper (`vmagent` in `values-cloud.yaml`)

* `victoriametrics_cloudmetrics_remote_write_url`: overrides where `vmagent-vmc` writes. Empty (default) sends to `vmagent-central` when enabled, otherwise `vminsert-vmc`.
* `vmagent.spec.hpa`: enables native `VMAgent` shard autoscaling (`spec.shardCount`, mutually exclusive with static `vmagent.spec.shardCount`).
* `vmagent.spec.inlineRelabelConfig`: global relabeling (`-remoteWrite.relabelConfig`), applied after scrape-time `metric_relabel_configs` and before `streamAggrConfig`.
* `vmagent.spec.streamAggrConfig`: scrape-time stream aggregation (`keepInput` defaults to `true` unless set or `dropInput: true`; `ignoreOldSamples` defaults to `true`).
  * **Guardrail**: whenever `streamAggrConfig` (or any `streamAggr*` extraArg) is combined with `hpa` (`maxReplicas > 1`) or `shardCount > 1`, `vmagent.spec.extraArgs."promscrape.cluster.shardByLabels"` is required (e.g. `"namespace,job"`). Every label in `promscrape.cluster.shardByLabels` must be preserved by every stream aggregation rule (not dropped by `without`/`by`). Set `ignoreFirstIntervals: 1` and a conservative `hpa.behaviour.scaleDown.stabilizationWindowSeconds` (e.g. `1800`) to keep shard resize transitions clean.

### Central fan-out tier (`vmagentCentral` in `values-cloud.yaml`)

* `enabled` (default `true`). When `false`, `vmagent-central` is not deployed: `vmagent-vmc` and the robot write route send to `vminsert-vmc` directly.
* `hpa` (default native `VMAgent` `EmbeddedHPA`: `minReplicas: 2`, `maxReplicas: 10`, CPU 70%, `behaviour.scaleUp.stabilizationWindowSeconds: 0`, `scaleDown: 300`): scales `spec.shardCount` across stateless fan-out Deployments behind `Service/vmagent-central`. Set `hpa: null` to disable and use static `replicaCount`.
* `podDisruptionBudget` (default `minAvailable: 1`): passed directly to `VMAgent/central` `spec.podDisruptionBudget`.
* `rollingUpdate` (default `maxUnavailable: 0`, `maxSurge: "100%"` when `statefulMode: false`): zero-downtime fast rollouts.
* `statefulMode` (default `false`): stateless Deployments allow instant HPA scaling without PVC attach latency or orphaned PVCs (upstream scrapers maintain local disk buffers, while `vmagent-central` bounds its per-pod ephemeral queue via `remoteWrite.maxDiskUsagePerURL: "500MB"`). Set `statefulMode: true` with `statefulStorage` if durable per-pod queues are desired (e.g. single-replica mode).
* `inlineRelabelConfig`: global relabeling (`-remoteWrite.relabelConfig`) applied before writing to every destination.
* `streamAggrConfig`: **blocked by guardrail** whenever `vmagent-central` scales horizontally (`hpa` with `maxReplicas > 1` or static `replicaCount`/`shardCount > 1`), because K8s Service round-robin across push-receiving replicas splits series across instances. Only permitted in single-replica opt-out mode (`hpa: null`, `replicaCount: 1`); for horizontally scaled deployments, run `streamAggrConfig` on `vmagent-vmc` / `vmagent-vmr` with `-promscrape.cluster.shardByLabels`.
* `externalRemoteWrites`: any number of Prometheus remote-write compatible endpoints, written after `vminsert-vmc`. Each entry takes:
  * `url`;
  * `tenant`, sent as `X-Scope-OrgID`;
  * `headers`;
  * `bearerTokenFile`, rendered into the per-URL `-remoteWrite.bearerTokenFile` list;
  * `forcePromProto` / `forceVMProto` (set `forcePromProto: true` for Grafana Mimir);
  * `inlineUrlRelabelConfig` (has `%{POD_NAME}` available via injected Downward API `extraEnvs`) and optional single-replica `streamAggrConfig`;
  * `bearerTokenSecret`, `basicAuth`, `oauth2`, `tlsConfig`, and `sendTimeout`.
* `serviceAccount.annotations`: applied to `ServiceAccount/vmagent-central` (e.g., Workload Identity for Mimir IAP).
* `externalLabels`: rendered as `-remoteWrite.label` (`spec.remoteWriteSettings.label`), stamping labels like `project_id` on every forwarded series.
* UI at `<domain>/victoriametrics/cloud/vmagent-central/` (legacy `/victoriametrics/robots/vmagent` redirects here).

### VMCluster & VMAlert native autoscaling

* `vmcluster.spec.{vminsert,vmselect}.hpa` / `vpa` / `podDisruptionBudget`: passed directly to the `VMCluster` CR (when `hpa` is set, static `replicaCount` is omitted so `vm-operator` delegates scaling cleanly).
* `vmcluster.spec.vmstorage.vpa` / `podDisruptionBudget`: passed directly to the `VMCluster` CR (`vmstorage.hpa` is rejected because HPA scale-down on stateful TSDB StatefulSets orphans data on higher-ordinal PVCs).
* `vmalert.spec.{replicaCount,resources,vpa,podDisruptionBudget}`: passed directly to the `VMAlert` CR (`vmalert.spec.hpa` is rejected because the `VMAlert` CRD has no HPA field).
* Native `spec.vpa` requires `victoria-metrics-operator.operator.vpa_support: true` (enabled by default in the cloud `victoriametrics-operator` chart).

### Deduplication (`vmcluster`)

When `replicationFactor > 1`, `dedup.minScrapeInterval: "1ms"` is automatically defaulted on both `vmstorage` and `vmselect` (unless explicitly overridden in `vmcluster.spec.{vmstorage,vmselect}.extraArgs`).

---

## Configuration Data Flow

The configuration of this chart passes through two-phase template expansion (`victoriametrics-cloudmetrics-cloud.values.yaml` -> `helm_template` -> `cloud/victoriametrics-cloudmetrics-operator.yaml`). See the [App Chart Variable Substitution Guide](../../app_charts_variable_substitution.md).

### Accessing the Cloudmetrics UI

* **VMUI (Query Dashboard):** `https://<domain>/victoriametrics/cloud/select/0/vmui/`
* **Active Alerts Dashboard:** `https://<domain>/victoriametrics/cloud/vmalert/`
* **Cloud Scraper (`vmagent-vmc`):** `https://<domain>/victoriametrics/cloud/vmagent/`
* **Central Fan-out (`vmagent-central`):** `https://<domain>/victoriametrics/cloud/vmagent-central/`
