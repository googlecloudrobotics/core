# VictoriaMetrics - Cloud Metrics (`victoriametrics-cloudmetrics`)

## Overview

`victoriametrics-cloudmetrics` is the metrics backend of a project. By default it deploys VictoriaMetrics' recommended two-layer cloud `vmagent` topology for horizontally scalable stream aggregation (`https://docs.victoriametrics.com/victoriametrics/stream-aggregation/#scaling-aggregation-horizontally`), with zero custom controllers:

* **`vmagent-vmc`**: scrapes cloud services, `kube-state-metrics`, node exporters, and the Kubernetes control plane. Supports native `VMAgent` `spec.hpa` (scaling `spec.shardCount`) or static `shardCount`/`replicaCount`.
* **`vmagent-router`**: stateless, HPA-autoscaled routing tier (`Deployment/vmagent-router`, `minReplicas: 2..10`). Receives:
  * robot vmagents (`vmagent-vmr`, from `victoriametrics-robotmetrics`) through `/victoriametrics-robotmetrics-write` (HTTPRoute `victoriametrics-cloudmetrics-write` + SecurityPolicy `victoriametrics-cloudmetrics-write-auth`);
  * `vmagent-vmc`;
  * in-cluster Prometheus remote write, at `http://vmagent-router.<namespace>.svc.cluster.local:8429/victoriametrics/cloud/vmagent-router/api/v1/write`.

  It runs optional pre-sharding relabeling (`vmagentRouter.inlineRelabelConfig`) and deterministically routes series over zstd VMProto directly to per-pod headless StatefulSet DNS (`vmagent-central-a-<i>`, and `vmagent-central-b-<i>` when `haReplicas: 2`).
* **`vmagent-central-a` & `vmagent-central-b`**: stateful stream-aggregation tier (`statefulMode: true`, headless Services `vmagent-central-{a,b}-headless`, shared ServiceAccount `vmagent-central`). Scales vertically via optional `VerticalPodAutoscaler` (`vmagentCentral.vpa`) and horizontally via declarative `vmagentCentral.shards`. Applies stream aggregation with `ignoreOldSamples: true` by default and writes to `vminsert-vmc` and every entry in `vmagentCentral.externalRemoteWrites`.
* **The single vmcluster** (`vminsert-vmc`, `vmstorage-vmc`, `vmselect-vmc` with `dedup.minScrapeInterval: 1ms` enabled by default) and **`vmalert-vmc`**, which evaluates all cloud and robot rules.

See the [architecture diagram](../README.md#unified-architecture-diagram) for the data flow.

---

### Cloud routing tier (`vmagentRouter` in `values-cloud.yaml`)

* `enabled` (default `true`). When `false`, reverts to a single non-sharded `VMAgent/central` replica (requires `vmagentCentral.haReplicas: 1`, `shards: 1`).
* `shardByLabels` (default `[__name__, job, namespace, robot, backend]`): labels used to deterministically shard series when `vmagentCentral.shards > 1` (maps to `-remoteWrite.shardByURL.labels` with consistent hashing when `haReplicas: 1`, or `hashmod` sourceLabels for disjoint HA shard pairs when `haReplicas: 2`). **Every label listed here must be retained (not dropped by `by`/`without`) by every stream aggregation rule on `vmagent-central`.**
* `shardByIgnoreLabels` (default `[]`, mutually exclusive with `shardByLabels` — set `shardByLabels: []` when using this): supported with `haReplicas: 1` and maps to `-remoteWrite.shardByURL.ignoreLabels` (must be a superset of all `without` labels in `streamAggrConfig`).
* `inlineRelabelConfig`: relabeling applied on `vmagent-router` **before** sharding (for example, copying ephemeral `vmp-xxxx-yyyy` worker IDs into `backend_worker` and normalizing `backend` to `vmp-xxxx` so all workers of a pool land on the same shard while preserving monotonic counter tracking).
* `rollingUpdate` (default `maxUnavailable: 0`, `maxSurge: "100%"`): rolls all router pods in a single fast wave with zero dropped ingress capacity whenever `vmagentCentral.shards` changes.
* `autoscaling` (default `enabled: true`, `minReplicas: 2`, `maxReplicas: 10`, CPU 70%, `scaleDown.stabilizationWindowSeconds: 300`): attaches `HorizontalPodAutoscaler/vmagent-router` targeting `Deployment/vmagent-router` (and omits `spec.replicaCount` on `VMAgent/router` so the operator does not fight the HPA).
* UI at `<domain>/victoriametrics/cloud/vmagent-router/`.

### Sharded central aggregation tier (`vmagentCentral` in `values-cloud.yaml`)

* `enabled` (default `true`). When `false`, neither `vmagent-router` nor `vmagent-central` is deployed: `vmagent-vmc` and the robot write route send to `vminsert-vmc` directly.
* `haReplicas` (default `2`, allowed `1` or `2`): number of disjoint HA legs per shard (`central-a` and `central-b`). Running disjoint HA pairs eliminates SPOFs, allows zero-downtime VPA resizing under `PodDisruptionBudget`, and lets **both** VictoriaMetrics (`-dedup.minScrapeInterval`) and Grafana Mimir HA tracker (`ha_cluster_label` per shard) deduplicate cleanly at any shard count. With `haReplicas: 1` and `shards > 1`, `vmagent-router` uses VictoriaMetrics' native consistent-hash `-remoteWrite.shardByURL` flags.
* `shards` (default `1`): declarative horizontal shard count (`total aggregator pods = shards × haReplicas`). Bump `shards` in values to scale horizontally; Helm updates the central StatefulSet(s) and `VMAgent/router`'s per-pod remote-write URLs together without any custom controller.
* `vpa` (default `enabled: false`): optional `VerticalPodAutoscaler` (`autoscaling.k8s.io/v1`) targeting `StatefulSet/vmagent-central-{a,b}` (or `vmagent-central` in single-replica mode). Scales only the `vmagent` container (`containerName: "*"` is set to `mode: "Off"` so sidecars like `prometheus-iap-auth` are untouched) with zero hash-ring churn and zero router restarts. Enable on clusters with the VPA CRD (e.g. GKE).
* `inlineRelabelConfig`: global relabeling (`-remoteWrite.relabelConfig`), applied before writing to **every** destination.
* `streamAggrConfig`: global stream aggregation, applied before writing to **every** destination, including `vminsert-vmc`.
  * Defaults `keepInput: true` unless set explicitly or `dropInput: true`.
  * Defaults `ignoreOldSamples: true` unless set explicitly to `false` (protects against IPC reconnection-storm WAL replay phantom spikes).
* `externalRemoteWrites`: any number of Prometheus remote-write compatible endpoints, written after `vminsert-vmc`. Each entry takes:
  * `url`;
  * `tenant`, sent as `X-Scope-OrgID`;
  * `headers`;
  * `bearerTokenFile`, rendered into the per-URL `-remoteWrite.bearerTokenFile` list;
  * `forcePromProto` / `forceVMProto` (set `forcePromProto: true` for Grafana Mimir);
  * `inlineUrlRelabelConfig` (has `%{POD_NAME}` available via injected Downward API `extraEnvs`) and `streamAggrConfig` (defaults `ignoreOldSamples: true`);
  * `bearerTokenSecret`, `basicAuth`, `oauth2`, `tlsConfig`, and `sendTimeout`.
* `serviceAccount.annotations`: applied to the shared `vmagent-central` ServiceAccount used by both `central-a` and `central-b` (e.g., for Workload Identity).
* `externalLabels`: rendered as `-remoteWrite.label` (`spec.remoteWriteSettings.label`).
* `statefulMode` (must remain `true` when `vmagentRouter.enabled: true`), `terminationGracePeriodSeconds` (default `60`), optional `persistentVolumeClaimRetentionPolicy`, and `statefulStorage`: persistent queues per destination (`maxDiskUsagePerURL x (1 + len(externalRemoteWrites))`).
* UI at `<domain>/victoriametrics/cloud/vmagent-central/` (served via `Service/vmagent-central`; write traffic never uses this ClusterIP Service).

### vmagent-vmc remote write target & autoscaling

* `victoriametrics_cloudmetrics_remote_write_url` overrides where `vmagent-vmc` writes. Empty (default) means `vmagent-router` when enabled, else `vmagent-central`, otherwise `vminsert-vmc`.
* `vmagent.spec.hpa` enables native `VMAgent` shard autoscaling on `vmagent-vmc` (mutually exclusive with static `vmagent.spec.shardCount`).

### Deduplication (`vmcluster`)

When `vmagentRouter.enabled: true` and `vmagentCentral.haReplicas > 1`, `dedup.minScrapeInterval: "1ms"` is automatically defaulted on both `vmstorage` and `vmselect` (unless explicitly overridden in `vmcluster.spec.{vmstorage,vmselect}.extraArgs`) to deduplicate identical-timestamp samples from both HA aggregator legs and `vmstorage` replication.

### Sizing & Resizing Behavior

* **Automatic scaling**: `vmagent-vmc` and `vmagent-vmr` scale horizontally via native `VMAgent` `spec.hpa` (`shardCount`); `vmagent-router` scales horizontally via `HorizontalPodAutoscaler`; `vmagent-central` scales vertically via `VerticalPodAutoscaler` (`vmagentCentral.vpa`) with zero hash-ring changes.
* **Horizontal aggregator scaling**: when a project approaches single-pod vertical headroom on `vmagent-central`, bump `vmagentCentral.shards` declaratively in values (`1 -> 2 -> 4 ...`). Changing `shards` causes a single-window aggregation reset for series that move shards (minimized by consistent hashing under `haReplicas: 1` and single-wave router rollout `maxSurge: 100%`).
* Size `vmcluster.spec.vmstorage` storage for combined robot + cloud ingestion rate times `retentionPeriod`.

### Upgrading from single-replica `vmagent-central`

* Robot write URL (`/victoriametrics-robotmetrics-write`) is unchanged — **zero robot reconfiguration required**.
* Update in-cluster Prometheus `remoteWrite` from `vmagent-central` to `http://vmagent-router.<namespace>.svc.cluster.local:8429/victoriametrics/cloud/vmagent-router/api/v1/write`.
* When migrating a project's Mimir push from Cloud Prometheus to `vmagent-central`, apply the Mimir `runtimeConfig.overrides.<project>.ha_cluster_label: vmagent_ha_cluster` and `vmagent_ha_cluster` `labeldrop` first, ensure Workload Identity grants `app-victoriametrics-cloudmetrics/vmagent-central` access to `central-prometheus-iap-caller`, then roll out `victoriametrics-cloudmetrics` and `prometheus`.

---

## Configuration Data Flow

The configuration of this chart passes through two-phase template expansion (`victoriametrics-cloudmetrics-cloud.values.yaml` -> `helm_template` -> `cloud/victoriametrics-cloudmetrics-operator.yaml`). See the [App Chart Variable Substitution Guide](../../app_charts_variable_substitution.md).

### Accessing the Cloudmetrics UI

* **VMUI (Query Dashboard):** `https://<domain>/victoriametrics/cloud/select/0/vmui/`
* **Active Alerts Dashboard:** `https://<domain>/victoriametrics/cloud/vmalert/`
* **Cloud Scraper (`vmagent-vmc`):** `https://<domain>/victoriametrics/cloud/vmagent/`
* **Cloud Router (`vmagent-router`):** `https://<domain>/victoriametrics/cloud/vmagent-router/`
* **Central Aggregator (`vmagent-central`):** `https://<domain>/victoriametrics/cloud/vmagent-central/`
