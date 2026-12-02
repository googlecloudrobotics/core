# VictoriaMetrics Telemetry Architecture

## Overview

VictoriaMetrics in this repository collects both edge robot telemetry and internal cloud infrastructure telemetry into a single per-project backend using VictoriaMetrics' recommended two-layer `vmagent` sharding topology for horizontal stream aggregation (`https://docs.victoriametrics.com/victoriametrics/stream-aggregation/#scaling-aggregation-horizontally`):

1. **Stateless, autoscalable scrapers**:
   * **`victoriametrics-robotmetrics`** (edge, per robot): deploys `vmagent-vmr`, which scrapes local robot targets and pushes zstd-compressed payloads over TLS to the project's single stable cloud write endpoint (`/victoriametrics-robotmetrics-write`). Supports horizontal autoscaling via native `VMAgent` `spec.hpa` (`spec.shardCount`) with zero stream aggregation state on the IPC.
   * **`vmagent-vmc`** (cloud, in `victoriametrics-cloudmetrics`): scrapes cloud services, `kube-state-metrics`, node exporters, and the Kubernetes control plane, autoscaling via native `VMAgent` `spec.hpa` (`spec.shardCount`).
2. **Stateless, HPA-autoscaled cloud router (`vmagent-router`)**:
   * Receives all writes (robot vmagents, `vmagent-vmc`, and legacy in-cluster Prometheus) behind one stable endpoint so resizing the aggregator fleet never requires reconfiguring robots.
   * Rendered directly as a `VMAgent` (no custom controller deployment). Deterministically shards time series to per-pod headless StatefulSet DNS — never via a round-robin load balancer:
     * With `haReplicas: 1` and `shards > 1`: uses VictoriaMetrics' native consistent-hashing flags (`-remoteWrite.shardByURL=true` + `-remoteWrite.shardByURL.labels` or `-remoteWrite.shardByURL.ignoreLabels`).
     * With `haReplicas: 2` and `shards == 1`: uses native fan-out replication to `vmagent-central-a-0` and `vmagent-central-b-0`.
     * With `haReplicas: 2` and `shards > 1`: routes shard `i` via `hashmod` to disjoint HA pairs (`vmagent-central-a-<i>` and `vmagent-central-b-<i>`) so both `vmcluster` (`-dedup.minScrapeInterval=1ms`) and Grafana Mimir's `ha_tracker` deduplicate cleanly.
3. **Stateful central aggregator fleet (`vmagent-central-a` & `vmagent-central-b`)**:
   * Runs in `statefulMode: true` with per-pod headless Services (`vmagent-central-{a,b}-headless`) and persistent remote-write queues.
   * Scales **vertically** via optional `VerticalPodAutoscaler` (`vmagentCentral.vpa`, resizing only the `vmagent` container with zero hash-ring churn and zero downtime under `PodDisruptionBudget` when `haReplicas: 2`), and scales **horizontally** declaratively via `vmagentCentral.shards`.
   * Applies stream aggregation with `ignoreOldSamples: true` by default (preventing IPC reconnection-storm WAL replay phantom spikes) and fans out to the single `vmcluster` (`vminsert-vmc`, deduplicated via `-dedup.minScrapeInterval=1ms`) and any `externalRemoteWrites` (such as central Grafana Mimir with per-shard HA tracker deduplication).

---

## Unified Architecture Diagram

```mermaid
flowchart TD
    subgraph Edge[Edge - per robot: victoriametrics-robotmetrics]
        RA["vmagent-vmr (stateless, VMAgent HPA -> shardCount)"] -->|Scrapes| RT[Robot local services]
    end

    subgraph CloudMetrics[Cloud - per project: victoriametrics-cloudmetrics]
        ING[Write HTTPRoute /victoriametrics-robotmetrics-write - token-vendor auth]
        CA["vmagent-vmc (cloud scraper, VMAgent HPA -> shardCount)"]
        RTR["vmagent-router (stateless Deployment, HPA 2..10)"]
        CENA["vmagent-central-a-0..S-1 (StatefulSet + headless DNS, VPA)"]
        CENB["vmagent-central-b-0..S-1 (StatefulSet + headless DNS, VPA)"]
        VMI[vminsert-vmc]
        VMS["vmstorage-vmc (dedup.minScrapeInterval=1ms)"]
        VMQ["vmselect-vmc (dedup.minScrapeInterval=1ms)"]
        VMA[vmalert-vmc]

        ING --> RTR
        CA -->|zstd remoteWrite| RTR
        RTR -->|"deterministic shard i -> headless pod DNS (zstd VMProto)"| CENA
        RTR -->|"deterministic shard i -> headless pod DNS (zstd VMProto)"| CENB
        CENA -->|remoteWrite| VMI
        CENB -->|remoteWrite| VMI
        VMI --> VMS
        VMQ --> VMS
        VMA --> VMQ
    end

    PROM[In-cluster Prometheus - legacy relay] -.->|remoteWrite| RTR
    RA -->|TLS zstd remoteWrite| ING
    CENA -.->|"externalRemoteWrites (e.g. Mimir, per-shard HA labels)"| EXT["External remote-write (e.g. Grafana Mimir)"]
    CENB -.->|"externalRemoteWrites (e.g. Mimir, per-shard HA labels)"| EXT
```

## Extra Objects & Autoscaling

Both charts support native `VMAgent` `spec.hpa` / `spec.shardCount` for scraper autoscaling, built-in HPA for stateless `vmagent-router`, optional VPA + declarative `shards` for stateful `vmagent-central`, and injecting arbitrary Kubernetes manifests via `extraObjects` in `AppRollout`.

## Documentation

* [Robot Metrics README](victoriametrics-robotmetrics/README.md)
* [Cloud Metrics README](victoriametrics-cloudmetrics/README.md)
