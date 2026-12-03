# VictoriaMetrics Telemetry Architecture

## Overview

VictoriaMetrics in this repository collects both edge robot telemetry and internal cloud infrastructure telemetry into a single per-project backend using a **single-tier scrape-time aggregation + stateless central fan-out** topology powered entirely by native VictoriaMetrics Operator autoscaling primitives:

1. **Autoscalable scrapers with `-promscrape.cluster.shardByLabels`**:
   * **`victoriametrics-robotmetrics`** (edge, per robot): deploys `vmagent-vmr`, which scrapes local robot targets and pushes zstd-compressed payloads over TLS to the project's single stable cloud write endpoint (`/victoriametrics-robotmetrics-write`). Scales horizontally via native `VMAgent` `spec.hpa` (`spec.shardCount`), using `-promscrape.cluster.shardByLabels` (available since VictoriaMetrics `v1.146.0`) whenever local stream aggregation is enabled so all pods of each scraped service hash to the same shard.
   * **`vmagent-vmc`** (cloud, in `victoriametrics-cloudmetrics`): scrapes cloud services, `kube-state-metrics`, node exporters, and the Kubernetes control plane. Scales horizontally via native `VMAgent` `spec.hpa` (`spec.shardCount`) and runs scrape-time relabeling (`inlineRelabelConfig`) and stream aggregation (`streamAggrConfig`, with `-promscrape.cluster.shardByLabels` keeping all pods of each aggregated service on one shard and `ignoreFirstIntervals: 1` suppressing partial cold-start windows during shard resizes).
2. **Stateless, horizontally autoscaled central fan-out (`vmagent-central`)**:
   * Runs in `ingestOnlyMode: true`, `statefulMode: false`, with **no stream aggregation state**.
   * Receives all writes (robot vmagents via `/victoriametrics-robotmetrics-write`, `vmagent-vmc`, and legacy in-cluster Prometheus) behind one stable `Service/vmagent-central`.
   * Scales horizontally via native `VMAgent` `spec.hpa` (`2..10` shards by default) + native `spec.podDisruptionBudget`, stamps `project_id` (`-remoteWrite.label`), and fans out to local `vminsert-vmc` (zstd VMProto) and every `externalRemoteWrites` destination (e.g., central Grafana Mimir over IAP via `prometheus-iap-auth` + Workload Identity).
3. **Single `vmcluster` & `vmalert`**:
   * `vminsert-vmc` and `vmselect-vmc` scale horizontally via native `VMCluster` `hpa` + `podDisruptionBudget`.
   * `vmstorage-vmc` (`dedup.minScrapeInterval: 1ms` for `replicationFactor: 2`) and `vmalert-vmc` scale vertically via native `vpa` + `podDisruptionBudget` (backed by `operator.vpa_support: true` on the cloud `victoriametrics-operator`).

---

## Unified Architecture Diagram

```mermaid
flowchart TD
    subgraph Edge[Edge - per robot: victoriametrics-robotmetrics]
        RA["vmagent-vmr (VMAgent HPA 1..4 -> shardCount, shardByLabels)"] -->|Scrapes| RT[Robot local services]
    end

    subgraph CloudMetrics[Cloud - per project: victoriametrics-cloudmetrics]
        ING[Write HTTPRoute /victoriametrics-robotmetrics-write - token-vendor auth]
        CA["vmagent-vmc (cloud scraper, VMAgent HPA 1..4 -> shardCount + shardByLabels + streamAggr)"]
        CEN["vmagent-central (stateless fan-out, VMAgent HPA 2..10 + PDB)"]
        VMI["vminsert-vmc (native VMCluster HPA)"]
        VMS["vmstorage-vmc (dedup=1ms, native VMCluster VPA)"]
        VMQ["vmselect-vmc (dedup=1ms, native VMCluster HPA)"]
        VMA["vmalert-vmc (native VMAlert VPA)"]

        ING --> CEN
        CA -->|zstd VMProto remoteWrite| CEN
        CEN -->|zstd VMProto remoteWrite| VMI
        VMI --> VMS
        VMQ --> VMS
        VMA --> VMQ
    end

    PROM[In-cluster Prometheus - legacy relay] -.->|remoteWrite| CEN
    RA -->|TLS zstd remoteWrite| ING
    CEN -.->|"externalRemoteWrites (e.g. Grafana Mimir over IAP)"| EXT["External remote-write (e.g. Grafana Mimir)"]
```

## Native Operator Autoscaling & Extra Objects

Every VictoriaMetrics component uses native VictoriaMetrics Operator autoscaling fields (zero custom controllers or standalone HPA/VPA/PDB wrappers):
* `VMAgent` `spec.hpa` (`/scale` -> `spec.shardCount`) & `spec.podDisruptionBudget` for `vmagent-vmr`, `vmagent-vmc`, and stateless fan-out `vmagent-central`.
* `VMCluster` native `spec.{vminsert,vmselect}.hpa`, `spec.vmstorage.vpa`, and `podDisruptionBudget` (with cloud `victoriametrics-operator` enabling `operator.vpa_support: true`).
* `VMAlert` native `spec.vpa` and `spec.podDisruptionBudget`.
* Arbitrary extra manifests can also be injected via `extraObjects` in `AppRollout`.

## Documentation

* [Operator README](victoriametrics-operator/README.md)
* [Robot Metrics README](victoriametrics-robotmetrics/README.md)
* [Cloud Metrics README](victoriametrics-cloudmetrics/README.md)
