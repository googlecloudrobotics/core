# VictoriaMetrics Telemetry Architecture

## Overview

VictoriaMetrics in this repository collects both edge robot telemetry and internal cloud infrastructure telemetry into a single per-project backend.

Each project runs a **single vmcluster** (`vmc`). Each robot deploys `vmagent-vmr` (horizontally autoscalable via native `VMAgent` `spec.hpa` / `spec.shardCount`). Every writer (robot vmagents, the cloud scraper `vmagent-vmc` and in-cluster Prometheus) sends to `vmagent-central` next to the vmcluster. `vmagent-central` fans writes out to `vminsert-vmc` and to any number of Prometheus remote-write compatible endpoints (for example a Grafana Mimir instance); stream aggregation normally runs upstream on `vmagent-vmc` and `vmagent-vmr` so `vmagent-central` can stay stateless and scale horizontally via HPA (optional central `streamAggrConfig` is also supported when `vmagent-central` stays single-replica).

Both charts live under this directory:

1. **`victoriametrics-robotmetrics`**: robot-only app. Deploys `vmagent-vmr` on each robot. It scrapes local targets, buffers on disk and remote-writes to the cloud write route.
2. **`victoriametrics-cloudmetrics`**: cloud-only app, the metrics backend of the project:
   * `vmagent-vmc`: scrapes `kube-state-metrics`, node exporters and cloud services.
   * `vmagent-central`: the robot write route ends here, along with `vmagent-vmc` and Prometheus remote writes. Fans writes out to the vmcluster and `vmagentCentral.externalRemoteWrites` (and applies optional central stream aggregation when single-replica).
   * The single `vmcluster` (`vminsert`/`vmstorage`/`vmselect`) and `vmalert`.

---

## Unified Architecture Diagram

```mermaid
flowchart TD
    subgraph Edge[Edge - per robot: victoriametrics-robotmetrics]
        RA[vmagent-vmr - per robot, HPA-scalable] -->|Scrapes| RT[Robot local services]
    end

    subgraph CloudMetrics[Cloud - per project: victoriametrics-cloudmetrics]
        ING[Write HTTPRoute /victoriametrics-robotmetrics-write - token-vendor auth]
        CA[vmagent-vmc - cloud scraper]
        CEN[vmagent-central - central ingest fan-out]
        VMI[vminsert-vmc]
        VMS[vmstorage-vmc]
        VMQ[vmselect-vmc]
        VMA[vmalert-vmc]
        ING --> CEN
        CA -->|remoteWrite| CEN
        CEN -->|remoteWrite| VMI
        VMI --> VMS
        VMQ --> VMS
        VMA --> VMQ
    end

    PROM[In-cluster Prometheus - legacy relay] -.->|remoteWrite| CEN
    RA -->|TLS remoteWrite| ING
    CEN -.->|"vmagentCentral.externalRemoteWrites (per-URL tenant, auth, relabel, stream aggregation)"| EXT["Any Prometheus remote-write endpoint, e.g. Mimir"]
```

## Extra Objects & Autoscaling

Both charts plumb native VictoriaMetrics Operator `hpa` and `podDisruptionBudget` fields on `vmagent-vmr`, `vmagent-vmc`, `vmagent-central` (when `statefulMode: false` and no `streamAggrConfig`), `vminsert-vmc`, and `vmselect-vmc`, and also support injecting arbitrary Kubernetes manifests via `extraObjects` in `AppRollout`.

## Documentation

* [Robot Metrics README](victoriametrics-robotmetrics/README.md)
* [Cloud Metrics README](victoriametrics-cloudmetrics/README.md)
