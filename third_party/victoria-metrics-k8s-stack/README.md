# VictoriaMetrics Kubernetes Stack (`victoria-metrics-k8s-stack`)

This directory contains the vendored
[`victoria-metrics-k8s-stack`](https://github.com/VictoriaMetrics/helm-charts/tree/master/charts/victoria-metrics-k8s-stack)
Helm chart archive and extracted Custom Resource Definitions (CRDs) from
`https://victoriametrics.github.io/helm-charts`.

* Chart repository: `https://victoriametrics.github.io/helm-charts`
* Default values:
  [`victoria-metrics-k8s-stack/values.yaml`](https://github.com/VictoriaMetrics/helm-charts/blob/master/charts/victoria-metrics-k8s-stack/values.yaml)
* Chart dependencies:
  [`victoria-metrics-k8s-stack/Chart.yaml`](https://github.com/VictoriaMetrics/helm-charts/blob/master/charts/victoria-metrics-k8s-stack/Chart.yaml)

## Upgrading the Chart and CRDs

This chart is updated automatically by Renovate (see
`.github/ci/renovate-config.js`).

To upgrade manually to a specific `<NEW_VERSION>`, run:

```bash
third_party/victoria-metrics-k8s-stack/update.sh <NEW_VERSION>
```

This updates `VICTORIA_METRICS_K8S_STACK_VERSION` in `BUILD.bazel`, replaces
the vendored chart archive, and extracts
`charts/victoria-metrics-operator/crd.yaml` (which uses
`x-kubernetes-preserve-unknown-fields: true` on `spec` to stay within
`ChartAssignment` size limits) into `00-crds.yaml`.

Verify that the pre-rendered charts build and pass tests cleanly:

```bash
bazel test //src/app_charts/victoriametrics/...
```
