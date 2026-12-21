# Prometheus-operator updates

* [Kube Prometheus Stack](https://github.com/prometheus-community/helm-charts/tree/main/charts/kube-prometheus-stack#kube-prometheus-stack) (go to the tag you consider installing)  
* Values (this also lists the versions of the sub-components, search for tag:): [kube-prometheus-stack/values.yaml](https://github.com/prometheus-community/helm-charts/blob/main/charts/kube-prometheus-stack/values.yaml)  
* Deps (see dependencies section, seems to be minimum versions though): [kube-prometheus-stack/Chart.yaml](https://github.com/prometheus-community/helm-charts/blob/main/charts/kube-prometheus-stack/Chart.yaml)

## Update the chart

This chart is updated automatically by Renovate (see
`.github/ci/renovate-config.js`).

To update manually to a specific version, run:

```bash
third_party/kube-prometheus-stack/update.sh <version>
```

This updates `KUBE_PROMETHEUS_STACK_VERSION` in `BUILD.bazel`, replaces the
vendored chart archive, and regenerates `00-crds.yaml` and `01-crds.yaml`. Then
commit and push the resulting change for review.
