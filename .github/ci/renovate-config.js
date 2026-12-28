/**
 * @see https://docs.renovatebot.com/configuration-options/
 * @type {import("renovate/dist/config/types").RenovateConfig}
 */
export default {
  extends: ['config:best-practices', 'schedule:weekly'],
  hostRules: [
    ...(process.env.RENOVATE_GCR_TOKEN
      ? [
          {
            hostType: 'docker',
            matchHost: 'gcr.io',
            authType: 'Basic',
            token: process.env.RENOVATE_GCR_TOKEN,
          },
        ]
      : []),
  ],
  repositories: ['googlecloudrobotics/core'],
  allowedUnsafeExecutions: ['bazelModDeps'],
  // postUpgradeTasks commands are run without a shell, so `&&` etc. don't
  // work. Use postUpgradeTasks.installTools to install required tools.
  allowedCommands: [
    '^bazel mod deps --lockfile_mode=update$',
    '^python3 -m pip install pyyaml$',
    '^src/app_charts/base/fluent-bit-helm\\.sh$',
    '^src/app_charts/prometheus/update_prometheus_adapter\\.sh$',
    '^third_party/cert-manager/update\\.sh$',
    '^third_party/envoy-gateway/update\\.sh$',
    '^third_party/kube-prometheus-stack/update\\.sh$',
    '^third_party/victoria-metrics-k8s-stack/update\\.sh$',
  ],
  enabledManagers: [
    'bazel-module',
    'bazelisk',
    'custom.regex',
    'dockerfile',
    'github-actions',
  ],
  customManagers: [
    {
      customType: 'regex',
      managerFilePatterns: [
        '.github/workflows/renovate.yml',
        'MODULE.bazel',
        'non_module_deps.bzl',
        '.bazelversion',
        '.github/ci/Dockerfile.integration-test-image',
      ],
      matchStrings: [
        // Match annotated versions with commit SHA digest and release tag comment, e.g.:
        //   # renovate: datasource=github-releases dep_name=golang/tools
        //   - golang.org/x/tools/cmd/goimports@24a8e95f9d7ae2696f66314da5e50c0d98ccaa90 # v0.43.0
        `(?:#|\\/\\/) renovate: datasource=(?<datasource>\\S*) dep_name=(?<depName>\\S*)(?: versioning=(?<versioning>\\S*))?\\s*[\\s-]*\\S*?(?::\\s?|\\s?=\\s?|@)(?:"|')?(?<currentDigest>[0-9a-f]{40})(?:"|')?\\s+#\\s*(?<currentValue>\\S+)`,
        // Match annotated versions.
        //
        // Discovers marked versions by looking for a `renovate:` comment. This
        // comment looks like this:
        //
        //    # renovate: datasource=github-releases dep_name=org/repo versioning=loose
        //
        // The comment may start with `#` or `//`. The `versioning`
        // specification can be omitted entirely.
        //
        // The version to update must be on the next line. It must be prefixed
        // with some kind of string.
        //
        //    some_string: 1.2.3
        //
        // The version may be separated with a `:`, `=`, `@`, or whitespace.
        // The equals sign may have whitespace on either side. The version itself
        // may be quoted in single or double quotes.
        `(?:#|\\/\\/) renovate: datasource=(?<datasource>\\S*) dep_name=(?<depName>\\S*)(?: versioning=(?<versioning>\\S*))?\\s*[\\s-]*\\S*?(?::\\s?|\\s?=\\s?|@|\\s+)(?:"|')?(?<currentValue>[^#\\s"',]+)(?:"|')?,?`,
      ],
      versioningTemplate:
        '{{#if versioning}}{{{versioning}}}{{else}}semver{{/if}}',
    },
    {
      customType: 'regex',
      managerFilePatterns: ['/(^|/)MODULE\\.bazel$/'],
      matchStrings: [
        'go_sdk\\.download\\(version\\s*=\\s*"(?<currentValue>[^"]+)"\\)',
      ],
      datasourceTemplate: 'golang-version',
      depNameTemplate: 'go',
    },
    {
      // The cert-manager chart is vendored as a .tgz, which update.sh fetches
      // in the postUpgradeTask below.
      customType: 'regex',
      managerFilePatterns: ['third_party/cert-manager/BUILD.bazel'],
      matchStrings: ['CERT_MANAGER_VERSION = "(?<currentValue>[^"]+)"'],
      datasourceTemplate: 'helm',
      registryUrlTemplate: 'https://charts.jetstack.io',
      depNameTemplate: 'cert-manager',
    },
    {
      // Envoy Gateway (and matching Gateway API) manifests and dashboards are
      // vendored by update.sh in the postUpgradeTask below.
      customType: 'regex',
      managerFilePatterns: ['third_party/envoy-gateway/update.sh'],
      matchStrings: ['EG_VERSION="\\$\\{EG_VERSION:-(?<currentValue>[^}]+)\\}"'],
      datasourceTemplate: 'github-releases',
      depNameTemplate: 'envoyproxy/gateway',
    },
    {
      // The kube-prometheus-stack chart is vendored as a .tgz along with its
      // CRDs, which update.sh fetches and extracts in the postUpgradeTask below.
      customType: 'regex',
      managerFilePatterns: ['third_party/kube-prometheus-stack/BUILD.bazel'],
      matchStrings: [
        'KUBE_PROMETHEUS_STACK_VERSION = "(?<currentValue>[^"]+)"',
      ],
      datasourceTemplate: 'helm',
      registryUrlTemplate:
        'https://prometheus-community.github.io/helm-charts',
      depNameTemplate: 'kube-prometheus-stack',
    },
    {
      // The victoria-metrics-k8s-stack chart is vendored as a .tgz along with
      // its CRDs, which update.sh fetches and extracts in the postUpgradeTask
      // below.
      customType: 'regex',
      managerFilePatterns: [
        'third_party/victoria-metrics-k8s-stack/BUILD.bazel',
      ],
      matchStrings: [
        'VICTORIA_METRICS_K8S_STACK_VERSION = "(?<currentValue>[^"]+)"',
      ],
      datasourceTemplate: 'helm',
      registryUrlTemplate: 'https://victoriametrics.github.io/helm-charts',
      depNameTemplate: 'victoria-metrics-k8s-stack',
    },
    {
      // Fluent Bit manifests are rendered from the upstream Helm chart by
      // fluent-bit-helm.sh in the postUpgradeTask below.
      customType: 'regex',
      managerFilePatterns: ['src/app_charts/base/fluent-bit-helm.sh'],
      matchStrings: ['TEMPLATE_VERSION="(?<currentValue>[^"]+)"'],
      datasourceTemplate: 'helm',
      registryUrlTemplate: 'https://fluent.github.io/helm-charts',
      depNameTemplate: 'fluent-bit',
    },
    {
      // Prometheus Adapter manifests are downloaded and adapted by
      // update_prometheus_adapter.sh in the postUpgradeTask below.
      customType: 'regex',
      managerFilePatterns: [
        'src/app_charts/prometheus/update_prometheus_adapter.sh',
      ],
      matchStrings: ['PROMETHEUS_ADAPTER_VERSION="(?<currentValue>[^"]+)"'],
      datasourceTemplate: 'github-releases',
      depNameTemplate: 'kubernetes-sigs/prometheus-adapter',
    },
    {
      customType: 'regex',
      managerFilePatterns: [
        'src/app_charts/base/cloud/nginx-ingress-controller-shield.yaml',
        'src/app_charts/base/cloud/oauth2-proxy.yaml',
        'src/app_charts/prometheus/robot/smartctl-exporter.yaml',
        'src/app_charts/victoriametrics/victoriametrics-robotmetrics/robot/smartctl-exporter.yaml',
      ],
      matchStrings: [
        'image: (?<depName>nginx/nginx-unprivileged):(?<currentValue>[^@\\s]+)(?:@(?<currentDigest>sha256:[a-f0-9]{64}))?',
        'image: (?<depName>quay\\.io/oauth2-proxy/oauth2-proxy):(?<currentValue>[^@\\s]+)(?:@(?<currentDigest>sha256:[a-f0-9]{64}))?',
        'image: (?<depName>quay\\.io/prometheuscommunity/smartctl-exporter):(?<currentValue>[^@\\s]+)(?:@(?<currentDigest>sha256:[a-f0-9]{64}))?',
      ],
      datasourceTemplate: 'docker',
      versioningTemplate: 'docker',
      autoReplaceStringTemplate:
        'image: {{{depName}}}:{{#if newValue}}{{{newValue}}}{{else}}{{{currentValue}}}{{/if}}{{#if newDigest}}@{{{newDigest}}}{{/if}}',
    },
  ],
  packageRules: [
    {
      groupName: 'renovate',
      matchDepNames: ['renovate', 'ghcr.io/renovatebot/renovate'],
    },
    {
      matchDatasources: ['bazel-module'],
      matchDepNames: ['protobuf'],
      groupName: 'Protocol Buffers',
    },
    {
      matchDatasources: ['bazel-module'],
      matchDepNames: ['grpc'],
      groupName: 'gRPC',
    },
    {
      matchManagers: ['custom.regex'],
      matchFileNames: ['MODULE.bazel', 'non_module_deps.bzl'],
      postUpgradeTasks: {
        installTools: { bazelisk: {} },
        commands: ['bazel mod deps --lockfile_mode=update'],
        fileFilters: ['MODULE.bazel.lock'],
        executionMode: 'branch',
      },
    },
    {
      matchManagers: ['custom.regex'],
      matchDatasources: ['helm'],
      matchDepNames: ['cert-manager'],
      postUpgradeTasks: {
        installTools: { helm: {} },
        commands: ['third_party/cert-manager/update.sh'],
        fileFilters: ['third_party/cert-manager/*.tgz'],
        executionMode: 'update',
      },
    },
    {
      matchManagers: ['custom.regex'],
      matchDatasources: ['github-releases'],
      matchDepNames: ['envoyproxy/gateway'],
      postUpgradeTasks: {
        installTools: { python: {} },
        commands: [
          'python3 -m pip install pyyaml',
          'third_party/envoy-gateway/update.sh',
        ],
        fileFilters: [
          'third_party/envoy-gateway/README.md',
          'third_party/envoy-gateway/*.yaml',
          'third_party/envoy-gateway/dashboards/*.json',
          'third_party/gateway-api/gatewayapi-crds.yaml',
          'third_party/gateway-api/update.sh',
        ],
        executionMode: 'update',
      },
    },
    {
      matchManagers: ['custom.regex'],
      matchDatasources: ['helm'],
      matchDepNames: ['kube-prometheus-stack'],
      postUpgradeTasks: {
        installTools: { helm: {} },
        commands: ['third_party/kube-prometheus-stack/update.sh'],
        fileFilters: [
          'third_party/kube-prometheus-stack/*.tgz',
          'third_party/kube-prometheus-stack/*.yaml',
        ],
        executionMode: 'update',
      },
    },
    {
      matchManagers: ['custom.regex'],
      matchDatasources: ['helm'],
      matchDepNames: ['victoria-metrics-k8s-stack'],
      postUpgradeTasks: {
        installTools: { helm: {} },
        commands: ['third_party/victoria-metrics-k8s-stack/update.sh'],
        fileFilters: [
          'third_party/victoria-metrics-k8s-stack/*.tgz',
          'third_party/victoria-metrics-k8s-stack/*.yaml',
        ],
        executionMode: 'update',
      },
    },
    {
      matchManagers: ['custom.regex'],
      matchDatasources: ['helm'],
      matchDepNames: ['fluent-bit'],
      postUpgradeTasks: {
        installTools: { helm: {} },
        commands: ['src/app_charts/base/fluent-bit-helm.sh'],
        fileFilters: ['src/app_charts/base/robot/fluent-bit.yaml'],
        executionMode: 'update',
      },
    },
    {
      matchManagers: ['custom.regex'],
      matchDatasources: ['github-releases'],
      matchDepNames: ['kubernetes-sigs/prometheus-adapter'],
      postUpgradeTasks: {
        commands: ['src/app_charts/prometheus/update_prometheus_adapter.sh'],
        fileFilters: ['src/app_charts/prometheus/robot/prometheus-adapter.yaml'],
        executionMode: 'update',
      },
    },
  ],

  // Get PRs for config migration
  configMigration: true,

  // Limit PR creation rate
  prHourlyLimit: 10,
  prConcurrentLimit: 50,
  branchConcurrentLimit: 0,

  reviewers: ['ensonic'],

  // Only rebase when PR is behind base branch
  rebaseWhen: 'behind-base-branch',
  keepUpdatedLabel: 'renovate-keep-updated',

  labels: ['renovate', 'dependencies'],
};

