load("@rules_helm//helm:defs.bzl", "helm_push")
load("//bazel/build_rules/app_chart:run_parallel.bzl", "run_parallel")

def _chart_component(chart_name):
    if chart_name.endswith("-cloud-per-robot"):
        return "cloud-per-robot"
    _, comp = chart_name.rsplit("-", 1)
    return comp

def _app_manifest_impl(ctx):
    out = ctx.outputs.out
    if ctx.attr.repository:
        comp_lines = "".join([
            "    {}:\n      name: {}\n".format(_chart_component(c.label.name), c.label.name)
            for c in ctx.attr.charts
        ])
        ctx.actions.run_shell(
            outputs = [out],
            inputs = ctx.files.charts + [ctx.info_file],
            arguments = [
                out.path,
                ctx.info_file.path,
                ctx.attr.app_name,
                ctx.attr.repository,
                comp_lines,
            ],
            command = """
set -euo pipefail
out="$1"
info="$2"
app_name="$3"
repo="$4"
comp_lines="$5"
version="$(awk '$1 == "STABLE_BUILD_VERSION" {print $2; exit}' "$info")"
version="${version:-0.1.0-dev}"
{
  cat <<EOF
apiVersion: apps.cloudrobotics.com/v1alpha1
kind: App
metadata:
  name: ${app_name}-dev
spec:
  repository: ${repo}
  version: "${version}"
  components:
EOF
  printf '%s' "$comp_lines"
} > "$out"
""",
            toolchain = None,
        )
    else:
        args = [out.path, ctx.attr.app_name]
        for c in ctx.attr.charts:
            args.extend([_chart_component(c.label.name), c.files.to_list()[0].path])
        ctx.actions.run_shell(
            outputs = [out],
            inputs = ctx.files.charts,
            arguments = args,
            command = """
set -euo pipefail
out="$1"
app_name="$2"
shift 2
{
  cat <<EOF
apiVersion: apps.cloudrobotics.com/v1alpha1
kind: App
metadata:
  name: ${app_name}-dev
spec:
  components:
EOF
  while [ "$#" -ge 2 ]; do
    comp="$1"
    tgz="$2"
    shift 2
    printf '    %s:\n      inline: %s\n' "$comp" "$(base64 -w 0 "$tgz")"
  done
} > "$out"
""",
            toolchain = None,
        )
    return [DefaultInfo(files = depset([out]))]

_app_manifest = rule(
    implementation = _app_manifest_impl,
    attrs = {
        "app_name": attr.string(mandatory = True),
        "repository": attr.string(default = ""),
        "charts": attr.label_list(allow_files = True, mandatory = True),
        "out": attr.output(mandatory = True),
    },
)

def app(name, charts, repository = None, visibility = None):
    """Macro for a standard Cloud Robotics app.

    This macro establishes subrules for app name "foo":
    - :foo.push pushes the Docker images for the app.
    - :foo.push-charts pushes the Helm charts to repository (when repository is set).
    - :foo.yaml is a YAML file with the app CR that you need to push to
      Kubernetes. Use k8s_object to push it, or compile it into a Helm chart.

    Args:
      name: string. Name of the app.
      charts: list of targets. Helm charts for this app.
      repository: string. Optional Helm/OCI repository URL (e.g. "oci://...").
        When set, :foo.yaml emits spec.repository and stamped spec.version
        referencing the remote charts instead of embedding them inline, and
        :foo.push-charts is generated to push the charts.
      visibility: Visibility.
    """
    pkg = Label("{}//{}".format(native.repository_name(), native.package_name()))
    chart_labels = [pkg.relative(c) for c in charts]
    run_parallel(
        name = name + ".push",
        targets = ["//{}:{}.push".format(c.package, c.name) for c in chart_labels],
        visibility = visibility,
    )

    if repository:
        push_chart_targets = []
        for c in chart_labels:
            push_target = name + "." + c.name + ".push-chart"
            helm_push(
                name = push_target,
                package = "//{}:{}".format(c.package, c.name),
                registry_url = repository,
            )
            push_chart_targets.append(":" + push_target)
        run_parallel(
            name = name + ".push-charts",
            targets = push_chart_targets,
            visibility = visibility,
        )

    _app_manifest(
        # we name this differently than the file we produce to silence:
        #   target 'xxx.yaml' is both a rule and a file; please choose another name for the rule
        name = name + ".manifest",
        app_name = name,
        repository = repository or "",
        charts = ["//{}:{}".format(c.package, c.name) for c in chart_labels],
        out = name + ".yaml",
        visibility = visibility,
    )
