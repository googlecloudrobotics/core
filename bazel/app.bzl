load("@rules_helm//helm:defs.bzl", "helm_push")
load("//bazel/build_rules/app_chart:run_parallel.bzl", "run_parallel")

def _app_manifest_impl(ctx):
    out = ctx.outputs.out
    has_remote = ctx.attr.cloud_remote or ctx.attr.robot_remote
    inputs = []
    remote_comp_lines = ""
    inline_args = []

    for comp, chart_attr, chart_file, is_remote in [
        ("cloud", ctx.attr.cloud_chart, ctx.file.cloud_chart, ctx.attr.cloud_remote),
        ("robot", ctx.attr.robot_chart, ctx.file.robot_chart, ctx.attr.robot_remote),
    ]:
        if not chart_attr:
            continue
        inputs.append(chart_file)
        if is_remote:
            remote_comp_lines += "    {}:\n      name: {}\n".format(comp, chart_attr.label.name)
        else:
            inline_args.extend([comp, chart_file.path])

    info_path = ""
    if has_remote:
        inputs.append(ctx.info_file)
        info_path = ctx.info_file.path

    ctx.actions.run_shell(
        outputs = [out],
        inputs = inputs,
        arguments = [
            out.path,
            ctx.attr.app_name,
            ctx.attr.repository,
            info_path,
            remote_comp_lines,
        ] + inline_args,
        command = """
set -euo pipefail
out="$1"
app_name="$2"
repo="$3"
info="$4"
remote_comp_lines="$5"
shift 5
{
  cat <<EOF
apiVersion: apps.cloudrobotics.com/v1alpha1
kind: App
metadata:
  name: ${app_name}-dev
spec:
EOF
  if [ -n "$remote_comp_lines" ]; then
    version="$(awk '$1 == "STABLE_BUILD_VERSION" {print $2; exit}' "$info")"
    version="${version:-0.1.0-dev}"
    cat <<EOF
  repository: ${repo}
  version: "${version}"
EOF
  fi
  printf '  components:\n'
  printf '%s' "$remote_comp_lines"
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
        "cloud_chart": attr.label(allow_single_file = True),
        "robot_chart": attr.label(allow_single_file = True),
        "cloud_remote": attr.bool(default = False),
        "robot_remote": attr.bool(default = False),
        "out": attr.output(mandatory = True),
    },
)

def app(
        name,
        cloud_chart = None,
        robot_chart = None,
        cloud_remote = False,
        robot_remote = False,
        repository = None,
        visibility = None):
    """Macro for a standard Cloud Robotics app.

    This macro establishes subrules for app name "foo":
    - :foo.push pushes the Docker images for all charts in the app.
    - :foo.push-charts pushes the remote Helm charts to repository (when
      cloud_remote or robot_remote is True).
    - :foo.yaml is a YAML file with the app CR that you need to push to
      Kubernetes. Use k8s_object to push it, or compile it into a Helm chart.

    Args:
      name: string. Name of the app.
      cloud_chart: label. Optional Helm chart for the cloud component.
      robot_chart: label. Optional Helm chart for the robot component.
      cloud_remote: bool. If True, reference cloud_chart from repository and
        push it in :foo.push-charts instead of embedding it inline.
      robot_remote: bool. If True, reference robot_chart from repository and
        push it in :foo.push-charts instead of embedding it inline.
      repository: string. Optional Helm/OCI repository URL (e.g. "oci://...").
        Required when cloud_remote or robot_remote is True.
      visibility: Visibility.
    """
    if not cloud_chart and not robot_chart:
        fail("app({}): at least one of cloud_chart or robot_chart must be set".format(name))
    if cloud_remote and not cloud_chart:
        fail("app({}): cloud_remote requires cloud_chart to be set".format(name))
    if robot_remote and not robot_chart:
        fail("app({}): robot_remote requires robot_chart to be set".format(name))
    has_remote = cloud_remote or robot_remote
    if has_remote and not repository:
        fail("app({}): repository must be set when cloud_remote or robot_remote is True".format(name))
    if repository and not has_remote:
        fail("app({}): cloud_remote or robot_remote must be True when repository is set".format(name))

    pkg = Label("{}//{}".format(native.repository_name(), native.package_name()))
    cloud_label = pkg.relative(cloud_chart) if cloud_chart else None
    robot_label = pkg.relative(robot_chart) if robot_chart else None

    all_labels = [c for c in [cloud_label, robot_label] if c]
    remote_labels = []
    if cloud_remote:
        remote_labels.append(cloud_label)
    if robot_remote:
        remote_labels.append(robot_label)

    run_parallel(
        name = name + ".push",
        targets = ["//{}:{}.push".format(c.package, c.name) for c in all_labels],
        visibility = visibility,
    )

    if remote_labels:
        push_chart_targets = []
        for c in remote_labels:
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
        cloud_chart = "//{}:{}".format(cloud_label.package, cloud_label.name) if cloud_label else None,
        robot_chart = "//{}:{}".format(robot_label.package, robot_label.name) if robot_label else None,
        cloud_remote = cloud_remote,
        robot_remote = robot_remote,
        out = name + ".yaml",
        visibility = visibility,
    )
