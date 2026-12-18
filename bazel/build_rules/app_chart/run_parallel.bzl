def _get_runfile_path(ctx, f):
    """Return the runfiles relative path of f."""
    if ctx.workspace_name:
        return "${RUNFILES}/" + ctx.workspace_name + "/" + f.short_path
    else:
        return "${RUNFILES}/" + f.short_path

def _shell_quote(s):
    return "'" + s.replace("'", "'\\''") + "'"

def _build_command(ctx, target):
    parts = ["async"]
    if RunEnvironmentInfo in target and target[RunEnvironmentInfo].environment:
        parts.append("env")
        for k, v in sorted(target[RunEnvironmentInfo].environment.items()):
            parts.append(_shell_quote("{}={}".format(k, v)))
    parts.append("\"%s\"" % _get_runfile_path(ctx, target.files_to_run.executable))
    parts.append("\"$@\"")
    return " ".join(parts)

def _impl(ctx):
    """Run multiple targets in parallel.

    This rule builds a "bazel run" target that runs a series of subtargets in
    parallel. If a subtarget has errors, execution results in an error when all
    subtargets have completed.

    Args:
    targets: A list of targets that can be run with "bazel run".
    """
    runfiles = ctx.runfiles(files = [
        target.files_to_run.executable
        for target in ctx.attr.targets
    ]).merge(ctx.attr._sh_tpl.default_runfiles).merge_all([
        target.default_runfiles
        for target in ctx.attr.targets
    ])

    ctx.actions.expand_template(
        template = ctx.file._sh_tpl,
        substitutions = {
            "%{commands}": "\n".join([
                _build_command(ctx, command)
                for command in ctx.attr.targets
            ]),
        },
        output = ctx.outputs.executable,
        is_executable = True,
    )

    return [DefaultInfo(runfiles = runfiles)]

run_parallel = rule(
    attrs = {
        "targets": attr.label_list(
            allow_empty = False,
            mandatory = True,
        ),
        "_sh_tpl": attr.label(
            default = Label("//bazel/build_rules/app_chart:run_parallel.sh.tpl"),
            allow_single_file = True,
        ),
    },
    executable = True,
    implementation = _impl,
)
