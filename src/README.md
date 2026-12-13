# Source Code

This directory contains the source code for Cloud Robotics Core components. All
components are written in `Go` and everything is build using `bazel`.

## Bazel

Run `bazel build //...` to build everything and likewise `bazel test //...` to
run all tests. To run Go tests with the race detector enabled:

```shell
bazel test --config=race //src/go/...
```

For a test coverage report run:

```shell
bazel coverage --combined_report=lcov //...
genhtml --branch-coverage --output genhtml "$(bazel info output_path)/_coverage/_coverage_report.dat"
xdg-open genhtml/index.html
```

## Go

The [Gazelle](https://github.com/bazelbuild/bazel-gazelle) tool manages bazel
BUILD files for Go.

### Dependencies

To automatically update dependencies in bazel BUILD files run:

```shell
bazel run //:gazelle
```

To re-generate Go modules dependencies run this from the top-level source
directory:

```shell
./gomod.sh
```

This will always download the latest stable tag of a go module. To use a
specific version run eg::

```shell
cd src
# use an older version, that the latest stable
go get -d github.com/mitchellh/go-server-timing@v1.0.1
# use a specific, yet untagged version
go get -d github.com/mitchellh/go-server-timing@feb680ab92c20d57c527399b842e1941bde888c3
# to also upgrade dependencies, use:
go get -d -u github.com/mitchellh/go-server-timing@v1.0.1
```

More tips on this [one-pager](https://encore.dev/guide/go.mod)

### Licenses

Install go-license:

```shell
go install github.com/google/go-licenses@latest
```

run it:

```shell
cd src
# get a vsc of all licenses
~/go/bin/go-licenses csv .
# check for bad (forbidden) licenses, should be empty
~/go/bin/go-licenses check ./...
```

### Docs

In order to force a new snapshot, run

```shell
VERSION=$(curl -s https://proxy.golang.org/github.com/googlecloudrobotics/core/@latest | jq -r ".Version")
echo "https://pkg.go.dev/github.com/googlecloudrobotics/core/src/go@${VERSION}"
```

and open the printed link. Then that version is part of the history.
