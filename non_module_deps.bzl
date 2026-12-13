load("@bazel_tools//tools/build_defs/repo:http.bzl", "http_archive")
# -- load statements -- #

def _non_module_deps_impl(ctx):
    http_archive(
        name = "bazel_gomock",
        urls = [
            "https://github.com/jmhodges/bazel_gomock/archive/fde78c91cf1783cc1e33ba278922ba67a6ee2a84.tar.gz",
        ],
        sha256 = "692421b0c5e04ae4bc0bfff42fb1ce8671fe68daee2b8d8ea94657bb1fcddc0a",
        strip_prefix = "bazel_gomock-fde78c91cf1783cc1e33ba278922ba67a6ee2a84",
    )
    http_archive(
        name = "hashicorp_terraform",
        urls = [
            "https://releases.hashicorp.com/terraform/1.11.4/terraform_1.11.4_linux_amd64.zip",
        ],
        sha256 = "1ce994251c00281d6845f0f268637ba50c0005657eb3cf096b92f753b42ef4dc",
        build_file = "//third_party:terraform.BUILD",
    )
    http_archive(
        name = "com_github_kubernetes_sigs_application",
        urls = [
            "https://github.com/kubernetes-sigs/application/archive/c8e2959e57a02b3877b394984a288f9178977d8b.tar.gz",
        ],
        sha256 = "8bafd7fb97563d1a15d9afc68c87e3aabd664f60bd8005f1ae685d79842c1ac4",
        strip_prefix = "application-c8e2959e57a02b3877b394984a288f9178977d8b",
        build_file = "//third_party:app_crd.BUILD",
    )
    http_archive(
        name = "ingress-nginx",
        urls = [
            "https://github.com/kubernetes/ingress-nginx/archive/refs/tags/controller-v1.8.0.tar.gz",
        ],
        sha256 = "6e571764828b24545eea49582fd56d66d51fc66e52a375d98251c80c57fdb2fc",
        strip_prefix = "ingress-nginx-controller-v1.8.0",
        build_file = "//third_party:ingress-nginx.BUILD",
    )

# -- repo definitions -- #

non_module_deps = module_extension(implementation = _non_module_deps_impl)
