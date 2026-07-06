load("@bazel_tools//tools/build_defs/repo:git_worker.bzl", "git_repo")

def _impl(repo_ctx):
    git_repo(repo_ctx, str(repo_ctx.path(".")))
    repo_ctx.symlink(repo_ctx.attr.build_file, "BUILD.bazel")
    repo_ctx.delete(repo_ctx.path(".git"))

kortex_repository = repository_rule(
    implementation = _impl,
    attrs = {
        "build_file": attr.label(
            default = "//control/drivers/kortex:package.BUILD.bazel",
        ),
        "remote": attr.string(
            default = "git@github.com:ad1t7a/kortex.git",  # noqa
        ),
        "branch": attr.string(
            default = "main",  # noqa
        ),
        "tag": attr.string(),
        "commit": attr.string(),
        "init_submodules": attr.bool(),
        "recursive_init_submodules": attr.bool(),
        "shallow_since": attr.string(),
        "verbose": attr.bool(),
    },
)