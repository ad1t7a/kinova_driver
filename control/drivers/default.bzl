load("//control/drivers/kortex:repository.bzl", "kortex_repository")

def _repositories_impl(module_ctx):
    kortex_repository(name = "kortex")

kortex = module_extension(
    implementation = _repositories_impl,
)
