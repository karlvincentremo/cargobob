from pathlib import Path

Import("env")

root = Path(env.subst("$PROJECT_LIBDEPS_DIR")) / env.subst("$PIOENV") / "lwip"
source = root / "src"
if not (source / "core" / "init.c").is_file():
    raise RuntimeError("Pinned lwIP source is missing from the PlatformIO dependencies")
env.AppendUnique(CPPPATH=[str(source / "include"), env.subst("$PROJECT_INCLUDE_DIR")])
env.BuildSources(
    "$BUILD_DIR/cargobob_lwip",
    str(source),
    src_filter=[
        "+<core/*.c>",
        "+<core/ipv4/*.c>",
        "+<netif/ethernet.c>",
        "+<apps/mqtt/mqtt.c>",
    ],
)
