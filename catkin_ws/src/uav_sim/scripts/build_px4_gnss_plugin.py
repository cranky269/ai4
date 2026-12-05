"""Build the M0 Classic GNSS accuracy overlay without modifying the PX4 checkout."""
import hashlib
import json
from pathlib import Path
import shlex
import subprocess
import tempfile

# Conservatively above the measured 6 mm raw height residual. Keep normal GNSS
# noise, delay, bias, horizontal accuracy and speed accuracy.
VERTICAL_ACCURACY_M = 0.10
PLUGIN = "libgazebo_gps_plugin.so"
OBJECT = "CMakeFiles/gazebo_gps_plugin.dir/src/gazebo_gps_plugin.cpp.o"


def build_overlay(build, classic, cache):
    build = build / "build_gazebo-classic"
    original = classic / "src/gazebo_gps_plugin.cpp"
    database = json.loads((build / "compile_commands.json").read_text())
    entry, = [row for row in database if Path(row["file"]).resolve() == original.resolve()]
    compile_args = shlex.split(entry["command"])
    commands = subprocess.check_output(
        ["ninja", "-t", "commands", PLUGIN], cwd=build, text=True)
    link_line = commands.splitlines()[-1]
    if not link_line.startswith(": && ") or not link_line.endswith(" && :"):
        raise RuntimeError("unexpected Classic GPS plugin linker command")
    link_args = shlex.split(link_line[5:-5])
    source = original.read_text()
    anchor = "std_z_ = 1.0;"
    if source.count(anchor) != 1:
        raise RuntimeError(f"unexpected Classic GPS accuracy declaration in {original}")
    patched = source.replace(anchor, f"std_z_ = {VERTICAL_ACCURACY_M:.2f};")
    digest = hashlib.sha256((patched + entry["command"] + link_line).encode())
    digest.update((build / PLUGIN).read_bytes())
    overlay = cache / digest.hexdigest()[:16]
    if (overlay / PLUGIN).is_file():
        return overlay
    cache.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=cache) as temporary:
        stage = Path(temporary)
        src = stage / original.name
        obj = stage / "gazebo_gps_plugin.o"
        src.write_text(patched)
        compile_args[compile_args.index("-o") + 1] = str(obj)
        compile_args[compile_args.index("-c") + 1] = str(src)
        subprocess.run(compile_args, cwd=entry["directory"], check=True)
        link_args[link_args.index("-o") + 1] = str(stage / PLUGIN)
        link_args[link_args.index(OBJECT)] = str(obj)
        subprocess.run(link_args, cwd=build, check=True)
        overlay.mkdir(exist_ok=True)
        (stage / PLUGIN).replace(overlay / PLUGIN)
    return overlay
