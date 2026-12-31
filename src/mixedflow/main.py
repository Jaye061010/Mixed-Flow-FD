"""Reproduce the paper from the archived records or start SUMO from scratch."""

import argparse
import importlib.util
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import time

from . import batch

ROOT = Path(__file__).resolve().parents[2]
ARCHIVE = ROOT / "results" / "simulation"
OUTPUT = ROOT / "reproduced"
MENU = [
    ("paper", "Reproduce tables and figures from CSVs   用随包数据复算"),
    ("demo", "Check 16 SUMO runs on four roads         四路段试跑"),
    ("gui", "Explore a scene in SUMO-GUI              查看仿真动画"),
    ("full", "Run all 1,296 simulations and refit      完整仿真，可续跑"),
    ("setup", "Install dependencies in .venv            安装依赖"),
    ("inputs", "Export inputs and departure plans        导出仿真输入"),
]


def choose_action():
    for i, (_, description) in enumerate(MENU, 1):
        print(f"  {i}  {description}")
    answer = input("Enter = 1, 0 = quit / 回车选 1，0 退出: ").strip() or "1"
    if answer == "0":
        return None
    if answer not in [str(i) for i in range(1, len(MENU) + 1)]:
        raise ValueError("Choose a number from the menu.")
    return MENU[int(answer) - 1][0]


def setup():
    if not (3, 10) <= sys.version_info[:2] <= (3, 13):
        raise RuntimeError("Use Python 3.10–3.13. The reference environment uses Python 3.11.")
    environment = ROOT / ".venv"
    python = environment / ("Scripts/python.exe" if os.name == "nt" else "bin/python")
    if not python.exists():
        subprocess.run([sys.executable, "-m", "venv", str(environment)], check=True)
    subprocess.run(
        [str(python), "-m", "pip", "install", "--only-binary=:all:", "-r", str(ROOT / "requirements.txt")],
        check=True,
    )
    print("Ready. Open reproduce.cmd again and choose 1, or use the new .venv interpreter.")


def missing_packages():
    packages = ("numpy", "pandas", "scipy", "matplotlib", "PIL")
    return [name for name in packages if importlib.util.find_spec(name) is None]


def find_sumo():
    candidates = [os.environ.get("SUMO_HOME")]
    command = shutil.which("sumo")
    if command:
        candidates.append(Path(command).resolve().parents[1])
    for variable in ("ProgramFiles", "ProgramFiles(x86)"):
        if variable in os.environ:
            candidates.append(Path(os.environ[variable]) / "Eclipse" / "Sumo")
    candidates.append("C:/Sumo")
    for path in candidates:
        if not path:
            continue
        home = Path(str(path).strip('"')).expanduser().resolve()
        if home.name.lower() == "bin":
            home = home.parent
        if (home / "bin/sumo.exe").is_file():
            return home
    return None


def configure_sumo(home, gui=False):
    if not home:
        raise RuntimeError("Install SUMO 1.22.0 for Windows x64 and set SUMO_HOME to its folder.")
    files = ("bin/sumo-gui.exe", "tools/traci/__init__.py") if gui else ("bin/libsumocpp.dll",)
    for filename in files:
        if not (home / filename).is_file():
            raise FileNotFoundError(home / filename)
    os.environ["SUMO_HOME"] = str(home)
    version = subprocess.check_output([str(home / "bin/sumo.exe"), "--version"], text=True, errors="replace")
    print(version.splitlines()[0])
    if "Version 1.22.0" not in version:
        print("The paper uses SUMO 1.22.0. Other versions may change the results or the C++ interface.")


def new_screenshots(dest):
    from . import figures
    from .simulator import SCENES

    frames = dest / "shots"
    frames.mkdir(exist_ok=True, parents=True)
    with tempfile.TemporaryDirectory() as temp:
        for scene in SCENES:
            # Record the full state first. Rendering it separately keeps the
            # camera timing independent of how fast this machine can draw.
            batch.run_module("live", scene, "--test", "--pick", temp)
            batch.run_module("live", scene, "--render", temp, temp)
            (Path(temp) / f"{scene}.png").replace(frames / f"{scene}.png")
    panel = figures.network_figure(ROOT / "data/images", frames)
    panel.savefig(dest / f"{figures.F3}.svg", dpi=600)
    figures.save(panel, dest, figures.F3, dpi=600)


def run(action, jobs):
    if action == "setup":
        setup()
        return True
    if action == "inputs":
        from . import export_inputs

        export_inputs.write(OUTPUT / "inputs")
        return True

    if action == "check":
        print("Missing Python packages:", missing_packages() or "none")
        if find_sumo():
            configure_sumo(find_sumo())
        return not missing_packages()

    if action in ("gui", "shots", "demo", "full"):
        configure_sumo(find_sumo(), gui=action in ("gui", "shots"))
    if action == "gui":
        batch.run_module("live", "--menu")
        return True

    dest = OUTPUT / action
    dest.mkdir(exist_ok=True, parents=True)
    print("Writing to", dest, flush=True)
    if action == "demo":
        batch.demo(ARCHIVE, dest, jobs)
        return True
    if missing_packages():
        raise RuntimeError("Install requirements.txt or choose 5 in the menu.")
    if action == "shots":
        new_screenshots(dest)
        return True

    # Reuse the same analysis for both sources. The archived tables are
    # opened for verification only after we have computed the new tables.
    from . import results

    (dest / "verification.txt").unlink(missing_ok=True)
    if action == "full":
        return batch.full(dest, jobs, results.compute)
    return results.compute(ARCHIVE, dest)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", nargs="?", choices=[key for key, _ in MENU] + ["check", "shots"])
    parser.add_argument("--jobs", type=int, default=min(4, os.cpu_count() or 1), help="Parallel SUMO runs")
    args = parser.parse_args()
    if args.jobs < 1:
        parser.error("--jobs must be at least 1")
    if not __debug__:
        parser.error("Run without -O so the data checks stay enabled.")

    # Separate processes already run in parallel. Letting each one start
    # its own set of BLAS threads makes the small fits considerably slower.
    for name in ("OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS", "OMP_NUM_THREADS"):
        os.environ[name] = "1"
    print("MixedFlowFD  |  Python", sys.version.split()[0], " |  SUMO:", find_sumo() or "not found")
    try:
        action = args.action or choose_action()
        if not action:
            return 0
        start = time.monotonic()
        ok = run(action, args.jobs)
        print(f"Elapsed: {time.monotonic() - start:.1f} s")
        if not ok and action in ("paper", "full"):
            print("Check differences in", OUTPUT / action / "verification.txt")
        return 0 if ok else 2 if action in ("paper", "full") else 1
    except KeyboardInterrupt:
        print("Stopped. Run full again to resume completed seed groups.")
        return 130
    except (OSError, ValueError, RuntimeError, ImportError, subprocess.CalledProcessError) as exc:
        print(f"{type(exc).__name__}: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
