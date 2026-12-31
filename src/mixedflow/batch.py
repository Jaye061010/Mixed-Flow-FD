"""Run the four-road check or resume the paper's complete set of SUMO runs."""

import csv
import hashlib
import math
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

from . import demand_sweep, fixed_demand
from .simulator import HERE, NETWORKS, ROOT

SWEEP = ("road_fd.csv",)
FIXED = ("runs.csv", "windows.csv", "diagnostics.csv")


def run_module(module, *args):
    # The menu can start from an uninstalled checkout. Its child processes
    # need to use that same copy even if a different version is installed.
    env = os.environ.copy()
    path = [str(ROOT / "src")]
    if env.get("PYTHONPATH"):
        path.append(env["PYTHONPATH"])
    env["PYTHONPATH"] = os.pathsep.join(path)
    command = [sys.executable, "-B", "-X", "utf8", "-u", "-m", f"mixedflow.{module}"]
    subprocess.run(command + list(map(str, args)), cwd=ROOT, env=env, check=True)


def demo(archive, dest, jobs):
    """Reproduce one setting per road, then check every CSV field."""
    report = dest / "verification.txt"
    report.unlink(missing_ok=True)
    args = ["--jobs", jobs, "--seed", 101, "--p", 0.6]
    run_module("demand_sweep", *args, "--out", dest / "road_fd.csv")
    run_module("fixed_demand", *args, "--demand", 5000, "--out", dest)

    lines = ["Four roads, p = 0.6, seed = 101"]
    for name, count in zip(SWEEP + FIXED, (672, 12, 96, 12)):
        with (archive / name).open(encoding="utf-8-sig", newline="") as stream:
            expected = [
                row for row in csv.DictReader(stream)
                if row["seed"] == "101" and float(row["p"]) == 0.6
                and (name == "road_fd.csv" or row["demand"] == "5000")
            ]
        with (dest / name).open(encoding="utf-8-sig", newline="") as stream:
            observed = list(csv.DictReader(stream))
        if len(expected) != count or len(observed) != count:
            raise ValueError(f"{name}: expected {count} rows in both sets, got {len(expected)} and {len(observed)}")
        check_rows(name, expected, observed)
        lines.append(f"{name}: {count} rows, all fields matched")
    report.write_text("\n".join(lines) + "\n", encoding="utf-8")
    print("\n".join(lines))


def check_rows(name, expected, observed):
    def key(row):
        return row["scene"], row["mode"], int(row.get("start_s", 0))

    for ref, new in zip(sorted(expected, key=key), sorted(observed, key=key)):
        if ref.keys() != new.keys():
            raise ValueError(f"{name}: column names differ")
        for field, value in ref.items():
            if value == new[field]:
                continue
            try:
                if math.isclose(float(value), float(new[field]), rel_tol=1e-10, abs_tol=1e-9):
                    continue
            except ValueError:
                pass  # Text fields, including blanks, must match as written.
            raise ValueError(f"{name} {key(ref)} {field}: expected {value}, got {new[field]}")


def checkpoint_folder(dest):
    # A changed network or controller invalidates the old simulation. A
    # change to a plot label does not require another 1,296 runs.
    signature = hashlib.sha256()
    for filename in ("model.cpp", "simulator.py", "fixed_demand.py", "demand_sweep.py",
                     "theory.py", "batch.py", "main.py"):
        signature.update((HERE / filename).read_bytes())
    for network in sorted(NETWORKS.glob("*.net.xml")):
        signature.update(network.read_bytes())
    signature.update((Path(os.environ["SUMO_HOME"]) / "bin/libsumocpp.dll").read_bytes())
    signature.update(os.environ.get("MIXEDFLOW_BUILD", "0").encode())
    if (HERE / "model.exe").exists():
        signature.update((HERE / "model.exe").read_bytes())
    return dest / ("progress_" + signature.hexdigest()[:12])


def full(dest, jobs, compute):
    progress = checkpoint_folder(dest)
    progress.mkdir(exist_ok=True, parents=True)
    tasks = [("sweep", seed, SWEEP) for seed in demand_sweep.SEEDS]
    tasks.extend(("fixed", seed, FIXED) for seed in fixed_demand.SEEDS)

    for index, (kind, seed, files) in enumerate(tasks, 1):
        print(f"[{index}/{len(tasks)}] {kind}, seed {seed}", flush=True)
        group = progress / f"{kind}_{seed}"
        if all((group / filename).is_file() for filename in files):
            print("Already complete.")
            continue

        # A failed run never leaves a partial CSV marked as complete.
        with tempfile.TemporaryDirectory(dir=progress) as folder:
            work = Path(folder)
            options = ["--jobs", jobs, "--seed", seed, "--out"]
            if kind == "sweep":
                run_module("demand_sweep", *options, work / "road_fd.csv")
            else:
                run_module("fixed_demand", *options, work)
            group.mkdir(exist_ok=True)
            for name in files:
                (work / name).replace(group / name)

    data = dest / "simulation"
    data.mkdir(exist_ok=True)
    combine_sweeps(progress, data)
    for filename in FIXED:
        combine_fixed(progress, data, filename)

    ok = compute(data, dest)
    if ok:
        for kind, seed, files in tasks:
            group = progress / f"{kind}_{seed}"
            for name in files:
                (group / name).unlink()
            group.rmdir()
        progress.rmdir()
    return ok


def combine_sweeps(progress, data):
    """The sweep already has the correct seed order. Copy it without loading all the rows."""
    temp = data / "road_fd.csv.part"
    header = None
    with temp.open("wb") as output:
        for seed in demand_sweep.SEEDS:
            with (progress / f"sweep_{seed}/road_fd.csv").open("rb") as source:
                line = source.readline()
                if not line or (header and line != header):
                    raise ValueError(f"Invalid sweep header for seed {seed}")
                if header is None:
                    output.write(line)
                    header = line
                shutil.copyfileobj(source, output)
    temp.replace(data / "road_fd.csv")


def combine_fixed(progress, data, filename):
    """Restore the original road/seed/demand order after parallel execution."""
    rows = []
    header = None
    for seed in fixed_demand.SEEDS:
        path = progress / f"fixed_{seed}" / filename
        with path.open(encoding="utf-8-sig", newline="") as stream:
            reader = csv.DictReader(stream)
            if not reader.fieldnames or (header and reader.fieldnames != header):
                raise ValueError(f"Invalid header: {path}")
            header = reader.fieldnames
            rows.extend(reader)

    def order(row):
        return (row["scene"], int(row["seed"]), int(row["demand"]), float(row["p"]),
                row.get("executed_as", row["mode"]))

    temp = data / (filename + ".part")
    with temp.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, header)
        writer.writeheader()
        writer.writerows(sorted(rows, key=order))
    temp.replace(data / filename)
