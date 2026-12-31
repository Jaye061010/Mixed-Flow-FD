"""Hold demand constant and compare exit flows for Table 4 and Figure 6.

I assumes ideal cooperation, P requires a CAV leader, and D also checks
communication availability. Every control uses the same departures.
"""

import argparse
import csv
import math
import os
import random
import subprocess
import sys
import tempfile
import time
import xml.etree.ElementTree as ET
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

from .simulator import (
    HERE, NETWORKS, OUT, SCENES, assign_types, departure_lane, read_measurements,
    route_header, simulator, summary, sumo_environment,
)
from .theory import P_LIST

END = 240
WARM = 60
PERIOD = 30
SEEDS = (101, 202, 303)
DEMANDS = {1000: (0., .6, 1.), 2500: (0., .6, 1.), 5000: P_LIST}


def cases():
    """Yield one key per physical simulation. Expand duplicate controls at export."""
    for scene in SCENES:
        for seed in SEEDS:
            for demand, shares in DEMANDS.items():
                for p in shares:
                    modes = "IPD"
                    if p == 0:
                        modes = "I"   # no CAVs
                    elif p == 1:
                        modes = "ID"  # P and I are identical
                    for mode in modes:
                        yield scene, "main", seed, demand, p, mode


def planned(scene, seed, p, demand, boundary="main"):
    """Place one regularly spaced stream on each route, starting at a random offset."""
    if boundary != "main":
        raise ValueError("Unknown boundary setting")
    _, exit_lanes, routes = SCENES[scene]
    total = sum(weight for weight, _, _ in routes)
    rng = random.Random(seed)
    events = []
    for route, (weight, rule, _) in enumerate(routes):
        headway = 3600 * total / (demand * exit_lanes * weight)
        offset = headway * rng.random()
        count = math.ceil((END - offset) / headway)
        for i in range(count):
            # Keep the original truncation to 0.1 s, including near an exact tick.
            tick = int(10 * (offset + i * headway))
            if tick < 10 * END:
                lane = departure_lane(rule, i, seed, weight)
                events.append((tick, route, lane))
    return assign_types(events, rng, p)


def make_input(path, scene, seed, p, demand, boundary="main"):
    events = planned(scene, seed, p, demand, boundary)
    with Path(path).open("w", encoding="utf-8") as stream:
        stream.write(route_header(scene))
        for i, (tick, route, lane, car) in enumerate(events):
            stream.write(
                f'<vehicle id="{car}{i}" type="v" route="r{route}" depart="{tick / 10:.1f}" '
                f'departLane="{lane}" departSpeed="max"/>\n'
            )
        stream.write("</routes>\n")
    return len(events)


def audit_case(key):
    """Record the larger trip, lane and lane-change files for a small set of cases."""
    scene, _, seed, demand, p, _ = key
    sample = seed == 101 and p in (0., .6, 1.)
    return demand == 5000 and (sample or (scene == "YTDJ" and p == 1.))


def simulate(key, exe, work, env):
    scene, boundary, seed, demand, p, mode = key
    name = f"{scene}_{boundary}_{seed}_{demand}_{p}_{mode}"
    routes = work / (name + ".rou.xml")
    raw = work / (name + ".csv")
    make_input(routes, scene, seed, p, demand, boundary)

    # Parallel runs share a working directory. Use a unique file prefix per case.
    command = [
        str(exe), os.path.relpath(NETWORKS / f"{scene}.net.xml", HERE),
        str(routes.relative_to(HERE)), str(raw.relative_to(HERE)),
        SCENES[scene][0], mode, str(seed), str(END),
    ]
    audit = audit_case(key)
    if audit:
        (work / (name + ".add.xml")).write_text(
            f'<additional><laneData id="obs" period="{PERIOD}" begin="0" end="{END}" '
            f'speedThreshold="0.1" file="{name}.lane.xml"/></additional>',
            encoding="ascii",
        )
        command.append(str((work / name).relative_to(HERE)))

    proc = subprocess.run(command, cwd=HERE, env=env, capture_output=True,
                          creationflags=getattr(subprocess, "BELOW_NORMAL_PRIORITY_CLASS", 0))
    if proc.stderr:
        print(name, proc.stderr.decode("utf-8", "replace")[:1000], file=sys.stderr)
    proc.check_returncode()

    rows = load_windows(raw, key)
    details = diagnostic(work / name, key, rows) if audit else None
    return key, rows, details


def load_windows(path, key):
    scene, boundary, seed, demand, p, _ = key
    events = planned(scene, seed, p, demand, boundary)
    return read_measurements(path, key, events, PERIOD, END)


def diagnostic(prefix, key, rows):
    """Compare the C++ exit count with tripinfo and break down the final minute by lane."""
    scene, boundary, seed, demand, p, mode = key
    edge, _, routes = SCENES[scene]
    details = dict(scene=scene, boundary=boundary, seed=seed, demand=demand, p=p, mode=mode)
    prefix = str(prefix)

    changes = ET.parse(prefix + ".lc.xml").findall("change")
    reasons = [change.get("reason").split("|")[0] for change in changes
               if WARM <= float(change.get("time")) < END]
    details["changes"] = len(reasons)
    for reason in ("keepRight", "speedGain", "strategic", "cooperative"):
        details["lc_" + reason] = reasons.count(reason)

    # Each vehicle ID contains its position in the sorted departure plan.
    plan = planned(scene, seed, p, demand, boundary)
    trips = ET.parse(prefix + ".trip.xml").findall("tripinfo")
    for seconds in (END - WARM, 60):
        start = END - seconds
        arrivals = []
        for trip in trips:
            if start <= float(trip.get("arrival")) < END:
                vehicle = int(trip.get("id")[1:])
                arrivals.append(plan[vehicle][1])
        exits = sum(row["exited"] for row in rows if row["end_s"] > start)
        if len(arrivals) != exits:
            raise ValueError(f"Exit count mismatch for {key} in last {seconds} s")
        for i in range(4):
            details[f"route{i}_exited_{seconds}s"] = arrivals.count(i) if i < len(routes) else None

    intervals = ET.parse(prefix + ".lane.xml").findall("interval")
    if len(intervals) != END // PERIOD:
        raise ValueError(f"Incomplete lane data for {key}")
    # Five columns of lane statistics cover the widest observation edge.
    # Leave unused lanes empty, so zero still means a measured zero.
    for i in range(5):
        lane = f"./edge[@id='{edge}']/lane[@id='{edge}_{i}']"
        records = [r for window in intervals if float(window.get("begin")) >= END - 60
                   for r in window.findall(lane)]
        seconds = sum(float(r.get("sampledSeconds")) for r in records)
        stopped = sum(float(r.get("waitingTime", 0)) for r in records)
        distance = sum(float(r.get("sampledSeconds")) * float(r.get("speed", 0)) for r in records)
        exits = sum(int(r.get("left")) + int(r.get("arrived")) for r in records)
        details[f"lane{i}_veh_s"] = round(seconds, 3) if records else None
        details[f"lane{i}_stopped_s"] = round(stopped, 3) if records else None
        details[f"lane{i}_v"] = round(distance / seconds, 5) if seconds else None
        details[f"lane{i}_out"] = exits if records else None
    return details


def write_csv(path, rows):
    with path.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def export(results, out):
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    runs, windows = [], []
    for key, rows in sorted(results):
        _, _, _, _, p, physical = key
        modes = physical
        if p == 0:
            modes = "IPD"
        elif p == 1 and physical == "I":
            modes = "IP"

        # runs.csv reports the 180 s after warm-up. windows.csv keeps
        # all eight windows, so readers can inspect how the run started.
        kept = [row for row in rows if row["end_s"] > WARM]
        for mode in modes:
            run = summary(key, mode, kept, WARM)
            run.update(
                requested_all=sum(r["requested"] for r in rows),
                entered_all=sum(r["entered"] for r in rows),
                collision_veh_all=sum(r["collision_veh"] for r in rows),
                teleport_all=sum(r["teleport"] for r in rows),
                last60_exited=sum(r["exited"] for r in rows[-2:]),
                zero_exit_windows=sum(r["exited"] == 0 for r in kept),
            )
            runs.append(run)
            for row in rows:
                windows.append(summary(key, mode, [row], row["end_s"] - PERIOD))

    write_csv(out / "windows.csv", windows)
    write_csv(out / "runs.csv", runs)
    actual = [run for run in runs if run["mode"] == run["executed_as"]]
    print(f"{len(actual)} SUMO runs, {len(runs)} rows, {len(windows)} windows including warm-up.")
    print("Collision vehicle-events, teleport starts (including warm-up):",
          sum(r["collision_veh_all"] for r in actual), sum(r["teleport_all"] for r in actual))


def export_diagnostics(details, out):
    if details:
        fields = ("scene", "boundary", "seed", "demand", "p", "mode")
        ordered = sorted(details, key=lambda row: tuple(row[field] for field in fields))
        write_csv(Path(out) / "diagnostics.csv", ordered)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--jobs", type=int, default=2)
    parser.add_argument("--exe", type=Path, help="Use a locally compiled simulator.")
    parser.add_argument("--out", type=Path, default=OUT)
    parser.add_argument("--scene", choices=tuple(SCENES))
    parser.add_argument("--boundary", choices=("main",))
    parser.add_argument("--seed", type=int, choices=SEEDS)
    parser.add_argument("--demand", type=int, choices=tuple(DEMANDS))
    parser.add_argument("--p", type=float)
    args = parser.parse_args()
    filters = (args.scene, args.boundary, args.seed, args.demand, args.p)
    selected = [key for key in cases()
                if all(want is None or want == value for want, value in zip(filters, key))]
    if not selected or args.jobs < 1:
        parser.error("No matching cases or invalid number of workers.")

    env = sumo_environment()
    start = time.monotonic()
    print(f"Running {len(selected)} physical cases. Results: {args.out.resolve()}", flush=True)
    with tempfile.TemporaryDirectory(prefix="fd_", dir=HERE) as temp:
        work = Path(temp)
        exe = simulator(work, env, args.exe)
        results, details = [], []
        with ThreadPoolExecutor(max_workers=args.jobs) as pool:
            for key, rows, info in pool.map(lambda k: simulate(k, exe, work, env), selected):
                results.append((key, rows))
                if info:
                    details.append(info)
                if len(results) % 10 == 0 or len(results) == len(selected):
                    print(f"{len(results)}/{len(selected)} in {time.monotonic() - start:.1f} s", flush=True)
        export(results, args.out)
        export_diagnostics(details, args.out)


if __name__ == "__main__":
    main()
