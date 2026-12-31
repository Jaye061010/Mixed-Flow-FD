"""Vary demand and downstream speed to trace the fundamental diagram.

road_fd.csv contains one row every 10 s, including the 60 s warm-up.
The first three seeds supply the calibration data. The other fifteen
are reserved for the independent comparison in Table 3.
"""

import argparse
import csv
import math
import random
import subprocess
import tempfile
import time
import xml.etree.ElementTree as ET
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

from . import fixed_demand
from .simulator import (
    HERE, NETWORKS, OUT, SCENES, assign_types, departure_lane, read_measurements,
    route_header, simulator, summary, sumo_environment,
)
from .theory import P_LIST

P = P_LIST
SEEDS = fixed_demand.SEEDS + tuple(101 * i for i in range(4, 19))
BINS = 10  # seconds in one observation window
GATES = {
    "YTDJ": ["we_main_out"],
    "RML": ["main_out"],
    "XAM-N6": ["top_main_out", "top_ramp_out"],
    "highD58": ["discharge"],
}

# Each entry gives a duration, label, demand per exit lane and speed limit (m/s).
# None restores the original limit. Leave demand high as the queue clears.
DEMAND_LEVELS = (400, 800, 1200, 1400, 1600, 1800, 2000, 2200, 2500, 2800, 3200, 4000, 5000)
SPEED_LIMITS = (12., 8., 5., 3., 1.5, .5)
PROGRAM = [(60, "warm", 400, None)]
PROGRAM.extend((60, "rise", demand, None) for demand in DEMAND_LEVELS)
PROGRAM.extend((120, "queue", 5000, speed) for speed in SPEED_LIMITS)
PROGRAM.append((120, "release", 5000, None))
END = sum(phase[0] for phase in PROGRAM)


def phases():
    start = 0
    for i, (duration, stage, demand, cap) in enumerate(PROGRAM):
        yield i, start, duration, stage, demand, cap
        start += duration


def plan(scene, seed, p):
    """Preserve the fractional vehicle count when demand changes at a phase boundary."""
    _, lanes, paths = SCENES[scene]
    total = sum(weight for weight, _, _ in paths)
    rng = random.Random(seed)
    events = []
    for route, (weight, rule, _) in enumerate(paths):
        offset = rng.random()
        expected = 0.
        i = 0
        for _, start, duration, _, demand, _ in phases():
            rate = demand * lanes * weight / (3600 * total)
            # A car departs when cumulative scheduled arrivals reach i + offset.
            while i + offset < expected + rate * duration:
                tick = int(10 * (start + (i + offset - expected) / rate))
                if tick < 10 * END:
                    lane = departure_lane(rule, i, seed, weight)
                    events.append((tick, route, lane))
                i += 1
            expected += rate * duration
    return assign_types(events, rng, p)


def demand(path, scene, seed, p):
    root = ET.fromstring(route_header(scene, sweep=True) + "</routes>")
    events = plan(scene, seed, p)
    for i, (tick, route, lane, car) in enumerate(events):
        ET.SubElement(root, "vehicle", id=f"{car}{i}", type="v", route=f"r{route}",
                      depart=f"{tick / 10:.1f}", departLane=lane, departSpeed="max")
    ET.ElementTree(root).write(path, encoding="utf-8")
    return events


def add_highd_outlet(xml):
    """Place an 80 m discharge section after highD's 400 m observation edge."""
    root = xml.getroot()
    xml.find("location").set("convBoundary", "0,-10.63,480,0")
    junction = xml.find("./junction[@id='end']")
    junction.set("type", "priority")
    outlet = ET.Element("edge", {"id": "discharge", "from": "end", "to": "sink", "priority": "-1"})
    root.insert(list(root).index(junction), outlet)

    for i, lane in enumerate(xml.findall("./edge[@id='main']/lane")):
        y = lane.get("shape").split()[-1].split(",")[1]
        ET.SubElement(outlet, "lane", id=f"discharge_{i}", index=str(i),
                      speed=lane.get("speed"), width=lane.get("width"),
                      length="80.00", shape=f"400.00,{y} 480.00,{y}")
        ET.SubElement(junction, "request", index=str(i), response="000", foes="000", cont="0")

    ET.SubElement(root, "junction", id="sink", type="dead_end", x="480", y="0",
                  incLanes="discharge_0 discharge_1 discharge_2", intLanes="", shape="480,-10.63 480,0")
    for i in range(3):
        ET.SubElement(root, "connection", {
            "from": "main", "to": "discharge", "fromLane": str(i), "toLane": str(i),
            "dir": "s", "state": "M",
        })


def network(path, scene):
    xml = ET.parse(NETWORKS / f"{scene}.net.xml")
    if scene == "highD58":
        add_highd_outlet(xml)
    xml.write(path, encoding="utf-8")
    return xml


def signs(scene, xml, path):
    """Write SUMO speed signs and keep the exact 0.1 s schedules for the CSV."""
    additional = ET.Element("additional")
    schedules = {}
    for edge in GATES[scene]:
        if edge == SCENES[scene][0]:
            raise ValueError("Do not change speed inside the observation area")
        lanes = xml.findall(f"./edge[@id='{edge}']/lane")
        original = float(lanes[0].get("speed"))
        sign = ET.SubElement(additional, "variableSpeedSign", id="gate_" + edge,
                             lanes=" ".join(lane.get("id") for lane in lanes))
        ET.SubElement(sign, "step", time="0", speed=str(original))
        previous = original
        trajectory = []
        for _, start, duration, _, _, cap in phases():
            target = original if cap is None else min(original, cap)
            # Change the limit by at most 0.15 m/s per tick. The boundary
            # itself retains the old value until the first step at t + 0.1.
            steps = math.ceil(abs(target - previous) / .15)
            for i in range(1, steps + 1):
                speed = previous + (target - previous) * i / steps
                ET.SubElement(sign, "step", time=f"{start + i / 10:.1f}", speed=f"{speed:.8f}")
            for i in range(duration * 10):
                speed = previous + (target - previous) * i / steps if i < steps else target
                trajectory.append(speed)
            previous = target
        schedules[edge] = trajectory

    ET.SubElement(additional, "laneData", id="monitor", period=str(BINS), begin="0",
                  end=str(END), speedThreshold="0.1", file="single.lane.xml")
    ET.ElementTree(additional).write(path, encoding="utf-8")
    return schedules


def trial(key, exe, folder):
    scene, seed, p, mode = key
    folder.mkdir(exist_ok=True, parents=True)
    net = network(folder / "network.net.xml", scene)
    inputs = demand(folder / "routes.rou.xml", scene, seed, p)
    profiles = signs(scene, net, folder / "single.add.xml")

    edge = SCENES[scene][0]
    command = [
        str(exe), "network.net.xml", "routes.rou.xml", "raw.csv",
        edge, mode, str(seed), str(END), "single", str(BINS),
    ]
    started = time.monotonic()
    proc = subprocess.run(command, cwd=folder, env=sumo_environment(), capture_output=True,
                          creationflags=getattr(subprocess, "BELOW_NORMAL_PRIORITY_CLASS", 0))
    if proc.stderr:
        print(key, proc.stderr.decode("utf-8", "replace")[:1200], flush=True)
    proc.check_returncode()
    rows = read_windows(key, folder, inputs, profiles)
    return rows, time.monotonic() - started


def read_windows(key, folder, inputs, profiles):
    scene, seed, p, mode = key
    raw = read_measurements(folder / "raw.csv", key, inputs, BINS, END)
    intervals = ET.parse(folder / "single.lane.xml").findall("interval")
    if len(intervals) != END // BINS:
        raise ValueError(f"Missing lane data for {key}")

    rows = []
    for phase, start, duration, stage, demand_rate, cap in phases():
        run = (scene, "downstream", seed, demand_rate, p, mode)
        for begin in range(start, start + duration, BINS):
            i = begin // BINS
            row = summary(run, mode, [raw[i]], begin)
            row.update(stage=stage, phase=phase, gate_target=cap,
                       obs_limit=33.3 if scene == "highD58" else 16.67)

            window = intervals[i]
            if float(window.get("begin")) != begin:
                raise ValueError(f"Lane interval mismatch for {key} at {begin} s")
            observed = window.findall(f"./edge[@id='{row['obs']}']/lane")
            row["lane_changes"] = sum(int(lane.get("laneChangedFrom")) for lane in observed)

            # gate*_start/end are the signs. gate*_v is the speed SUMO
            # measured on those lanes, weighted by vehicle seconds.
            for j, (edge, speeds) in enumerate(profiles.items()):
                row[f"gate{j}_start"] = round(speeds[10 * begin], 6)
                row[f"gate{j}_end"] = round(speeds[10 * (begin + BINS) - 1], 6)
                lanes = window.findall(f"./edge[@id='{edge}']/lane")
                seconds = sum(float(lane.get("sampledSeconds")) for lane in lanes)
                distance = sum(float(lane.get("sampledSeconds")) * float(lane.get("speed", 0))
                               for lane in lanes)
                row[f"gate{j}_v"] = round(distance / seconds, 4) if seconds else None
            rows.append(row)
    return rows


def save(rows, path):
    # XAM-N6 has two downstream gates. Other scenes leave gate1_* blank.
    fields = (
        "scene seed p mode obs obs_limit lane_m start_s end_s stage phase demand gate_target "
        "gate0_start gate0_end gate0_v gate1_start gate1_end gate1_v requested requested_C "
        "entered entered_C exited exited_C waiting active collision_veh teleport brake_steps "
        "min_acc stopped_s lane_changes T_s D_m Tc_s k q v p_local N Npair Ncc Nch Ncacc sum_rcc "
        "switches same_pair_switches overrides checks "
        "n_HDV sum_v_HDV sum_gap_HDV n_ACC sum_v_ACC sum_gap_ACC n_CACC sum_v_CACC sum_gap_CACC"
    ).split()
    with path.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fields, extrasaction="ignore")
        writer.writeheader()
        writer.writerows(rows)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--jobs", type=int, default=2)
    parser.add_argument("--scene", choices=tuple(SCENES))
    parser.add_argument("--seed", type=int, choices=SEEDS)
    parser.add_argument("--p", type=float, choices=P)
    parser.add_argument("--mode", choices=tuple("IPD"), default="D")
    parser.add_argument("--exe", type=Path, help="Use a locally compiled simulator.")
    parser.add_argument("--out", type=Path, default=OUT / "road_fd.csv")
    args = parser.parse_args()
    if args.jobs < 1:
        parser.error("Set --jobs to a positive worker count.")

    env = sumo_environment()
    keys = []
    for seed in SEEDS:
        if args.seed is not None and seed != args.seed:
            continue
        for p in P:
            if args.p is not None and p != args.p:
                continue
            for scene in SCENES:
                if args.scene is None or scene == args.scene:
                    keys.append((scene, seed, p, args.mode))

    args.out.parent.mkdir(parents=True, exist_ok=True)
    started = time.monotonic()
    print(f"{len(keys)} physical runs, {END} seconds each", flush=True)
    with tempfile.TemporaryDirectory(prefix="road_fd_", dir=HERE) as temp:
        work = Path(temp)
        exe = simulator(work, env, args.exe)

        def one(key):
            with tempfile.TemporaryDirectory(dir=work) as folder:
                rows, elapsed = trial(key, exe, Path(folder))
                if len(keys) <= 8:
                    print(key, round(elapsed, 1), "s", flush=True)
                return rows

        # Preserve seed/p/scene order regardless of which worker finishes first.
        rows = []
        with ThreadPoolExecutor(max_workers=args.jobs) as pool:
            for i, part in enumerate(pool.map(one, keys), 1):
                rows.extend(part)
                if i % 44 == 0 or i == len(keys):
                    staging = work / "progress.csv"
                    save(rows, staging)
                    staging.replace(args.out)
                    print(f"{i}/{len(keys)} complete in {time.monotonic() - started:.1f} s", flush=True)


if __name__ == "__main__":
    main()
