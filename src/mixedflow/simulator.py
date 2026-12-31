"""Shared road geometry, departure rules and measurements for the two SUMO experiments."""

import csv
import hashlib
import os
import subprocess
from collections import Counter
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
NETWORKS = ROOT / "data" / "net"
OUT = ROOT / "reproduced" / "custom"

# Recompute this pair after compiling a new Windows release. Normalize the
# source to LF for the digest so Git's checkout settings don't force a build.
SOURCE_SHA256 = "53ea42bd45ac438ea3d3aee36fcc8166c1f294d32c3b58ad16011ffb3ba7a27b"
BINARY_SHA256 = "f5c3518c03263691a0f31434bd288cbf62af790b239adc11b3eaecf9a5fbdf60"

# Each scene gives the observed edge, the number of exit lanes and its routes.
# Each route gives a relative demand, a lane choice and the edges in travel order.
# Demand is per exit lane, even where the observed section has more lanes.
SCENES = {
    "YTDJ": ("we_parallel", 3, [
        (2819, "best", "we_main_in we_parallel we_main_out"),
        (2185, "alternate2", "we_ramp_in we_parallel we_main_out"),
    ]),
    "RML": ("parallel", 3, [
        (4575, "best", "main_in parallel main_out"),
        (2012, "free", "ramp_in parallel main_out"),
    ]),
    "XAM-N6": ("top_weave", 5, [
        (3, "balanced", "top_main_in top_weave top_main_out"),
        (2, "balanced", "top_ramp_in top_weave top_ramp_out"),
    ]),
    "highD58": ("main", 3, [(1, "free", "main")]),
}

# All vehicles use the same SUMO safety and lane-change settings. The c/h
# prefix of their ID tells model.cpp which longitudinal controller to use.
VEHICLE_TYPE = (
    '<vType id="v" carFollowModel="Krauss" tau="0.1" accel="2" decel="4.5" '
    'emergencyDecel="9" sigma="0" length="5" minGap="2" maxSpeed="33.3" '
    'speedFactor="1" speedDev="0" laneChangeModel="LC2013"/>'
)


def departure_lane(rule, index, seed, weight):
    if rule == "balanced":
        # At XAM-N6 the two demand weights are also the two approach lane counts.
        return str((index + seed) % weight)
    if rule == "alternate2":
        return str((index + seed) % 2)
    return rule  # "best" and "free" are native SUMO options.


def assign_types(events, rng, p):
    """Sort the full plan before drawing vehicle types, including ties between routes."""
    events.sort()
    if p is None:  # The input export needs the original draws for all p.
        return [(tick, route, lane, rng.random()) for tick, route, lane in events]
    return [(tick, route, lane, "c" if rng.random() < p else "h")
            for tick, route, lane in events]


def route_header(scene, sweep=False):
    lines = ["<routes>", VEHICLE_TYPE]
    for i, (_, _, edges) in enumerate(SCENES[scene][2]):
        if sweep and scene == "highD58":
            edges += " discharge"
        lines.append(f'<route id="r{i}" edges="{edges}"/>')
    return "\n".join(lines) + "\n"


def check_modes(row, mode, key):
    """Check the partition of observed follower steps before calculating any shares."""
    cc, ch = row["Ncc"], row["Nch"]
    cooperating = row["Ncacc"]
    if (cc + ch != row["n_ACC"] + row["n_CACC"]
            or cc + ch + row["n_HDV"] != row["Npair"]
            or cooperating != row["n_CACC"]
            or row["Npair"] > row["N"]
            or row["N"] != row["commands"]):
        raise ValueError(f"Inconsistent follower counts for {key} at {row['end_s']} s")

    if ((mode == "I" and row["n_ACC"] != 0)
            or (mode == "P" and cooperating != cc)
            or (mode == "D" and cooperating > cc)):
        raise ValueError(f"Unexpected control mode for {key} at {row['end_s']} s")


def read_measurements(path, key, events, period, end):
    """Match the C++ counters to scheduled arrivals. Keep warm-up windows in this check."""
    def number(value):
        # C++ writes counts as integers. Preserve them as such when saving CSVs.
        if "." in value or "e" in value or "E" in value:
            return float(value)
        return int(value)

    with Path(path).open(encoding="utf-8") as stream:
        rows = [{k: number(v) for k, v in row.items()} for row in csv.DictReader(stream)]
    if [r["end_s"] for r in rows] != list(range(period, end + 1, period)):
        raise ValueError(f"Missing or out-of-order intervals for {key}")

    # Route schedules use tenths of a second. A departure at an interval
    # boundary belongs to the new interval, even if SUMO queues it at entry.
    ticks = 10 * period
    planned = Counter(t // ticks for t, _, _, _ in events)
    planned_cavs = Counter(t // ticks for t, _, _, car in events if car == "c")
    waiting = active = 0
    for i, row in enumerate(rows):
        row["requested"] = planned[i]
        row["requested_C"] = planned_cavs[i]
        waiting += planned[i] - row["entered"]
        active += row["entered"] - row["exited"]
        if waiting != row["waiting"] or active != row["active"]:
            raise ValueError(f"Vehicle balance failed for {key} at {row['end_s']} s")
        check_modes(row, key[-1], key)
    return rows


def divide(total, count):
    # An empty interval has no measured mean speed. Keep that CSV cell blank.
    return total / count if count else None


def summary(key, mode, rows, begin):
    """Pool distances and times first so crowded intervals have their proper weight."""
    scene, boundary, seed, demand, p, executed = key
    edge, lanes, _ = SCENES[scene]
    end = rows[-1]["end_s"]
    duration = end - begin
    data = dict(scene=scene, boundary=boundary, seed=seed, demand=demand, p=p,
                mode=mode, executed_as=executed, obs=edge, exit_lanes=lanes,
                start_s=begin, end_s=end)

    # Queue length and the number of cars still on the road are snapshots.
    for field in rows[0]:
        if field in ("end_s", "waiting", "active", "lane_m"):
            data[field] = rows[-1][field]
        else:
            data[field] = sum(r[field] for r in rows)

    # q_out and q_in are boundary counts per exit lane. The fundamental
    # diagram uses q instead, measured inside the observation edge.
    hourly = 3600 / (lanes * duration)
    area = data["lane_m"] * duration
    data["q_out"] = hourly * data["exited"]
    data["q_in"] = hourly * data["entered"]
    data["k"] = 1000 * data["T_s"] / area
    data["v"] = divide(data["D_m"], data["T_s"])
    data["q"] = 3600 * data["D_m"] / area
    data["p_local"] = divide(data["Tc_s"], data["T_s"])
    data["p_in"] = divide(data["entered_C"], data["entered"])
    data["cc_share"] = divide(data["Ncc"], data["Npair"])
    data["cacc_share"] = divide(data["Ncacc"], data["Npair"])

    # I lets a CAV cooperate even behind an HDV. Count only CC pairs for r.
    cooperative_cc = data["Ncc"] if mode == "I" else data["Ncacc"]
    data["r_actual"] = divide(cooperative_cc, data["Ncc"])
    data["r_mean"] = divide(data["sum_rcc"], data["Ncc"])
    data["override_rate"] = divide(data["overrides"], data["checks"])
    data["mean_abs_dv"] = divide(data["absolute_dv"], data["checks"])
    data["mean_stopped"] = data["stopped_s"] / duration
    return {k: round(v, 11) if isinstance(v, float) else v for k, v in data.items()}


def sumo_environment():
    env = os.environ.copy()
    if not env.get("SUMO_HOME"):
        raise RuntimeError("Set SUMO_HOME to the directory containing bin and tools.")
    binaries = Path(env["SUMO_HOME"]) / "bin"
    if not (binaries / "libsumocpp.dll").is_file():
        raise FileNotFoundError(f"Cannot find libsumocpp.dll in {binaries}")
    env["PATH"] = str(binaries) + os.pathsep + env["PATH"]
    return env


def find_vcvars(env):
    """Respect an explicit toolchain, then try Visual Studio's installation locator."""
    if env.get("VCVARS64"):
        return Path(env["VCVARS64"].strip('"'))
    if env.get("VCToolsInstallDir"):
        return None  # Already in an x64 developer shell.
    programs = Path(env.get("ProgramFiles(x86)", r"C:\Program Files (x86)"))
    studio = programs / "Microsoft Visual Studio"
    vswhere = studio / "Installer" / "vswhere.exe"
    startup = Path("VC/Auxiliary/Build/vcvars64.bat")
    if vswhere.is_file():
        location = subprocess.check_output(
            [str(vswhere), "-latest", "-products", "*", "-requires",
             "Microsoft.VisualStudio.Component.VC.Tools.x86.x64",
             "-property", "installationPath", "-utf8"],
            encoding="utf-8-sig", env=env,
        ).strip()
        if location:
            return Path(location) / startup
    return studio / "2022" / "BuildTools" / startup


def build(work, env):
    """Compile once per batch with the MSVC x64 compiler and the local SUMO headers."""
    vc = find_vcvars(env)
    commands = ["@echo off"]
    if vc is not None:
        if not vc.is_file():
            raise FileNotFoundError("Use an MSVC x64 Native Tools shell or set VCVARS64 to vcvars64.bat.")
        env["FD_VC"] = str(vc)
        commands.extend(['call "%FD_VC%"', "if errorlevel 1 exit /b 1"])

    # Both drivers create the batch folder inside this directory. Passing
    # relative names to cl also works when the repository path contains Chinese.
    folder = work.relative_to(HERE)
    commands.append(
        r'cl /nologo /EHsc /std:c++17 /utf-8 /O2 /MD /I"%SUMO_HOME%\include" '
        r'model.cpp "%SUMO_HOME%\bin\libsumocpp.lib" '
        fr'/Fo"{folder}\model.obj" /Fe:"{folder}\model.exe"'
    )
    script = work / "build.cmd"
    script.write_text("\n".join(commands) + "\n", encoding="ascii")
    subprocess.run(["cmd.exe", "/d", "/c", str(script.relative_to(HERE))],
                   cwd=HERE, env=env, check=True)
    return work / "model.exe"


def simulator(work, env, exe=None):
    """Use an explicit executable, a matching Windows release, or a local build."""
    if exe is not None:
        return Path(exe).resolve()

    # A source change, even just a comment, should trigger recompilation.
    binary = HERE / "model.exe"
    if os.name == "nt" and binary.is_file() and env.get("MIXEDFLOW_BUILD") != "1":
        source = (HERE / "model.cpp").read_bytes().replace(b"\r\n", b"\n")
        source_digest = hashlib.sha256(source).hexdigest()
        binary_digest = hashlib.sha256(binary.read_bytes()).hexdigest()
        if source_digest == SOURCE_SHA256 and binary_digest == BINARY_SHA256:
            print("Using the bundled Windows build. Set MIXEDFLOW_BUILD=1 to compile model.cpp.")
            return binary
    return build(work, env)
