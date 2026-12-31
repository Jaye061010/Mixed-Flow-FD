"""Watch one run through TraCI or save the exact traffic state for Figure 3."""

import argparse
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import threading
import time
import xml.etree.ElementTree as ET

from . import demand_sweep, fixed_demand
from .export_inputs import FRAMES, write_xml
from .road_markings import CAMERA, lane_paint, style
from .simulator import NETWORKS, SCENES

# Use the Python client from the SUMO installation that owns the running server.
HOME = Path(os.environ.get("SUMO_HOME") or Path(shutil.which("sumo-gui") or ".").resolve().parents[1])
sys.path.insert(0, str(HOME / "tools"))
import traci
from sumolib.miscutils import getFreeSocketPort
from traci import constants as tc

EXPERIMENTS = {
    "demo": "Figure 3: explore a road",
    "fig4": "Figures 4 and 5: demand and speed sweep",
    "fig6": "Figure 6: high fixed demand",
}
MODES = {"D": "D: both degradation mechanisms", "P": "P: reliable CAV links", "I": "I: ideal cooperation"}
HDV, ACC, CACC, FREE = range(4)
COLORS = ((177, 183, 191),) + ((58, 132, 210),) * 3
FIELDS = (tc.VAR_SPEED, tc.VAR_ACCELERATION, tc.VAR_ROAD_ID, tc.VAR_ALLOWED_SPEED, tc.VAR_LEADER)
MASK = (1 << 64) - 1


def threshold(seed, follower, leader):
    """Match the unsigned 64-bit operations in model.cpp for one ordered pair."""
    z = (seed * 0x9E3779B97F4A7C15 + (follower << 32) + leader) & MASK
    z = ((z ^ (z >> 30)) * 0xBF58476D1CE4E5B9) & MASK
    z = ((z ^ (z >> 27)) * 0x94D049BB133111EB) & MASK
    return ((z ^ (z >> 31)) >> 11) / 9007199254740992.0


def link_availability(state, lengths):
    """Compute density and mean speed from the same snapshot for all cars on an edge."""
    counts = {edge: 0 for edge in lengths}
    speeds = {edge: 0.0 for edge in lengths}
    for vehicle in sorted(state):
        car = state[vehicle]
        edge = car[tc.VAR_ROAD_ID]
        if edge in counts:
            counts[edge] += 1
            speeds[edge] += car[tc.VAR_SPEED]

    rates = {}
    for edge, count in counts.items():
        density_term = 0.02 * 1000.0 * count / lengths[edge]
        speed_term = 0.01 * speeds[edge] / max(count, 1)
        rates[edge] = 1.0 / (1.0 + math.exp(-3.0 + density_term + speed_term))
    return rates


def speed_command(vehicle, state, rate, policy, seed):
    """Read the previous step's measurements before issuing any new speed commands."""
    car = state[vehicle]
    speed = car[tc.VAR_SPEED]
    cav = vehicle.startswith("c")
    mode = FREE if cav else HDV
    acceleration = 2.0 if cav else 2.0 * (1.0 - math.pow(speed / 33.3, 4))
    lead = car[tc.VAR_LEADER]
    pair = False
    if lead and lead[0]:
        leader, distance = lead
        gap = distance + 2.0  # TraCI excludes the configured minGap.
        dv = speed - state[leader][tc.VAR_SPEED]
        pair = cav and leader.startswith("c")
        cooperate = cav and policy == "I"
        if pair and policy != "I":
            cooperate = policy == "P" or threshold(seed, int(vehicle[1:]), int(leader[1:])) < rate

        if cooperate:
            mode = CACC
            acceleration = state[leader][tc.VAR_ACCELERATION] + 0.2 * (gap - 2.0 - 0.6 * speed) - 3.0 * dv
        elif cav:
            mode = ACC
            acceleration = 0.23 * (gap - 2.0 - 1.1 * speed) - 0.07 * dv
        else:
            desired = 2.0 + 1.5 * speed + speed * dv / 4.0
            acceleration -= 2.0 * math.pow(desired / max(0.01, gap), 2)

    bounded = min(2.0, max(-4.5, acceleration))
    command = max(0.0, min(33.3, car[tc.VAR_ALLOWED_SPEED], speed + 0.1 * bounded))
    return command, mode, pair


def save_frame(args, view, step, state, modes, commands):
    """SUMO saves positions. Keep colours and the next commands beside the saved state."""
    traci.simulation.saveState(str(args.pick / f"{args.scene}.state.xml"))
    vehicles = {}
    for vehicle, car in state.items():
        vehicles[vehicle] = [
            modes[vehicle], car[tc.VAR_SPEED],
            traci.vehicle.getLaneID(vehicle), traci.vehicle.getLanePosition(vehicle),
        ]
    frame = {
        "time": step / 10, "demand": args.demand, "p": args.p, "seed": args.seed,
        "view": view, "mode": args.mode, "cmd": commands, "vehicles": vehicles,
    }
    (args.pick / f"{args.scene}.json").write_text(json.dumps(frame), encoding="utf-8")


def set_camera(bounds, margin):
    x0, x1, y = bounds
    view = traci.gui.getIDList()[0]
    traci.gui.setSchema(view, "real world")
    traci.gui.setBoundary(view, x0, y - margin, x1, y + margin)
    return view


def steps(args, lengths, bounds):
    if not args.test:
        view = set_camera(bounds, 5)
    observation = SCENES[args.scene][0]
    frame_step = round(10 * FRAMES[args.scene][1])
    interval = demand_sweep.BINS if args.experiment == "fig4" else fixed_demand.PERIOD
    last = {}
    entered = exited = samples = pairs = cooperative = 0
    speed_sum = 0.0
    started = time.monotonic()

    for step in range(1, args.end * 10 + 1):
        traci.simulationStep()
        new = traci.simulation.getDepartedIDList()
        for vehicle in new:
            traci.vehicle.subscribe(vehicle, FIELDS, parameters={tc.VAR_LEADER: ("d", 500.0)})
        entered += len(new)
        exited += traci.simulation.getArrivedNumber()

        state = traci.vehicle.getAllSubscriptionResults()
        rates = link_availability(state, lengths)
        commands = {}
        counts = [0] * 4
        for vehicle, car in state.items():
            edge = car[tc.VAR_ROAD_ID]
            # Internal junction links have no rate of their own.
            rate = rates.get(edge, rates[observation])
            command, mode, pair = speed_command(vehicle, state, rate, args.mode, args.seed)
            traci.vehicle.setSpeed(vehicle, command)
            if edge == observation:
                samples += 1
                speed_sum += car[tc.VAR_SPEED]
                pairs += pair
                cooperative += mode == CACC
            counts[mode] += 1
            if args.pick and step == frame_step:
                commands[vehicle] = command
            if (not args.test or args.pick) and last.get(vehicle) != mode:
                traci.vehicle.setColor(vehicle, COLORS[mode])
                last[vehicle] = mode

        if step == frame_step:
            if args.pick:
                save_frame(args, bounds, step, state, last, commands)
            if args.shots and not args.test:
                print(f"Frame {step / 10} s: HDV/ACC/CACC/free {counts}", flush=True)
                traci.gui.screenshot(view, f"{args.scene}_{step / 10:g}.png", 1680, 378)

        if step % (10 * interval) == 0:
            stats = ""
            if args.experiment == "fig4":
                # The 0.1 s sample duration is folded into both conversion factors.
                area = lengths[observation] * interval
                stats = f" k={100 * samples / area:.9f} q={360 * speed_sum / area:.9f}"
            print(f"{step // 10:3d}s  in={entered} out={exited} active={len(state)} "
                  f"N={samples} Ncc={pairs} Ncacc={cooperative}{stats}   "
                  f"elapsed={time.monotonic() - started:.1f}s", flush=True)
            entered = exited = samples = pairs = cooperative = 0
            speed_sum = 0.0


def sumo_command(gui, network, seed):
    name = "sumo-gui" if gui else "sumo"
    exe = HOME / "bin" / (name + ".exe" if os.name == "nt" else name)
    return [
        str(exe), "-n", network, "--seed", str(seed), "--step-length", "0.1",
        "--no-step-log", "true", "--duration-log.disable", "true",
        "--time-to-teleport", "-1", "--collision.action", "warn", "--collision.mingap-factor", "0",
        "--xml-validation", "never", "--xml-validation.net", "never",
    ]


def stop_requested(args):
    return args.stop and args.stop.exists()


def drive(args):
    bounds = CAMERA[args.scene]
    sweep = args.experiment == "fig4"
    if sweep and args.scene == "highD58":
        bounds = (240.0, 430.0, bounds[2])  # Include the outlet speed sign.
    write_xml(Path.cwd(), args.scene, args.seed, args.p, "sweep" if sweep else args.demand)
    lengths = {}
    for edge in ET.parse("network.net.xml").iter("edge"):
        if not edge.get("id").startswith(":"):
            lengths[edge.get("id")] = sum(float(lane.get("length")) for lane in edge.findall("lane"))

    command = sumo_command(not args.test, "network.net.xml", args.seed)
    command += ["-r", "routes.rou.xml", "--save-state.precision", "13", "--save-state.rng", "true"]
    extra = ["single.add.xml"] if sweep else []
    if not args.test:
        # A vehicle can be visible before its first TraCI update.
        routes = ET.parse("routes.rou.xml")
        for car in routes.findall("vehicle"):
            color = COLORS[ACC] if car.get("id").startswith("c") else COLORS[HDV]
            car.set("color", ",".join(map(str, color)))
        routes.write("routes.rou.xml", encoding="utf8")
        Path("style.xml").write_text(style(args.scene), encoding="utf-8")
        lane_paint(args.scene, "network.net.xml", bounds)
        extra.append("paint.add.xml")
        command += ["--gui-settings-file", "style.xml", "--start", "--delay", str(args.delay),
                    "--quit-on-end", "--window-size", "1280,600", "--window-pos", "24,40"]
    if extra:
        command += ["--additional-files", ",".join(extra)]

    port = getFreeSocketPort()
    process = subprocess.Popen(command + ["--remote-port", str(port)])
    done = threading.Event()

    def watch_stop_button():
        # A paused SUMO window can block simulationStep(), so the stop button
        # needs a thread that doesn't depend on the step loop returning.
        deadline = time.monotonic() + 60 + args.delay * args.end / 100.0
        while not done.wait(0.15):
            if process.poll() is not None:
                return
            if stop_requested(args) or (args.shots and time.monotonic() > deadline):
                process.terminate()
                return

    threading.Thread(target=watch_stop_button, daemon=True).start()
    try:
        time.sleep(0.55)
        if not stop_requested(args):
            traci.init(port, host="127.0.0.1", numRetries=15, proc=process)
            steps(args, lengths, bounds)
    except (traci.exceptions.TraCIException, traci.exceptions.FatalTraCIError, OSError) as error:
        if not stop_requested(args):
            if args.test or (args.shots and not list(Path.cwd().glob("*.png"))):
                raise
            print("SUMO-GUI closed:", error)
    finally:
        done.set()
        close_session(process)


def close_session(process):
    # The window may have been closed by the user, or paused just as we finished.
    timer = threading.Timer(3, lambda: process.terminate() if process.poll() is None else None)
    timer.start()
    try:
        if traci.isLoaded():
            traci.close(wait=False)
    except (traci.exceptions.FatalTraCIError, OSError):
        pass
    finally:
        try:
            process.wait(timeout=4)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait(timeout=4)
        timer.cancel()


def render(scene, saved, target):
    """Replay a Figure 3 frame. Check every lane, position and speed before drawing it."""
    meta = json.loads((saved / f"{scene}.json").read_text(encoding="utf-8"))
    target.mkdir(parents=True, exist_ok=True)
    shutil.copyfile(NETWORKS / f"{scene}.net.xml", "road.net.xml")
    shutil.copyfile(saved / f"{scene}.state.xml", "frame.xml")
    Path("style.xml").write_text(style(scene), encoding="utf-8")
    lane_paint(scene, "road.net.xml")
    command = sumo_command(True, "road.net.xml", meta["seed"])
    port = getFreeSocketPort()
    command += [
        "--additional-files", "paint.add.xml", "--load-state", "frame.xml",
        "--gui-settings-file", "style.xml", "--start", "--quit-on-end", "--delay", "30",
        "--window-size", "1050,500", "--window-pos", "45,60", "--error-log", "sumo-error.txt",
        "--remote-port", str(port),
    ]
    process = subprocess.Popen(command)
    timeout = threading.Timer(45, lambda: process.terminate() if process.poll() is None else None)
    timeout.start()
    try:
        time.sleep(1.7)
        traci.init(port, host="127.0.0.1", numRetries=15, proc=process)
        view = set_camera(CAMERA[scene], 4)
        ids = traci.vehicle.getIDList()
        assert set(ids) == set(meta["vehicles"])
        assert abs(traci.simulation.getTime() - meta["time"]) < 1e-5
        for vehicle in ids:
            mode, speed, lane, position = meta["vehicles"][vehicle]
            assert traci.vehicle.getLaneID(vehicle) == lane
            assert abs(traci.vehicle.getLanePosition(vehicle) - position) < 1e-6
            assert abs(traci.vehicle.getSpeed(vehicle) - speed) < 1e-6
            traci.vehicle.setColor(vehicle, COLORS[mode])
            traci.vehicle.setSpeed(vehicle, meta["cmd"][vehicle])
        print(scene, meta["time"], "s:", len(ids), "vehicles checked", flush=True)
        time.sleep(0.12)
        traci.gui.screenshot(view, "frame.png", 1680, 378)
        # SUMO writes the requested screenshot on the next rendered step.
        traci.simulationStep()
        time.sleep(0.2)
        traci.simulationStep()
    finally:
        close_session(process)
        timeout.cancel()
        if Path("sumo-error.txt").exists():
            print(Path("sumo-error.txt").read_text(encoding="utf-8", errors="replace")[:500])
    shutil.copyfile("frame.png", target / f"{scene}.png")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scene", nargs="?", choices=SCENES, default="YTDJ")
    parser.add_argument("--experiment", choices=EXPERIMENTS, default="demo")
    parser.add_argument("--p", type=float, default=.6)
    parser.add_argument("--seed", type=int, default=101)
    parser.add_argument("--mode", choices=MODES, default="D")
    parser.add_argument("--demand", type=int, help="Vehicles per hour per exit lane")
    parser.add_argument("--delay", type=int, help="Display delay in milliseconds")
    parser.add_argument("--end", type=int, help="Stop after this many seconds of simulation")
    parser.add_argument("--test", action="store_true", help="Use sumo instead of sumo-gui")
    parser.add_argument("--stop", type=Path, help=argparse.SUPPRESS)
    parser.add_argument("--shots", type=Path, help="Save viewport captures here")
    parser.add_argument("--pick", type=Path, help="Save the Figure 3 vehicle state here")
    parser.add_argument("--render", nargs=2, type=Path, metavar=("STATES", "SHOTS"))
    parser.add_argument("--menu", action="store_true")
    args = parser.parse_args()
    if args.menu:
        from .viewer_menu import menu
        return menu(EXPERIMENTS, MODES)

    sweep = args.experiment == "fig4"
    duration = demand_sweep.END if sweep else fixed_demand.END
    args.end = min(duration, args.end) if args.end is not None else duration
    if args.delay is None:
        args.delay = 3 if sweep else 65
    if args.end < 1 or args.delay < 0 or not 0 <= args.p <= 1:
        parser.error("Check --end, --delay and --p.")
    if sweep:
        if args.mode != "D" or args.demand is not None:
            parser.error("fig4 requires D and the scheduled demand")
    elif args.experiment == "fig6":
        if args.demand not in (None, 5000):
            parser.error("fig6 requires 5000 veh/h per exit lane")
        args.demand = 5000
    elif args.demand is None:
        args.demand = FRAMES[args.scene][0]
    if not sweep and args.demand <= 0:
        parser.error("Demand must be positive.")

    # SUMO stores some paths relative to its working directory. Keep one
    # directory per run and only copy back files explicitly requested.
    if args.stop:
        args.stop = args.stop.resolve()
    if args.pick:
        args.pick = args.pick.resolve()
        args.pick.mkdir(exist_ok=True, parents=True)
    if args.shots:
        args.shots = args.shots.resolve()
        args.shots.mkdir(exist_ok=True, parents=True)
    if args.render:
        args.render = [path.resolve() for path in args.render]
    previous = Path.cwd()
    with tempfile.TemporaryDirectory(prefix="sumo_fd_") as temp:
        os.chdir(temp)
        try:
            if args.render:
                return render(args.scene, *args.render)
            print(EXPERIMENTS[args.experiment], args.scene, "p =", args.p, MODES[args.mode],
                  "seed =", args.seed, "demand =", args.demand or "400-5000", flush=True)
            print("Grey: HDV    Blue: CAV (including ACC)", flush=True)
            drive(args)
        finally:
            os.chdir(previous)
            if args.shots:
                for image in Path(temp).glob("*.png"):
                    shutil.copy2(image, args.shots / image.name)


if __name__ == "__main__":
    main()
