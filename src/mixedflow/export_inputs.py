"""Export a schedule for inspection or generate the SUMO XML files for one case.

The XML files set routes, vehicles and signs. Running the paper's controller
also requires model.cpp. See fixed_demand and demand_sweep for the drivers.
"""

import argparse
import csv
from pathlib import Path

from . import demand_sweep, fixed_demand, theory
from .simulator import NETWORKS, ROOT, SCENES

OUT = ROOT / "reproduced" / "inputs"
# Figure 3 uses a separate set of demand rates and screenshot times (s).
FRAMES = {"YTDJ": (1400, 121.7), "RML": (1000, 180.), "XAM-N6": (1000, 176.5), "highD58": (1000, 70.5)}


def plan_id(scene, seed, profile):
    return f"{scene}_{seed}_{profile}"


def cases():
    """One row per simulation. Keep the paper's original CSV labels for comparison."""
    for seed in demand_sweep.SEEDS:
        group = "标定" if seed in fixed_demand.SEEDS else "检验"
        for p in demand_sweep.P:
            for scene in SCENES:
                yield plan_id(scene, seed, "sweep"), scene, seed, "sweep", p, "D", group

    for scene, _, seed, demand, p, mode in fixed_demand.cases():
        group = "表4和图6" if demand == 5000 else "补充工况"
        yield plan_id(scene, seed, demand), scene, seed, str(demand), p, mode, group


def write_xml(dest, scene, seed, p, profile):
    dest = Path(dest)
    dest.mkdir(exist_ok=True, parents=True)
    net = dest / "network.net.xml"
    routes = dest / "routes.rou.xml"
    if profile == "sweep":
        network = demand_sweep.network(net, scene)
        demand_sweep.signs(scene, network, dest / "single.add.xml")
        demand_sweep.demand(routes, scene, seed, p)
    else:
        net.write_bytes((NETWORKS / f"{scene}.net.xml").read_bytes())
        fixed_demand.make_input(routes, scene, seed, p, int(profile))


def save(path, fields, rows):
    with path.open("w", encoding="utf-8-sig", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(fields.split())
        writer.writerows(rows)


def route_rows():
    for scene, (edge, lanes, routes) in SCENES.items():
        gates = " ".join(demand_sweep.GATES[scene])
        for i, (weight, rule, route) in enumerate(routes):
            swept = route + " discharge" if scene == "highD58" else route
            yield scene, f"r{i}", weight, rule, route, swept, edge, lanes, gates


def departure_rows(plans):
    for key, (scene, seed, profile) in plans.items():
        # Asking for p=None gives the draw u recorded before assigning a car type.
        # Readers can recover any penetration level with the single test u < p.
        if profile == "sweep":
            events = demand_sweep.plan(scene, seed, None)
        else:
            events = fixed_demand.planned(scene, seed, None, int(profile))
        for i, (tick, route, lane, u) in enumerate(events):
            yield key, i, f"{tick / 10:.1f}", f"r{route}", lane, u, "CAV" if u < .6 else "HDV"


def write(dest):
    """Write all six CSVs and a complete sample input for YTDJ."""
    dest = Path(dest)
    dest.mkdir(exist_ok=True, parents=True)
    runs = list(cases())
    frames = [(plan_id(scene, 101, rate), scene, 101, str(rate), .6, "D", time)
              for scene, (rate, time) in FRAMES.items()]
    save(dest / "cases.csv", "plan_id scene seed profile p mode 用途", runs)
    save(dest / "figure3_views.csv", "plan_id scene seed profile p mode time_s", frames)
    save(dest / "demand_schedule.csv", "phase start_s end_s stage demand_veh_h_lane gate_target_m_s",
         ((i, start, start + duration, stage, rate, cap)
          for i, start, duration, stage, rate, cap in demand_sweep.phases()))
    save(dest / "routes.csv", "scene route_id weight depart_lane fixed_edges sweep_edges obs exit_lanes gate_edges",
         route_rows())
    save(dest / "following_parameters.csv", "参数 符号 数值 单位", [
        ("仿真步长", "dt", .1, "s"),
        ("期望速度", "v_f", theory.VF, "m/s"),
        ("车长", "L", theory.LENGTH, "m"),
        ("静止净间距", "s0", theory.S0, "m"),
        ("HDV 时距", "T", theory.TH, "s"),
        ("CACC 时距", "t_c", theory.TC, "s"),
        ("ACC 时距", "t_d", theory.TD, "s"),
        ("最大加速度", "a_max", 2., "m/s²"),
        ("减速度上限", "b_max", 4.5, "m/s²"),
        ("协同可用率常数项", "alpha", 3., "1"),
        ("协同可用率密度系数", "beta_k", .02, "km/veh"),
        ("协同可用率速度系数", "beta_v", .01, "s/m"),
    ])

    # All controls and all penetrations of a given case share one departure plan.
    plans = {row[0]: row[1:4] for row in runs + frames}
    with (dest / "departures.csv").open("w", encoding="utf-8-sig", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(["plan_id", "vehicle_index", "depart_s", "route_id", "depart_lane", "u", "type_p06"])
        count = 0
        for row in departure_rows(plans):
            writer.writerow(row)
            count += 1

    write_xml(dest / "example_YTDJ_101_sweep_p06", "YTDJ", 101, .6, "sweep")
    print(f"{len(runs):,} simulations and {len(frames)} views share {len(plans)} departure plans "
          f"with {count:,} vehicle records.")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scene", choices=tuple(SCENES), required=True)
    parser.add_argument("--seed", type=int, default=101, choices=demand_sweep.SEEDS)
    parser.add_argument("--p", type=float, default=.6, choices=demand_sweep.P)
    parser.add_argument("--profile", default="sweep", choices=["sweep", "1000", "1400", "2500", "5000"])
    args = parser.parse_args()
    name = plan_id(args.scene, args.seed, args.profile)
    dest = OUT / f"{name}_p{round(10 * args.p):02d}"
    write_xml(dest, args.scene, args.seed, args.p, args.profile)
    print("Exported to", dest)


if __name__ == "__main__":
    main()
