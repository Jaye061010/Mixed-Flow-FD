"""Choose a road and run SUMO-GUI in a separate process so Pause never locks the menu."""

from pathlib import Path
import subprocess
import sys
import tempfile
import tkinter as tk
from tkinter import messagebox, ttk

from . import demand_sweep, fixed_demand


def menu(experiments, modes):
    window = tk.Tk()
    window.title("MixedFlowFD | SUMO")
    window.resizable(False, False)
    panel = ttk.Frame(window, padding=(18, 14))
    panel.grid()

    def dropdown(row, label, values, default=0):
        ttk.Label(panel, text=label).grid(row=row, column=0, sticky="w", pady=4)
        box = ttk.Combobox(panel, values=values, state="readonly", width=44)
        box.current(default)
        box.grid(row=row, column=1, padx=(10, 0), sticky="ew")
        return box

    experiment = dropdown(0, "Experiment", tuple(experiments.values()))
    road = dropdown(1, "Road", ["YTDJ  Two-lane merge", "RML  Single-lane merge",
                                 "XAM-N6  Five through lanes", "highD58  Three through lanes"])
    mode = dropdown(2, "Control", tuple(modes.values()))
    share = dropdown(3, "CAV share", [f"{p:.1f}" for p in demand_sweep.P], demand_sweep.P.index(.6))
    demand = dropdown(4, "Demand (veh/h/exit lane)", ["1000", "1400", "2500", "5000"], 1)
    seed = dropdown(5, "Seed", list(fixed_demand.SEEDS))
    hint = tk.StringVar()
    status = tk.StringVar(value="Use Play and Pause in SUMO-GUI. Stop here even when paused.")
    ttk.Label(panel, textvariable=hint).grid(row=6, columnspan=2, pady=(10, 2))
    ttk.Label(panel, text="Grey: human driver       Blue: CAV (including ACC)").grid(
        row=7, columnspan=2, pady=5)
    ttk.Label(panel, textvariable=status).grid(row=9, columnspan=2, sticky="w", pady=(8, 0))

    def update_choices(event=None):
        case = tuple(experiments)[experiment.current()]
        mode["state"] = "disabled" if case == "fig4" else "readonly"
        demand["state"] = "readonly" if case == "demo" else "disabled"
        if case == "fig4":
            mode.current(0)
            demand.set("400 to 5000")
            hint.set("1,680 s. Downstream speed limits fall at 840 s and reset at 1,560 s.")
        elif case == "fig6":
            demand.set("5000")
            hint.set("240 s. Count exits over the final 180 s.")
        else:
            if event is not None:
                demand.current(1 if road.current() == 0 else 0)
            hint.set("240 s. Pick a road, control policy and demand.")

    experiment.bind("<<ComboboxSelected>>", update_choices)
    road.bind("<<ComboboxSelected>>", update_choices)
    update_choices()

    # The child watches this file independently of TraCI. Closing the window
    # should stop just this session, never another SUMO process.
    scratch = tempfile.TemporaryDirectory(prefix="fd_menu_")
    stop_file = Path(scratch.name) / "stop"
    log = Path(scratch.name) / "last.txt"
    child = None
    closing = False

    def poll():
        nonlocal child
        if child.poll() is None:
            window.after(200, poll)
            return
        failed = child.returncode != 0 and not stop_file.exists()
        child = None
        if closing:
            window.destroy()
            return
        start["state"] = "normal"
        stop["state"] = "disabled"
        for box in (experiment, road, share, seed):
            box["state"] = "readonly"
        update_choices()
        status.set("Run finished.")
        if failed:
            messagebox.showerror("SUMO exited", log.read_text(encoding="utf-8", errors="replace")[-750:])

    def play():
        nonlocal child
        if child is not None:
            return
        stop_file.unlink(missing_ok=True)
        scene = road.get().split()[0]
        case = tuple(experiments)[experiment.current()]
        args = [
            sys.executable, "-B", "-X", "utf8", "-m", "mixedflow.live", scene,
            "--experiment", case, "--mode", tuple(modes)[mode.current()],
            "--p", share.get(), "--seed", seed.get(), "--stop", str(stop_file),
        ]
        if case == "demo":
            args.extend(["--demand", demand.get()])
        with log.open("wb") as stream:
            child = subprocess.Popen(
                args, stdout=stream, stderr=subprocess.STDOUT,
                creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0),
            )
        status.set(f"Running {scene} …")
        start["state"] = "disabled"
        stop["state"] = "normal"
        for box in (experiment, road, mode, share, demand, seed):
            box["state"] = "disabled"
        window.after(200, poll)

    def halt():
        if child is not None:
            stop_file.touch()
            status.set("Stopping SUMO …")

    def close():
        nonlocal closing
        if child is None:
            window.destroy()
        else:
            closing = True
            halt()

    start = ttk.Button(panel, text="Start", command=play)
    stop = ttk.Button(panel, text="Stop current run", command=halt, state="disabled")
    start.grid(row=8, column=0, sticky="ew", pady=4)
    stop.grid(row=8, column=1, padx=(10, 0), sticky="ew")
    window.protocol("WM_DELETE_WINDOW", close)
    window.mainloop()
    scratch.cleanup()
