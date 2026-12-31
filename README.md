# MixedFlowFD: Fundamental Diagram of Mixed Traffic Flow Considering Functional Degradation of Cooperative Car-Following

[![Python](https://img.shields.io/badge/Python-3.10%E2%80%933.13-3776AB)](pyproject.toml)
[![SUMO](https://img.shields.io/badge/SUMO-1.22.0-44883E)](src/mixedflow/simulator.py)
[![Rights](https://img.shields.io/badge/Rights-All%20rights%20reserved-lightgrey)](LICENSE)

**English** · [简体中文](README.zh-CN.md) · [How we implemented the eight models in Table 3](docs/model-comparison.md)

## 📖 Introduction

When a connected and automated vehicle (CAV) follows a human-driven vehicle (HDV), a better radio link alone cannot make the leader broadcast its state. Even two adjacent CAVs may lose contact. Both situations increase the spacing a CAV needs, but only the second can be addressed by improving communication.

MixedFlowFD estimates how these two effects shape the fundamental diagram and lane capacity. This repository contains the implementation, four SUMO road networks, experiment inputs, simulation records, figures and tables. The public version of Figure 3 shows the SUMO views only. The original figure labels and some CSV fields remain in Chinese so readers can match them to the manuscript.

## 🚀 Reproduce the results

Run the commands from the repository root. **To check Table 3 immediately**, use Python alone. This reads the archived predictions and recomputes the error metrics without fitting any models. The numerical checks cover all 48 entries at the precision shown in the paper.

```bash
python scripts/evaluate.py
```

**To fit the models yourself**, use a fresh Python 3.11 environment. The first command installs the project and dependencies. The second fits all eight models from the recorded simulation windows. The third independently runs the complete paper analysis, including the comparison. Neither analysis requires SUMO.

```bash
python -m pip install -e .
python -m mixedflow.compare --save
python scripts/reproduce.py paper
```

- The full plotting command requires a CJK font such as SimSun, Microsoft YaHei or Noto Sans CJK SC. The Table 3 commands work without these fonts.
- Run `python -m unittest discover -s tests -v` to check the analytical model and comparison code.
- The comparison writes fitted parameters, predictions and paired tests to `reproduced/comparison/model/`.
- The paper analysis writes figures, tables and `verification.txt` to `reproduced/paper/`. Compare them with the archived [figures](results/figures/) and [tables](results/tables/).
- On Windows, you can also double-click `reproduce.cmd`. Choose **5** to install dependencies, then reopen the menu and choose **1** to reproduce the paper.

## 📐 Method overview

### 1. From the vehicle pair to its spacing

HDVs use the intelligent driver model (IDM). A CAV uses cooperative adaptive cruise control (CACC) when its leader is a CAV and their link is available. Otherwise it uses adaptive cruise control (ACC). Under random mixing, the probability of an ordered CAV–CAV pair is $p^2$, where $p$ is the CAV share.

![Figure 1. Following modes and the information available to each follower](results/figures/figure1_modes.png)

### 2. From spacing to capacity

At each speed, [theory.py](src/mixedflow/theory.py) averages the three equilibrium front-to-front spacings using their occurrence probabilities. Mean spacing determines density, and density times speed gives flow. Each scenario has its own maximum flow. The ideal case **I** gives every CAV a short headway. **P** requires a CAV leader. **D** also requires a working link.

![Figure 2. Fundamental diagrams as the CAV share changes](results/figures/figure2_fundamental_diagrams.png)

With the paper’s parameters, improving communication alone recovers **12.3%** of the capacity loss at $p=0.6$ and **48.6%** at $p=0.9$. See [Table 2](results/tables/table2_capacity.csv).

## 📊 Experimental results

### 1. Four road sections

YTDJ and RML are merging sections. XAM-N6 and highD 58 are through sections. SUMO generates the traffic from the supplied routes and departure plans. The evaluation uses simulated observations. YTDJ, RML and XAM-N6 are based on [Ubiquitous Traffic Eyes (UTE)](https://github.com/Ruyi-Feng/Ubiquitous-Traffic-Eye) by [Feng et al.](https://doi.org/10.1080/19427867.2025.2559276). The highway section follows recording 58 of the [highD dataset](https://levelxdata.com/highd-dataset/) by [Krajewski et al.](https://doi.org/10.1109/ITSC.2018.8569552).

The simulation networks and synthetic demand are included. Original aerial imagery, source recordings and raw site metadata are omitted. No external dataset download is required. For the aerial comparisons, see Figure 3 in the paper.

![Figure 3. SUMO views of the four road sections](results/figures/figure3_scenes.png)

### 2. What changes when the following parameters stay fixed?

Accounting for degradation reduces the per-lane flow RMSE from **313.4 to 248.3 veh/h**. [Figure 4](results/figures/figure4_validation.png) shows the underlying flow–density observations.

![Figure 5. Prediction errors with the same following parameters](results/figures/figure5_rmse.png)

### 3. How do the eight calibrated models compare?

The comparison uses three calibration seeds and 15 held-out seeds. After warm-up, the test set contains 106,920 ten-second windows across four roads and 11 CAV shares. The table pools the windows across roads. The proposed model has the lowest pooled RMSE. The triangular diagram has the lowest RMSE on each merging section.

| Model | RMSE (veh/h per lane) | R² |
| --- | ---: | ---: |
| Greenshields | 437.9 | 0.554 |
| Underwood | 430.5 | 0.569 |
| Triangular | 152.1 | 0.946 |
| Qin et al. [4] | 162.2 | 0.939 |
| Qin & Wang [25] | 153.9 | 0.945 |
| Jiang et al. [26] | 150.7 | 0.947 |
| Yu et al. [27] | 151.0 | 0.947 |
| **MixedFlowFD** | **145.5** | **0.951** |

[Implementation notes](docs/model-comparison.md) walk through the equations, fitted parameters, constraints and scoring rules. The four literature-based mixed diagrams use a common road model with the respective spacing rules. See [comparison code](src/mixedflow/compare.py), [fitted parameters](results/model/parameters.csv) and [road-level results](results/tables/table3_comparison.csv).

### 4. Fixed demand and downstream flow

[Table 4](results/tables/table4_outflow.csv) counts vehicles crossing the downstream boundary. This differs from the distance-based flow measured over a road section in the variable-demand experiments.

![Figure 6. Downstream flow at a demand of 5,000 veh/h per exit lane](results/figures/figure6_outflow.png)

## 🛣️ Run SUMO

The reference setup uses **Windows x64 and SUMO 1.22.0**. Set `SUMO_HOME` to the installation folder containing `bin` and `tools`. A Windows controller built from [model.cpp](src/mixedflow/model.cpp) is included. Rebuilding it requires the SUMO headers and libraries and the MSVC x64 build tools. Set `MIXEDFLOW_BUILD=1` to force a rebuild.

| Command | What it does |
| --- | --- |
| `python scripts/reproduce.py check` | Check Python packages and the detected SUMO installation. |
| `python scripts/reproduce.py inputs` | Export the input snapshots and departure plans without running SUMO. |
| `python scripts/reproduce.py demo --jobs 2` | Run 16 simulations on the four roads and compare them with the archive. |
| `python scripts/reproduce.py full --jobs 2` | Run 792 demand sweeps and 504 fixed-demand cases, then refit the models. Rerun the command to resume after completed seed groups. |
| `python scripts/reproduce.py gui` | Choose a road and watch the simulation in SUMO-GUI. |
| `python scripts/reproduce.py shots` | Capture new scene images for Figure 3 using SUMO-GUI. |

## 📂 Project structure

```text
mixed-flow-fd/
├── data/
│   ├── net/
│   ├── images/
│   └── shots/
├── results/
│   ├── simulation/
│   ├── model/
│   ├── plot_data/
│   ├── figures/
│   └── tables/
├── configs/
├── experiments/
├── scripts/
│   ├── evaluate.py
│   └── reproduce.py
├── src/
│   └── mixedflow/
│       ├── main.py
│       ├── theory.py
│       ├── compare.py
│       ├── simulator.py
│       ├── model.cpp
│       ├── model.exe
│       ├── demand_sweep.py
│       ├── fixed_demand.py
│       ├── batch.py
│       ├── export_inputs.py
│       ├── results.py
│       ├── figures.py
│       ├── live.py
│       ├── viewer_menu.py
│       └── road_markings.py
├── docs/
├── tests/
├── reproduce.cmd
├── requirements.txt
├── pyproject.toml
├── LICENSE
├── README.md
└── README.zh-CN.md
```

[Cases](experiments/cases.csv) and [departures](experiments/departures.csv) are reproducible snapshots of the schedules generated in Python. They share a `plan_id`. The CSVs in [configs](configs/) document the inputs exported by the code. The simulation reads the network XML files and generates the demand from the code and seeds. To change a scenario, edit the [route weights](src/mixedflow/simulator.py), the [demand sweep](src/mixedflow/demand_sweep.py) or [fixed demand](src/mixedflow/fixed_demand.py). If you change following parameters, also check [theory.py](src/mixedflow/theory.py), [model.cpp](src/mixedflow/model.cpp), [live.py](src/mixedflow/live.py) and the parameter list in [export_inputs.py](src/mixedflow/export_inputs.py). New runs go to `reproduced/`, keeping the archived results intact.

---

© 2026 the respective authors and rights holders. [All rights reserved](LICENSE). No open-source license has been granted. Third-party imagery and dataset-derived materials remain subject to their owners’ terms.
