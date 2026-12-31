# MixedFlowFD：考虑协同跟驰功能退化的混合交通流基本图

[![Python](https://img.shields.io/badge/Python-3.10%E2%80%933.13-3776AB)](pyproject.toml)
[![SUMO](https://img.shields.io/badge/SUMO-1.22.0-44883E)](src/mixedflow/simulator.py)
[![Rights](https://img.shields.io/badge/Rights-All%20rights%20reserved-lightgrey)](LICENSE)

[English](README.md) · **简体中文** · [表 3 的八种模型是怎么实现的](docs/model-comparison.zh-CN.md)

## 📖 项目简介

一辆智能网联汽车（CAV）跟在未配备通信设备的人工驾驶汽车（HDV）后面时，即使通信条件很好，也收不到前车的协同信息。两辆 CAV 前后相邻时，也可能因通信中断而退出协同跟驰。这两种情况都会拉大跟驰间距，改善通信能解决的只有后一种。

MixedFlowFD 研究这两类功能退化如何改变混合交通流基本图和单车道通行能力。仓库包含论文使用的模型代码、四个路段的 SUMO 路网、实验输入、仿真记录和图表。图内文字与部分 CSV 字段保留了论文中的中文，方便逐项对照。

## 🚀 快速复现

下列命令都在项目根目录运行。**只想核对表 3**，用 Python 标准库即可。下面这条命令读取[逐条预测值](results/model/predictions.csv)，重新计算误差指标，按论文精度核对表中 48 个数值，无需重新标定模型。

```bash
python scripts/evaluate.py
```

**想从仿真记录重新标定模型**，建议使用独立的 Python 3.11 环境。第一行安装项目和依赖。第二行单独标定并比较八种模型。第三行复算整篇论文的图表，已经包含第二行的模型对比。两种复算都无需安装 SUMO。

```bash
python -m pip install -e .
python -m mixedflow.compare --save
python scripts/reproduce.py paper
```

- 绘图需要宋体、微软雅黑或 Noto Sans CJK SC 等中文字体。单独复算表 3 无需安装这些字体。
- 安装项目后，可运行 `python -m unittest discover -s tests -v` 检查解析模型和模型对比代码。
- 单独复算表 3 时，拟合参数、逐条预测和配对检验保存在 `reproduced/comparison/model/`。
- 复算整篇论文时，图表和核对记录 `verification.txt` 保存在 `reproduced/paper/`。可对照随包的[原图](results/figures/)和[原表](results/tables/)。
- Windows 用户也可以双击 `reproduce.cmd`，首次选 **5** 安装依赖，再次打开后选 **1** 复算论文图表。

## 📐 方法概览

### 1. 从前后车组合确定跟驰间距

HDV 采用智能驾驶员模型（IDM）。CAV 的前车也是 CAV 且通信可用时，采用协同自适应巡航控制（CACC）。其余情况下，CAV 采用自适应巡航控制（ACC）。设 CAV 渗透率为 $p$，在车辆随机混合的假设下，前后两车均为 CAV 的概率为 $p^2$。

![图 1　前后车组合与跟驰模式](results/figures/figure1_modes.png)

### 2. 从车头间距计算通行能力

给定车速后，[theory.py](src/mixedflow/theory.py) 按三种模式的发生概率对稳态车头间距加权，由平均车头间距求密度，再由密度和车速求流量。对三个情形分别求最大流量，得到各自的通行能力。理想情形 **I** 允许所有 CAV 采用短时距，情形 **P** 要求前车也是 CAV，情形 **D** 进一步要求通信可用。

![图 2　不同 CAV 渗透率下的基本图](results/figures/figure2_fundamental_diagrams.png)

按论文参数计算，当 $p=0.6$ 和 $p=0.9$ 时，仅改善通信分别能弥补 **12.3%** 和 **48.6%** 的通行能力损失。各渗透率的结果见[表 2](results/tables/table2_capacity.csv)。

## 📊 实验结果

### 1. 四个仿真路段

YTDJ 为双车道汇入，RML 为单车道汇入，XAM-N6 取五车道直行方向。三个路段的几何设置参考 [Feng 等](https://doi.org/10.1080/19427867.2025.2559276)的 [UTE 数据集](https://github.com/Ruyi-Feng/Ubiquitous-Traffic-Eye)。高速公路直行段参考 [Krajewski 等](https://doi.org/10.1109/ITSC.2018.8569552)的 [highD 数据集](https://levelxdata.com/highd-dataset/)第 58 号记录。

用于评价模型的观测值均来自 SUMO 仿真。仓库已提供四个仿真路网和车辆需求，复现实验无需下载原始数据。公开版图 3 仅展示 SUMO 画面，航拍对照见论文。

![图 3　四个路段的 SUMO 场景](results/figures/figure3_scenes.png)

### 2. 跟驰参数相同时，考虑退化能改善多少？

考虑功能退化后，单车道流量估计的均方根误差（RMSE）由 **313.4 降至 248.3 veh/h**。各路段的流量与密度观测点见[图 4](results/figures/figure4_validation.png)。

![图 5　跟驰参数相同时的流量估计误差](results/figures/figure5_rmse.png)

### 3. 八种模型分别标定后，结果如何？

用 3 个随机种子对应的仿真记录标定模型，另用 15 个种子独立检验。剔除预热期后，检验集包含 4 个路段、11 档渗透率下的 106,920 个 10 秒观测窗口。下表汇总所有检验窗口。本文模型的总体 RMSE 最小，两个合流路段上则是三角形基本图的 RMSE 最小。

| 模型 | 单车道 RMSE（veh/h） | R² |
| --- | ---: | ---: |
| Greenshields | 437.9 | 0.554 |
| Underwood | 430.5 | 0.569 |
| 三角形基本图 | 152.1 | 0.946 |
| 秦严严等 [4] | 162.2 | 0.939 |
| Qin 和 Wang [25] | 153.9 | 0.945 |
| Jiang 等 [26] | 150.7 | 0.947 |
| Yu 等 [27] | 151.0 | 0.947 |
| **本文模型** | **145.5** | **0.951** |

[八种模型实现说明](docs/model-comparison.zh-CN.md)逐一列出了公式、标定参数、取值范围和误差计算方法。对比的四种文献混合流模型在统一路段模型中分别采用原文的间距或时距规则。可以直接查看[对比代码](src/mixedflow/compare.py)、[拟合参数](results/model/parameters.csv)和[表 3 的分路段结果](results/tables/table3_comparison.csv)。

### 4. 固定需求下的出口流量

[表 4](results/tables/table4_outflow.csv)统计车辆通过路段下游边界的次数。变需求实验按车辆在路段内行驶的总距离计算流量。两组实验的流量统计口径不同。

![图 6　每条出口车道需求为 5,000 veh/h 时的出口流量](results/figures/figure6_outflow.png)

## 数据怎么用

| 文件 | 每行记录的内容 |
| --- | --- |
| [road_fd.csv](results/simulation/road_fd.csv) | 变需求实验中某路段的一个 10 s 时段，含预热记录 |
| [windows.csv](results/simulation/windows.csv) | 固定需求实验中某一方案的一个 30 s 时段 |
| [runs.csv](results/simulation/runs.csv) | 固定需求下某一工况在预热后 180 s 内的汇总结果 |
| [diagnostics.csv](results/simulation/diagnostics.csv) | 选定工况的分路径车辆数、车道速度及换道统计 |
| [capacity.csv](results/model/capacity.csv) | 给定限速和渗透率下的解析通行能力、临界状态及恢复比例 |
| [parameters.csv](results/model/parameters.csv) | 某个模型的一组标定参数。渗透率列为空时，同一路段共用一组参数 |
| [predictions.csv](results/model/predictions.csv) | 一个检验时段的仿真流量 `q` 和八种模型的估计值，`D` 为本文模型 |

可按路段 `scene`、随机种子 `seed`、CAV 渗透率 `p` 和时段起始秒数 `start_s` 将 `predictions.csv` 与 `road_fd.csv` 逐行对应。绘制基本图用路段流量 `q`，复算表 4 和图 6 用出口流量 `q_out`。

## 🛣️ 重新运行 SUMO

论文复算环境为 **Windows x64 和 SUMO 1.22.0**。将 `SUMO_HOME` 指向包含 `bin` 和 `tools` 的 SUMO 安装目录。仓库已附由 [model.cpp](src/mixedflow/model.cpp) 编译的 Windows 控制程序。如需强制重编译，请准备 SUMO 头文件、库文件和 MSVC x64 编译工具，再设置 `MIXEDFLOW_BUILD=1`。

| 命令 | 用途 |
| --- | --- |
| `python scripts/reproduce.py check` | 检查 Python 依赖和检测到的 SUMO 环境。 |
| `python scripts/reproduce.py inputs` | 导出参数快照和发车计划，无需启动 SUMO。 |
| `python scripts/reproduce.py demo --jobs 2` | 在四个路段运行 16 次仿真，与随包记录核对。 |
| `python scripts/reproduce.py full --jobs 2` | 运行 792 次变需求仿真和 504 次固定需求仿真，再重新标定。中断后重复此命令即可跳过已完成的种子组。 |
| `python scripts/reproduce.py gui` | 选择路段，在 SUMO-GUI 中查看仿真。 |
| `python scripts/reproduce.py shots` | 通过 SUMO-GUI 重新截取图 3 的场景。 |

## 📂 项目结构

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

[工况清单](experiments/cases.csv)和[发车计划](experiments/departures.csv)通过 `plan_id` 关联。若车辆的抽样值 `u < p`，该车为 CAV，否则为 HDV。这两份清单和 [configs](configs/) 中的 CSV 均由程序导出，便于查阅当次实验的设置。

仿真读取[路网文件](data/net/)，按代码中的设置和随机种子生成车辆需求。调整需求时，请修改[路线权重](src/mixedflow/simulator.py)、[变需求计划](src/mixedflow/demand_sweep.py)或[固定需求设置](src/mixedflow/fixed_demand.py)。调整跟驰参数时，请同步核对[解析模型](src/mixedflow/theory.py)、[仿真控制程序](src/mixedflow/model.cpp)、[可视化程序](src/mixedflow/live.py)和[导出参数](src/mixedflow/export_inputs.py)。新结果统一写入 `reproduced/`，随包结果保留在 `results/`。

---

© 2026 各作者及相应权利人。[保留所有权利](LICENSE)，暂未授予开源许可。第三方图片及数据衍生材料适用各自权利人的使用条款。
