# How Table 3 compares the eight fundamental diagrams

[中文说明](model-comparison.zh-CN.md) · [Comparison code](../src/mixedflow/compare.py) · [Steady-state calculations](../src/mixedflow/theory.py)

Each model gets an observed density and predicts the flow during that same 10-second interval. Calibration and evaluation use different simulation seeds. All eight models see the same test intervals.

This guide describes the equations actually fitted in this repository. For the four literature-based mixed diagrams, the comparison uses their spacing or headway rules within a common road model. It does not run the original authors' full simulation, lane-changing, ramp-metering or network-control experiments. The reference numbers match the paper.

## Run just the comparison

After [installing the package](../README.md), run this from the project root. The simulation records are included, so this step needs no SUMO installation.

```bash
python -m mixedflow.compare --save
```

The default input is [results/simulation/road_fd.csv](../results/simulation/road_fd.csv). An alternative `--data PATH` must have the same run design and columns. Without `--save` the command prints the results without writing files. With it, the following files go to `reproduced/comparison/model/`. The [reference files](../results/model/) stay unchanged.

| File | How to use it |
| --- | --- |
| `parameters.csv` | Read the fitted parameters for one road and model. A blank `p` means all penetration levels shared the fit. Other blank cells denote unused parameters. |
| `predictions.csv` | Compare observed `q` with all eight predictions. Join on `scene, seed, p, start_s` to inspect the original interval. |
| `rmse_by_seed.csv` | Read one pooled RMSE per model and test seed. |
| `paired_tests.csv` | Check the seven paired sign tests against model `D` and the Holm-adjusted probabilities. |

To check one headline result directly, run this from the same directory after calibration.

```python
import pandas as pd

rows = pd.read_csv("reproduced/comparison/model/predictions.csv")
assert len(rows) == 106_920
rmse = ((rows["D"] - rows["q"]) ** 2).mean() ** 0.5
print(round(rmse, 1))  # 145.5 veh/h/lane
```

## 1. Select the observations

`sample` reads only the variable-demand runs under following policy `D`. A run covers 1,680 seconds. It must have 168 distinct 10-second intervals and zero values in `collision_veh`, `teleport` and `brake_steps`. The first 60 seconds are warm-up. Each retained run contributes 162 rows.

| Use | Seeds | Runs | Intervals after warm-up |
| --- | --- | ---: | ---: |
| Fit | 101, 202, 303 | 132 | 21,384 |
| Test | 404, 505, …, 1818 in steps of 101 | 660 | 106,920 |

One seed covers four roads and eleven CAV shares $p=0,0.1,\ldots,1$. The test split measures variation across seeds on the same roads and demand schedule. It gives no direct estimate for an unseen road.

For a 10-second interval, `lane_m` is the total lane length in metres. `T_s` and `D_m` are the total time and distance accumulated by vehicles inside the measurement area. The code checks

$$
k = \frac{1000\,T_s}{10\,L_{\rm lane}}, \qquad
q = \frac{3600\,D_m}{10\,L_{\rm lane}} .
$$

Here $k$ is in veh/km/lane and $q$ in veh/h/lane. Table 3 scores $q$. The exit-count flow `q_out` belongs to the fixed-demand experiment in Table 4.

## 2. Predict flow at the measured density

A 5 m vehicle and a 2 m standstill gap give a jam density of $K_j=1000/7$ veh/km/lane for Greenshields, the triangular diagram and the five mixed diagrams. Underwood has no finite jam density. Its fit uses $K_j$ only as an upper bound for $k_c$. Step 3 adds the downstream constraint on each merge.

### Three conventional curves

`conventional` fits one curve for each road and each $p$. Here `u` and `w` are in **km/h**. The parameter `kc` is in veh/km/lane.

| CSV label | Flow $q(k)$ | Downstream capacity at speed $U$ in km/h |
| --- | --- | --- |
| `Greenshields` | $uk(1-k/K_j)$ | $UK_j/4$ |
| `Underwood` | $uk\exp(-k/k_c)$ | $Uk_c/e$ |
| `三角形` (triangular) | $\min(uk,w(K_j-k))$ | $UwK_j/(U+w)$ |

### Five mixed-traffic curves

`spacing` gives the mean front-to-front spacing $H$ in metres. Here `v` and the fitted `u` are in **m/s**. For a test row, `mixed` finds the highest feasible speed $v\le u$ satisfying $kH(v,k,p)\le1000$ by 50 bisections. Predicted flow is $3.6kv$. At low density the solution reaches the fitted speed limit.

Write $C(t)=7+vt$ and let the weighted human-driven contribution be

$$
H_{\rm human}=(1-p)\left(5+\frac{2+vT}{\sqrt{\max(1-(v/33.3)^4,10^{-30})}}\right).
$$

The numerical floor avoids a division by zero at the final speed-grid point. The IDM free speed remains 33.3 m/s even when the fitted speed cap is lower.

**Qin17.** All CAVs use the short cooperative time gap regardless of their leader. The implementation uses the steady-state rule from [Qin et al. (2017)](https://doi.org/10.7498/aps.66.094502), *Acta Physica Sinica*, 66(9), 094502, Eqs. (14)–(16).

$$
H=H_{\rm human}+pC(t_c).
$$

**QW19.** Human drivers, CAVs behind human drivers and CAVs behind CAVs all use linear spacings. This gives a triangular diagram. The comparison uses the time-gap relationships from [Qin and Wang (2019)](https://doi.org/10.1061/JTEPBS.0000238), Eqs. (1)–(6) and (15).

$$
H=7+v[(1-p)T+p(1-p)t_d+p^2t_c].
$$

**Jiang23.** The settings are platoon intensity $E=1$ and a maximum platoon size of five. A CAV following a human driver has share $a=p(1-p)$. The share of CAVs starting a new platoon behind a full platoon is $c=p^6/(1+p+p^2+p^3+p^4)$. This finite sum gives $c=1/5$ at $p=1$. The remaining CAVs are followers. See [Jiang et al. (2023)](https://doi.org/10.1155/2023/3325530), Eqs. (7)–(13) and (17)–(21).

$$
H=H_{\rm human}+aC(t_d)+cC(t_l)+(p-a-c)C(t_c).
$$

**Yu24.** One CAV class is randomly mixed with human drivers. Only CAVs behind other CAVs use the short spacing. The human contribution follows IDM, which distinguishes this implementation from QW19. See [Yu et al. (2024)](https://doi.org/10.3390/su162210055), Eqs. (8)–(9).

$$
H=H_{\rm human}+pC(t_d)-p^2v(t_d-t_c).
$$

**D.** For a CAV pair the probability of usable cooperative information is $r(k,v)=[1+\exp(-3+0.02k+0.01v)]^{-1}$. The coefficients stay fixed during fitting. Only the share $p^2r$ benefits from cooperative spacing.

$$
H=H_{\rm human}+pC(t_d)-p^2r(k,v)v(t_d-t_c).
$$

The calibrated `D` prediction here uses fitted time gaps. Table 2 in `theory.py` uses the nominal gaps. Its `I`, `P` and `D` are three control assumptions, not three extra entries in Table 3.

## 3. Apply the downstream limit

At each merge, $m$ upstream lanes feed three lanes downstream. For the model being fitted, compute one downstream lane's capacity $Q_{\rm down}$ at the normal downstream limit. Use $\min(q,3bQ_{\rm down}/m)$ as the predicted flow per observed lane. The reduction factor $b$ is fitted only on these two roads.

| Road | Observed speed limit (m/s) | $m$ | Downstream limit (m/s) |
| --- | ---: | ---: | ---: |
| YTDJ | 16.67 | 5 | 16.67 |
| RML | 16.67 | 4 | 22.22 |
| XAM-N6 | 16.67 | — | — |
| highD58 | 33.3 | — | — |

For the conventional curves, use the capacities in step 2 with $U=3.6$ times the downstream limit. For a mixed diagram, `capacity` maximizes $3.6vk(v,p)$ up to the downstream speed limit using 52 ternary-search steps and explicitly checking the upper endpoint. The downstream calculation uses its own posted limit, independent of the fitted upstream cap.

## 4. Fit the parameters

`calibrate` fits each conventional diagram separately for each road and penetration rate. Each mixed diagram shares one set across all eleven rates on a road. That makes $3\times4\times11+5\times4=152$ fitted parameter sets.

| CSV field | Used by | Bounds | First start |
| --- | --- | --- | --- |
| `u` | All models | 0.00001 to the observed road limit in model units | 88% of that limit |
| `kc` | Underwood | 0.1 to $K_j$ | 40 |
| `w` | Triangular | 0.00001 to 120 km/h | 20 |
| `T` | All mixed models | 0.75 to 2.25 s | 1.5 |
| `tc` | All mixed models | 0.30 to 0.90 s | 0.6 |
| `td` | All mixed models except Qin17 | 0.55 to 1.65 s | 1.1 |
| `tl` | Jiang23 | 0.50 to 1.50 s | 1.0 |
| `b` | Merges only | 0 to 1 | 0.85 |

At every residual evaluation and on export, `fit_group` replaces `td` and `tl`, where present, by the larger of that parameter and `tc`.

- Two more starts use 35% and 75% of each allowed interval above its lower bound. Override `u` with 72% and 98% of its upper bound and `b` with 0.96 and 0.70, respectively.
- Conventional models get three further starts. Reset to the first start and vary only the second fitted parameter at 10%, 45% and 92% of its interval. This parameter is `kc`, `w` or the Greenshields merge factor `b`. If `u` is the only parameter, the first start repeats.
- Minimize the unweighted flow residual sum of squares with SciPy `least_squares`. Settings are `ftol=xtol=1e-11`, `gtol=1e-10` and `max_nfev=200`. Keep the lowest training cost. If that run did not converge, stop and report the fit.

**Numerical shortcut during fitting.** `train_curve` samples 1,537 angles from 0 to $\pi/2$, transforms them to $33.3\sin(\theta)$ and adds 16.67, 22.22 and 33.3 m/s before dropping duplicates. At each speed `density` computes $1000/H$ directly for four mixed diagrams. For D it starts with $1000/H(v,0,p)$ and takes six Newton steps on $kH-1000$. The code interpolates speed against increasing density, caps it at `u` and uses the largest grid flow allowed downstream on merges. After fitting, the maximum absolute difference from direct predictions must be below 0.05 veh/h/lane on that training group. The test set always uses the direct solver.

## 5. Read the scores

`scores` computes RMSE separately by road and across all test rows (`全部`). Pooled $R^2$ uses the mean measured flow over all test rows. The reference results are

| Model | Pooled RMSE (veh/h/lane) | Pooled $R^2$ |
| --- | ---: | ---: |
| Greenshields | 437.9 | 0.554 |
| Underwood | 430.5 | 0.569 |
| Triangular | 152.1 | 0.946 |
| Qin17 | 162.2 | 0.939 |
| QW19 | 153.9 | 0.945 |
| Jiang23 | 150.7 | 0.947 |
| Yu24 | 151.0 | 0.947 |
| D | 145.5 | 0.951 |

`paired` pools 7,128 intervals per seed, giving 15 paired RMSE values for each alternative versus D. Each difference is alternative minus D. Positive values count towards `D_lower`. The two-sided exact sign test drops ties, doubles the smaller binomial tail under probability 0.5 and caps it at one. The seven p-values receive a Holm correction. The extra diagnostic for the last twelve seeds is separate from the full 15-seed result.

**Interpreting small discrepancies.** A merge factor may be weakly identified. For example, the Greenshields ceiling on RML never binds when $b\ge4u/(3U)$, so two solutions with different `b` can give the same flow. Check the predictions and scores as well as the fitted parameters. Floating-point libraries can also change the last digits of a solution.
