# 100 UAVs, two obstacles

A MATLAB simulation of 100 agents moving toward a fixed deployment target. Each agent responds to its peers and to two obstacles. The planar run splits into three streams. The spatial run reuses the same controller in three planes.

![Planar simulation with all 100 agents and 20 full logged trails](media/plan.gif)

The preview shows the initial positions, then every 0.25 s of the reproduced log. All distances are in metres. The cross marks the supplied target. The circles each have a radius of 6 m.

## Inspect a turn without MATLAB

Download the folder and open [index.html](index.html) locally. Drag the timeline or use the arrow keys to step through agent 31’s turn. Select **Display minimum** and compare all three readings at 16.00 s. The page runs offline.

![Plan view and clearance plot at the same update](media/analysis.png)

At that instant the internal position is 0.959 m outside the circle and the log is 0.954 m outside. The average of the last 33 logged positions falls 0.437 m inside. The apparent crossing comes from averaging across the bend.

## Reproduce the two scenes

Use MATLAB with Statistics and Machine Learning Toolbox for `binornd`. The paired run was tested in R2022b on Windows using the CPU. No Simulink model or trained policy is required for these scenes.

From the repository root in MATLAB, run

```matlab
addpath('matlab')
[plan, space] = run_showcase();
```

For a console-only run, use `[plan, space] = run_showcase(false);`. Both calls test the reference minima and centroid distances to within 0.000001 m. They also check the IDs of the two agents whose displayed samples entered a circle. The runner resets the random stream once before 2D, then runs 3D on the continuing stream. Running 3D on its own can change the result.

## How motion becomes a visible path

![Motion updates feed a position log. A separate feedback path uses prior display samples to compute the log correction.](media/architecture.png)

- Each agent checks 99 peers. Separation acts below 3 m in the current plane. More distant peers contribute position and velocity terms. Both sums use 99 as the denominator.
- Before the obstacle centres, a corridor test selects straight guidance. Outside that band, the closest centre distance determines when to turn. In 2D the threshold is 31.2 m and the turn calculation uses an expanded radius of 7.2 m. In 3D these values are 20.4 m and 7.8 m. The spatial code tests distance in 3D and computes the detour angle in XY.
- In 3D, XY and XZ each supply an x estimate. The same pairing applies to y and z. Three planar pose updates share one heading. This simplified model omits full aircraft attitude dynamics.
- The motion update uses the internal state. A separate correction, `Xt1`, combines stochastic link weights and earlier display samples. The log adds this correction to the state. Starting at MATLAB column 33, the display averages 33 log columns.

## Results

One reproduced run per scene, 100 agents each, 0.05 s per update. The time labels include both endpoints. Column 1 holds the initial state and log. The measurements start at column 2, the first update at 0 s.

| Measure | 2D | 3D |
|---|---:|---:|
| Loop duration | 18 s | 22 s |
| Agent samples | 36,100 | 44,100 |
| Minimum state clearance | +0.207 m | +1.319 m |
| Minimum log clearance | +0.197 m | +1.310 m |
| Minimum display clearance | −0.437 m | +1.010 m |
| Agents with a negative display sample | 26 and 31 | None |
| Final state centroid distance to target | 17.14 m | 17.30 m |

Clearance is the distance from an agent centre to the nearest obstacle centre minus its radius. Each minimum is taken independently. The extra guidance term switches off when the fleet centroid comes within 17.32 m of the target. Local motion continues. See [sample minima](results/metrics.csv) and [agent 31’s full update history](results/agent31.csv).

These samples do not establish continuous collision safety, inter-agent clearance, packet-loss robustness or global optimality. The scenarios have different obstacles, durations and gains. Both use preset targets. Neither measures wireless coverage or flight performance.

## Project and authorship

**Zhengqi Liu**  
Project Leader & Lead Algorithm and Simulation Developer  
Nanjing University of Posts and Telecommunications, 2021–2022

I assembled and led a five-person team across three majors. I translated models from papers into MATLAB, wrote and adapted simulation code, extended the controller to 3D and debugged the obstacle rules. I ran the experiments and made the original demonstration. My teammates collected research materials, kept meeting notes, wrote the report and prepared presentations. We prepared the defence slides together.

Our undergraduate project, *Deployment Optimization for UAV Base Station Groups*, also considered site selection. I explored PID tuning in a separate Simulink experiment. The fleet scripts use fixed gains. The paired runner, state history, clearance analysis and browser replay are later additions.

[Source history and attribution](PROVENANCE.md)