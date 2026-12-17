# Source history and attribution

The formation code comes from the five-member undergraduate project *Deployment Optimization for UAV Base Station Groups* at Nanjing University of Posts and Telecommunications, supervised by Lu Yin. Zhengqi Liu led the team and the algorithm and simulation work. The team used research papers and adapted existing code. The surviving project folder does not assign every function to an individual author.

## What changed for the reproduction

| Undergraduate source | Current file or change |
|---|---|
| `2D/main2D.m` and `3D/main3D.m` | `matlab/scene2d.m` and `matlab/scene3d.m` keep the numeric sequence. Functions replace scripts, remove workspace resets, unused map drawing and live figures, and save the position at each step. |
| Two versions of `func_Collaborative_control.m` | The repulsion weight is an argument. The planar call passes 4 and the spatial calls pass 10. |
| `func_UAV_bk.m` | The original declaration used `feedbackLin`. The adapted function name now matches the filename. |
| `func_dist_btuav.m`, `func_ranges.m`, `func_position.m` | Shared helpers for distances, command limiting and straight or turning increments. |
| Later review | `run_pair`, `run_showcase`, `check_metrics`, the tables, diagrams and offline inspection page. |

Comments in the adapted entry points describe the executed branches. The original files remain in the project archive. The selected formation sources had no explicit author or licence header. No blanket claim of sole authorship or redistribution licence is made here.

The original project report cites work on multi-UAV formation control, including the two sources listed below. These are background references in the report. The available material does not map individual helper functions to a particular paper.

- 宗群、王丹丹、邵士凯等. 《多无人机协同编队飞行控制研究现状及发展》. 哈尔滨工业大学学报, 2017, 49(3), 1–14. Project report reference 7.
- 刘超. 《无人机协同编队队形保持控制算法研究》. 沈阳航空航天大学, 2016. Project report reference 10.

## Separate work

A single-aircraft training folder in the original project included a Python tutorial example credited to [Morvan Zhou](https://morvanzhou.github.io/tutorials/) and references to [Schulman et al.](https://arxiv.org/abs/1707.06347) and [Heess et al.](https://arxiv.org/abs/1707.02286). The MATLAB training script mentions adapting that example. That folder and its models are excluded here. The formation code neither calls the tutorial nor loads a trained policy.
