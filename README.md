<h1 align="center">EconomicalPlanner</h1>

<p align="center">
  <strong>Distance-sensitive motion planning for on-road autonomous driving</strong><br>
  Yueshuo Sun &nbsp;·&nbsp; Bai Li &nbsp;·&nbsp; <em>Machines</em> 2026
</p>

<p align="center">
  <a href="https://doi.org/10.3390/machines14020200">Paper</a> &nbsp;·&nbsp;
  <a href="https://mdpi-res.com/machines/machines-14-00200/article_deploy/machines-14-00200.pdf">PDF</a> &nbsp;·&nbsp;
  <a href="https://www.bilibili.com/video/BV1HTx6zcEpK/">Experiment video</a> &nbsp;·&nbsp;
  <a href="#run-in-rviz">Run in RViz</a> &nbsp;·&nbsp;
  <a href="#citation">BibTeX</a> &nbsp;·&nbsp;
  <a href="README.zh-CN.md">简体中文</a>
</p>

![Path sampling schematic. The first quarter has 10 layers of 30 samples and the rest has 15 layers of 13. A yellow path passes two obstacles.](docs/images/path-lattice.svg)

In the paper’s experiments, the vehicle gets a new **10-second plan every 100 ms**. It may replan dozens of times before it reaches a distant bend. EconomicalPlanner spends more of its computation on the part of the trajectory the vehicle will follow next.

The diagram illustrates the [default path lattice](Planner/planning/decider/dp_path_decider_config.h). **300 of 495 candidate positions** fall in the first quarter of the distance ahead. The yellow curve shows one possible path.

## How it works

1. **Search for a path and speed profile.** Dynamic programming (DP) first chooses [where to drive](Planner/planning/decider/dp_path_decider.cc), then [how fast to travel](Planner/planning/decider/dp_sv_graph.cc) along that path. Both searches sample more densely near the vehicle.
2. **Refine the trajectory.** The [iterative optimizer](Planner/planning/trajectory_nlp/trajectory_optimizer.cc) starts from the coarse plan, builds collision-avoidance corridors and penalizes kinematic errors more heavily at early time steps. The [replanning loop](Planner/interface.cc) can retain a short segment of the previous trajectory and join it to the new plan.

## Indoor experiment

[![Six overhead frames show the scale vehicle passing a mobile robot on the indoor track from 0 to 10 seconds. Open the experiment video.](docs/images/indoor-trial.webp)](https://www.bilibili.com/video/BV1HTx6zcEpK/)

*Figure 6 from the paper. Read left to right across each row, at two-second intervals.*

A scale vehicle shared the track with three moving robots. At each update, the planner used their latest measured positions and held them fixed over that planning horizon. [Watch the overhead view alongside RViz](https://www.bilibili.com/video/BV1HTx6zcEpK/).

## Simulation results

EconomicalPlanner and the uniform baseline both succeeded on **all 1,000 planning instances** on the S2 track with static obstacles. EconomicalPlanner reduced mean planning time by **6.3%** (2.113 ms per frame).

| Planner | Success | Mean | P99 |
| :--- | ---: | ---: | ---: |
| **G0 · Proposed** | **100.0%** | **31.273 ms** | **47.159 ms** |
| G1 · Uniform DP + iterative solver | 100.0% | 33.386 ms | 48.373 ms |
| G2 · Hard-cut DP + one nonlinear solve | 65.6% | 28.783 ms | 46.587 ms |

[Table 2 of the paper](https://mdpi-res.com/machines/machines-14-00200/article_deploy/machines-14-00200.pdf#page=23) reports wall-clock time for **successful frames only** on an Intel Core i9-13900HX. G2’s times cover 656 successful frames. The RViz demo below runs one scenario.

## Run in RViz

The demo uses **ROS 1 Noetic** with catkin, RViz and `tf`. The paper used Ubuntu 20.04.6 LTS. You’ll also need a C++17 compiler, LAPACK, nlohmann/json and the following solver components.

- [CasADi](https://github.com/casadi/casadi) C++ headers and `libcasadi.so` on the compiler and linker search paths.
- CasADi’s [IPOPT](https://coin-or.github.io/Ipopt/INSTALL.html) plugin with access to [HSL MA27](https://licences.stfc.ac.uk/product/coin-hsl). Both [solver configurations](Planner/planning/trajectory_nlp/trajectory_nlp.cc) explicitly request `ma27`, even when `WITH_HSL` is off in CMake.

### Build the demo

With ROS and the solver components installed, clone once into a fresh catkin workspace. Catkin discovers the packages under `Planner/` and `Util/`. Generate the C++ message headers before building the planner.

```bash
sudo apt install build-essential git liblapack-dev nlohmann-json3-dev
source /opt/ros/noetic/setup.bash
mkdir -p ~/economical_ws/src
cd ~/economical_ws
git clone https://github.com/YueshuoSun/EconomicalPlanner.git src/EconomicalPlanner

catkin_make sandbox_msgs_generate_messages_cpp planner_node_generate_messages_cpp
catkin_make planner_node1
```

### Set a starting pose

> **Before launching**, back up any files you want to keep at `~/logs/time.csv` and `Planner/config/env.json`. The node deletes the first file on startup and regenerates the second.

```bash
source ~/economical_ws/devel/setup.bash
roslaunch planner_node planning.launch
```

1. In RViz, choose **2D Pose Estimate** and click a clear spot near the center of the track.
2. Drag along the track **counterclockwise** and release. On the upper straight, point the arrow **left**.
3. Look for `Received start pose` in the terminal. The green vehicle outline should start moving along the refined trajectory.

![RViz view of the indoor experiment. The purple coarse plan and green refined trajectory separate as the vehicle passes an obstacle.](docs/images/rviz.webp)

*Figure 7 from the paper shows a hardware run in RViz. Purple marks the coarse plan and green marks the refined trajectory. The default demo uses simulated motion.*

<details>
<summary><strong>Nothing moves in RViz?</strong></summary>

- **`Wait First Plan`** — The [node](Planner/planner_node.cpp) listens on `/initialpose`. The **2D Nav Goal** tool publishes on a different topic.
- **No markers** — Check that the fixed frame is `world` and the MarkerArray topic is `/planner_node1/planning/markers`, as in [exp.rviz](Planner/config/exp.rviz).
- **The node exits on the first plan** — Check the terminal for solver errors, then relaunch and choose a clear starting pose aligned with the lane.

</details>

## Configuration

| To change | Edit |
| :--- | :--- |
| Vehicle limits, track geometry or obstacle seed (`random_seed: 1021`) | [planner.yaml](Planner/config/planner.yaml) |
| The near-field distance and sampling density | [Path search](Planner/planning/decider/dp_path_decider_config.h) and [speed search](Planner/planning/decider/dp_sv_graph_config.h) |
| The time split and optimization weights | [Trajectory refinement](Planner/planning/trajectory_nlp/trajectory_nlp_config.h) |

Relaunch after editing YAML. Rebuild `planner_node1` after changing a C++ header.

## Citation

If you use EconomicalPlanner in your research, please cite the following paper.

Yueshuo Sun and Bai Li. [Economical Motion Planning for On-Road Autonomous Driving with Distance-Sensitive Spatio-Temporal Resolutions](https://doi.org/10.3390/machines14020200). *Machines*, 14(2), Article 200, 2026.

```bibtex
@article{sun2026economical,
  author  = {Sun, Yueshuo and Li, Bai},
  title   = {Economical Motion Planning for On-Road Autonomous Driving
             with Distance-Sensitive Spatio-Temporal Resolutions},
  journal = {Machines},
  year    = {2026},
  volume  = {14},
  number  = {2},
  pages   = {200},
  doi     = {10.3390/machines14020200}
}
```

## License and figure credits

Code © 2026 Bai Li and Yueshuo Sun · [GPL-3.0](LICENSE)

Figures 6 and 7 © 2026 Yueshuo Sun and Bai Li · [*Machines* 14(2), 200](https://doi.org/10.3390/machines14020200) · [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/). Resized and converted to WebP for this README.
