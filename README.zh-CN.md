<h1 align="center">EconomicalPlanner</h1>

<p align="center">
  <strong>面向道路自动驾驶的变分辨率运动规划</strong><br>
  Yueshuo Sun &nbsp;·&nbsp; Bai Li &nbsp;·&nbsp; <em>Machines</em> 2026
</p>

<p align="center">
  <a href="https://doi.org/10.3390/machines14020200">原文</a> &nbsp;·&nbsp;
  <a href="https://mdpi-res.com/machines/machines-14-00200/article_deploy/machines-14-00200.pdf">PDF</a> &nbsp;·&nbsp;
  <a href="https://www.bilibili.com/video/BV1HTx6zcEpK/">视频</a> &nbsp;·&nbsp;
  <a href="#运行-rviz-仿真">仿真</a> &nbsp;·&nbsp;
  <a href="#引用论文">引用</a> &nbsp;·&nbsp;
  <a href="README.md">English</a>
</p>

![路径采样示意图。近处 10 层，每层 30 个采样点。远处 15 层，每层 13 个采样点。黄色曲线绕过两个障碍物。](docs/images/path-lattice.svg)

论文实验中，车辆**每 100 毫秒重新规划一次未来 10 秒的轨迹**。在抵达远处的弯道前，车辆还有数十次调整路线的机会。因此，EconomicalPlanner 把更多计算资源用于车辆即将驶过的路段。

上图展示了[默认的路径采样方式](Planner/planning/decider/dp_path_decider_config.h)。在 495 个候选位置中，**300 个集中在前 25% 的路段**。黄色曲线是一条可能的绕障路径。

## 规划方法

1. **搜索路径与速度。** 先用动态规划（DP）选择[行驶路径](Planner/planning/decider/dp_path_decider.cc)，再沿路径规划[速度曲线](Planner/planning/decider/dp_sv_graph.cc)。两次搜索都在近处密集采样，在远处稀疏采样。
2. **优化轨迹。** [迭代优化器](Planner/planning/trajectory_nlp/trajectory_optimizer.cc)以粗轨迹为初值，构建避障走廊，对近期轨迹偏离运动学模型的误差施加更高的惩罚。[滚动规划](Planner/interface.cc)时可保留上一条轨迹的前段，与新规划的轨迹拼接。

## 室内实车实验

[![缩比车在室内环道上绕过移动机器人的六帧俯视画面，点击观看实验视频。](docs/images/indoor-trial.webp)](https://www.bilibili.com/video/BV1HTx6zcEpK/)

*论文图 6。按从左到右、从上到下的顺序，展示 0 至 10 秒的绕障过程，相邻画面间隔 2 秒。*

缩比车与三台移动机器人在同一场地运行。规划器在每个周期开始时读取机器人的最新实测位置，并在本次规划中将这些位置视为固定。[观看 RViz 与场地俯视画面的对照视频](https://www.bilibili.com/video/BV1HTx6zcEpK/)。

## 仿真结果

在设有静态障碍物的 S2 环道上，EconomicalPlanner 和均匀采样基线都成功完成了 **1,000 个规划实例**。相比基线，EconomicalPlanner 的平均单帧耗时缩短了 **6.3%**，即 2.113 毫秒。

| 规划方法 | 成功率 | 平均耗时 | P99 耗时 |
| :--- | ---: | ---: | ---: |
| **G0 · 本文方法** | **100.0%** | **31.273 ms** | **47.159 ms** |
| G1 · 均匀采样 DP 与迭代优化 | 100.0% | 33.386 ms | 48.373 ms |
| G2 · 近远场硬切换 DP 与单次非线性优化 | 65.6% | 28.783 ms | 46.587 ms |

数据来自[论文表 2](https://mdpi-res.com/machines/machines-14-00200/article_deploy/machines-14-00200.pdf#page=23)，测试使用 Intel Core i9-13900HX。耗时**仅统计成功帧**，因此 G2 的耗时统计只包含 656 帧。下方 RViz 示例运行的是单个场景。

## 运行 RViz 仿真

示例使用 **ROS 1 Noetic**、catkin、RViz 和 `tf`。论文的实验系统为 Ubuntu 20.04.6 LTS。除了 C++17 编译器、LAPACK 和 nlohmann/json，还需配置以下求解组件。

- 安装 [CasADi](https://github.com/casadi/casadi) 的 C++ 头文件和 `libcasadi.so`，确保编译器和链接器能找到它们。
- 确保 CasADi 的 [IPOPT 插件](https://coin-or.github.io/Ipopt/INSTALL.html)能够调用 [HSL MA27](https://licences.stfc.ac.uk/product/coin-hsl)。[两处求解器配置](Planner/planning/trajectory_nlp/trajectory_nlp.cc)都指定了 `ma27`，关闭 CMake 的 `WITH_HSL` 选项仍会使用它。

### 编译示例

装好 ROS 和求解组件后，在新的 catkin 工作空间内克隆一次仓库即可。catkin 会识别 `Planner/` 和 `Util/` 下的包。先生成 C++ 消息头文件，再编译规划节点。

```bash
sudo apt install build-essential git liblapack-dev nlohmann-json3-dev
source /opt/ros/noetic/setup.bash
mkdir -p ~/economical_ws/src
cd ~/economical_ws
git clone https://github.com/YueshuoSun/EconomicalPlanner.git src/EconomicalPlanner

catkin_make sandbox_msgs_generate_messages_cpp planner_node_generate_messages_cpp
catkin_make planner_node1
```

### 设置起始位姿

> **启动前请注意**，节点会删除已有的 `~/logs/time.csv`，并重新生成 `Planner/config/env.json`。如需保留这两个文件的内容，请先备份。

```bash
source ~/economical_ws/devel/setup.bash
roslaunch planner_node planning.launch
```

1. 在 RViz 中选择 **2D Pose Estimate**，在车道中间没有障碍物的位置按下鼠标。
2. 沿环道的**逆时针方向**拖动并松开鼠标。例如，在上方直道上，让箭头**向左**。
3. 终端出现 `Received start pose` 后，观察绿色车身轮廓是否沿优化后的轨迹移动。

![室内实车实验的 RViz 画面。车辆绕过障碍物时，紫色粗轨迹与绿色优化轨迹明显分开。](docs/images/rviz.webp)

*论文图 7 展示了室内实车实验的 RViz 画面。紫色为粗轨迹，绿色为优化轨迹。默认示例使用仿真车辆。*

<details>
<summary><strong>如果 RViz 中的车辆不动</strong></summary>

- **终端显示 `Wait First Plan`** — [规划节点](Planner/planner_node.cpp)监听的是 `/initialpose`。请使用 **2D Pose Estimate**，因为 **2D Nav Goal** 会向另一个话题发送消息。
- **看不到图形** — 对照 [exp.rviz](Planner/config/exp.rviz)，检查固定坐标系是否为 `world`、MarkerArray 话题是否为 `/planner_node1/planning/markers`。
- **首次规划后节点退出** — 先查看终端有无求解器报错，再重新启动，选择空旷的路段并让车头沿车道切线方向朝前。

</details>

## 参数设置

| 想调整的内容 | 对应文件 |
| :--- | :--- |
| 车辆约束、道路几何、障碍物随机种子（`random_seed: 1021`） | [planner.yaml](Planner/config/planner.yaml) |
| 近场范围和采样密度 | [路径搜索](Planner/planning/decider/dp_path_decider_config.h)与[速度搜索](Planner/planning/decider/dp_sv_graph_config.h) |
| 近远时段的分界点和优化权重 | [轨迹优化](Planner/planning/trajectory_nlp/trajectory_nlp_config.h) |

修改 YAML 后重新启动节点即可。修改 C++ 头文件后，请重新编译 `planner_node1`。

## 引用论文

如果本项目对你的研究有帮助，欢迎引用这篇论文。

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

## 许可证与图源

代码 © 2026 Bai Li 和 Yueshuo Sun，采用 [GPL-3.0](LICENSE) 许可证。

图 6 和图 7 © 2026 Yueshuo Sun 和 Bai Li，出自 [*Machines* 14(2), 200](https://doi.org/10.3390/machines14020200)，采用 [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/) 许可。为方便网页加载，两幅图均已缩放并转换为 WebP 格式。
