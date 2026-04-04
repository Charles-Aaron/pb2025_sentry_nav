# 仿真性能与负载分散

Gazebo + Nav2 + RViz 同时运行时 CPU 占用高是正常现象，三者都是计算/渲染密集型。若需三者同时开且希望减轻单机压力，可从**参数优化**和**负载分散**两方面入手。

## 0. “以前不卡、现在卡住”的常见原因

若你之前测试时没有出现高占用到卡死，现在才出现，多半是下面几类**差异**导致，而不是某一条参数配错：

| 可能原因 | 说明 | 怎么验证/缓解 |
|----------|------|----------------|
| **双车仿真** | 当前 `gz_world.yaml` 里 `rmuc_2025` 会 spawn **红+蓝两辆车**，两套 bridge、state_publisher、odom 等，负载接近翻倍。 | 临时只 spawn 一辆：在 `rmu_gazebo_simulator/config/gz_world.yaml` 里把 `robots:` 下 `rmuc_2025` 的 `blue_standard_robot1` 整段注释掉，只保留 `red_standard_robot1`，再启动仿真。若立刻不卡，说明双车是主因。 |
| **terrain_analysis 轮询 100Hz** | `terrain_analysis` 和 `terrain_analysis_ext` 主循环以前是 **100Hz** 空转（`spin_some`），两个节点合起来 200 次/秒，容易和 Point LIO、Nav2 抢 CPU。 | 已改为 **30Hz** 轮询（见下），重新编译 `terrain_analysis` / `terrain_analysis_ext` 后即可生效。 |
| **Point LIO 主循环 500Hz** | Point LIO 主循环为 500Hz，算法需要高频率；在弱机上会明显占 CPU。 | 一般不建议改；若只做导航测试可考虑用更轻的定位（如仅 odom）对比。 |
| **同一台机器/环境不同** | 以前可能在不同机器、或未同时开 RViz/双车/terrain。 | 用上面“只 spawn 一辆 + terrain 已降频”对比。 |

**建议先做**：  
1）只 spawn 一辆车（改 gz_world 注释蓝车）；2）确认已重新编译并跑新代码（terrain 30Hz）；3）再跑一次仿真看是否还卡。若明显好转，说明是双车 + 高频 terrain 叠加导致；之后可按需再开双车或做多机/绑核。

## 1. 已做的参数优化（无需改代码）

当前仿真配置已针对 CPU 做过一轮收敛，在保证功能的前提下降低了更新频率：

| 项目 | 仿真配置 | 说明 |
|------|----------|------|
| controller_frequency | 20 Hz | 控制与代价地图回调频率 |
| local_costmap update/publish | 3 Hz | 局部代价地图更新 |
| global_costmap update/publish | 3 / 1 Hz | 全局代价地图更新与发布 |
| planner expected_planner_frequency | 8 Hz | 规划触发频率 |
| behavior_server cycle_frequency | 8 Hz | 行为服务器周期 |
| velocity_smoother smoothing_frequency | 20 Hz | 速度平滑频率 |
| bt_navigator bt_loop_duration | 80 ms | 行为树 tick 周期 |
| RViz 全局 Frame Rate | 20 | 界面刷新率 |
| terrain_analysis / terrain_analysis_ext 主循环 | 30 Hz | 由 100Hz 降至 30Hz，减轻与 Point LIO/Nav2 争抢 CPU |

实车仍使用 `config/reality/nav2_params.yaml`，未做上述降频。

## 2. 负载分散方式

### 2.1 多机分散（推荐）

把 Gazebo 和 Nav2+RViz 分到两台机器，或把 RViz 单独放到第三台（如笔记本）：

- **机器 A**：只跑仿真与 spawn  
  - `ros2 launch rmu_gazebo_simulator bringup_sim.launch.py`  
  - 保证 A 的 IP 在 B 可访问（同一局域网或 VPN）。

- **机器 B**：跑导航与 RViz（使用 A 的仿真时间与话题）  
  - 设置与 A 相同的 `ROS_DOMAIN_ID`（例如 0）。  
  - 设置使用仿真时间：  
    `ros2 launch pb2025_nav_bringup rm_navigation_simulation_launch.py world:=rmuc_2025 slam:=False`  
    （launch 内已配 `use_sim_time: true`，无需额外设置。）  
  - 确保 B 能订阅到 A 的 `/clock`、`/tf`、`/odometry`、地图、点云等话题（ROS 2 自动发现）。

- **可选：RViz 在第三台机器 C**  
  - 在 C 上只启动 RViz，同样设置 `ROS_DOMAIN_ID` 和 `use_sim_time: true`，订阅 map、path、costmap 等即可。

多机时若发现找不到话题，请检查防火墙、`FASTRTPS_DEFAULT_PROFILES_FILE`（若用了 DDS 多播限制）以及两边 `ROS_DOMAIN_ID` 一致。

### 2.2 单机绑核（减轻竞争）

单机跑全栈时，可把不同进程绑到不同 CPU 核，减少争抢和缓存抖动：

- 终端 1（Gazebo 占 0–3 核）：  
  `taskset -c 0-3 ros2 launch rmu_gazebo_simulator bringup_sim.launch.py`

- 终端 2（Nav2 + RViz 占 4–7 核，核数按本机改）：  
  `taskset -c 4-7 ros2 launch pb2025_nav_bringup rm_navigation_simulation_launch.py world:=rmuc_2025 slam:=False`

也可用 `ros2 launch pb2025_nav_bringup rm_full_simulation_launch.py ...` 一键启动，再在系统里用 `taskset` 调整已运行进程的亲和性（需知道 PID）。

核数分配建议：Gazebo server + GUI 给 2–4 核，Nav2 给 2 核，RViz 给 1–2 核，按本机总核数微调。

## 3. RViz 一卡一卡 / PC 卡顿

- **轻量 RViz**：启动时加 **`use_light_rviz:=true`**，会用 `nav2_light_view.rviz`（无点云/激光/全局代价地图、10Hz 刷新），显著减轻 RViz 负载。  
  示例：  
  `ros2 launch pb2025_nav_bringup rm_full_simulation_launch.py world:=rmuc_2025 slam:=False use_light_rviz:=true`
- **仿真 Nav2 已再降频**：controller 15Hz，local/global costmap 2Hz，进一步减轻 CPU。

## 4. 是否“设置问题”导致高占用？

高占用主要来自三者本身的计算量，而不是某处配错：

- **Gazebo**：物理步进、传感器仿真、渲染，通常就会占满 1–2 核（server + GUI）。
- **Nav2**：规划、控制、代价地图（点云转栅格、膨胀等），频率越高占用越高。
- **RViz**：渲染地图、点云、路径、TF 等，刷新率越高占用越高。

当前仿真参数已经做过降频；若再降（例如 controller 15 Hz、costmap 2 Hz、RViz 15 fps），会进一步省 CPU，但控制与显示会略滞后。  
若仍卡顿，优先考虑**多机分散**或**单机绑核**，再按需微调上述频率。
