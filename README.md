# 差速清扫机器人仿真教学项目

`diff_sweep_robot_sim` 是一个基于 **ROS 2 Humble + Gazebo Classic** 的室内差速清扫机器人仿真工作区。项目覆盖了机器人建模、传感器仿真、建图与定位、全覆盖路径规划、局部动态避障、速度控制、清扫面积统计、自动回充和任务状态机等完整流程。

这份文档面向第一次接触 ROS 2 移动机器人的学习者。建议不要一上来就钻进 600 多行的规划器，而是先运行系统、观察话题，再按文末的学习路线逐层阅读。

## 1. 项目能做什么

- 在 Gazebo 中生成一个圆形差速清扫机器人和 10 m × 8 m 的室内环境。
- 仿真左右驱动轮、万向轮、二维激光雷达和 IMU。
- 使用 SLAM Toolbox 创建地图，或加载已有地图并使用 AMCL 定位。
- 对障碍物进行膨胀，只规划机器人能够安全通过的区域。
- 将可清扫空间分区，并为每个区域生成往复式（弓字形）覆盖路径。
- 使用 A* 连接不同区域，使用 Held-Karp 动态规划或最近邻算法决定区域访问顺序。
- 使用轻量级 DWA 局部规划器跟踪全局路径、绕开激光雷达发现的动态障碍物。
- 对速度、加速度和左右轮转速进行最终限制，使运动更平滑。
- 按机器人实际经过的面积统计清扫覆盖率，而不是简单按路径点数量估算。
- 达到覆盖率阈值后自动规划回充路径，并在到达充电点后结束任务。
- 在 RViz 中显示地图、机器人、全局路径、局部轨迹、分区和已清扫区域。
<img width="1885" height="974" alt="image" src="https://github.com/user-attachments/assets/582cd3ed-de2a-428d-b5c1-e56dde98b86d" />

## 2. 技术栈

| 技术 | 在本项目中的用途 |
| --- | --- |
| Ubuntu 22.04 | ROS 2 Humble 的推荐运行系统 |
| ROS 2 Humble | 节点、话题、参数、TF、Launch 和包管理框架 |
| Python 3 / `rclpy` | 规划、控制、监控和任务状态机节点 |
| CMake / `ament_cmake` | ROS 2 功能包构建和文件安装 |
| `colcon` | 一次编译整个工作区 |
| Gazebo Classic 11 | 机器人、传感器、物理和室内场景仿真 |
| URDF / Xacro | 描述机器人连杆、关节、惯性和 Gazebo 插件 |
| SDF | 描述 Gazebo 世界、墙体、家具和动态障碍物 |
| RViz 2 | 可视化 TF、地图、路径、雷达和清扫结果 |
| SLAM Toolbox | 激光建图并发布 `map -> odom` 变换 |
| Nav2 Map Server / AMCL | 加载静态地图并进行粒子滤波定位 |
| Robot Localization EKF | 融合轮式里程计与 IMU 数据 |
| A* | 栅格地图上的点到点路径搜索和区域连接 |
| 栅格分区 + 往复式覆盖 | 把自由空间拆成区域并生成弓字形清扫路线 |
| Held-Karp / 最近邻 TSP | 决定多个清扫区域的访问顺序 |
| DWA | 采样可行速度、预测轨迹并进行局部避障 |
| `unittest` | 覆盖规划核心算法的单元测试 |

> 本仓库当前是 ROS 2 工作区，不是原生 Windows 工程。仓库可以在 Windows 上阅读和编辑，但完整仿真建议在 Ubuntu 22.04，或配置了图形界面支持的 WSL2/虚拟机中运行。

## 3. 先理解 ROS 2 中的几个概念

- **功能包（package）**：一组相关代码、配置和启动文件，例如 `sweepbot_planner` 专门负责规划。
- **节点（node）**：运行中的独立程序，例如 `coverage_planner` 节点。
- **话题（topic）**：节点之间持续传递消息的通道，例如 `/scan` 传激光数据，`/cmd_vel` 传速度命令。
- **参数（parameter）**：节点运行时可调整的配置，例如最大速度和机器人半径。
- **TF**：ROS 的坐标变换系统。本项目主要使用 `map -> odom -> base_footprint -> base_link -> laser_link/imu_link`。
- **Launch 文件**：同时启动多个节点并传入参数的 Python 文件。
- **占据栅格地图**：把空间切成小格；通常 `0` 是自由区域，`100` 是障碍物，`-1` 是未知区域。

## 4. 系统架构与数据流

```mermaid
flowchart LR
    G["Gazebo + 机器人模型"] -->|/scan| L["SLAM 或 AMCL"]
    G -->|/odom 与 /imu/data| E["EKF"]
    L -->|/map 与 map→odom| P["全局覆盖规划器"]
    P -->|/global_path| D["DWA 局部跟踪器"]
    G -->|/scan| D
    P -->|/inflated_map| D
    D -->|/cmd_vel_raw| S["速度平滑器"]
    S -->|/cmd_vel| G
    T["任务状态机"] -->|/sweepbot/command| P
    M["清扫面积监控器"] -->|覆盖率| T
    D -->|路径进度| T
    G -->|机器人 TF 位姿| M
    P -->|/coverage_regions| M
```

一次自动清扫的完整过程如下：

1. Gazebo 发布里程计、IMU、激光数据和 TF。
2. 定位模块发布地图，并建立 `map` 坐标系下的机器人位姿。
3. 任务管理器等待 `/map` 和 `/odom` 就绪，然后发送 `START_CLEANING`。
4. 全局规划器膨胀障碍物、保留机器人可达区域、分解自由空间并生成覆盖路径。
5. DWA 跟踪器根据全局路径、静态代价地图和实时激光数据选择安全速度。
6. 速度平滑器限制速度、加速度和轮速后，将 `/cmd_vel` 交给 Gazebo 差速驱动插件。
7. 清扫监控器不断把机器人清扫圆盘“盖”到栅格上，计算真实覆盖率。
8. 覆盖率达到阈值后，任务管理器发送 `RETURN_DOCK`。
9. 全局规划器使用 A* 生成回充路径；路径进度达到阈值后任务结束。

## 5. 目录结构

```text
diff_sweep_robot_sim/
├── src/
│   ├── sweepbot_description/   # 机器人本体、关节、传感器和 Gazebo 插件
│   ├── sweepbot_gazebo/        # 仿真世界和机器人生成
│   ├── sweepbot_localization/  # SLAM、静态地图、AMCL 和 EKF
│   ├── sweepbot_control/       # 速度平滑与差速轮速约束
│   ├── sweepbot_planner/       # 覆盖规划、A*、TSP、DWA 和路径跟踪
│   └── sweepbot_task/          # 清扫统计、任务状态机和全系统启动
├── rviz/sweepbot_view.rviz     # RViz 显示配置
├── scripts/                    # 地图生成与离线覆盖率分析工具
├── test/                       # 覆盖规划核心算法测试
├── docs/architecture.md        # 简要英文架构说明
├── colcon.meta                 # 各包的 colcon 编译选项
└── README.md                   # 当前教学文档
```

## 6. 六个功能包的作用和主要文件

### 6.1 `sweepbot_description`：机器人是什么样

职责：定义机器人的几何、质量、碰撞体、关节、坐标系、传感器和 Gazebo 插件。

主要文件：

- `urdf/sweepbot.urdf.xacro`：最重要的模型文件。定义圆形机身、左右驱动轮、前后万向轮、清扫刷、激光雷达、IMU，以及差速驱动、激光和 IMU Gazebo 插件。插件负责发布 `/odom`、`/scan`、`/imu/data`，并订阅 `/cmd_vel`。
- `launch/description.launch.py`：将 Xacro 转换为 `robot_description`，启动 `robot_state_publisher` 和 `joint_state_publisher`。
- `config/sweepbot_physics.yaml`：集中记录机身、轮子和传感器物理参数，便于查阅。当前 Xacro 中的模型数值仍直接写在 Xacro 属性里，修改尺寸时应注意两处保持一致。
- `package.xml`：声明 `xacro`、`robot_state_publisher`、`gazebo_ros` 等运行依赖。
- `CMakeLists.txt`：把配置、Launch、网格和模型描述安装到 ROS 2 的 `share` 目录。

关键模型参数：机身半径 0.235 m，规划使用的机器人/清扫半径 0.265 m，轮半径 0.055 m，轮距 0.345 m。

### 6.2 `sweepbot_gazebo`：机器人在哪里运行

职责：启动 Gazebo、加载家庭场景并把机器人生成到指定位置。

主要文件：

- `worlds/home.world`：10 m × 8 m 仿真环境，包含外墙、隔断、桌子、沙发、充电桩和一个可移动圆柱体。
- `launch/sweepbot_world.launch.py`：启动 Gazebo 和 `robot_state_publisher`，默认在 `(-4.05, 2.95, -1.57 rad)` 生成机器人。
- `config/gazebo_params.yaml`：Gazebo 时钟和物理更新率相关配置。
- `package.xml` / `CMakeLists.txt`：声明依赖并安装 world、model、config 和 launch 文件。

静态地图故意不包含可移动圆柱体，因此机器人必须依靠激光雷达和局部规划器实时避让它。

### 6.3 `sweepbot_localization`：机器人如何知道自己在哪

职责：提供两种运行模式，并融合传感器数据。

- **建图模式**：SLAM Toolbox 根据 `/scan` 和里程计创建 `/map`。
- **导航模式**：Map Server 加载已有地图，AMCL 在地图上定位机器人。
- **EKF**：Robot Localization 融合 `/odom` 与 `/imu/data`。当前配置 `publish_tf: false`，避免和 Gazebo 已发布的 `odom -> base_footprint` TF 冲突。

主要文件：

- `launch/slam.launch.py`：启动 EKF 与异步 SLAM Toolbox。
- `launch/static_map.launch.py`：启动 EKF、Map Server、AMCL 和生命周期管理器，并设置初始位姿。
- `config/slam_toolbox.yaml`：建图分辨率、扫描匹配、回环检测等参数。
- `config/map_server.yaml`：Map Server 和 AMCL 的坐标系、粒子数、更新阈值等参数。
- `config/ekf.yaml`：指定里程计和 IMU 中哪些状态量参与融合。
- `maps/home.yaml`：地图元数据，包括图像路径、0.05 m/cell 分辨率和原点。
- `maps/home.pgm`：黑白占据栅格图像。

### 6.4 `sweepbot_control`：让速度命令可执行、可控

职责：接收局部规划器的 `/cmd_vel_raw`，输出给 Gazebo 的 `/cmd_vel`。

主要文件：

- `src/cmd_vel_smoother.py`：限制线速度、角速度、线加速度和角加速度；命令超时会自动减速到零；根据差速模型计算左右轮角速度，并在超出轮速上限时等比例缩放命令。
- `config/cmd_vel_smoother.yaml`：速度、加速度、轮距、轮半径、超时时间等参数。
- `launch/control.launch.py`：加载配置并启动速度平滑节点。

差速轮速公式：

```text
左轮线速度 = v - L × ω / 2
右轮线速度 = v + L × ω / 2
车轮角速度 = 车轮线速度 / R
```

其中 `v` 是机器人线速度，`ω` 是角速度，`L` 是轮距，`R` 是轮半径。

### 6.5 `sweepbot_planner`：决定扫哪里、怎么走

这是项目中算法最集中的功能包，包含两个 ROS 节点和一个纯算法模块。

#### `src/coverage_core.py`

不依赖 ROS 的核心算法，适合初学者最先阅读和测试：

- `decompose_free_space()`：按栅格列的连通变化切分空间，并对 slab 内的自由格做连通分量分解。
- `boustrophedon_path()`：为每个区域生成横向或纵向的往复式覆盖路线。
- `_path_inside_region()`：用区域内部的四邻域搜索连接清扫线段。
- `held_karp_order()`：对少量区域求精确的开放式 TSP 访问顺序。
- `nearest_neighbor_order()`：区域较多时使用计算更快的最近邻近似。
- `remove_consecutive_duplicates()`：清理路径中的连续重复点。

#### `src/coverage_planner.py`

全局规划 ROS 节点，主要能力：

- 订阅 `/map`，识别障碍物和未知区域。
- 根据机器人半径与安全距离构建 `/inflated_map`。
- 只保留机器人当前位置所在的可达自由空间，避免规划到孤立房间。
- 调用 `coverage_core.py` 完成分区和弓字形覆盖。
- 用区域中心之间的 A* 路径长度构建 TSP 代价矩阵。
- 用 A* 连接机器人、各区域路径以及回充点。
- 接收 RViz 的 `/goal_pose`，生成普通点到点 A* 路径。
- 发布 `/global_path`、`/coverage_regions`、`/inflated_map` 和规划状态。

支持的 `/sweepbot/command` 命令：

- `START_CLEANING`：生成整屋覆盖路径。
- `RETURN_DOCK`：生成当前位置到充电点的 A* 路径。
- `STOP`：发布空路径，使局部跟踪停止。

#### `src/local_path_tracker.py`

DWA 局部规划与路径跟踪节点，主要能力：

- 根据当前速度和加速度约束生成动态速度窗口。
- 采样多组 `(v, ω)`，向前模拟短时轨迹。
- 使用实时激光点和全局膨胀地图淘汰碰撞轨迹。
- 综合路径距离、目标距离、朝向、间隙、速度、转弯幅度和静态代价评分。
- 在尖角前减速，朝向偏差过大时原地转向。
- 路径长期无进展时执行后退和转向恢复。
- 发布 `/cmd_vel_raw`、`/local_trajectory`、`/local_costmap`、路径进度和跟踪状态。

其他主要文件：

- `config/planner.yaml`：上述两个节点的全部关键参数，是调试规划行为的第一入口。
- `launch/planner.launch.py`：同时启动 `coverage_planner.py` 与 `local_path_tracker.py`。
- `test/test_coverage_core.py`：验证自由格分解完整性、路径不穿障碍、转弯内缩和 TSP 最优顺序。

### 6.6 `sweepbot_task`：组织一次完整清扫任务

职责：把所有功能包串起来，统计实际覆盖率，并管理自动清扫生命周期。

主要文件：

- `src/sweep_task_manager.py`：任务状态机。状态依次为 `WAITING_FOR_MAP -> CLEANING -> RETURNING_DOCK -> FINISHED`，也支持 `STOPPED`。
- `src/coverage_monitor.py`：从 TF 获取机器人位置，把半径为 `cleaning_radius` 的圆形清扫范围写入 `/cleaned_map`，并发布真实已清扫面积比例。
- `config/task.yaml`：自动启动、清扫完成阈值、回充完成阈值、清扫半径等参数。
- `launch/sweepbot_full.launch.py`：总启动文件，组合 Gazebo、定位、控制、规划、任务和 RViz。
- `launch/navigation.launch.py`：加载静态地图的正常运行入口。
- `launch/mapping.launch.py`：启用 SLAM 的建图入口。

为什么使用两个进度：

- `/sweepbot/coverage_progress` 表示真正扫过的可清扫面积比例，用它判断清扫是否完成。
- `/sweepbot/path_progress` 表示当前全局路径走到了哪里，只在回充阶段用它判断是否到达充电点。

这样可以避免机器人虽然“跳过了路径索引”，实际却没有扫完整块地面的错误判断。

## 7. 主要节点和话题

### 节点

| 节点 | 功能 |
| --- | --- |
| `/gazebo` | 物理仿真与仿真时间 |
| `/robot_state_publisher` | 根据 URDF 发布机器人 TF |
| `/slam_toolbox` | 建图模式下创建地图 |
| `/map_server` + `/amcl` | 导航模式下加载地图并定位 |
| `/ekf_filter_node` | 融合里程计和 IMU |
| `/coverage_planner` | 障碍膨胀、覆盖分区、A* 和全局路径规划 |
| `/local_path_tracker` | DWA 局部避障与路径跟踪 |
| `/cmd_vel_smoother` | 最终速度、加速度和轮速限制 |
| `/coverage_monitor` | 统计实际清扫面积 |
| `/sweep_task_manager` | 清扫与回充状态机 |

### 话题

| 话题 | 消息类型 | 发布者 → 使用者 | 含义 |
| --- | --- | --- | --- |
| `/scan` | `sensor_msgs/LaserScan` | Gazebo → SLAM、DWA | 二维激光扫描 |
| `/imu/data` | `sensor_msgs/Imu` | Gazebo → EKF | IMU 数据 |
| `/odom` | `nav_msgs/Odometry` | Gazebo → EKF、任务管理器 | 轮式里程计 |
| `/map` | `nav_msgs/OccupancyGrid` | SLAM/Map Server → 规划器 | 原始全局地图 |
| `/inflated_map` | `nav_msgs/OccupancyGrid` | 全局规划器 → DWA | 膨胀后的全局代价地图 |
| `/coverage_regions` | `nav_msgs/OccupancyGrid` | 全局规划器 → 监控器/RViz | 分区后的可清扫区域 |
| `/goal_pose` | `geometry_msgs/PoseStamped` | RViz → 全局规划器 | 人工导航目标 |
| `/global_path` | `nav_msgs/Path` | 全局规划器 → DWA | 覆盖、导航或回充路径 |
| `/local_trajectory` | `nav_msgs/Path` | DWA → RViz | 当前被选中的短时轨迹 |
| `/local_costmap` | `nav_msgs/OccupancyGrid` | DWA → RViz | 激光构建的局部代价地图 |
| `/cmd_vel_raw` | `geometry_msgs/Twist` | DWA → 平滑器 | 未做最终平滑的速度 |
| `/cmd_vel` | `geometry_msgs/Twist` | 平滑器 → Gazebo | 最终底盘速度 |
| `/wheel_speeds` | `std_msgs/Float32MultiArray` | 平滑器 → 调试工具 | `[左轮, 右轮]`，单位 rad/s |
| `/cleaned_map` | `nav_msgs/OccupancyGrid` | 清扫监控器 → RViz | 实际扫过的栅格 |
| `/sweepbot/command` | `std_msgs/String` | 状态机 → 规划器/监控器 | `START_CLEANING` 等内部命令 |
| `/sweepbot/task_command` | `std_msgs/String` | 用户 → 状态机 | `START`、`RETURN_DOCK`、`STOP` |
| `/sweepbot/coverage_progress` | `std_msgs/Float32` | 监控器 → 状态机 | 0～1 的面积覆盖率 |
| `/sweepbot/path_progress` | `std_msgs/Float32` | DWA → 状态机 | 0～1 的路径执行进度 |
| `/sweepbot/task_state` | `std_msgs/String` | 状态机 → 用户/RViz | 当前任务状态 |
| `/sweepbot/planner_status` | `std_msgs/String` | 全局规划器 → 用户 | 规划状态或错误原因 |
| `/sweepbot/tracker_status` | `std_msgs/String` | DWA → 用户 | 跟踪、避障或恢复状态 |

## 8. 环境安装

以下命令面向 Ubuntu 22.04，假设 ROS 2 Humble 已按官方方式安装。

```bash
sudo apt update
sudo apt install -y \
  ros-humble-desktop \
  ros-humble-gazebo-ros-pkgs \
  ros-humble-slam-toolbox \
  ros-humble-robot-localization \
  ros-humble-navigation2 \
  ros-humble-nav2-bringup \
  python3-colcon-common-extensions \
  python3-rosdep
```

首次使用 `rosdep` 时：

```bash
sudo rosdep init       # 如果已经初始化，出现提示可忽略
rosdep update
```

进入仓库并安装 `package.xml` 中声明的依赖：

```bash
cd ~/diff_sweep_robot_sim
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
```

## 9. 编译工作区

每次打开新终端，先加载 ROS 环境；修改代码后重新编译并加载本工作区：

```bash
cd ~/diff_sweep_robot_sim
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

`--symlink-install` 会让 Python、Launch 和配置文件的开发迭代更方便。新增文件、修改安装规则或切换终端后仍应重新编译/加载环境。

验证功能包是否可见：

```bash
ros2 pkg list | grep sweepbot
```

应该能看到六个以 `sweepbot_` 开头的包。

## 10. 第一次运行：使用已有地图清扫

### 10.1 启动完整系统

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch sweepbot_task navigation.launch.py
```

Gazebo、RViz 和所有功能节点会一起启动。机器人默认停在充电区，但不会自动开始清扫。

### 10.2 手动开始清扫

推荐通过任务状态机的外部接口启动：

```bash
ros2 topic pub --once /sweepbot/task_command std_msgs/msg/String "{data: START}"
```

也可以绕过状态机，直接给规划器发布内部命令：

```bash
ros2 topic pub --once /sweepbot/command std_msgs/msg/String "{data: START_CLEANING}"
```

前一种方式会正确维护任务状态，教学和正常使用时更推荐。

### 10.3 自动开始清扫

```bash
ros2 launch sweepbot_task navigation.launch.py autostart:=true
```

地图和里程计就绪，并经过 `start_delay_sec` 后自动开始。

### 10.4 查看状态

另开终端并加载工作区：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 topic echo /sweepbot/task_state
ros2 topic echo /sweepbot/coverage_progress
ros2 topic echo /sweepbot/planner_status
ros2 topic echo /sweepbot/tracker_status
```

也可以使用：

```bash
ros2 node list
ros2 topic list
ros2 node info /coverage_planner
rqt_graph
```

### 10.5 停止或立即回充

```bash
ros2 topic pub --once /sweepbot/task_command std_msgs/msg/String "{data: STOP}"
ros2 topic pub --once /sweepbot/task_command std_msgs/msg/String "{data: RETURN_DOCK}"
```

使用 `Ctrl+C` 关闭整个 Launch。Gazebo 偶尔残留时可确认没有其他仿真任务后再结束相关进程。

## 11. RViz 中进行普通点到点导航

1. 启动 `navigation.launch.py`。
2. 如果机器人当前位姿与地图初始位姿不一致，先点击 RViz 的 **2D Pose Estimate** 校正位置。
3. 点击 **2D Goal Pose** 选择目标点和朝向。
4. `/goal_pose` 被全局规划器接收，A* 生成 `/global_path`。
5. DWA 发布 `/local_trajectory` 并实时避障。

加载其他地图：

```bash
ros2 launch sweepbot_task navigation.launch.py map:=/绝对路径/your_map.yaml
```

若新地图的初始位置不同，还要相应调整 `static_map.launch.py` 的初始位姿参数或在 RViz 中重新定位。

## 12. 建图并保存地图

启动建图模式：

```bash
ros2 launch sweepbot_task mapping.launch.py
```

用键盘遥控等工具驱动机器人遍历环境。若系统未安装键盘遥控包：

```bash
sudo apt install ros-humble-teleop-twist-keyboard
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=cmd_vel_raw
```

保存地图：

```bash
ros2 run nav2_map_server map_saver_cli \
  -f src/sweepbot_localization/maps/home
```

停止建图并重新编译，然后使用 `navigation.launch.py` 加载新地图。

如果只修改了仓库自带 `home.world` 的静态几何，也可以直接重新生成匹配地图：

```bash
python3 scripts/generate_home_map.py
```

该脚本会写入 `home.pgm`，包含墙体、隔断、家具和充电桩，但有意排除可移动圆柱体。

## 13. 常用独立启动方式

只看机器人和 Gazebo 世界：

```bash
ros2 launch sweepbot_gazebo sweepbot_world.launch.py
```

单独显示机器人描述：

```bash
ros2 launch sweepbot_description description.launch.py
```

只启动规划器：

```bash
ros2 launch sweepbot_planner planner.launch.py
```

注意：规划器独立启动时不会加载地图，也不会产生里程计、激光和 TF；需要另一个系统提供 `/map`、`/scan` 和机器人位姿。

关闭 RViz 以节省资源：

```bash
ros2 launch sweepbot_task navigation.launch.py rviz:=false
```

`navigation.launch.py` 当前没有直接声明 `rviz` 参数；若需使用该参数，可直接启动总 Launch：

```bash
ros2 launch sweepbot_task sweepbot_full.launch.py slam:=false rviz:=false
```

## 14. 参数调试指南

### 全局覆盖规划：`src/sweepbot_planner/config/planner.yaml`

| 参数 | 作用 | 调大后的典型影响 |
| --- | --- | --- |
| `robot_radius` | 规划使用的机器人半径 | 更安全，但窄区域更可能不可达 |
| `global_safety_margin` | 全局硬安全余量 | 路径离障碍更远 |
| `inflation_radius` | 障碍代价影响半径 | 更早远离障碍 |
| `cleaning_width` | 相邻清扫线间距 | 路径更短，但可能漏扫 |
| `turn_clearance` | 清扫线端部转弯内缩 | 转弯更安全，但边缘覆盖减少 |
| `min_region_area` | 最小保留区域面积 | 小碎片区域会被忽略 |
| `max_slab_width` | 单个分解条带最大宽度 | 区域数可能增加 |
| `tsp_exact_limit` | 精确 TSP 的最大区域数 | 更可能求最优顺序，但计算量指数增长 |
| `dock_x/y/yaw` | 回充目标位姿 | 必须与地图中的充电区匹配 |

### DWA 与路径跟踪：同一配置文件

| 参数 | 作用 |
| --- | --- |
| `lookahead_distance` | 沿全局路径向前看的距离 |
| `max_linear_speed` / `max_angular_speed` | 局部规划速度上限 |
| `simulation_time` | 每个速度样本向前预测多久 |
| `linear_samples` / `angular_samples` | 速度采样密度；更大更细致也更耗 CPU |
| `robot_radius` + `safety_margin` | 局部碰撞半径 |
| `path_weight` | 贴近全局路径的重要程度 |
| `clearance_weight` | 远离障碍的重要程度 |
| `speed_weight` | 偏好更快速度的程度 |
| `stuck_timeout` | 多久没有路径进展后触发恢复 |

### 速度平滑：`src/sweepbot_control/config/cmd_vel_smoother.yaml`

重点关注 `max_linear_speed`、`max_angular_speed`、两个加速度上限、`command_timeout` 和 `max_wheel_speed`。平滑器上限应不小于局部规划器的正常输出上限，否则规划器选择的速度会再次被截断。

### 任务：`src/sweepbot_task/config/task.yaml`

- `autostart`：默认是否自动开始，也可被 Launch 参数覆盖。
- `complete_threshold`：实际面积达到该比例后回充，当前为 0.995。
- `return_complete_threshold`：回充路径执行进度阈值，当前为 0.98。
- `cleaning_radius`：机器人每次经过时计入清扫的半径，当前为 0.265 m。

调参时一次只改变一类参数，并记录现象。机器人贴墙时先检查半径和安全余量；路径转角卡住时再检查转角减速、原地转向和 DWA 参数。

## 15. 测试与辅助脚本

运行纯算法单元测试，不需要启动 ROS 或 Gazebo：

```bash
python3 -m unittest discover -s test -v
```

测试覆盖：

- 分区是否完整保存全部自由栅格。
- 区域清扫路径是否始终位于区域内部。
- 转弯内缩是否有效。
- 清扫线布局是否出现边界密集重复线。
- Held-Karp 是否返回最小开放式访问顺序。

离线覆盖率报告工具：

```bash
python3 scripts/coverage_report.py \
  --planned planned.csv \
  --actual actual.csv \
  --resolution 0.05
```

`planned.csv` 和 `actual.csv` 均为每行一个 `x,y` 坐标。脚本把坐标量化到指定分辨率的栅格，输出实际命中规划栅格的覆盖比例。

## 16. 常见问题

### `Package 'sweepbot_task' not found`

当前终端没有加载工作区：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
```

### Gazebo 有机器人，但 RViz 看不到地图或路径

依次检查：

```bash
ros2 topic echo /map --once
ros2 run tf2_ros tf2_echo map base_footprint
ros2 topic echo /global_path --once
```

没有 `/map` 时检查 Map Server/SLAM；没有 `map -> base_footprint` 时检查 AMCL/SLAM 和初始位姿；没有路径时查看 `/sweepbot/planner_status`。

### 机器人不动

```bash
ros2 topic hz /scan
ros2 topic echo /cmd_vel_raw
ros2 topic echo /cmd_vel
ros2 topic echo /sweepbot/tracker_status
```

DWA 在激光超时、TF 缺失或找不到安全轨迹时会主动停车。若 `/cmd_vel_raw` 有值而 `/cmd_vel` 没有，检查速度平滑器；两者都有而机器人不动，检查 Gazebo 差速插件和 `/clock`。

### 机器人规划到了墙里或离墙太远

检查 URDF 的实际尺寸是否与 `planner.yaml`、`task.yaml` 和 `cmd_vel_smoother.yaml` 中的半径、轮距、轮半径一致。地图分辨率和世界几何也必须匹配。

### 地图与 Gazebo 场景错位

修改 `home.world` 后运行 `generate_home_map.py`，或重新用 SLAM 建图。还要核对 `home.yaml` 中的 `resolution` 和 `origin`。

### 清扫一直达不到 100%

墙边安全距离、不可达碎片和栅格离散化会影响最终比例。先在 RViz 查看 `/coverage_regions` 与 `/cleaned_map`，再谨慎调整 `complete_threshold`、`cleaning_radius`、`cleaning_width` 和安全余量，不要只为达到数字而取消碰撞安全距离。

## 17. 推荐的零基础学习路线

1. **运行并观察**：启动 `navigation.launch.py`，用 `ros2 node list`、`ros2 topic list` 和 RViz 建立整体印象。
2. **ROS 2 通信**：阅读 `cmd_vel_smoother.py`，理解订阅、发布、参数和定时器。这是最短、最适合入门的节点。
3. **机器人模型**：阅读 `sweepbot.urdf.xacro`，在 RViz 中对应每个 link、joint 和 TF。
4. **Gazebo 仿真**：阅读 `home.world` 与 `sweepbot_world.launch.py`，理解 world、模型生成和仿真时间。
5. **定位与坐标系**：画出 `map -> odom -> base_footprint -> sensor`，再阅读 SLAM、AMCL 和 EKF 配置。
6. **纯算法**：运行 `test_coverage_core.py`，逐个理解栅格分区、往复式路径和 TSP；这一步不需要 ROS。
7. **全局规划**：阅读 `coverage_planner.py`，从 `on_map()`、`execute_command()` 和 `build_coverage_cells()` 三条主线进入。
8. **局部规划**：阅读 `local_path_tracker.py` 的 `tick()`、`choose_velocity()`、`simulate()` 和 `score_trajectory()`。
9. **任务闭环**：最后阅读 `coverage_monitor.py` 和 `sweep_task_manager.py`，理解清扫、回充和结束条件。
10. **做一个小改动**：例如修改最大速度、清扫线间距、充电点或场景家具，编译后观察结果并记录原因。

## 18. 适合继续扩展的方向

- 在障碍膨胀前加入禁扫区、多边形虚拟墙或房间选择。
- 将当前轻量级 DWA 替换为 Nav2 Controller Server，接入行为树、恢复服务器和分层代价地图。
- 增加电量模型，把“覆盖率完成”扩展为“低电量中途回充后续扫”。
- 增加边刷覆盖模型，区分机身半径、碰撞半径和真实清扫形状。
- 保存清扫历史并生成热力图、重复清扫率和漏扫率报告。
- 为 `coverage_planner.py` 和 `local_path_tracker.py` 增加更多可重复的算法测试。
- 加入动态重规划，使全局路径能长期绕开持续存在的新障碍物。

## 19. 阅读代码时的一个重要原则

本项目刻意把“纯算法”和“ROS 通信”部分分开了一部分：`coverage_core.py` 负责可独立测试的算法，其他节点负责消息、TF、参数和生命周期。继续开发时也建议保持这种边界——先把算法写成普通 Python 函数并测试，再接入 ROS 节点。这样出错时，你能更快判断问题究竟来自算法、坐标变换、消息通信，还是仿真环境。

祝你从第一条 `/scan` 开始，一路学到机器人自己扫完屋子、稳稳回家。
