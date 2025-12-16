# 基于 ROS 2 和 Navigation 2 自动巡检机器人

定位方法修改，不使用acml，使用[text](https://gitee.com/s-robot/jie_ware)

## 1.项目介绍

本项目基于 ROS 2 和  Navigation 2 设计了一个自动巡检机器人仿真功能。

该巡检机器人要能够在不同的目标点之间进行循环移动，每到达一个目标点后首先通过语音播放到达的目标点信息，接着通过摄像头采集一张实时的图像并保存到本地。

各功能包功能如下：
- fishbot_description 机器人描述文件，包含仿真相关配置
- fishbot_navigation2 机器人导航配置文件
- fishbot_application 机器人导航应用 Python 代码
- autopatrol_interfaces  自动巡检相关接口
- autopatrol_robot  自动巡检实现功能包

## 2.使用方法

本项目开发平台信息如下：

- 系统版本： Ubunt22.04
- ROS 版本：ROS 2 Humble

### 2.1安装

本项目建图采用 slam-toolbox，导航采用 Navigation 2 ,仿真采用 Gazebo，运动控制采用 ros2-control 实现，构建之前请先安装依赖，指令如下：

1. 安装 SLAM 和 Navigation 2

```
sudo apt install ros-$ROS_DISTRO-nav2-bringup ros-$ROS_DISTRO-slam-toolbox
```

2. 安装仿真相关功能包

```
sudo apt install ros-$ROS_DISTRO-robot-state-publisher  ros-$ROS_DISTRO-joint-state-publisher ros-$ROS_DISTRO-gazebo-ros-pkgs ros-$ROS_DISTRO-ros2-controllers ros-$ROS_DISTRO-xacro
```

3. 安装语音合成和图像相关功能包

```
sudo apt install python3-pip  -y
sudo apt install espeak-ng -y
sudo pip3 install espeakng
sudo apt install ros-$ROS_DISTRO-tf-transformations
sudo pip3 install transforms3d
```

### 2.2运行

安装完成依赖后，可以使用 colcon 工具进行构建和运行。

构建功能包

```
colcon build
```

运行仿真

```
source install/setup.bash
ros2 launch fishbot_description gazebo_sim.launch.py
```

运行导航

> 现在 `fishbot_navigation2` 默认启用了 ROS 2 版本的 `jie_ware` 激光定位节点（会在 `fishbot_navigation2/launch/navigation2.launch.py` 中随 Nav2 一起启动），因此无需再手动启动 AMCL。

```
source install/setup.bash
ros2 launch fishbot_navigation2 navigation2.launch.py
```

### 2.3 jie_ware 参数

`src/jie_ware` 已经被移植为 ROS 2 `ament_cmake` 功能包，默认参数如下（可在 `fishbot_navigation2/config/nav2_params.yaml` 的 `lidar_loc` 区域统一配置，保持与实际 TF 名称一致）：

- `map_topic`：地图话题，默认 `map`
- `laser_topic`：激光雷达话题，默认 `scan`
- `base_frame` / `odom_frame` / `laser_frame`：TF 坐标系名称，可在 launch 中通过 `ros2 param` 或 YAML 重映射
- `clear_costmap_service`：触发 Nav2 代价地图清理的服务，默认 `/clear_entirely_global_costmap`

如果需要单独运行节点，可执行：

```
source install/setup.bash
ros2 run jie_ware lidar_loc --ros-args -p laser_topic:=scan_filtered
```

同包还提供 `lidar_filter_node` 与 `costmap_cleaner` 可选工具节点。

运行自动巡检

```
source install/setup.bash
ros2 launch autopatrol_robot autopatrol.launch.py
```

## 3.作者

- [fishros](https://github.com/fishros)
