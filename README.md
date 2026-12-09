# Web Control

用于差速车和阿克曼车的 ROS 2 网页控制台，支持三维地图查看、单车导航、双车协同、建图与探索，以及运行诊断。

## 构建与启动

先加载 ROS 2 和提供建图、定位及协同接口的工作区。构建依赖见 [package.xml](package.xml)。

```bash
cd ~/web_ws
colcon build --packages-select web_control --symlink-install \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/local_setup.bash
ros2 launch web_control web_control.launch.py
```

在运行 Web 服务的机器上访问 `http://localhost:8080`。从其他机器访问时，使用 Web 服务所在机器的 IP 地址。

- Web 默认同时启动协同协调器。已有协调器运行时，追加 `start_coordinator:=false`。
- 仿真或 rosbag 回放时，追加 `use_sim_time:=true`，并为相关节点提供同一个 `/clock`。
- 可用 `config_file:=/path/to/web_control.yaml` 加载自定义配置，监听地址、端口和 ROS 话题见默认配置。 [web_control.yaml](config/web_control.yaml)

## 导航

将 `GlobalMap.pcd` 和 `GroundMap.pcd` 放在 `map_root` 下的同一子目录中。地图根目录默认为 Web 服务用户的 `~/map`。在 **导航** 页面选定地图后，再启动定位和导航。切换地图前先停止正在使用该地图的定位和导航。

车端代理在线后，可在页面查看车辆状态、位姿、路径和地形图层。单车模式下可选定车辆并下发目标。编排双车任务时，在底部选择 **协同 → 发点**，点击地图添加航点，再选择 **下发并开始** 或 **仅入队**。双车应使用与地面站一致的地图。

## 建图与录制

- **建图** 页面可查看点云、建图轨迹和探索状态。建图运行后可选择 **保存地图**，填写服务端的保存目录和地图名称，按需导出地面点云和分块地图。
- **数据录制** 中选择 **开始录制**，勾选 ROS 话题，填写服务端已存在且可写的目录及数据包名称。点击 **停止录制** 后等待保存完成。
- `recording_root` 控制地图保存和 rosbag 录制可访问的目录范围。

## 系统诊断

**系统** 页面可查看资源占用、话题状态、TF 坐标系和历史日志。双车视图中的运行诊断和历史日志来自 Web 服务所在机器，TF 可查看两车。历史日志的存储位置由 `managed_log_dir` 配置。
