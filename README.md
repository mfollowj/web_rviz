# RViz2 Web Debug（FAST-LIVO2 & Nav2 & Vision 网页调试台）

开箱即用的跨平台（Windows / Linux）网页版 RViz2 调试工具：只要电脑与车机连在**同一个 Wi-Fi 或手机热点**下，打开即**自动扫描网段内带雷达数据的车机并自动连接**，无需手动查 IP。

## 核心特性
- **零配置自动发现 & 按车机能力动态适配 UI**：自动扫描当前 Wi-Fi / 热点 `/24` 网段内运行 `ros2_ws_bridge.py` 的车机，支持多车切换与 `robot_id` 指令隔离；桥接端实时探测本车在线 ROS 2 能力（`lidar` / `odom` / `mcu_bridge` / `nav2` / `vision` / `debug_image` / `grid_map` / `prior_map` / `relocalization`），网页端仅显示当前车机实际具备的功能与面板（模块热启停 2 秒内自动刷新）。
- **低延迟推流与渲染**：桥接端支持 `TCP_NODELAY` + 反压丢弃陈旧帧（防止 Wi-Fi 队列积压），前端使用预分配 8 万点环形显存缓冲与 5 Hz HUD 节流。
- **RViz2 风格 3D 视口**：实时点云（`/cloud_registered`）、先验图（`/Laser_map`）、2D 栅格图（`/map`）、TF 树、0.6m 车体轮廓、里程计与规划路径（`/plan`）。
- **TowerPose V6.0 视觉联动**：3D 物块立方体渲染（`/vision/blocks_4d`）、多视角质量加权记忆融合、右下角实时调试图（`/vision/debug_image`）、**一键选框导航**（按物块 90° 对称平面平行正对底盘中心 + 10 Hz 独立线程 MCU 保活；各车相机内参/外参与底盘偏置全部由对应车机与电控独立管理，网页端零单车耦合）。

## 开箱即用

### 1. 电脑端一键启动
- **Windows**：直接双击根目录的 [`start.bat`](./start.bat)（首次自动安装依赖并打开浏览器 `http://localhost:5173`）。
- **Linux / macOS**：运行 `./start.sh` 后浏览器打开 `http://localhost:5173`。

打开网页后会自动扫描当前 Wi-Fi / 热点下的车机并连接；如果当前没有车机在线，会自动进入 **Mock 离线演示模式**（随时可点右上角 **`扫描`** 重新搜索）。

### 2. 车机端部署（仅需配置一次）
将 `bridge/` 拷贝到车机并设为开机自启（零额外 Python 第三方依赖，只需系统自带 `rclpy` + `numpy`）：
```bash
chmod +x ~/rviz_web_bridge/start_bridge.sh
ROBOT_ID=br DOMAIN=43 ~/rviz_web_bridge/start_bridge.sh
```

## 常用快捷键
- **`G`** / `2D Nav Goal`：在地图上按住左键拖拽确定位置和朝向，松手发布目标（支持 `直发MCU` `/mcu_bridge/target_pose` 与 `Nav2规划` `/goal_pose` 切换）
- **`B`** / `选框导航`：点击 3D 视口中的任意识别物块框，一键平行正对物块平面并保持设定距离（默认 100 cm）
- **`P`** / `2D Pose Estimate`：拖拽发布重定位初始位姿到 `/initialpose`
- **`Clear Goal`**：立即停止保活并发布 `/mcu_bridge/clear`
- **`Esc`**：退出打点/选框模式，返回 `Interact` 视角漫游

## 联调问题排查记录
历次真机联调遇到的问题、根因分析与解决方案详见 [`docs/DEBUG_LOG.md`](./docs/DEBUG_LOG.md)。
