# RViz2 Web Debug（FAST-LIVO2 & Nav2 网页调试台）

专为 `SCU27RC_Nav`（ROS 2 Humble + FAST-LIVO2 + `nav_goal_dispatch` + `mcu_bridge`）打造的网页版 RViz2 调试工具，支持局域网 Wi-Fi 下实时查看 3D 点云 / 里程计 / TF / 栅格地图 / 规划路径，并在网页上直接点图下发导航目标。

## 目录结构

- `bridge/ros2_ws_bridge.py`：ROS 2 ⇄ WebSocket 二进制桥接节点（放到黑雷神或车机运行，零额外依赖）
- `bridge/start_bridge.sh`：一键加载 `~/SCU27RC_Nav/env.sh`（`ROS_DOMAIN_ID=42`）并启动桥接
- `web/`：RViz2 风格暗色 3D 网页前端（Vite + React + Three.js，内置离线 Mock 模拟模式）

## 快速启动

### 1. 本机启动网页前端（Windows）

```powershell
cd d:\CODE\rivz_debug\web
npm install
npm run dev
```

浏览器打开 `http://localhost:5173`。默认进入 **Mock 离线演示模式**，可直接体验点云渲染与点击 `2D Nav Goal` 拖拽发目标点。

### 2. 黑雷神 / 车机启动桥接服务

将 `bridge/` 拷到黑雷神或车机（例如 `scp -r bridge rc:~/rviz_web_bridge`），然后运行：

```bash
chmod +x ~/rviz_web_bridge/start_bridge.sh
~/rviz_web_bridge/start_bridge.sh
```

在网页右上角填入 `ws://<黑雷神或车机局域网IP>:8765`（如 `ws://192.168.10.19:8765`），点击 **连接实车** 即可。

## 快捷键与操作说明

- **左键拖拽**：旋转 3D 视角；**右键拖拽**：平移；**滚轮**：缩放
- **`G` / `2D Nav Goal`**：在地图上按住左键拖拽确定位置和朝向，松手发布到 `/goal_pose`（自动切回浏览模式防误触）
- **`P` / `2D Pose Estimate`**：拖拽发布重定位初始位姿到 `/initialpose`
- **`Clear Goal`**：发布 `std_msgs/msg/Empty` 到 `/mcu_bridge/clear` 立即取消当前导航目标
- **`Esc`**：取消打点模式，返回 `Interact` 视角浏览
