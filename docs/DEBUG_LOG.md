# WebRViz & 真机联调问题排查记录（Debug Log）

本文档记录 `web_rviz`（网页端 + `bridge/ros2_ws_bridge.py`）与车机（TR / BR）真机联调过程中定位并解决的关键问题与设计演进，方便后续排查与回溯。

> 车机端 FAST-LIVO2 / TowerPose V6.0 / LiDAR-RGB 融合 / Systemd 排查记录见 `27RC_Nav/docs/debug_logs/`。

---

## 一、桥接通信与稳定性（`bridge/ros2_ws_bridge.py`）

### 1. Ubuntu 22.04 `websockets 9.1` 握手重置 & `rclpy.Node` 属性冲突
- **现象**：桥接启动后浏览器连接瞬间断开；初版节点初始化时出现属性覆盖异常。
- **根因**：
  1. Ubuntu 22.04 系统自带的 `websockets 9.1` 在 Python 3.10 下存在握手/连接重置问题；
  2. `Ros2WsBridgeNode` 中使用 `self._clients` 与 ROS 2 `rclpy.node.Node` 基类内部维护服务客户端的私有属性 `_clients` 重名冲突。
- **修复**：移除第三方 `websockets` 依赖，改用纯 Python 标准库 `asyncio` 实现 RFC-6455 WebSocket 服务端（车机零额外依赖）；将连接集合重命名为 `self._ws_clients`。

### 2. 单线程 `rclpy` 定时器漂移触发电控 0.60 s 看门狗超时
- **现象**：网页端下发 `2D Nav Goal` 后，车频繁半途停住或始终无法落到目标点。
- **根因**：桥接原本使用 `rclpy.create_timer` 以 5 Hz 保活 `/mcu_bridge/target_pose`。当点云/调试图等重型回调占据单线程执行器时，保活发包间隔会被拉长至 `0.73 s`，超过 `mcu_bridge` 的 `0.60 s` 看门狗超时阈值，目标被清零。
- **修复**：将 `/mcu_bridge/target_pose` 保活移至独立 Python 后台线程，以稳定 **10 Hz** 发送；在 WebSocket 断开或点击 `Clear Goal` 时立即停止保活并发布 `/mcu_bridge/clear`。

### 3. 桥接端 0 客户端空载时 CPU 高达 91.5%
- **现象**：没有任何网页客户端连接时，车机上 `ros2_ws_bridge.py` 仍占用 91.5% CPU。
- **根因**：FAST-LIVO2 此前以 15 Hz 发布无限增长的 `/path`（10 分钟近万个 `PoseStamped`），即便回调函数首行做了 `if not self._ws_clients: return`，`rclpy` 底层在进入回调前仍会每秒构造并销毁十余万个 Python 消息对象。
- **修复**：配合车机端 `LIVMapper.cpp` 对 `/path` 做 5 cm 位移门限、1200 点上限与静止 1 Hz 节流后，桥接实时 CPU 从 `91.5%`（0 客户端）降至 **`9.8%`（1 客户端在线）**。

---

## 二、选框导航与坐标对齐（`web/src/App.tsx` / `RvizViewport.tsx`）

### 4. 一键对齐物块固定向左偏 26 cm、靠后 6 cm（重复偏置补偿）
- **现象**：在相机-雷达外参已标定准确（误差 `~1 mm ~ 1 cm`）的前提下，点击物块一键对齐后，车停稳时相机中心每次都稳定向左偏 26 cm、靠后 6 cm。
- **根因**：
  - 车机 `base_link -> camera_color_optical_frame` 实测水平偏置为 `t_base_to_cam = (+0.1718 m 前, -0.2898 m 左为正)`；
  - 电控底盘内部**已经**对 `0x01(base_link/雷达) -> 底盘中心` 做了偏置补偿，实测两朝向停稳后车体系下 `tgt - cur` 恒定为 `t_base_to_chassis = (+0.060 m 前, -0.260 m 左为正)`；
  - 即 `/mcu_bridge/target_pose` 实际控制的是**底盘中心**，而非雷达原点 `base_link`。WebRViz 原先扣除了整段 `t_base_to_cam`，叠加电控内部补偿导致 26 cm / 6 cm 重复扣除。
- **修复**：反算导航目标时改为只扣除「底盘中心 → 相机」净偏置：
  $$t_{\text{chassis}\to\text{cam}} = t_{\text{base}\to\text{cam}}(\text{实时读取 } \texttt{/tf\_static}) - t_{\text{base}\to\text{chassis}}$$
  目标反算公式（`odom`/`map` 系，+X 前 / +Y 左）：
  $$\text{goal}_x = \text{cam\_target}_x - (dx\cos\psi - dy\sin\psi), \quad \text{goal}_y = \text{cam\_target}_y - (dx\sin\psi + dy\cos\psi)$$
  并将 `t_base_to_chassis = [0.060, -0.260]` 做成前端界面可调参数，方便随电控参数微调。

### 5. 选框导航偏航角未平行物块平面 & 绕行时短暂丢失目标
- **现象**：仅按“车到物块连线”定朝向时，车头未与物块正表面平行；车绕行到侧面/背面时相机短时间看不到物块即丢失目标框。
- **修复**：
  - 读取物块 `pose_4d.yaw_rad`（正方体 90° 四重对称），在 4 个表面法向中选择与当前车体方向夹角最小的一面，生成**垂直正对该平面几何中心、保持设定距离（默认 1.0 m）**的精确目标位姿；
  - 前端新增多视角置信度加权 3D 物块记忆（`0.22 m` 空间聚类半径），在短暂遮挡或移出视野时保留稳定位姿。

### 6. 调试图像倒置（倒装相机）
- **现象**：机械改为倒装后，WebRViz 右下角调试图上下颠倒。
- **修复**：除车机视觉节点支持 `rotate_180` 外，前端调试图面板也增加了 `180° 翻转` 快捷切换按钮以适配不同装车姿态。

---

## 三、实时流畅度、自动发现与跨平台启动

### 7. 网页端高延迟与点云渲染掉帧
- **现象**：无线热点下打开 WebRViz 一段时间后画面滞后数秒、交互卡顿。
- **修复**：
  - 桥接端开启 `TCP_NODELAY`，引入 `heavy_in_flight` 反压机制，前帧尚未发完时直接丢弃积压的陈旧点云与图像帧；`/vision/debug_image` 端侧缩放至 `≤480 px` JPEG @ `2.5 Hz`；
  - 前端点云改用 80,000 点预分配环形显存缓冲（避免每帧新建数组触发 GC），右侧 HUD 面板 5 Hz 节流刷新。

### 8. 切换热点 IP 变动、端口误连与多车串台
- **现象**：实验室断网改连手机/电脑热点后车机 IP 变化；Windows 本机 `8765` 端口被其他软件占用导致误判；多台车（TR / BR）同网段易发错目标。
- **修复**：
  - 桥接端新增轻量 HTTP `GET /info` 探测接口，返回 `{"service":"rviz2_web_bridge","robot_id":...,"ros_domain_id":...,"has_lidar":...,"has_vision":...}`；
  - 前端 Vite 中间件 `/api/discover` 自动扫描当前网段 `/24` 并严格校验 `service == "rviz2_web_bridge"`，过滤非桥接端口，优先自动连接 `has_lidar: true` 的车机；
  - 所有下发指令携带 `target_robot_id`，桥接端强校验不匹配即拒收，实现多车隔离。

### 9. Windows 双击 `start.bat` 浏览器抢跑报 `ERR_CONNECTION_REFUSED`
- **现象**：双击 `start.bat` 后浏览器打开瞬间报 `localhost:5173 refused to connect`，刷新后才正常。
- **修复**：在 `start.bat` 中加入对 `127.0.0.1:5173` 的就绪轮询，待 Vite 监听成功后自动打开浏览器。
