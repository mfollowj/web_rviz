#!/usr/bin/env python3
"""
ROS 2 Humble <-> WebSocket Binary Bridge for RViz2 Web Debug (FAST-LIVO2 & Nav2)

运行方式（在黑雷神 / 车机上，先 source SCU27RC_Nav/env.sh 确保 ROS_DOMAIN_ID=42）：
    source ~/SCU27RC_Nav/env.sh
    python3 ros2_ws_bridge.py --host 0.0.0.0 --port 8765

依赖：仅需系统自带的 rclpy、numpy、websockets（黑雷神已全部预装）。
"""

import argparse
import asyncio
import base64
import hashlib
import json
import math
import os
import socket
import struct
import threading
import time
from typing import Dict, Optional, Set, Tuple, Union

import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from sensor_msgs.msg import Image, PointCloud2, PointField
from std_msgs.msg import Empty, String
from tf2_msgs.msg import TFMessage

try:
    import cv2  # type: ignore
except Exception:
    cv2 = None


POINTFIELD_TO_NP = {
    PointField.INT8: np.int8,
    PointField.UINT8: np.uint8,
    PointField.INT16: np.int16,
    PointField.UINT16: np.uint16,
    PointField.INT32: np.int32,
    PointField.UINT32: np.uint32,
    PointField.FLOAT32: np.float32,
    PointField.FLOAT64: np.float64,
}


def pack_binary_frame(meta: dict, payload: bytes) -> bytes:
    """Header: uint32 LE meta_len + UTF-8 JSON meta + raw binary payload."""
    meta_bytes = json.dumps(meta, separators=(",", ":")).encode("utf-8")
    return struct.pack("<I", len(meta_bytes)) + meta_bytes + payload


def parse_pointcloud2_xyzi(
    msg: PointCloud2, step: int = 1, max_points: int = 0
) -> Tuple[np.ndarray, int, bool]:
    """Fast zero-loop PointCloud2 -> contiguous float32 (N, 4) [x, y, z, intensity_or_packed_rgb]."""
    total = msg.width * msg.height
    if total == 0 or msg.point_step == 0 or not msg.data:
        return np.empty((0, 4), dtype=np.float32), 0, False

    fields = {f.name: f for f in msg.fields}
    if not ("x" in fields and "y" in fields and "z" in fields):
        return np.empty((0, 4), dtype=np.float32), 0, False

    endian = ">" if msg.is_bigendian else "<"
    names = ["x", "y", "z"]
    formats = [
        np.dtype(POINTFIELD_TO_NP[fields["x"].datatype]).newbyteorder(endian),
        np.dtype(POINTFIELD_TO_NP[fields["y"].datatype]).newbyteorder(endian),
        np.dtype(POINTFIELD_TO_NP[fields["z"].datatype]).newbyteorder(endian),
    ]
    offsets = [fields["x"].offset, fields["y"].offset, fields["z"].offset]

    rgb_field = "rgb" if "rgb" in fields else ("rgba" if "rgba" in fields else None)
    has_rgb = rgb_field is not None
    has_intensity = (not has_rgb) and ("intensity" in fields)
    if has_rgb:
        # PCL packs RGB as 4 bytes (0x00RRGGBB in little-endian uint32); read raw uint32 bits
        names.append("rgb_u32")
        formats.append(np.dtype(f"{endian}u4"))
        offsets.append(fields[rgb_field].offset)
    elif has_intensity:
        names.append("intensity")
        formats.append(
            np.dtype(POINTFIELD_TO_NP[fields["intensity"].datatype]).newbyteorder(
                endian
            )
        )
        offsets.append(fields["intensity"].offset)

    dtype = np.dtype(
        {
            "names": names,
            "formats": formats,
            "offsets": offsets,
            "itemsize": msg.point_step,
        }
    )

    arr = np.frombuffer(msg.data, dtype=dtype, count=total)

    eff_step = max(1, int(step))
    if max_points > 0 and (total // eff_step) > max_points:
        eff_step = max(eff_step, math.ceil(total / max_points))
    if eff_step > 1:
        arr = arr[::eff_step]

    x = arr["x"].astype(np.float32, copy=False)
    y = arr["y"].astype(np.float32, copy=False)
    z = arr["z"].astype(np.float32, copy=False)
    valid = np.isfinite(x) & np.isfinite(y) & np.isfinite(z)

    if not np.all(valid):
        x = x[valid]
        y = y[valid]
        z = z[valid]
        if has_rgb:
            # 24-bit integer 0..16777215 is 100% lossless exact in IEEE-754 float32
            c4 = (arr["rgb_u32"][valid] & np.uint32(0x00FFFFFF)).astype(np.float32)
        elif has_intensity:
            c4 = arr["intensity"][valid].astype(np.float32, copy=False)
        else:
            c4 = np.zeros_like(x)
    else:
        if has_rgb:
            c4 = (arr["rgb_u32"] & np.uint32(0x00FFFFFF)).astype(np.float32)
        elif has_intensity:
            c4 = arr["intensity"].astype(np.float32, copy=False)
        else:
            c4 = np.zeros_like(x)

    n = x.shape[0]
    out = np.empty((n, 4), dtype=np.float32)
    out[:, 0] = x
    out[:, 1] = y
    out[:, 2] = z
    out[:, 3] = c4
    return out, n, has_rgb


def yaw_to_quat(yaw: float) -> Tuple[float, float, float, float]:
    half = 0.5 * yaw
    return (0.0, 0.0, math.sin(half), math.cos(half))


WS_GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"


class SimpleWSClient:
    """Minimal RFC-6455 WebSocket connection over stdlib asyncio streams (zero 3rd-party deps)."""

    def __init__(self, reader: asyncio.StreamReader, writer: asyncio.StreamWriter):
        self.reader = reader
        self.writer = writer
        self.remote_address = writer.get_extra_info("peername")
        sock = writer.get_extra_info("socket")
        if sock is not None:
            try:
                sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            except Exception:
                pass
        self._write_lock = asyncio.Lock()
        self.heavy_in_flight = False
        self.closed = False

    async def send(self, payload: Union[str, bytes]) -> None:
        if self.closed:
            raise ConnectionError("WebSocket closed")
        if isinstance(payload, str):
            opcode = 0x1
            data = payload.encode("utf-8")
        else:
            opcode = 0x2
            data = payload

        length = len(data)
        header = bytearray()
        header.append(0x80 | opcode)
        if length < 126:
            header.append(length)
        elif length < 65536:
            header.append(126)
            header.extend(struct.pack("!H", length))
        else:
            header.append(127)
            header.extend(struct.pack("!Q", length))

        async with self._write_lock:
            self.writer.write(bytes(header) + data)
            await self.writer.drain()

    async def recv(self) -> Optional[Union[str, bytes]]:
        while True:
            hdr = await self.reader.readexactly(2)
            b1, b2 = hdr[0], hdr[1]
            opcode = b1 & 0x0F
            masked = (b2 & 0x80) != 0
            length = b2 & 0x7F
            if length == 126:
                length = struct.unpack("!H", await self.reader.readexactly(2))[0]
            elif length == 127:
                length = struct.unpack("!Q", await self.reader.readexactly(8))[0]
            mask_key = await self.reader.readexactly(4) if masked else b""
            data = bytearray(await self.reader.readexactly(length))
            if masked:
                for i in range(length):
                    data[i] ^= mask_key[i & 3]

            if opcode == 0x8:  # Close
                await self.close()
                return None
            if opcode == 0x9:  # Ping -> Pong
                async with self._write_lock:
                    self.writer.write(bytes([0x8A, len(data)]) + bytes(data))
                    await self.writer.drain()
                continue
            if opcode == 0xA:  # Pong
                continue
            if opcode == 0x1:
                return data.decode("utf-8", errors="replace")
            if opcode == 0x2:
                return bytes(data)

    async def close(self) -> None:
        if self.closed:
            return
        self.closed = True
        try:
            self.writer.close()
            await self.writer.wait_closed()
        except Exception:
            pass


async def perform_ws_handshake(
    reader: asyncio.StreamReader,
    writer: asyncio.StreamWriter,
    info_provider=None,
) -> Optional[SimpleWSClient]:
    try:
        raw_req = await asyncio.wait_for(reader.readuntil(b"\r\n\r\n"), timeout=5.0)
    except Exception:
        writer.close()
        return None

    lines = raw_req.decode("latin1", errors="ignore").split("\r\n")
    req_line = lines[0] if lines else ""
    headers: Dict[str, str] = {}
    for line in lines[1:]:
        if ":" in line:
            k, v = line.split(":", 1)
            headers[k.strip().lower()] = v.strip()

    key = headers.get("sec-websocket-key")
    if not key:
        # Support lightweight HTTP GET /info probe for zero-config LAN auto-discovery
        if req_line.startswith("GET /info") and info_provider is not None:
            body = json.dumps(info_provider(), separators=(",", ":")).encode("utf-8")
            resp = (
                "HTTP/1.1 200 OK\r\n"
                "Content-Type: application/json\r\n"
                "Access-Control-Allow-Origin: *\r\n"
                f"Content-Length: {len(body)}\r\n"
                "Connection: close\r\n\r\n"
            ).encode("ascii") + body
            writer.write(resp)
            await writer.drain()
            writer.close()
            return None
        writer.write(b"HTTP/1.1 400 Bad Request\r\nContent-Length: 0\r\n\r\n")
        await writer.drain()
        writer.close()
        return None

    accept = base64.b64encode(hashlib.sha1((key + WS_GUID).encode("ascii")).digest()).decode("ascii")
    resp = (
        "HTTP/1.1 101 Switching Protocols\r\n"
        "Upgrade: websocket\r\n"
        "Connection: Upgrade\r\n"
        f"Sec-WebSocket-Accept: {accept}\r\n\r\n"
    )
    writer.write(resp.encode("ascii"))
    await writer.drain()
    return SimpleWSClient(reader, writer)


class Ros2WsBridgeNode(Node):
    def __init__(self, args: argparse.Namespace):
        super().__init__("rviz2_web_bridge")
        self.args = args
        self.robot_id = str(args.robot_id or socket.gethostname())

        # Runtime tunable parameters (adjustable from web UI)
        self.live_cloud_hz = float(args.live_cloud_hz)
        self.live_cloud_step = int(args.live_cloud_step)
        self.prior_map_max_points = int(args.prior_map_max_points)

        self._last_sent: Dict[str, float] = {}
        self._last_lidar_rx: float = 0.0
        self._last_vision_rx: float = 0.0
        self._last_debug_img_rx: float = 0.0
        self._last_livo_img_rx: float = 0.0
        self._last_visual_submap_rx: float = 0.0
        self._last_rgb_cloud_rx: float = 0.0
        self._last_caps_snapshot: Optional[Dict[str, bool]] = None
        self._loop: Optional[asyncio.AbstractEventLoop] = None
        self._ws_clients: Set[SimpleWSClient] = set()

        # Latched caches so newly joined browsers immediately see map/prior/static TF
        self._cache_prior_cloud: Optional[bytes] = None
        self._cache_map: Optional[bytes] = None
        self._cache_tf_static: Dict[Tuple[str, str], dict] = {}
        self._cache_mcu_status: Optional[str] = None
        self._cache_lock = threading.Lock()
        self._active_mcu_target: Optional[PoseStamped] = None

        # QoS profiles
        qos_sensor = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )
        qos_best_effort = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )
        qos_latched = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        qos_tf_static = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=100,
        )

        # Publishers (Web -> ROS 2)
        self.pub_goal = self.create_publisher(PoseStamped, "/goal_pose", 10)
        self.pub_mcu_target = self.create_publisher(
            PoseStamped, "/mcu_bridge/target_pose", 10
        )
        self.pub_init_pose = self.create_publisher(
            PoseWithCovarianceStamped, "/initialpose", 10
        )
        self.pub_clear_goal = self.create_publisher(Empty, "/mcu_bridge/clear", 10)

        # Subscriptions (ROS 2 -> Web)
        self.create_subscription(
            PointCloud2, "/cloud_registered", self._on_live_cloud, qos_sensor
        )
        self.create_subscription(
            PointCloud2, "/Laser_map", self._on_prior_cloud, qos_sensor
        )
        self.create_subscription(
            Odometry, "/aft_mapped_to_init", self._on_odom, qos_sensor
        )
        self.create_subscription(Path, "/path", self._make_path_cb("/path"), qos_sensor)
        self.create_subscription(Path, "/plan", self._make_path_cb("/plan"), qos_sensor)
        self.create_subscription(
            Path, "/local_plan", self._make_path_cb("/local_plan"), qos_sensor
        )
        self.create_subscription(
            OccupancyGrid, "/map", self._on_map, qos_latched
        )
        self.create_subscription(
            PoseStamped, "/mcu_bridge/target_pose", self._on_target_pose, qos_sensor
        )
        self.create_subscription(
            String, "/mcu_bridge/status", self._on_mcu_status, qos_sensor
        )
        self.create_subscription(
            String, "/vision/blocks_4d", self._on_vision_blocks, qos_sensor
        )
        self.create_subscription(
            Image, "/vision/debug_image", self._on_debug_image, qos_best_effort
        )
        # FAST-LIVO2 visual-inertial outputs (active when img_en == 1)
        self.create_subscription(
            Image, "/rgb_img", self._on_livo_rgb_image, qos_sensor
        )
        self.create_subscription(
            PointCloud2,
            "/cloud_visual_sub_map_before",
            self._on_visual_submap,
            qos_sensor,
        )
        # Remove duplicate /tf subscription (Reliable matches both BestEffort/Reliable publishers or keep 1)
        self.create_subscription(TFMessage, "/tf", self._on_tf, qos_sensor)
        self.create_subscription(
            TFMessage, "/tf_static", self._on_tf_static, qos_tf_static
        )

        # Dedicated 10 Hz keepalive thread for /mcu_bridge/target_pose
        # (independent of rclpy.spin so heavy pointcloud/image callbacks never delay watchdog feed)
        self._keepalive_thread = threading.Thread(
            target=self._mcu_target_keepalive_loop, daemon=True
        )
        self._keepalive_thread.start()

        domain_id = os.environ.get("ROS_DOMAIN_ID", "0")
        self.get_logger().info(
            f"[rviz2_web_bridge] Ready robot_id={self.robot_id} ROS_DOMAIN_ID={domain_id}, "
            f"ws://{args.host}:{args.port}"
        )

    def set_event_loop(self, loop: asyncio.AbstractEventLoop) -> None:
        self._loop = loop

    def _allow_rate(self, key: str, max_hz: float) -> bool:
        if max_hz <= 0:
            return True
        now = time.monotonic()
        last = self._last_sent.get(key, 0.0)
        if now - last < (1.0 / max_hz):
            return False
        self._last_sent[key] = now
        return True

    def _broadcast(self, payload, droppable: bool = False) -> None:
        if not self._loop or not self._ws_clients:
            return
        asyncio.run_coroutine_threadsafe(
            self._async_broadcast(payload, droppable=droppable), self._loop
        )

    async def _async_broadcast(self, payload, droppable: bool = False) -> None:
        if not self._ws_clients:
            return
        dead = []
        for ws in list(self._ws_clients):
            if droppable and ws.heavy_in_flight:
                # Drop stale heavy frame (pointcloud/image) instead of queueing TCP backlog
                continue
            try:
                if droppable:
                    ws.heavy_in_flight = True
                await ws.send(payload)
            except Exception:
                dead.append(ws)
            finally:
                if droppable:
                    ws.heavy_in_flight = False
        for ws in dead:
            self._ws_clients.discard(ws)

    def get_capabilities(self) -> Dict[str, bool]:
        """Auto-detect onboard robot capabilities from live ROS 2 DDS graph + recent data."""
        now = time.monotonic()
        with self._cache_lock:
            has_prior_cache = self._cache_prior_cloud is not None
            has_map_cache = self._cache_map is not None
            has_mcu_cache = self._cache_mcu_status is not None

        def _pubs(topic: str) -> int:
            try:
                return int(self.count_publishers(topic))
            except Exception:
                return 0

        def _subs(topic: str) -> int:
            try:
                return int(self.count_subscribers(topic))
            except Exception:
                return 0

        lidar = (_pubs("/cloud_registered") > 0) or ((now - self._last_lidar_rx) < 5.0)
        odom = (_pubs("/aft_mapped_to_init") > 0) or ((now - self._last_lidar_rx) < 5.0)
        prior_map = (_pubs("/Laser_map") > 0) or has_prior_cache
        grid_map = (_pubs("/map") > 0) or has_map_cache
        path = _pubs("/path") > 0
        vision = (_pubs("/vision/blocks_4d") > 0) or ((now - self._last_vision_rx) < 5.0)
        debug_image = (_pubs("/vision/debug_image") > 0) or ((now - self._last_debug_img_rx) < 5.0)
        # Note: this bridge itself subscribes to /mcu_bridge/target_pose (count >= 1),
        # so an external mcu_bridge node means subscribers > 1 or status publisher exists.
        mcu_bridge = (
            (_subs("/mcu_bridge/target_pose") > 1)
            or (_pubs("/mcu_bridge/status") > 0)
            or has_mcu_cache
        )
        nav2 = (_subs("/goal_pose") > 0) or (_pubs("/plan") > 0) or (_pubs("/local_plan") > 0)
        relocalization = _subs("/initialpose") > 0
        # FAST-LIVO2 always advertises /rgb_img & /cloud_visual_sub_map_before even when img_en=0,
        # so detect active VIO outputs by actual recent frames rather than publisher count.
        livo_rgb_img = (now - self._last_livo_img_rx) < 5.0
        livo_visual_submap = (now - self._last_visual_submap_rx) < 5.0
        rgb_cloud = (now - self._last_rgb_cloud_rx) < 5.0

        return {
            "lidar": lidar,
            "odom": odom,
            "prior_map": prior_map,
            "grid_map": grid_map,
            "path": path,
            "vision": vision,
            "debug_image": debug_image,
            "livo_rgb_img": livo_rgb_img,
            "livo_visual_submap": livo_visual_submap,
            "rgb_cloud": rgb_cloud,
            "mcu_bridge": mcu_bridge,
            "nav2": nav2,
            "relocalization": relocalization,
        }

    def get_discovery_info(self) -> dict:
        caps = self.get_capabilities()
        return {
            "service": "rviz2_web_bridge",
            "robot_id": self.robot_id,
            "ros_domain_id": int(os.environ.get("ROS_DOMAIN_ID", "0")),
            "port": int(self.args.port),
            "has_lidar": caps["lidar"],
            "has_vision": caps["vision"],
            "capabilities": caps,
            "clients": len(self._ws_clients),
        }

    # ---------------- ROS Callbacks ----------------

    def _on_live_cloud(self, msg: PointCloud2) -> None:
        now = time.monotonic()
        self._last_lidar_rx = now
        if any(f.name in ("rgb", "rgba") for f in msg.fields):
            self._last_rgb_cloud_rx = now
        if not self._ws_clients:
            return
        if not self._allow_rate("/cloud_registered", self.live_cloud_hz):
            return
        # Skip parsing entirely if every client is still draining a previous heavy frame
        if all(ws.heavy_in_flight for ws in list(self._ws_clients)):
            return
        pts, count, has_rgb = parse_pointcloud2_xyzi(
            msg, step=self.live_cloud_step, max_points=12000
        )
        if count == 0:
            return
        meta = {
            "type": "pointcloud",
            "robot_id": self.robot_id,
            "topic": "/cloud_registered",
            "frame_id": msg.header.frame_id or "odom",
            "stamp": msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9,
            "count": count,
            "stride": 4,
            "has_rgb": has_rgb,
        }
        self._broadcast(pack_binary_frame(meta, pts.tobytes()), droppable=True)

    def _on_visual_submap(self, msg: PointCloud2) -> None:
        self._last_visual_submap_rx = time.monotonic()
        if not self._ws_clients:
            return
        if not self._allow_rate("/cloud_visual_sub_map_before", 2.0):
            return
        if all(ws.heavy_in_flight for ws in list(self._ws_clients)):
            return
        pts, count, has_rgb = parse_pointcloud2_xyzi(msg, step=1, max_points=6000)
        if count == 0:
            return
        meta = {
            "type": "pointcloud",
            "robot_id": self.robot_id,
            "topic": "/cloud_visual_sub_map_before",
            "frame_id": msg.header.frame_id or "odom",
            "stamp": msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9,
            "count": count,
            "stride": 4,
            "has_rgb": has_rgb,
        }
        self._broadcast(pack_binary_frame(meta, pts.tobytes()), droppable=True)

    def _on_prior_cloud(self, msg: PointCloud2) -> None:
        if not self._allow_rate("/Laser_map", 0.5):
            return
        pts, count, has_rgb = parse_pointcloud2_xyzi(
            msg, step=1, max_points=self.prior_map_max_points
        )
        if count == 0:
            return
        meta = {
            "type": "pointcloud",
            "robot_id": self.robot_id,
            "topic": "/Laser_map",
            "frame_id": msg.header.frame_id or "odom",
            "stamp": msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9,
            "count": count,
            "stride": 4,
            "has_rgb": has_rgb,
        }
        frame = pack_binary_frame(meta, pts.tobytes())
        with self._cache_lock:
            self._cache_prior_cloud = frame
        self._broadcast(frame)

    def _on_odom(self, msg: Odometry) -> None:
        self._last_lidar_rx = time.monotonic()
        if not self._ws_clients:
            return
        if not self._allow_rate("/aft_mapped_to_init", 20.0):
            return
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        v = msg.twist.twist.linear
        w = msg.twist.twist.angular
        data = {
            "type": "odom",
            "robot_id": self.robot_id,
            "topic": "/aft_mapped_to_init",
            "frame_id": msg.header.frame_id or "odom",
            "child_frame_id": msg.child_frame_id or "base_link",
            "stamp": msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9,
            "pose": {
                "x": p.x,
                "y": p.y,
                "z": p.z,
                "qx": q.x,
                "qy": q.y,
                "qz": q.z,
                "qw": q.w,
            },
            "twist": {
                "vx": v.x,
                "vy": v.y,
                "vz": v.z,
                "wx": w.x,
                "wy": w.y,
                "wz": w.z,
            },
        }
        self._broadcast(json.dumps(data, separators=(",", ":")))

    def _make_path_cb(self, topic: str):
        def _cb(msg: Path) -> None:
            if not self._ws_clients:
                return
            if not self._allow_rate(topic, 5.0):
                return
            n = len(msg.poses)
            step = max(1, n // 1500)
            pts = [
                [
                    round(ps.pose.position.x, 4),
                    round(ps.pose.position.y, 4),
                    round(ps.pose.position.z, 4),
                ]
                for ps in msg.poses[::step]
            ]
            data = {
                "type": "path",
                "robot_id": self.robot_id,
                "topic": topic,
                "frame_id": msg.header.frame_id or "odom",
                "points": pts,
            }
            self._broadcast(json.dumps(data, separators=(",", ":")))

        return _cb

    def _on_map(self, msg: OccupancyGrid) -> None:
        arr = np.asarray(msg.data, dtype=np.int8)
        o = msg.info.origin
        meta = {
            "type": "map",
            "robot_id": self.robot_id,
            "topic": "/map",
            "frame_id": msg.header.frame_id or "map",
            "width": int(msg.info.width),
            "height": int(msg.info.height),
            "resolution": float(msg.info.resolution),
            "origin": {
                "x": o.position.x,
                "y": o.position.y,
                "z": o.position.z,
                "qx": o.orientation.x,
                "qy": o.orientation.y,
                "qz": o.orientation.z,
                "qw": o.orientation.w,
            },
        }
        frame = pack_binary_frame(meta, arr.tobytes())
        with self._cache_lock:
            self._cache_map = frame
        self._broadcast(frame)

    def _on_target_pose(self, msg: PoseStamped) -> None:
        if not self._ws_clients:
            return
        p = msg.pose.position
        q = msg.pose.orientation
        data = {
            "type": "pose",
            "robot_id": self.robot_id,
            "topic": "/mcu_bridge/target_pose",
            "frame_id": msg.header.frame_id or "map",
            "pose": {
                "x": p.x,
                "y": p.y,
                "z": p.z,
                "qx": q.x,
                "qy": q.y,
                "qz": q.z,
                "qw": q.w,
            },
        }
        self._broadcast(json.dumps(data, separators=(",", ":")))

    def _on_mcu_status(self, msg: String) -> None:
        text = str(msg.data)
        with self._cache_lock:
            self._cache_mcu_status = text
        if not self._ws_clients or not self._allow_rate("/mcu_bridge/status", 4.0):
            return
        data = {
            "type": "mcu_status",
            "robot_id": self.robot_id,
            "topic": "/mcu_bridge/status",
            "text": text,
        }
        self._broadcast(json.dumps(data, separators=(",", ":")))

    def _on_vision_blocks(self, msg: String) -> None:
        self._last_vision_rx = time.monotonic()
        if not self._ws_clients or not self._allow_rate("/vision/blocks_4d", 10.0):
            return
        try:
            payload = json.loads(msg.data)
        except Exception:
            return
        data = {
            "type": "vision_blocks",
            "robot_id": self.robot_id,
            "topic": "/vision/blocks_4d",
            "frame_id": str(payload.get("frame_id") or "map"),
            "blocks": payload.get("blocks_4d_pose") or [],
        }
        self._broadcast(json.dumps(data, separators=(",", ":")))

    def _send_jpeg_image(self, msg: Image, topic: str, max_hz: float = 2.5) -> None:
        if cv2 is None or not self._ws_clients:
            return
        if not self._allow_rate(topic, max_hz):
            return
        if all(ws.heavy_in_flight for ws in list(self._ws_clients)):
            return
        h, w = int(msg.height), int(msg.width)
        if h <= 0 or w <= 0 or not msg.data:
            return
        enc = (msg.encoding or "bgr8").lower()
        try:
            arr = np.frombuffer(msg.data, dtype=np.uint8)
            if enc in ("bgr8", "rgb8"):
                img = arr.reshape((h, msg.step))[:, : w * 3].reshape((h, w, 3))
                if enc == "rgb8":
                    img = img[:, :, ::-1]
            elif enc == "mono8":
                img = arr.reshape((h, msg.step))[:, :w]
            else:
                return
            # Resize to <=480px wide & quality 55 to keep hotspot Wi-Fi latency ultra-low
            if w > 480:
                scale = 480.0 / w
                img = cv2.resize(img, (480, max(1, int(h * scale))), interpolation=cv2.INTER_AREA)
            ok, buf = cv2.imencode(".jpg", img, [int(cv2.IMWRITE_JPEG_QUALITY), 55])
            if not ok:
                return
            meta = {
                "type": "image",
                "robot_id": self.robot_id,
                "topic": topic,
                "format": "jpeg",
                "width": int(img.shape[1]),
                "height": int(img.shape[0]),
            }
            self._broadcast(pack_binary_frame(meta, buf.tobytes()), droppable=True)
        except Exception:
            return

    def _on_debug_image(self, msg: Image) -> None:
        self._last_debug_img_rx = time.monotonic()
        self._send_jpeg_image(msg, "/vision/debug_image", max_hz=2.5)

    def _on_livo_rgb_image(self, msg: Image) -> None:
        self._last_livo_img_rx = time.monotonic()
        self._send_jpeg_image(msg, "/rgb_img", max_hz=3.0)

    def _extract_tf_list(self, msg: TFMessage):
        items = []
        for t in msg.transforms:
            parent = t.header.frame_id.lstrip("/")
            child = t.child_frame_id.lstrip("/")
            tr = t.transform.translation
            ro = t.transform.rotation
            items.append(
                {
                    "parent": parent,
                    "child": child,
                    "x": tr.x,
                    "y": tr.y,
                    "z": tr.z,
                    "qx": ro.x,
                    "qy": ro.y,
                    "qz": ro.z,
                    "qw": ro.w,
                }
            )
        return items

    def _on_tf(self, msg: TFMessage) -> None:
        if not self._ws_clients or not msg.transforms:
            return
        if not self._allow_rate("/tf", 25.0):
            return
        data = {"type": "tf", "robot_id": self.robot_id, "static": False, "transforms": self._extract_tf_list(msg)}
        self._broadcast(json.dumps(data, separators=(",", ":")))

    def _on_tf_static(self, msg: TFMessage) -> None:
        items = self._extract_tf_list(msg)
        if not items:
            return
        with self._cache_lock:
            for item in items:
                self._cache_tf_static[(item["parent"], item["child"])] = item
        data = {"type": "tf", "robot_id": self.robot_id, "static": True, "transforms": items}
        self._broadcast(json.dumps(data, separators=(",", ":")))

    def _mcu_target_keepalive_loop(self) -> None:
        tick = 0
        while rclpy.ok():
            time.sleep(0.1)
            tick += 1
            # Periodically broadcast capability changes (every 2.0s) so Web UI adapts live
            if tick % 20 == 0 and self._ws_clients:
                try:
                    caps = self.get_capabilities()
                    if caps != self._last_caps_snapshot:
                        self._last_caps_snapshot = dict(caps)
                        self._broadcast(
                            json.dumps(
                                {
                                    "type": "capabilities",
                                    "robot_id": self.robot_id,
                                    "capabilities": caps,
                                },
                                separators=(",", ":"),
                            )
                        )
                except Exception:
                    pass
            with self._cache_lock:
                target = self._active_mcu_target
            if target is None:
                continue
            if not self._ws_clients:
                with self._cache_lock:
                    self._active_mcu_target = None
                continue
            try:
                target.header.stamp = self.get_clock().now().to_msg()
                self.pub_mcu_target.publish(target)
            except Exception:
                pass

    # ---------------- Web -> ROS Commands ----------------

    def handle_client_command(self, msg: dict) -> dict:
        cmd = msg.get("type")
        target = msg.get("target_robot_id")
        if target is not None and str(target) != "" and str(target) != self.robot_id:
            return {
                "type": "ack",
                "robot_id": self.robot_id,
                "action": str(cmd),
                "ok": False,
                "detail": f"Rejected: command targeted '{target}', but this bridge is '{self.robot_id}'",
            }
        if cmd == "goal_pose":
            topic = str(msg.get("topic", "/goal_pose"))
            frame_id = str(msg.get("frame_id", "map"))
            x = float(msg["x"])
            y = float(msg["y"])
            yaw = float(msg.get("yaw", 0.0))
            qx, qy, qz, qw = yaw_to_quat(yaw)

            out = PoseStamped()
            out.header.stamp = self.get_clock().now().to_msg()
            out.header.frame_id = frame_id
            out.pose.position.x = x
            out.pose.position.y = y
            out.pose.position.z = 0.0
            out.pose.orientation.x = qx
            out.pose.orientation.y = qy
            out.pose.orientation.z = qz
            out.pose.orientation.w = qw
            if topic == "/mcu_bridge/target_pose":
                with self._cache_lock:
                    self._active_mcu_target = out
                self.pub_mcu_target.publish(out)
            else:
                topic = "/goal_pose"
                with self._cache_lock:
                    self._active_mcu_target = None
                self.pub_goal.publish(out)
            self.get_logger().info(
                f"[goal_pose] -> {topic} ({frame_id}): x={x:.2f}, y={y:.2f}, yaw={math.degrees(yaw):.1f} deg"
            )
            return {
                "type": "ack",
                "action": "goal_pose",
                "ok": True,
                "detail": f"Sent {topic} ({frame_id}): ({x:.2f}, {y:.2f}), yaw={math.degrees(yaw):.1f}°",
            }

        if cmd == "initialpose":
            frame_id = str(msg.get("frame_id", "map"))
            x = float(msg["x"])
            y = float(msg["y"])
            yaw = float(msg.get("yaw", 0.0))
            qx, qy, qz, qw = yaw_to_quat(yaw)

            out = PoseWithCovarianceStamped()
            out.header.stamp = self.get_clock().now().to_msg()
            out.header.frame_id = frame_id
            out.pose.pose.position.x = x
            out.pose.pose.position.y = y
            out.pose.pose.position.z = 0.0
            out.pose.pose.orientation.x = qx
            out.pose.pose.orientation.y = qy
            out.pose.pose.orientation.z = qz
            out.pose.pose.orientation.w = qw
            cov = [0.0] * 36
            cov[0] = 0.25
            cov[7] = 0.25
            cov[35] = 0.06853891909122467
            out.pose.covariance = cov
            self.pub_init_pose.publish(out)
            self.get_logger().info(
                f"[initialpose] -> /initialpose ({frame_id}): x={x:.2f}, y={y:.2f}, yaw={math.degrees(yaw):.1f} deg"
            )
            return {
                "type": "ack",
                "action": "initialpose",
                "ok": True,
                "detail": f"Sent /initialpose ({frame_id}): ({x:.2f}, {y:.2f}), yaw={math.degrees(yaw):.1f}°",
            }

        if cmd == "clear_goal":
            with self._cache_lock:
                self._active_mcu_target = None
            self.pub_clear_goal.publish(Empty())
            self.get_logger().info("[clear_goal] -> /mcu_bridge/clear")
            return {
                "type": "ack",
                "action": "clear_goal",
                "ok": True,
                "detail": "Sent /mcu_bridge/clear",
            }

        if cmd == "config":
            if "live_cloud_hz" in msg:
                self.live_cloud_hz = max(1.0, min(20.0, float(msg["live_cloud_hz"])))
            if "live_cloud_step" in msg:
                self.live_cloud_step = max(1, min(10, int(msg["live_cloud_step"])))
            if "prior_map_max_points" in msg:
                self.prior_map_max_points = max(
                    5000, min(500000, int(msg["prior_map_max_points"]))
                )
            return {
                "type": "ack",
                "action": "config",
                "ok": True,
                "detail": f"hz={self.live_cloud_hz}, step={self.live_cloud_step}",
            }

        return {"type": "ack", "action": str(cmd), "ok": False, "detail": "Unknown command"}

    # ---------------- WebSocket Client Lifecycle ----------------

    async def ws_handler(self, reader: asyncio.StreamReader, writer: asyncio.StreamWriter) -> None:
        websocket = await perform_ws_handshake(
            reader, writer, info_provider=self.get_discovery_info
        )
        if websocket is None:
            return
        peer = websocket.remote_address
        self._ws_clients.add(websocket)
        self.get_logger().info(f"[WS] Client connected: {peer} (total={len(self._ws_clients)})")
        try:
            caps = self.get_capabilities()
            self._last_caps_snapshot = dict(caps)
            hello = {
                "type": "hello",
                "robot_id": self.robot_id,
                "ros_domain_id": int(os.environ.get("ROS_DOMAIN_ID", "0")),
                "live_cloud_hz": self.live_cloud_hz,
                "live_cloud_step": self.live_cloud_step,
                "capabilities": caps,
            }
            await websocket.send(json.dumps(hello))

            # Replay latched static TF, map, prior cloud, mcu_status
            with self._cache_lock:
                static_tfs = list(self._cache_tf_static.values())
                cached_map = self._cache_map
                cached_prior = self._cache_prior_cloud
                cached_mcu = self._cache_mcu_status

            if static_tfs:
                await websocket.send(
                    json.dumps({"type": "tf", "static": True, "transforms": static_tfs})
                )
            if cached_map:
                await websocket.send(cached_map)
            if cached_prior:
                await websocket.send(cached_prior)
            if cached_mcu:
                await websocket.send(
                    json.dumps({
                        "type": "mcu_status",
                        "robot_id": self.robot_id,
                        "topic": "/mcu_bridge/status",
                        "text": cached_mcu,
                    })
                )

            while True:
                raw = await websocket.recv()
                if raw is None:
                    break
                if isinstance(raw, str):
                    try:
                        data = json.loads(raw)
                        resp = self.handle_client_command(data)
                        await websocket.send(json.dumps(resp))
                    except Exception as exc:
                        await websocket.send(
                            json.dumps({"type": "ack", "ok": False, "detail": str(exc)})
                        )
        except (asyncio.IncompleteReadError, ConnectionError, OSError):
            pass
        finally:
            self._ws_clients.discard(websocket)
            if not self._ws_clients:
                with self._cache_lock:
                    self._active_mcu_target = None
            await websocket.close()
            self.get_logger().info(
                f"[WS] Client disconnected: {peer} (total={len(self._ws_clients)})"
            )


def main() -> None:
    parser = argparse.ArgumentParser(description="ROS 2 <-> WebSocket Bridge for RViz2 Web")
    parser.add_argument("--robot-id", default="", help="Unique robot identifier for multi-robot isolation")
    parser.add_argument("--host", default="0.0.0.0", help="Bind address (default: 0.0.0.0)")
    parser.add_argument("--port", type=int, default=8765, help="WebSocket port (default: 8765)")
    parser.add_argument("--live-cloud-hz", type=float, default=6.0, help="Max /cloud_registered Hz (default: 6)")
    parser.add_argument("--live-cloud-step", type=int, default=2, help="Downsample stride for /cloud_registered (default: 2)")
    parser.add_argument("--prior-map-max-points", type=int, default=120000, help="Max points for /Laser_map")
    args = parser.parse_args()

    rclpy.init()
    node = Ros2WsBridgeNode(args)

    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()

    async def run_server():
        node.set_event_loop(asyncio.get_running_loop())
        server = await asyncio.start_server(node.ws_handler, args.host, args.port)
        async with server:
            await server.serve_forever()

    try:
        asyncio.run(run_server())
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
