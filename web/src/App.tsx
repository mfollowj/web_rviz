import React, { useCallback, useEffect, useRef, useState } from 'react';
import {
  Box,
  ChevronDown,
  ChevronRight,
  Compass,
  Crosshair,
  Eye,
  Navigation,
  OctagonX,
  Plug,
  PlugZap,
  Radar,
  RotateCcw,
  Trash2,
} from 'lucide-react';
import {
  ALL_CAPABILITIES,
  BridgeStats,
  ColorTransformer,
  DEFAULT_DISPLAY_CONFIG,
  DisplayConfig,
  EMPTY_CAPABILITIES,
  LEGACY_FALLBACK_CAPABILITIES,
  RobotCapabilities,
  ToolMode,
} from './types';
import { RvizViewport, RvizViewportHandle } from './RvizViewport';
import { MockLivoSimulator, StreamCallbacks } from './mockStream';

function quatToYawDeg(qx: number, qy: number, qz: number, qw: number): number {
  const siny = 2 * (qw * qz + qx * qy);
  const cosy = 1 - 2 * (qy * qy + qz * qz);
  return (Math.atan2(siny, cosy) * 180) / Math.PI;
}

export interface RobotProfile {
  id: string;
  label: string;
  wsUrl: string;
  hasLidar?: boolean;
  hasVision?: boolean;
}

const DEFAULT_ROBOTS: RobotProfile[] = [
  { id: 'br', label: 'BR (192.168.43.228 · D43)', wsUrl: 'ws://192.168.43.228:8765' },
  { id: 'tr', label: 'TR (192.168.10.10 · D42)', wsUrl: 'ws://192.168.10.10:8765' },
];

interface BlockMemoryEntry {
  id: number;
  class_id: number;
  class_name: string;
  edge_m: number;
  best_state: string;
  frame_id: string;
  sumW: number;
  sumX: number;
  sumY: number;
  sumZ: number;
  sumSin: number;
  sumCos: number;
  samples: number;
  lastSeenMs: number;
}

function stateWeight(state?: string): number {
  if (state === 'CLEAR_4D') return 3.0;
  if (state === 'SINGLE_PLANE_4D') return 1.0;
  return 0.3;
}

export function App() {
  const viewportRef = useRef<RvizViewportHandle>(null);
  const wsRef = useRef<WebSocket | null>(null);
  const mockRef = useRef<MockLivoSimulator | null>(null);
  const blockMemRef = useRef<BlockMemoryEntry[]>([]);
  const nextBlockIdRef = useRef<number>(1);
  const activeDirectGoalRef = useRef<{ x: number; y: number; frameId: string } | null>(null);

  const [robots, setRobots] = useState<RobotProfile[]>(DEFAULT_ROBOTS);
  const [activeRobotId, setActiveRobotId] = useState<string>('br');
  const [connectedRobotId, setConnectedRobotId] = useState<string>('');
  const [scanning, setScanning] = useState<boolean>(false);
  const activeRobot = robots.find((r) => r.id === activeRobotId) ?? robots[0];
  const [wsUrl, setWsUrl] = useState(activeRobot.wsUrl);
  const [config, setConfig] = useState<DisplayConfig>(DEFAULT_DISPLAY_CONFIG);
  const [toolMode, setToolMode] = useState<ToolMode>('interact');
  const [goalTopic, setGoalTopic] = useState<'/mcu_bridge/target_pose' | '/goal_pose'>(
    '/mcu_bridge/target_pose'
  );
  const [blockDistCm, setBlockDistCm] = useState<number>(100);
  const [capabilities, setCapabilities] = useState<RobotCapabilities>(ALL_CAPABILITIES);
  const bridgeReportsCapsRef = useRef<boolean>(false);
  const [frames, setFrames] = useState<string[]>(['odom', 'map', 'base_link']);
  const [bridgeHz, setBridgeHz] = useState(6);
  const [bridgeStep, setBridgeStep] = useState(2);
  const [debugImgUrl, setDebugImgUrl] = useState<string | null>(null);
  const [livoImgUrl, setLivoImgUrl] = useState<string | null>(null);
  const [activePipTab, setActivePipTab] = useState<'livo' | 'vision'>('livo');
  const [flipDebugImg, setFlipDebugImg] = useState<boolean>(false);
  const debugImgUrlRef = useRef<string | null>(null);
  const livoImgUrlRef = useRef<string | null>(null);
  const autoRgbSwitchedRef = useRef<boolean>(false);
  // Throttled HUD ref so high-frequency odom/cloud/cursor packets never spam React re-renders
  const hudRef = useRef({
    liveCloudCount: 0,
    priorCloudCount: 0,
    fps: 0,
    odomPose: null as { x: number; y: number; z: number; yawDeg: number } | null,
    cursorPos: null as { x: number; y: number } | null,
    dirty: false,
  });

  const [expanded, setExpanded] = useState<Record<string, boolean>>({
    global: true,
    grid: false,
    tf: false,
    map: false,
    priorCloud: false,
    liveCloud: true,
    odom: false,
    path: false,
    globalPlan: false,
    targetPose: false,
  });

  const [stats, setStats] = useState<BridgeStats>({
    connected: false,
    mockMode: true,
    rosDomainId: 42,
    liveCloudCount: 0,
    priorCloudCount: 0,
    fps: 0,
    odomPose: null,
    mcuStatus: '',
    visionBlocks: [],
    lastAck: '离线 Mock 演示模式已启动 — 点击顶部 2D Nav Goal 可在地图上拖拽发目标点',
    cursorPos: null,
  });

  const toggleExpand = (key: string) =>
    setExpanded((prev) => ({ ...prev, [key]: !prev[key] }));

  // Flush throttled HUD stats to React at 5 Hz (keeps 3D WebGL smooth at 60 FPS)
  useEffect(() => {
    const id = window.setInterval(() => {
      if (!hudRef.current.dirty) return;
      hudRef.current.dirty = false;
      setStats((s) => ({
        ...s,
        liveCloudCount: hudRef.current.liveCloudCount,
        priorCloudCount: hudRef.current.priorCloudCount,
        fps: hudRef.current.fps,
        odomPose: hudRef.current.odomPose,
        cursorPos: hudRef.current.cursorPos,
      }));
    }, 200);
    return () => window.clearInterval(id);
  }, []);

  const applyCapabilities = useCallback((raw: Partial<RobotCapabilities>) => {
    const next: RobotCapabilities = {
      lidar: Boolean(raw.lidar),
      odom: Boolean(raw.odom),
      prior_map: Boolean(raw.prior_map),
      grid_map: Boolean(raw.grid_map),
      path: Boolean(raw.path),
      vision: Boolean(raw.vision),
      debug_image: Boolean(raw.debug_image),
      livo_rgb_img: Boolean(raw.livo_rgb_img),
      livo_visual_submap: Boolean(raw.livo_visual_submap),
      rgb_cloud: Boolean(raw.rgb_cloud),
      mcu_bridge: Boolean(raw.mcu_bridge),
      nav2: Boolean(raw.nav2),
      relocalization: Boolean(raw.relocalization),
    };
    setCapabilities(next);
    // Keep goalTopic aligned with what the connected robot actually accepts
    if (next.mcu_bridge && !next.nav2) {
      setGoalTopic('/mcu_bridge/target_pose');
    } else if (next.nav2 && !next.mcu_bridge) {
      setGoalTopic('/goal_pose');
    }
    // Exit any tool mode whose required capability is absent on this robot
    setToolMode((cur) => {
      if (cur === 'select_block' && !(next.vision && (next.mcu_bridge || next.nav2))) return 'interact';
      if (cur === 'pose_estimate' && !next.relocalization) return 'interact';
      if (cur === 'nav_goal' && !(next.mcu_bridge || next.nav2)) return 'interact';
      return cur;
    });
  }, []);

  const inferLegacyCap = useCallback((patch: Partial<RobotCapabilities>) => {
    if (bridgeReportsCapsRef.current) return;
    setCapabilities((prev) => {
      let changed = false;
      for (const [k, v] of Object.entries(patch)) {
        if (prev[k as keyof RobotCapabilities] !== v) {
          changed = true;
          break;
        }
      }
      return changed ? { ...prev, ...patch } : prev;
    });
  }, []);

  const streamCallbacks: StreamCallbacks = {
    onPointCloud: (pkt) => {
      viewportRef.current?.pushPointCloud(pkt);
      if (pkt.topic === '/Laser_map') {
        hudRef.current.priorCloudCount = pkt.count;
        inferLegacyCap({ prior_map: true });
      } else if (pkt.topic === '/cloud_visual_sub_map_before') {
        inferLegacyCap({ livo_visual_submap: true });
      } else {
        hudRef.current.liveCloudCount = pkt.count;
        inferLegacyCap({ lidar: true, ...(pkt.hasRgb ? { rgb_cloud: true } : {}) });
        if (pkt.hasRgb && !autoRgbSwitchedRef.current) {
          autoRgbSwitchedRef.current = true;
          setConfig((prev) => ({
            ...prev,
            liveCloud: { ...prev.liveCloud, colorMode: 'RGB8' },
          }));
        }
      }
      hudRef.current.dirty = true;
    },
    onMap: (pkt) => {
      viewportRef.current?.pushMap(pkt);
      inferLegacyCap({ grid_map: true });
    },
    onOdom: (pkt) => {
      viewportRef.current?.pushOdom(pkt);
      const { x, y, z, qx, qy, qz, qw } = pkt.pose;
      const g = activeDirectGoalRef.current;
      if (g) {
        const dist = Math.hypot(g.x - x, g.y - y);
        if (dist < 0.08) {
          activeDirectGoalRef.current = null;
          viewportRef.current?.pushPath({ topic: '/plan', frame_id: g.frameId, points: [] });
        } else {
          viewportRef.current?.pushPath({
            topic: '/plan',
            frame_id: g.frameId,
            points: [
              [x, y, 0.08],
              [g.x, g.y, 0.08],
            ],
          });
        }
      }
      hudRef.current.odomPose = { x, y, z, yawDeg: quatToYawDeg(qx, qy, qz, qw) };
      hudRef.current.dirty = true;
    },
    onPath: (pkt) => viewportRef.current?.pushPath(pkt),
    onPose: (pkt) => viewportRef.current?.pushPose(pkt),
    onTF: (items) => viewportRef.current?.pushTF(items),
    onVisionBlocks: (pkt) => {
      inferLegacyCap({ vision: true });
      const now = performance.now();
      const mem = blockMemRef.current;
      for (const blk of pkt.blocks) {
        const p4 = blk.pose_4d;
        if (!p4 || p4.x_m == null || p4.y_m == null || p4.z_m == null) continue;
        const x = p4.x_m;
        const y = p4.y_m;
        const z = p4.z_m;
        const yaw = p4.yaw_rad ?? 0;
        const cid = blk.class_id ?? 0;
        const cname = blk.class_name ?? `cls${cid}`;
        const edge = blk.edge_m ?? 0.35;
        const st = blk.overall_pose_state ?? 'UNCLEAR_4D';
        const w = stateWeight(st);

        // Spatial association within 0.22m (smaller than 0.35m block edge so stacked/adjacent blocks never merge)
        let best: BlockMemoryEntry | null = null;
        let bestDist = 0.22;
        for (const e of mem) {
          const ex = e.sumX / e.sumW;
          const ey = e.sumY / e.sumW;
          const ez = e.sumZ / e.sumW;
          const d = Math.hypot(x - ex, y - ey, z - ez);
          if (d < bestDist) {
            bestDist = d;
            best = e;
          }
        }

        if (best) {
          // Cap total weight so newer observations still adapt gently while averaging out jitter
          const decay = best.sumW > 60 ? 0.96 : 1.0;
          best.sumW = best.sumW * decay + w;
          best.sumX = best.sumX * decay + x * w;
          best.sumY = best.sumY * decay + y * w;
          best.sumZ = best.sumZ * decay + z * w;
          best.sumSin = best.sumSin * decay + Math.sin(yaw) * w;
          best.sumCos = best.sumCos * decay + Math.cos(yaw) * w;
          best.samples += 1;
          best.lastSeenMs = now;
          if (stateWeight(st) >= stateWeight(best.best_state)) {
            best.best_state = st;
            best.class_id = cid;
            best.class_name = cname;
          }
        } else {
          mem.push({
            id: nextBlockIdRef.current++,
            class_id: cid,
            class_name: cname,
            edge_m: edge,
            best_state: st,
            frame_id: pkt.frame_id,
            sumW: w,
            sumX: x * w,
            sumY: y * w,
            sumZ: z * w,
            sumSin: Math.sin(yaw) * w,
            sumCos: Math.cos(yaw) * w,
            samples: 1,
            lastSeenMs: now,
          });
        }
      }

      const fused = mem.map((e) => {
        const yawRad = Math.atan2(e.sumSin, e.sumCos);
        return {
          class_id: e.class_id,
          class_name: e.class_name,
          edge_m: e.edge_m,
          overall_pose_state: e.best_state,
          samples: e.samples,
          pose_4d: {
            x_m: e.sumX / e.sumW,
            y_m: e.sumY / e.sumW,
            z_m: e.sumZ / e.sumW,
            yaw_rad: yawRad,
            yaw_deg: (yawRad * 180) / Math.PI,
          },
        };
      });

      viewportRef.current?.pushVisionBlocks({
        topic: pkt.topic,
        frame_id: mem[0]?.frame_id ?? pkt.frame_id,
        blocks: fused,
      });
      setStats((s) => ({ ...s, visionBlocks: fused }));
    },
    onMcuStatus: (text) => {
      inferLegacyCap({ mcu_bridge: true });
      setStats((s) => ({ ...s, mcuStatus: text }));
    },
    onAck: (detail) => setStats((s) => ({ ...s, lastAck: detail })),
  };

  const cbRef = useRef(streamCallbacks);
  cbRef.current = streamCallbacks;

  const stopMock = useCallback(() => {
    mockRef.current?.stop();
    mockRef.current = null;
  }, []);

  const startMock = useCallback(() => {
    wsRef.current?.close();
    wsRef.current = null;
    stopMock();
    bridgeReportsCapsRef.current = true;
    setCapabilities(ALL_CAPABILITIES);
    const sim = new MockLivoSimulator({
      onPointCloud: (p) => cbRef.current.onPointCloud(p),
      onMap: (m) => cbRef.current.onMap(m),
      onOdom: (o) => cbRef.current.onOdom(o),
      onPath: (p) => cbRef.current.onPath(p),
      onPose: (p) => cbRef.current.onPose(p),
      onTF: (t) => cbRef.current.onTF(t),
      onVisionBlocks: (v) => cbRef.current.onVisionBlocks(v),
      onMcuStatus: (m) => cbRef.current.onMcuStatus(m),
      onAck: (d) => cbRef.current.onAck(d),
    });
    sim.start();
    mockRef.current = sim;
    setStats((s) => ({
      ...s,
      connected: false,
      mockMode: true,
      rosDomainId: 42,
      lastAck: 'Mock 模拟模式运行中（点击 2D Nav Goal 拖拽发点测试）',
    }));
  }, [stopMock]);

  const disconnectWs = useCallback(() => {
    wsRef.current?.close();
    wsRef.current = null;
    setStats((s) => ({ ...s, connected: false, lastAck: '已断开 WebSocket 连接' }));
  }, []);

  const connectWs = useCallback((overrideUrl?: string) => {
    const targetUrl = overrideUrl ?? wsUrl;
    stopMock();
    wsRef.current?.close();
    blockMemRef.current = [];
    activeDirectGoalRef.current = null;
    viewportRef.current?.clearAll();
    setConnectedRobotId('');
    bridgeReportsCapsRef.current = false;
    autoRgbSwitchedRef.current = false;
    setCapabilities(EMPTY_CAPABILITIES);
    setConfig((prev) => ({
      ...prev,
      liveCloud: { ...prev.liveCloud, colorMode: 'Intensity' },
    }));
    setToolMode('interact');

    try {
      const ws = new WebSocket(targetUrl);
      ws.binaryType = 'arraybuffer';
      wsRef.current = ws;

      setStats((s) => ({
        ...s,
        connected: false,
        mockMode: false,
        odomPose: null,
        mcuStatus: '',
        visionBlocks: [],
        liveCloudCount: 0,
        priorCloudCount: 0,
        lastAck: `正在连接 ${targetUrl} ...`,
      }));
      if (debugImgUrlRef.current) {
        URL.revokeObjectURL(debugImgUrlRef.current);
        debugImgUrlRef.current = null;
        setDebugImgUrl(null);
      }
      if (livoImgUrlRef.current) {
        URL.revokeObjectURL(livoImgUrlRef.current);
        livoImgUrlRef.current = null;
        setLivoImgUrl(null);
      }

      ws.onopen = () => {
        setStats((s) => ({
          ...s,
          connected: true,
          mockMode: false,
          lastAck: `已连接 ${targetUrl}`,
        }));
      };

      ws.onclose = () => {
        setStats((s) => ({
          ...s,
          connected: false,
          lastAck: `连接已断开 (${targetUrl})`,
        }));
      };

      ws.onerror = () => {
        setStats((s) => ({
          ...s,
          connected: false,
          lastAck: `无法连接 ${targetUrl} — 请确认对应车机已启动 ros2_ws_bridge.py`,
        }));
      };

      ws.onmessage = (ev) => {
        if (ev.data instanceof ArrayBuffer) {
          const buf = ev.data;
          if (buf.byteLength < 4) return;
          const view = new DataView(buf);
          const metaLen = view.getUint32(0, true);
          const metaBytes = new Uint8Array(buf, 4, metaLen);
          const meta = JSON.parse(new TextDecoder().decode(metaBytes));
          const payloadOffset = 4 + metaLen;

          if (meta.type === 'pointcloud') {
            // Ensure 4-byte alignment for Float32Array
            const sliced = buf.slice(payloadOffset);
            const data = new Float32Array(sliced);
            cbRef.current.onPointCloud({
              topic: meta.topic,
              frame_id: meta.frame_id,
              stamp: meta.stamp,
              count: meta.count,
              stride: meta.stride ?? 4,
              hasRgb: Boolean(meta.has_rgb),
              data,
            });
          } else if (meta.type === 'map') {
            const data = new Int8Array(buf, payloadOffset);
            cbRef.current.onMap({
              topic: meta.topic,
              frame_id: meta.frame_id,
              width: meta.width,
              height: meta.height,
              resolution: meta.resolution,
              origin: meta.origin,
              data,
            });
          } else if (meta.type === 'image') {
            const blob = new Blob([buf.slice(payloadOffset)], { type: 'image/jpeg' });
            const url = URL.createObjectURL(blob);
            if (meta.topic === '/rgb_img') {
              inferLegacyCap({ livo_rgb_img: true });
              if (livoImgUrlRef.current) URL.revokeObjectURL(livoImgUrlRef.current);
              livoImgUrlRef.current = url;
              setLivoImgUrl(url);
            } else {
              inferLegacyCap({ debug_image: true });
              if (debugImgUrlRef.current) URL.revokeObjectURL(debugImgUrlRef.current);
              debugImgUrlRef.current = url;
              setDebugImgUrl(url);
            }
          }
          return;
        }

        if (typeof ev.data === 'string') {
          const msg = JSON.parse(ev.data);
          switch (msg.type) {
            case 'hello':
              if (msg.robot_id) setConnectedRobotId(String(msg.robot_id));
              if (msg.capabilities && typeof msg.capabilities === 'object') {
                bridgeReportsCapsRef.current = true;
                applyCapabilities(msg.capabilities);
              } else {
                bridgeReportsCapsRef.current = false;
                setCapabilities(LEGACY_FALLBACK_CAPABILITIES);
              }
              setStats((s) => ({
                ...s,
                rosDomainId: msg.ros_domain_id ?? s.rosDomainId,
                lastAck: `已接入 [${msg.robot_id || 'robot'}] ROS_DOMAIN_ID=${msg.ros_domain_id}`,
              }));
              break;
            case 'capabilities':
              if (msg.capabilities && typeof msg.capabilities === 'object') {
                bridgeReportsCapsRef.current = true;
                applyCapabilities(msg.capabilities);
              }
              break;
            case 'odom':
              cbRef.current.onOdom(msg);
              break;
            case 'tf':
              cbRef.current.onTF(msg.transforms ?? []);
              break;
            case 'path':
              cbRef.current.onPath(msg);
              break;
            case 'pose':
              cbRef.current.onPose(msg);
              break;
            case 'vision_blocks':
              cbRef.current.onVisionBlocks(msg);
              break;
            case 'mcu_status':
              cbRef.current.onMcuStatus(String(msg.text ?? ''));
              break;
            case 'ack':
              cbRef.current.onAck(msg.detail ?? JSON.stringify(msg));
              break;
          }
        }
      };
    } catch (err) {
      setStats((s) => ({ ...s, lastAck: `连接异常: ${String(err)}` }));
    }
  }, [stopMock, wsUrl]);

  const scanLanRobots = useCallback(
    async (autoConnect: boolean, fallbackMock: boolean) => {
      setScanning(true);
      setStats((s) => ({ ...s, lastAck: '正在自动扫描当前 Wi-Fi / 热点网段下的雷达设备...' }));
      try {
        const res = await fetch('/api/discover');
        const data = (await res.json()) as {
          subnets?: string[];
          robots?: Array<{
            ip: string;
            port: number;
            wsUrl: string;
            robot_id: string;
            ros_domain_id: number;
            has_lidar: boolean;
            has_vision: boolean;
          }>;
        };
        const found = data.robots ?? [];
        if (found.length > 0) {
          const profiles: RobotProfile[] = found.map((r) => {
            const tags: string[] = [];
            if (r.has_lidar) tags.push('雷达在线');
            if (r.has_vision) tags.push('视觉');
            const badge = tags.length > 0 ? `[${tags.join('+')}] ` : '';
            return {
              id: `${r.robot_id}_${r.ip}`,
              label: `${badge}${r.robot_id} (${r.ip} · D${r.ros_domain_id})`,
              wsUrl: r.wsUrl,
              hasLidar: r.has_lidar,
              hasVision: r.has_vision,
            };
          });
          setRobots(profiles);
          const best = profiles.find((p) => p.hasLidar) ?? profiles[0];
          setActiveRobotId(best.id);
          setWsUrl(best.wsUrl);
          setStats((s) => ({
            ...s,
            lastAck: `扫描到 ${found.length} 台设备（网段 ${(data.subnets ?? []).join(', ')}），已选中 ${best.label}`,
          }));
          if (autoConnect) {
            connectWs(best.wsUrl);
          }
        } else {
          const subText = (data.subnets ?? []).map((s) => `${s}.*`).join(', ') || '无可用局域网';
          if (fallbackMock) {
            startMock();
            setStats((s) => ({
              ...s,
              lastAck: `未在 ${subText} 发现运行桥接的车机，已自动进入 Mock 演示模式（点右上角「扫描」可重试）`,
            }));
          } else {
            setStats((s) => ({
              ...s,
              lastAck: `扫描完成（${subText}）：暂未发现端口 8765 的车机桥接`,
            }));
          }
        }
      } catch {
        if (fallbackMock) startMock();
      } finally {
        setScanning(false);
      }
    },
    [connectWs, startMock]
  );

  // Auto-discover robots on current Wi-Fi / hotspot on startup; fall back to Mock if none found
  useEffect(() => {
    void scanLanRobots(true, true);
    return () => {
      stopMock();
      wsRef.current?.close();
    };
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, []);

  const sendCommand = (payload: Record<string, unknown>) => {
    if (wsRef.current && wsRef.current.readyState === WebSocket.OPEN) {
      const tagged = connectedRobotId
        ? { ...payload, target_robot_id: connectedRobotId }
        : payload;
      wsRef.current.send(JSON.stringify(tagged));
    }
  };

  const handleSelectRobot = (id: string) => {
    const found = robots.find((r) => r.id === id);
    if (!found) return;
    setActiveRobotId(id);
    setWsUrl(found.wsUrl);
    if (stats.connected) {
      connectWs(found.wsUrl);
    }
  };

  const handleAddRobot = () => {
    const idx = robots.length + 1;
    const id = `robot${idx}`;
    const newRobot: RobotProfile = {
      id,
      label: `Robot-${idx}`,
      wsUrl: `ws://192.168.10.${10 + idx}:8765`,
    };
    setRobots((prev) => [...prev, newRobot]);
    setActiveRobotId(id);
    setWsUrl(newRobot.wsUrl);
  };

  const updateDirectGoalVisual = (gx: number, gy: number) => {
    if (goalTopic === '/mcu_bridge/target_pose') {
      activeDirectGoalRef.current = { x: gx, y: gy, frameId: config.fixedFrame };
      const latestPose = hudRef.current.odomPose ?? stats.odomPose;
      const rx = latestPose?.x ?? 0;
      const ry = latestPose?.y ?? 0;
      viewportRef.current?.pushPath({
        topic: '/plan',
        frame_id: config.fixedFrame,
        points: [
          [rx, ry, 0.08],
          [gx, gy, 0.08],
        ],
      });
    } else {
      activeDirectGoalRef.current = null;
    }
  };

  const handleGoalPose = (x: number, y: number, yaw: number) => {
    if (stats.mockMode && mockRef.current) {
      mockRef.current.setGoal(x, y, yaw);
    } else {
      sendCommand({ type: 'goal_pose', topic: goalTopic, frame_id: config.fixedFrame, x, y, yaw });
      updateDirectGoalVisual(x, y);
    }
    // Auto return to Interact mode like RViz2 (safety against accidental clicks)
    setToolMode('interact');
  };

  const handleInitialPose = (x: number, y: number, yaw: number) => {
    if (stats.mockMode && mockRef.current) {
      mockRef.current.setInitialPose(x, y, yaw);
    } else {
      sendCommand({ type: 'initialpose', frame_id: config.fixedFrame, x, y, yaw });
    }
    setToolMode('interact');
  };

  const handleClearGoal = () => {
    activeDirectGoalRef.current = null;
    viewportRef.current?.pushPath({ topic: '/plan', frame_id: config.fixedFrame, points: [] });
    if (stats.mockMode && mockRef.current) {
      mockRef.current.clearGoal();
    } else {
      sendCommand({ type: 'clear_goal' });
    }
  };

function wrapToPi(rad: number): number {
  let a = rad;
  while (a > Math.PI) a -= 2 * Math.PI;
  while (a < -Math.PI) a += 2 * Math.PI;
  return a;
}

  /**
   * Compute chassis-center approach pose strictly perpendicular to the nearest face of the block
   * (robot front plane parallel to block face) at `blockDistCm` cm stand-off.
   * Uses `blockYawRad` (90° symmetric square faces) to pick the outward face normal closest
   * to the current robot side; lidar<->chassis offset is owned by each robot's MCU, and
   * camera<->lidar calibration is owned by each robot's onboard TF.
   */
  const navigateToBlockCenter = (
    bx: number,
    by: number,
    label: string,
    blockYawRad?: number | null
  ) => {
    const distM = Math.max(0.1, (Number(blockDistCm) || 100) / 100.0);
    const latestPose = hudRef.current.odomPose ?? stats.odomPose;
    const rx = latestPose?.x ?? 0;
    const ry = latestPose?.y ?? 0;

    const approachAngle = Math.atan2(ry - by, rx - bx);
    let faceNormal = approachAngle;
    let alignNote = '连线';

    if (blockYawRad != null && Number.isFinite(blockYawRad)) {
      // Square block has 4 outward face normals spaced by 90°; pick the one facing the robot
      let bestErr = Infinity;
      for (let k = 0; k < 4; k++) {
        const cand = wrapToPi(blockYawRad + (k * Math.PI) / 2);
        const err = Math.abs(wrapToPi(cand - approachAngle));
        if (err < bestErr) {
          bestErr = err;
          faceNormal = cand;
        }
      }
      alignNote = `平行平面(${((faceNormal * 180) / Math.PI).toFixed(1)}°)`;
    }

    const gx = bx + Math.cos(faceNormal) * distM;
    const gy = by + Math.sin(faceNormal) * distM;
    const yaw = wrapToPi(faceNormal + Math.PI);

    if (stats.mockMode && mockRef.current) {
      mockRef.current.setGoal(gx, gy, yaw);
    } else {
      sendCommand({ type: 'goal_pose', topic: goalTopic, frame_id: config.fixedFrame, x: gx, y: gy, yaw });
      updateDirectGoalVisual(gx, gy);
    }
    setStats((s) => ({
      ...s,
      lastAck: `一键导航 [${label}] ${alignNote} ${(distM * 100).toFixed(0)}cm -> (${gx.toFixed(2)}, ${gy.toFixed(2)}), yaw=${((yaw * 180) / Math.PI).toFixed(1)}°`,
    }));
    setToolMode('interact');
  };

  const handleBlockSelected = (blockIndex: number, worldCenter: { x: number; y: number; z: number }) => {
    const blk = stats.visionBlocks[blockIndex];
    const label = blk?.class_name ?? `block_${blockIndex + 1}`;
    navigateToBlockCenter(worldCenter.x, worldCenter.y, label, blk?.pose_4d?.yaw_rad);
  };

  const pushBridgeConfig = (hz: number, step: number) => {
    setBridgeHz(hz);
    setBridgeStep(step);
    sendCommand({ type: 'config', live_cloud_hz: hz, live_cloud_step: step });
  };

  // Keyboard shortcuts matching RViz2 (gated by the connected robot's actual capabilities)
  useEffect(() => {
    const canNav = capabilities.mcu_bridge || capabilities.nav2;
    const onKey = (e: KeyboardEvent) => {
      if (e.target instanceof HTMLInputElement || e.target instanceof HTMLSelectElement) return;
      if ((e.key === 'g' || e.key === 'G') && canNav) setToolMode('nav_goal');
      else if ((e.key === 'p' || e.key === 'P') && capabilities.relocalization) setToolMode('pose_estimate');
      else if ((e.key === 'b' || e.key === 'B') && capabilities.vision && canNav) setToolMode('select_block');
      else if (e.key === 'Escape') setToolMode('interact');
    };
    window.addEventListener('keydown', onKey);
    return () => window.removeEventListener('keydown', onKey);
  }, [capabilities]);

  const canNav = capabilities.mcu_bridge || capabilities.nav2;
  const activeCapLabels: string[] = [];
  if (capabilities.lidar) activeCapLabels.push('LiDAR');
  if (capabilities.odom) activeCapLabels.push('Odom');
  if (capabilities.mcu_bridge) activeCapLabels.push('MCU');
  if (capabilities.nav2) activeCapLabels.push('Nav2');
  if (capabilities.vision) activeCapLabels.push('Vision');
  if (capabilities.livo_rgb_img || capabilities.livo_visual_submap || capabilities.rgb_cloud) {
    activeCapLabels.push('LIVO-VIO');
  }
  if (capabilities.grid_map) activeCapLabels.push('Map');
  if (capabilities.prior_map) activeCapLabels.push('PriorMap');
  if (capabilities.relocalization) activeCapLabels.push('Reloc');

  return (
    <div className="rviz-shell">
      {/* RViz2 Top Toolbar */}
      <header className="rviz-toolbar">
        <div className="rviz-tool-group">
          <button
            className={`rviz-btn ${toolMode === 'interact' ? 'active' : ''}`}
            onClick={() => setToolMode('interact')}
            title="Interact / Orbit Camera (Esc)"
          >
            <Compass size={14} />
            <span>Interact</span>
          </button>
          {capabilities.relocalization && (
            <button
              className={`rviz-btn ${toolMode === 'pose_estimate' ? 'active-green' : ''}`}
              onClick={() => setToolMode('pose_estimate')}
              title="发布 /initialpose 重定位初始位姿 (快捷键 P)"
            >
              <Crosshair size={14} />
              <span>2D Pose Estimate</span>
            </button>
          )}
          {canNav && (
            <button
              className={`rviz-btn ${toolMode === 'nav_goal' ? 'active-goal' : ''}`}
              onClick={() => setToolMode('nav_goal')}
              title={`在地图上拖拽发布目标点到 ${goalTopic} (快捷键 G)`}
            >
              <Navigation size={14} />
              <span>2D Nav Goal</span>
            </button>
          )}
          {capabilities.mcu_bridge && capabilities.nav2 && (
            <select
              className="rviz-robot-select"
              style={{ maxWidth: 130 }}
              value={goalTopic}
              onChange={(e) =>
                setGoalTopic(e.target.value as '/mcu_bridge/target_pose' | '/goal_pose')
              }
              title="选择 2D Nav Goal 下发的目标话题：直发 MCU 或走 Nav2 规划"
            >
              <option value="/mcu_bridge/target_pose">直发MCU</option>
              <option value="/goal_pose">Nav2规划</option>
            </select>
          )}
          {capabilities.vision && canNav && (
            <button
              className={`rviz-btn ${toolMode === 'select_block' ? 'active-block' : ''}`}
              onClick={() => setToolMode('select_block')}
              title={`点击 3D 视口中的相机识别物块框，一键导航至正对其几何中心前方 ${blockDistCm}cm 处 (快捷键 B)`}
            >
              <Box size={14} />
              <span>选框导航({blockDistCm}cm)</span>
            </button>
          )}
          {capabilities.mcu_bridge && (
            <button
              className="rviz-btn danger"
              onClick={handleClearGoal}
              title="发布 /mcu_bridge/clear 清除当前目标点"
            >
              <OctagonX size={14} />
              <span>Clear Goal</span>
            </button>
          )}
        </div>

        <div className="rviz-sep" />

        <div className="rviz-tool-group">
          <button
            className="rviz-btn"
            onClick={() => viewportRef.current?.setTopDownView()}
            title="俯视 2D 视角（方便点图导航）"
          >
            <Eye size={14} />
            <span>Top-Down</span>
          </button>
          <button
            className="rviz-btn"
            onClick={() => viewportRef.current?.resetView()}
            title="重置 3D 视角"
          >
            <RotateCcw size={14} />
            <span>Reset</span>
          </button>
          {capabilities.lidar && (
            <button
              className="rviz-btn"
              onClick={() => viewportRef.current?.clearLiveCloud()}
              title="清空累积的实时点云"
            >
              <Trash2 size={14} />
              <span>Clear Cloud</span>
            </button>
          )}
        </div>

        <div className="rviz-spacer" />

        {/* Connection Bar with Auto-Discovery & Multi-Robot Isolation */}
        <div className="rviz-conn-bar">
          <button
            className="rviz-btn"
            onClick={() => void scanLanRobots(true, false)}
            disabled={scanning}
            title="自动扫描当前 Wi-Fi / 热点网段下带雷达数据的车机并自动连接"
          >
            <Radar size={14} />
            <span>{scanning ? '扫描中...' : '扫描'}</span>
          </button>
          <select
            className="rviz-robot-select"
            value={activeRobotId}
            onChange={(e) => handleSelectRobot(e.target.value)}
            title="选择当前调试的机器人（切换时自动隔离场景与指令目标）"
          >
            {robots.map((r) => (
              <option key={r.id} value={r.id}>
                {r.label}
              </option>
            ))}
          </select>
          <button className="rviz-btn" onClick={handleAddRobot} title="新增一台机器人配置">
            <span>+车</span>
          </button>
          <span
            className={`rviz-dot ${
              stats.connected ? 'online' : stats.mockMode ? 'mock' : 'offline'
            }`}
          />
          <input
            className="rviz-url-input"
            value={wsUrl}
            onChange={(e) => {
              const v = e.target.value;
              setWsUrl(v);
              setRobots((prev) =>
                prev.map((r) => (r.id === activeRobotId ? { ...r, wsUrl: v } : r))
              );
            }}
            placeholder="ws://192.168.10.10:8765"
          />
          {stats.connected ? (
            <button className="rviz-btn" onClick={disconnectWs}>
              <Plug size={14} />
              <span>断开</span>
            </button>
          ) : (
            <button className="rviz-btn primary" onClick={() => connectWs()}>
              <PlugZap size={14} />
              <span>连接实车</span>
            </button>
          )}
          <button
            className={`rviz-btn ${stats.mockMode ? 'active' : ''}`}
            onClick={startMock}
            title="离线模拟 FAST-LIVO2 点云与点图导航"
          >
            <span>Mock</span>
          </button>
        </div>
      </header>

      {/* Main Split Area: Left Displays Panel + Center 3D Viewport */}
      <div className="rviz-body">
        <aside className="rviz-sidebar">
          <div className="rviz-panel-title" style={{ display: 'flex', justifyContent: 'space-between', alignItems: 'center' }}>
            <span>Displays</span>
            <span style={{ fontSize: 10, color: '#9ca3af', fontWeight: 400 }} title="当前车机在线模块（按实际运行话题动态显示）">
              {activeCapLabels.length > 0 ? activeCapLabels.join(' · ') : '等待车机能力...'}
            </span>
          </div>
          <div className="rviz-tree">
            {/* Global Options */}
            <div className="tree-section">
              <div className="tree-row header" onClick={() => toggleExpand('global')}>
                {expanded.global ? <ChevronDown size={13} /> : <ChevronRight size={13} />}
                <span className="tree-label bold">Global Options</span>
              </div>
              {expanded.global && (
                <div className="tree-children">
                  <div className="prop-row">
                    <span>Fixed Frame</span>
                    <select
                      value={config.fixedFrame}
                      onChange={(e) => setConfig({ ...config, fixedFrame: e.target.value })}
                    >
                      {Array.from(new Set(['odom', 'map', 'base_link', ...frames])).map((f) => (
                        <option key={f} value={f}>
                          {f}
                        </option>
                      ))}
                    </select>
                  </div>
                  <div className="prop-row">
                    <span>Background Color</span>
                    <input
                      type="color"
                      value={config.backgroundColor}
                      onChange={(e) => setConfig({ ...config, backgroundColor: e.target.value })}
                    />
                  </div>
                  {capabilities.lidar && (
                    <>
                      <div className="prop-row">
                        <span>Bridge Cloud Hz</span>
                        <input
                          type="number"
                          min={1}
                          max={20}
                          value={bridgeHz}
                          onChange={(e) => pushBridgeConfig(Number(e.target.value), bridgeStep)}
                        />
                      </div>
                      <div className="prop-row">
                        <span>Bridge Downsample</span>
                        <input
                          type="number"
                          min={1}
                          max={8}
                          value={bridgeStep}
                          onChange={(e) => pushBridgeConfig(bridgeHz, Number(e.target.value))}
                        />
                      </div>
                    </>
                  )}
                </div>
              )}
            </div>

            {/* Grid */}
            <div className="tree-section">
              <div className="tree-row">
                <button className="expand-btn" onClick={() => toggleExpand('grid')}>
                  {expanded.grid ? <ChevronDown size={13} /> : <ChevronRight size={13} />}
                </button>
                <span className="tree-label">Grid</span>
                <input
                  type="checkbox"
                  checked={config.grid.enabled}
                  onChange={(e) =>
                    setConfig({ ...config, grid: { ...config.grid, enabled: e.target.checked } })
                  }
                />
              </div>
              {expanded.grid && (
                <div className="tree-children">
                  <div className="prop-row">
                    <span>Plane Cell Count</span>
                    <input
                      type="number"
                      min={4}
                      max={100}
                      value={config.grid.cellCount}
                      onChange={(e) =>
                        setConfig({
                          ...config,
                          grid: { ...config.grid, cellCount: Number(e.target.value) || 20 },
                        })
                      }
                    />
                  </div>
                  <div className="prop-row">
                    <span>Cell Size (m)</span>
                    <input
                      type="number"
                      step={0.5}
                      min={0.5}
                      max={10}
                      value={config.grid.cellSize}
                      onChange={(e) =>
                        setConfig({
                          ...config,
                          grid: { ...config.grid, cellSize: Number(e.target.value) || 1 },
                        })
                      }
                    />
                  </div>
                </div>
              )}
            </div>

            {/* TF */}
            <div className="tree-section">
              <div className="tree-row">
                <button className="expand-btn" onClick={() => toggleExpand('tf')}>
                  {expanded.tf ? <ChevronDown size={13} /> : <ChevronRight size={13} />}
                </button>
                <span className="tree-label">TF</span>
                <input
                  type="checkbox"
                  checked={config.tf.enabled}
                  onChange={(e) =>
                    setConfig({ ...config, tf: { ...config.tf, enabled: e.target.checked } })
                  }
                />
              </div>
              {expanded.tf && (
                <div className="tree-children">
                  <div className="prop-row">
                    <span>Frames</span>
                    <span className="prop-val">{frames.join(', ')}</span>
                  </div>
                </div>
              )}
            </div>

            {/* Map (/map) */}
            {capabilities.grid_map && (
              <div className="tree-section">
                <div className="tree-row">
                  <button className="expand-btn" onClick={() => toggleExpand('map')}>
                    {expanded.map ? <ChevronDown size={13} /> : <ChevronRight size={13} />}
                  </button>
                  <span className="tree-label">Map</span>
                  <span className="topic-tag">/map</span>
                  <input
                    type="checkbox"
                    checked={config.map.enabled}
                    onChange={(e) =>
                      setConfig({ ...config, map: { ...config.map, enabled: e.target.checked } })
                    }
                  />
                </div>
                {expanded.map && (
                  <div className="tree-children">
                    <div className="prop-row">
                      <span>Alpha</span>
                      <input
                        type="range"
                        min={0.1}
                        max={1}
                        step={0.05}
                        value={config.map.alpha}
                        onChange={(e) =>
                          setConfig({
                            ...config,
                            map: { ...config.map, alpha: Number(e.target.value) },
                          })
                        }
                      />
                    </div>
                  </div>
                )}
              </div>
            )}

            {/* PriorMapCloud (/Laser_map) */}
            {capabilities.prior_map && (
              <div className="tree-section">
                <div className="tree-row">
                  <button className="expand-btn" onClick={() => toggleExpand('priorCloud')}>
                    {expanded.priorCloud ? <ChevronDown size={13} /> : <ChevronRight size={13} />}
                  </button>
                  <span className="tree-label">PriorMapCloud</span>
                  <span className="topic-tag">/Laser_map</span>
                  <input
                    type="checkbox"
                    checked={config.priorCloud.enabled}
                    onChange={(e) =>
                      setConfig({
                        ...config,
                        priorCloud: { ...config.priorCloud, enabled: e.target.checked },
                      })
                    }
                  />
                </div>
                {expanded.priorCloud && (
                  <div className="tree-children">
                    <div className="prop-row">
                      <span>Size (m)</span>
                      <input
                        type="number"
                        step={0.01}
                        min={0.01}
                        max={0.3}
                        value={config.priorCloud.size}
                        onChange={(e) =>
                          setConfig({
                            ...config,
                            priorCloud: { ...config.priorCloud, size: Number(e.target.value) || 0.04 },
                          })
                        }
                      />
                    </div>
                    <div className="prop-row">
                      <span>Color Transformer</span>
                      <select
                        value={config.priorCloud.colorMode}
                        onChange={(e) =>
                          setConfig({
                            ...config,
                            priorCloud: {
                              ...config.priorCloud,
                              colorMode: e.target.value as ColorTransformer,
                            },
                          })
                        }
                      >
                        <option value="AxisColorZ">AxisColor (Z)</option>
                        <option value="Intensity">Intensity</option>
                        <option value="FlatColor">FlatColor</option>
                      </select>
                    </div>
                  </div>
                )}
              </div>
            )}

            {/* LiveCloud (/cloud_registered) */}
            {capabilities.lidar && (
              <div className="tree-section">
                <div className="tree-row">
                  <button className="expand-btn" onClick={() => toggleExpand('liveCloud')}>
                    {expanded.liveCloud ? <ChevronDown size={13} /> : <ChevronRight size={13} />}
                  </button>
                  <span className="tree-label">LiveCloud</span>
                  <span className="topic-tag">/cloud_registered</span>
                  <input
                    type="checkbox"
                    checked={config.liveCloud.enabled}
                    onChange={(e) =>
                      setConfig({
                        ...config,
                        liveCloud: { ...config.liveCloud, enabled: e.target.checked },
                      })
                    }
                  />
                </div>
                {expanded.liveCloud && (
                  <div className="tree-children">
                    <div className="prop-row">
                      <span>Size (m)</span>
                      <input
                        type="number"
                        step={0.01}
                        min={0.01}
                        max={0.3}
                        value={config.liveCloud.size}
                        onChange={(e) =>
                          setConfig({
                            ...config,
                            liveCloud: { ...config.liveCloud, size: Number(e.target.value) || 0.05 },
                          })
                        }
                      />
                    </div>
                    <div className="prop-row">
                      <span>Decay Time (s)</span>
                      <input
                        type="number"
                        step={1}
                        min={0}
                        max={60}
                        value={config.liveCloud.decaySec}
                        onChange={(e) =>
                          setConfig({
                            ...config,
                            liveCloud: { ...config.liveCloud, decaySec: Number(e.target.value) },
                          })
                        }
                      />
                    </div>
                    <div className="prop-row">
                      <span>Color Transformer</span>
                      <select
                        value={config.liveCloud.colorMode}
                        onChange={(e) =>
                          setConfig({
                            ...config,
                            liveCloud: {
                              ...config.liveCloud,
                              colorMode: e.target.value as ColorTransformer,
                            },
                          })
                        }
                      >
                        {(capabilities.rgb_cloud || config.liveCloud.colorMode === 'RGB8') && (
                          <option value="RGB8">RGB8 (FAST-LIVO2)</option>
                        )}
                        <option value="Intensity">Intensity</option>
                        <option value="AxisColorZ">AxisColor (Z)</option>
                        <option value="FlatColor">FlatColor</option>
                      </select>
                    </div>
                  </div>
                )}
              </div>
            )}

            {/* Odometry */}
            {capabilities.odom && (
              <div className="tree-section">
                <div className="tree-row">
                  <span className="swatch" style={{ background: config.odom.color }} />
                  <span className="tree-label">Odometry</span>
                  <span className="topic-tag">/aft_mapped_to_init</span>
                  <input
                    type="checkbox"
                    checked={config.odom.enabled}
                    onChange={(e) =>
                      setConfig({ ...config, odom: { ...config.odom, enabled: e.target.checked } })
                    }
                  />
                </div>
              </div>
            )}

            {/* Path */}
            {capabilities.path && (
              <div className="tree-section">
                <div className="tree-row">
                  <span className="swatch" style={{ background: config.path.color }} />
                  <span className="tree-label">Path</span>
                  <span className="topic-tag">/path</span>
                  <input
                    type="checkbox"
                    checked={config.path.enabled}
                    onChange={(e) =>
                      setConfig({ ...config, path: { ...config.path, enabled: e.target.checked } })
                    }
                  />
                </div>
              </div>
            )}

            {/* GlobalPlan */}
            {canNav && (
              <div className="tree-section">
                <div className="tree-row">
                  <span className="swatch" style={{ background: config.globalPlan.color }} />
                  <span className="tree-label">GlobalPlan</span>
                  <span className="topic-tag">/plan</span>
                  <input
                    type="checkbox"
                    checked={config.globalPlan.enabled}
                    onChange={(e) =>
                      setConfig({
                        ...config,
                        globalPlan: { ...config.globalPlan, enabled: e.target.checked },
                      })
                    }
                  />
                </div>
              </div>
            )}

            {/* TargetPose */}
            {capabilities.mcu_bridge && (
              <div className="tree-section">
                <div className="tree-row">
                  <span className="swatch" style={{ background: config.targetPose.color }} />
                  <span className="tree-label">TargetPose</span>
                  <span className="topic-tag">/mcu_bridge/target_pose</span>
                  <input
                    type="checkbox"
                    checked={config.targetPose.enabled}
                    onChange={(e) =>
                      setConfig({
                        ...config,
                        targetPose: { ...config.targetPose, enabled: e.target.checked },
                      })
                    }
                  />
                </div>
              </div>
            )}

            {/* RobotFootprint 0.6m */}
            {capabilities.odom && (
              <div className="tree-section">
                <div className="tree-row">
                  <span className="swatch" style={{ background: config.footprint.color }} />
                  <span className="tree-label">RobotFootprint (0.6m)</span>
                  <span className="topic-tag">base_link</span>
                  <input
                    type="checkbox"
                    checked={config.footprint.enabled}
                    onChange={(e) =>
                      setConfig({
                        ...config,
                        footprint: { ...config.footprint, enabled: e.target.checked },
                      })
                    }
                  />
                </div>
              </div>
            )}

            {/* VisionBlocks (/vision/blocks_4d) */}
            {capabilities.vision && (
              <div className="tree-section">
                <div className="tree-row">
                  <span className="swatch" style={{ background: '#26d1ff' }} />
                  <span className="tree-label">VisionBlocks ({stats.visionBlocks.length})</span>
                  <span className="topic-tag">/vision/blocks_4d</span>
                  <input
                    type="checkbox"
                    checked={config.visionBlocks.enabled}
                    onChange={(e) =>
                      setConfig({
                        ...config,
                        visionBlocks: { ...config.visionBlocks, enabled: e.target.checked },
                      })
                    }
                  />
                </div>
              </div>
            )}

            {/* FAST-LIVO2 VisualSubMap (/cloud_visual_sub_map_before) */}
            {capabilities.livo_visual_submap && (
              <div className="tree-section">
                <div className="tree-row">
                  <span className="swatch" style={{ background: config.visualSubMap.color }} />
                  <span className="tree-label">LIVO2 VisualSubMap</span>
                  <span className="topic-tag">/cloud_visual_sub_map_before</span>
                  <input
                    type="checkbox"
                    checked={config.visualSubMap.enabled}
                    onChange={(e) =>
                      setConfig({
                        ...config,
                        visualSubMap: { ...config.visualSubMap, enabled: e.target.checked },
                      })
                    }
                  />
                </div>
              </div>
            )}

            {/* FAST-LIVO2 VIO Image (/rgb_img) */}
            {capabilities.livo_rgb_img && (
              <div className="tree-section">
                <div className="tree-row">
                  <span className="swatch" style={{ background: '#4caf50' }} />
                  <span className="tree-label">LIVO2 VisualImg</span>
                  <span className="topic-tag">/rgb_img</span>
                  <input
                    type="checkbox"
                    checked={config.livoRgbImage.enabled}
                    onChange={(e) =>
                      setConfig({
                        ...config,
                        livoRgbImage: { ...config.livoRgbImage, enabled: e.target.checked },
                      })
                    }
                  />
                </div>
              </div>
            )}

            {/* VisionImage (/vision/debug_image) */}
            {capabilities.debug_image && (
              <div className="tree-section">
                <div className="tree-row">
                  <span className="swatch" style={{ background: '#ff8526' }} />
                  <span className="tree-label">VisionDebugImage</span>
                  <span className="topic-tag">/vision/debug_image</span>
                  <input
                    type="checkbox"
                    checked={config.visionImage.enabled}
                    onChange={(e) =>
                      setConfig({
                        ...config,
                        visionImage: { ...config.visionImage, enabled: e.target.checked },
                      })
                    }
                  />
                </div>
              </div>
            )}
          </div>

          {/* Compact Telemetry Footer inside Displays panel */}
          <div className="rviz-telemetry">
            {capabilities.odom && (
              <>
                <div className="tele-title">Robot Pose ({config.fixedFrame})</div>
                {stats.odomPose ? (
                  <div className="tele-grid">
                    <div>X: {stats.odomPose.x.toFixed(2)} m</div>
                    <div>Y: {stats.odomPose.y.toFixed(2)} m</div>
                    <div>Z: {stats.odomPose.z.toFixed(2)} m</div>
                    <div>Yaw: {stats.odomPose.yawDeg.toFixed(1)}°</div>
                  </div>
                ) : (
                  <div className="tele-empty">等待 /aft_mapped_to_init ...</div>
                )}
              </>
            )}
            {capabilities.mcu_bridge && stats.mcuStatus && (
              <div className="tele-mcu" title={stats.mcuStatus}>
                <div className="tele-title" style={{ marginTop: 6 }}>MCU Bridge (16B)</div>
                <div className="tele-mcu-text">{stats.mcuStatus}</div>
              </div>
            )}
            {capabilities.vision && stats.visionBlocks.length > 0 && (
              <div className="tele-blocks">
                <div className="tele-blocks-head">
                  <span className="tele-title" style={{ marginBottom: 0 }}>
                    Vision 4D Blocks ({stats.visionBlocks.length})
                  </span>
                  <label className="tele-dist-label" title="导航停在物块几何中心前方的距离（厘米）">
                    <span>距</span>
                    <input
                      type="number"
                      min={20}
                      max={200}
                      step={5}
                      value={blockDistCm}
                      onChange={(e) => setBlockDistCm(Number(e.target.value) || 100)}
                    />
                    <span>cm</span>
                  </label>
                  <button
                    className="tele-nav-btn"
                    style={{ background: '#4e342e', borderColor: '#8d6e63' }}
                    onClick={() => {
                      blockMemRef.current = [];
                      viewportRef.current?.pushVisionBlocks({
                        topic: '/vision/blocks_4d',
                        frame_id: config.fixedFrame,
                        blocks: [],
                      });
                      setStats((s) => ({ ...s, visionBlocks: [] }));
                    }}
                    title="清空已记忆融合的多视角物块位姿"
                  >
                    清记忆
                  </button>
                </div>
                {stats.visionBlocks.slice(0, 6).map((b, i) => {
                  const hasPos = b.pose_4d?.x_m != null && b.pose_4d?.y_m != null;
                  const label = b.class_name ?? `cls${b.class_id ?? 0}`;
                  return (
                    <div key={i} className="tele-block-row">
                      <span>
                        {label}
                        {b.samples ? `[${b.samples}]` : ''} ({b.pose_4d?.x_m?.toFixed(2) ?? '-'},{' '}
                        {b.pose_4d?.y_m?.toFixed(2) ?? '-'})
                      </span>
                      {hasPos && canNav && (
                        <button
                          className="tele-nav-btn"
                          onClick={() =>
                            navigateToBlockCenter(
                              b.pose_4d!.x_m!,
                              b.pose_4d!.y_m!,
                              label,
                              b.pose_4d?.yaw_rad
                            )
                          }
                          title={`一键平行正对 ${label} 物块平面并保持 ${blockDistCm}cm 距离`}
                        >
                          导航
                        </button>
                      )}
                    </div>
                  );
                })}
              </div>
            )}
          </div>
        </aside>

        {/* Center 3D Canvas */}
        <main className="rviz-canvas-wrap">
          <RvizViewport
            ref={viewportRef}
            config={config}
            toolMode={toolMode}
            onGoalPose={handleGoalPose}
            onInitialPose={handleInitialPose}
            onBlockSelected={handleBlockSelected}
            onCursorMove={(pos) => {
              hudRef.current.cursorPos = pos;
              hudRef.current.dirty = true;
            }}
            onFpsUpdate={(fps) => {
              hudRef.current.fps = fps;
              hudRef.current.dirty = true;
            }}
            onFramesDiscovered={(f) => setFrames(f)}
          />
          {toolMode !== 'interact' && (
            <div className={`rviz-mode-banner ${toolMode}`}>
              {toolMode === 'nav_goal'
                ? `[${connectedRobotId || activeRobot.label}] 2D Nav Goal (${config.fixedFrame})：按住左键拖拽确定位置与朝向，松手发送到 ${goalTopic} (Esc 取消)`
                : toolMode === 'select_block'
                  ? `[${connectedRobotId || activeRobot.label}] 选框导航：直接点击 3D 视口中的任意识别物块框，将自动导航至正对其几何中心前方 ${blockDistCm}cm 处 (Esc 取消)`
                  : `[${connectedRobotId || activeRobot.label}] 2D Pose Estimate (${config.fixedFrame})：按住左键拖拽设置初始位姿到 /initialpose (Esc 取消)`}
            </div>
          )}
          {(() => {
            const showLivo = Boolean(capabilities.livo_rgb_img && config.livoRgbImage.enabled && livoImgUrl);
            const showVision = Boolean(capabilities.debug_image && config.visionImage.enabled && debugImgUrl);
            if (!showLivo && !showVision) return null;
            const currentTab: 'livo' | 'vision' =
              showLivo && showVision ? activePipTab : showLivo ? 'livo' : 'vision';
            const currentUrl = currentTab === 'livo' ? livoImgUrl! : debugImgUrl!;
            const currentTopic = currentTab === 'livo' ? '/rgb_img' : '/vision/debug_image';
            return (
              <div className="rviz-pip-image">
                <div
                  className="rviz-pip-header"
                  style={{ display: 'flex', justifyContent: 'space-between', alignItems: 'center', gap: 6 }}
                >
                  {showLivo && showVision ? (
                    <div style={{ display: 'flex', gap: 4 }}>
                      <button
                        className="tele-nav-btn"
                        style={{
                          height: 16,
                          fontSize: 9,
                          padding: '0 5px',
                          background: currentTab === 'livo' ? '#1b5e20' : '#2c2f36',
                        }}
                        onClick={() => setActivePipTab('livo')}
                      >
                        /rgb_img
                      </button>
                      <button
                        className="tele-nav-btn"
                        style={{
                          height: 16,
                          fontSize: 9,
                          padding: '0 5px',
                          background: currentTab === 'vision' ? '#0d47a1' : '#2c2f36',
                        }}
                        onClick={() => setActivePipTab('vision')}
                      >
                        /vision/debug_image
                      </button>
                    </div>
                  ) : (
                    <span>{currentTopic}</span>
                  )}
                  <button
                    className="tele-nav-btn"
                    style={{ height: 16, fontSize: 9, padding: '0 5px' }}
                    onClick={() => setFlipDebugImg((v) => !v)}
                    title="旋转相机画面 180°（仅影响显示）"
                  >
                    {flipDebugImg ? '已翻转180°' : '翻转180°'}
                  </button>
                </div>
                <img
                  src={currentUrl}
                  alt={currentTopic}
                  style={flipDebugImg ? { transform: 'rotate(180deg)' } : undefined}
                />
              </div>
            );
          })()}
        </main>
      </div>

      {/* RViz2 Bottom Status Bar */}
      <footer className="rviz-statusbar">
        <span className="status-msg">{stats.lastAck}</span>
        <div className="status-right">
          {stats.cursorPos && (
            <span>
              Cursor: ({stats.cursorPos.x.toFixed(2)}, {stats.cursorPos.y.toFixed(2)})
            </span>
          )}
          <span>Domain: {stats.rosDomainId ?? '-'}</span>
          {capabilities.lidar && <span>Live: {stats.liveCloudCount} pts</span>}
          {capabilities.prior_map && <span>Prior: {stats.priorCloudCount} pts</span>}
          <span>{stats.fps} FPS</span>
        </div>
      </footer>
    </div>
  );
}
