import React, { useCallback, useEffect, useRef, useState } from 'react';
import {
  ChevronDown,
  ChevronRight,
  Compass,
  Crosshair,
  Eye,
  Navigation,
  OctagonX,
  Plug,
  PlugZap,
  RotateCcw,
  Trash2,
} from 'lucide-react';
import {
  BridgeStats,
  ColorTransformer,
  DEFAULT_DISPLAY_CONFIG,
  DisplayConfig,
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
}

const DEFAULT_ROBOTS: RobotProfile[] = [
  { id: 'tr', label: 'TR (192.168.10.10 · D42)', wsUrl: 'ws://192.168.10.10:8765' },
  { id: 'br', label: 'BR (192.168.10.24 · D43)', wsUrl: 'ws://192.168.10.24:8765' },
  { id: 'tr_tunnel', label: 'TR (SSH 隧道 18766)', wsUrl: 'ws://127.0.0.1:18766' },
];

export function App() {
  const viewportRef = useRef<RvizViewportHandle>(null);
  const wsRef = useRef<WebSocket | null>(null);
  const mockRef = useRef<MockLivoSimulator | null>(null);

  const [robots, setRobots] = useState<RobotProfile[]>(DEFAULT_ROBOTS);
  const [activeRobotId, setActiveRobotId] = useState<string>('tr');
  const [connectedRobotId, setConnectedRobotId] = useState<string>('');
  const activeRobot = robots.find((r) => r.id === activeRobotId) ?? robots[0];
  const [wsUrl, setWsUrl] = useState(activeRobot.wsUrl);
  const [config, setConfig] = useState<DisplayConfig>(DEFAULT_DISPLAY_CONFIG);
  const [toolMode, setToolMode] = useState<ToolMode>('interact');
  const [frames, setFrames] = useState<string[]>(['odom', 'map', 'base_link']);
  const [bridgeHz, setBridgeHz] = useState(10);
  const [bridgeStep, setBridgeStep] = useState(1);
  const [debugImgUrl, setDebugImgUrl] = useState<string | null>(null);
  const debugImgUrlRef = useRef<string | null>(null);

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

  const streamCallbacks: StreamCallbacks = {
    onPointCloud: (pkt) => {
      viewportRef.current?.pushPointCloud(pkt);
      if (pkt.topic === '/Laser_map') {
        setStats((s) => ({ ...s, priorCloudCount: pkt.count }));
      } else {
        setStats((s) => ({ ...s, liveCloudCount: pkt.count }));
      }
    },
    onMap: (pkt) => viewportRef.current?.pushMap(pkt),
    onOdom: (pkt) => {
      viewportRef.current?.pushOdom(pkt);
      const { x, y, z, qx, qy, qz, qw } = pkt.pose;
      setStats((s) => ({
        ...s,
        odomPose: { x, y, z, yawDeg: quatToYawDeg(qx, qy, qz, qw) },
      }));
    },
    onPath: (pkt) => viewportRef.current?.pushPath(pkt),
    onPose: (pkt) => viewportRef.current?.pushPose(pkt),
    onTF: (items) => viewportRef.current?.pushTF(items),
    onVisionBlocks: (pkt) => {
      viewportRef.current?.pushVisionBlocks(pkt);
      setStats((s) => ({ ...s, visionBlocks: pkt.blocks }));
    },
    onMcuStatus: (text) => setStats((s) => ({ ...s, mcuStatus: text })),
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
    viewportRef.current?.clearAll();
    setConnectedRobotId('');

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
            if (debugImgUrlRef.current) URL.revokeObjectURL(debugImgUrlRef.current);
            debugImgUrlRef.current = url;
            setDebugImgUrl(url);
          }
          return;
        }

        if (typeof ev.data === 'string') {
          const msg = JSON.parse(ev.data);
          switch (msg.type) {
            case 'hello':
              if (msg.robot_id) setConnectedRobotId(String(msg.robot_id));
              setStats((s) => ({
                ...s,
                rosDomainId: msg.ros_domain_id ?? s.rosDomainId,
                lastAck: `已接入 [${msg.robot_id || 'robot'}] ROS_DOMAIN_ID=${msg.ros_domain_id}`,
              }));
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

  // Start in Mock mode by default so page is alive immediately on open
  useEffect(() => {
    startMock();
    return () => {
      stopMock();
      wsRef.current?.close();
    };
  }, [startMock, stopMock]);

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

  const handleGoalPose = (x: number, y: number, yaw: number) => {
    if (stats.mockMode && mockRef.current) {
      mockRef.current.setGoal(x, y, yaw);
    } else {
      sendCommand({ type: 'goal_pose', frame_id: config.fixedFrame, x, y, yaw });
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
    if (stats.mockMode && mockRef.current) {
      mockRef.current.clearGoal();
    } else {
      sendCommand({ type: 'clear_goal' });
    }
  };

  const pushBridgeConfig = (hz: number, step: number) => {
    setBridgeHz(hz);
    setBridgeStep(step);
    sendCommand({ type: 'config', live_cloud_hz: hz, live_cloud_step: step });
  };

  // Keyboard shortcuts matching RViz2 (g = 2D Nav Goal, p = 2D Pose Estimate, Esc = Interact)
  useEffect(() => {
    const onKey = (e: KeyboardEvent) => {
      if (e.target instanceof HTMLInputElement || e.target instanceof HTMLSelectElement) return;
      if (e.key === 'g' || e.key === 'G') setToolMode('nav_goal');
      else if (e.key === 'p' || e.key === 'P') setToolMode('pose_estimate');
      else if (e.key === 'Escape') setToolMode('interact');
    };
    window.addEventListener('keydown', onKey);
    return () => window.removeEventListener('keydown', onKey);
  }, []);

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
          <button
            className={`rviz-btn ${toolMode === 'pose_estimate' ? 'active-green' : ''}`}
            onClick={() => setToolMode('pose_estimate')}
            title="发布 /initialpose 重定位初始位姿 (快捷键 P)"
          >
            <Crosshair size={14} />
            <span>2D Pose Estimate</span>
          </button>
          <button
            className={`rviz-btn ${toolMode === 'nav_goal' ? 'active-goal' : ''}`}
            onClick={() => setToolMode('nav_goal')}
            title="在地图上拖拽发布 /goal_pose 目标点 (快捷键 G)"
          >
            <Navigation size={14} />
            <span>2D Nav Goal</span>
          </button>
          <button
            className="rviz-btn danger"
            onClick={handleClearGoal}
            title="发布 /mcu_bridge/clear 清除当前目标点"
          >
            <OctagonX size={14} />
            <span>Clear Goal</span>
          </button>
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
          <button
            className="rviz-btn"
            onClick={() => viewportRef.current?.clearLiveCloud()}
            title="清空累积的实时点云"
          >
            <Trash2 size={14} />
            <span>Clear Cloud</span>
          </button>
        </div>

        <div className="rviz-spacer" />

        {/* Connection Bar with Multi-Robot Isolation */}
        <div className="rviz-conn-bar">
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
          <div className="rviz-panel-title">Displays</div>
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

            {/* PriorMapCloud (/Laser_map) */}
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

            {/* LiveCloud (/cloud_registered) */}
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
                      <option value="Intensity">Intensity</option>
                      <option value="AxisColorZ">AxisColor (Z)</option>
                      <option value="FlatColor">FlatColor</option>
                    </select>
                  </div>
                </div>
              )}
            </div>

            {/* Odometry */}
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

            {/* Path */}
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

            {/* GlobalPlan */}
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

            {/* TargetPose */}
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

            {/* RobotFootprint 0.6m */}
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

            {/* VisionBlocks (/vision/blocks_4d) */}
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

            {/* VisionImage (/vision/debug_image) */}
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
          </div>

          {/* Compact Telemetry Footer inside Displays panel */}
          <div className="rviz-telemetry">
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
            {stats.mcuStatus && (
              <div className="tele-mcu" title={stats.mcuStatus}>
                <div className="tele-title" style={{ marginTop: 6 }}>MCU Bridge (16B)</div>
                <div className="tele-mcu-text">{stats.mcuStatus}</div>
              </div>
            )}
            {stats.visionBlocks.length > 0 && (
              <div className="tele-blocks">
                <div className="tele-title" style={{ marginTop: 6 }}>
                  Vision 4D Blocks ({stats.visionBlocks.length})
                </div>
                {stats.visionBlocks.slice(0, 4).map((b, i) => (
                  <div key={i} className="tele-block-row">
                    <span>{b.class_name ?? `cls${b.class_id ?? 0}`}</span>
                    <span>
                      ({b.pose_4d?.x_m?.toFixed(2) ?? '-'}, {b.pose_4d?.y_m?.toFixed(2) ?? '-'},{' '}
                      {b.pose_4d?.z_m?.toFixed(2) ?? '-'})
                    </span>
                  </div>
                ))}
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
            onCursorMove={(pos) => setStats((s) => ({ ...s, cursorPos: pos }))}
            onFpsUpdate={(fps) => setStats((s) => ({ ...s, fps }))}
            onFramesDiscovered={(f) => setFrames(f)}
          />
          {toolMode !== 'interact' && (
            <div className={`rviz-mode-banner ${toolMode}`}>
              {toolMode === 'nav_goal'
                ? `[${connectedRobotId || activeRobot.label}] 2D Nav Goal (${config.fixedFrame})：按住左键拖拽确定位置与朝向，松手发送到 /goal_pose (Esc 取消)`
                : `[${connectedRobotId || activeRobot.label}] 2D Pose Estimate (${config.fixedFrame})：按住左键拖拽设置初始位姿到 /initialpose (Esc 取消)`}
            </div>
          )}
          {config.visionImage.enabled && debugImgUrl && (
            <div className="rviz-pip-image">
              <div className="rviz-pip-header">/vision/debug_image</div>
              <img src={debugImgUrl} alt="vision debug" />
            </div>
          )}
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
          <span>Live: {stats.liveCloudCount} pts</span>
          <span>Prior: {stats.priorCloudCount} pts</span>
          <span>{stats.fps} FPS</span>
        </div>
      </footer>
    </div>
  );
}
