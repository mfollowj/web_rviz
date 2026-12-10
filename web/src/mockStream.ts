import {
  MapPacket,
  OdomPacket,
  PathPacket,
  PointCloudPacket,
  PosePacket,
  TFItem,
  VisionBlocksPacket,
} from './types';

export interface StreamCallbacks {
  onPointCloud: (pkt: PointCloudPacket) => void;
  onMap: (pkt: MapPacket) => void;
  onOdom: (pkt: OdomPacket) => void;
  onPath: (pkt: PathPacket) => void;
  onPose: (pkt: PosePacket) => void;
  onTF: (items: TFItem[]) => void;
  onVisionBlocks: (pkt: VisionBlocksPacket) => void;
  onMcuStatus: (text: string) => void;
  onAck: (detail: string) => void;
}

/**
 * Offline FAST-LIVO2 + Nav2 mock simulator so the user can immediately preview
 * the RViz2 layout, point clouds, TF, map, and interactive 2D Nav Goal control.
 */
export class MockLivoSimulator {
  private timer: number | null = null;
  private x = 0;
  private y = 0;
  private yaw = 0;
  private goal: { x: number; y: number; yaw: number } | null = null;
  private trail: [number, number, number][] = [];
  private tickCount = 0;
  private walls: { x1: number; y1: number; x2: number; y2: number; h: number }[] = [
    // Arena outer walls (12m x 8m)
    { x1: -6, y1: -4, x2: 6, y2: -4, h: 1.8 },
    { x1: 6, y1: -4, x2: 6, y2: 4, h: 1.8 },
    { x1: 6, y1: 4, x2: -6, y2: 4, h: 1.8 },
    { x1: -6, y1: 4, x2: -6, y2: -4, h: 1.8 },
    // Obstacles / pillars inside field
    { x1: -2, y1: -1.5, x2: -1, y2: -1.5, h: 1.4 },
    { x1: -1, y1: -1.5, x2: -1, y2: -0.5, h: 1.4 },
    { x1: -1, y1: -0.5, x2: -2, y2: -0.5, h: 1.4 },
    { x1: -2, y1: -0.5, x2: -2, y2: -1.5, h: 1.4 },
    { x1: 2.0, y1: 0.8, x2: 3.2, y2: 0.8, h: 1.2 },
    { x1: 3.2, y1: 0.8, x2: 3.2, y2: 2.0, h: 1.2 },
    { x1: 3.2, y1: 2.0, x2: 2.0, y2: 2.0, h: 1.2 },
    { x1: 2.0, y1: 2.0, x2: 2.0, y2: 0.8, h: 1.2 },
  ];

  constructor(private cb: StreamCallbacks) {}

  start(): void {
    this.stop();
    this.emitStaticMap();
    this.emitPriorCloud();
    this.timer = window.setInterval(() => this.step(), 100);
  }

  stop(): void {
    if (this.timer !== null) {
      window.clearInterval(this.timer);
      this.timer = null;
    }
  }

  setGoal(x: number, y: number, yaw: number): void {
    this.goal = { x, y, yaw };
    this.cb.onAck(`[Mock] /goal_pose -> (${x.toFixed(2)}, ${y.toFixed(2)}), yaw=${((yaw * 180) / Math.PI).toFixed(1)}°`);
    this.emitPlan();
  }

  setInitialPose(x: number, y: number, yaw: number): void {
    this.x = x;
    this.y = y;
    this.yaw = yaw;
    this.trail = [[x, y, 0.05]];
    this.cb.onAck(`[Mock] /initialpose -> (${x.toFixed(2)}, ${y.toFixed(2)}), yaw=${((yaw * 180) / Math.PI).toFixed(1)}°`);
  }

  clearGoal(): void {
    this.goal = null;
    this.cb.onPath({ topic: '/plan', frame_id: 'map', points: [] });
    this.cb.onPath({ topic: '/local_plan', frame_id: 'map', points: [] });
    this.cb.onAck('[Mock] /mcu_bridge/clear — 已清除当前导航目标');
  }

  private emitStaticMap(): void {
    const res = 0.1;
    const width = 140;
    const height = 100;
    const originX = -7.0;
    const originY = -5.0;
    const data = new Int8Array(width * height);
    data.fill(-1);

    for (let j = 0; j < height; j++) {
      const wy = originY + (j + 0.5) * res;
      for (let i = 0; i < width; i++) {
        const wx = originX + (i + 0.5) * res;
        if (wx >= -6 && wx <= 6 && wy >= -4 && wy <= 4) {
          data[j * width + i] = 0;
        }
        // Outer border walls
        if (
          (Math.abs(Math.abs(wx) - 6) < 0.15 && Math.abs(wy) <= 4.15) ||
          (Math.abs(Math.abs(wy) - 4) < 0.15 && Math.abs(wx) <= 6.15)
        ) {
          data[j * width + i] = 100;
        }
        // Two inner boxes
        if (wx >= -2 && wx <= -1 && wy >= -1.5 && wy <= -0.5) {
          data[j * width + i] = 100;
        }
        if (wx >= 2.0 && wx <= 3.2 && wy >= 0.8 && wy <= 2.0) {
          data[j * width + i] = 100;
        }
      }
    }

    this.cb.onMap({
      topic: '/map',
      frame_id: 'map',
      width,
      height,
      resolution: res,
      origin: { x: originX, y: originY, z: 0, qx: 0, qy: 0, qz: 0, qw: 1 },
      data,
    });
  }

  private emitPriorCloud(): void {
    const pts: number[] = [];
    for (const w of this.walls) {
      const len = Math.hypot(w.x2 - w.x1, w.y2 - w.y1);
      const steps = Math.max(8, Math.floor(len * 10));
      for (let i = 0; i <= steps; i++) {
        const u = i / steps;
        const bx = w.x1 + (w.x2 - w.x1) * u;
        const by = w.y1 + (w.y2 - w.y1) * u;
        for (let z = 0.05; z <= w.h; z += 0.15) {
          pts.push(
            bx + (Math.random() - 0.5) * 0.03,
            by + (Math.random() - 0.5) * 0.03,
            z + (Math.random() - 0.5) * 0.02,
            40 + z * 35
          );
        }
      }
    }
    this.cb.onPointCloud({
      topic: '/Laser_map',
      frame_id: 'odom',
      stamp: performance.now() * 1e-3,
      count: pts.length / 4,
      stride: 4,
      data: new Float32Array(pts),
    });
  }

  private emitPlan(): void {
    if (!this.goal) return;
    const pts: [number, number, number][] = [];
    const steps = 32;
    const midX = (this.x + this.goal.x) * 0.5;
    const midY = (this.y + this.goal.y) * 0.5 + 0.6;
    for (let i = 0; i <= steps; i++) {
      const t = i / steps;
      const omt = 1 - t;
      const px = omt * omt * this.x + 2 * omt * t * midX + t * t * this.goal.x;
      const py = omt * omt * this.y + 2 * omt * t * midY + t * t * this.goal.y;
      pts.push([px, py, 0.06]);
    }
    this.cb.onPath({ topic: '/plan', frame_id: 'map', points: pts });
  }

  private step(): void {
    this.tickCount++;
    const dt = 0.1;

    if (this.goal) {
      const dx = this.goal.x - this.x;
      const dy = this.goal.y - this.y;
      const dist = Math.hypot(dx, dy);
      if (dist > 0.12) {
        const targetYaw = Math.atan2(dy, dx);
        let diff = targetYaw - this.yaw;
        while (diff > Math.PI) diff -= 2 * Math.PI;
        while (diff < -Math.PI) diff += 2 * Math.PI;
        this.yaw += Math.max(-1.6 * dt, Math.min(1.6 * dt, diff * 2.5 * dt));
        const speed = Math.min(1.2, dist * 1.1);
        this.x += Math.cos(this.yaw) * speed * dt;
        this.y += Math.sin(this.yaw) * speed * dt;

        // Publish lookahead target pose
        const lookDist = Math.min(dist, 0.8);
        const lx = this.x + (dx / dist) * lookDist;
        const ly = this.y + (dy / dist) * lookDist;
        this.cb.onPose({
          topic: '/mcu_bridge/target_pose',
          frame_id: 'map',
          pose: {
            x: lx,
            y: ly,
            z: 0.05,
            qx: 0,
            qy: 0,
            qz: Math.sin(this.goal.yaw * 0.5),
            qw: Math.cos(this.goal.yaw * 0.5),
          },
        });
      } else {
        // Align final yaw
        let diff = this.goal.yaw - this.yaw;
        while (diff > Math.PI) diff -= 2 * Math.PI;
        while (diff < -Math.PI) diff += 2 * Math.PI;
        if (Math.abs(diff) < 0.05) {
          this.yaw = this.goal.yaw;
          this.goal = null;
          this.cb.onAck('[Mock] 已到达目标点');
        } else {
          this.yaw += Math.sign(diff) * Math.min(Math.abs(diff), 1.8 * dt);
        }
      }
    } else {
      // Gentle idle figure-eight motion if no goal has ever been set and trail is small
      if (this.tickCount < 600 && this.trail.length < 250) {
        const t = this.tickCount * 0.03;
        const nx = 1.6 * Math.sin(t);
        const ny = 0.8 * Math.sin(2 * t);
        this.yaw = Math.atan2(ny - this.y, nx - this.x);
        this.x = nx;
        this.y = ny;
      }
    }

    const qz = Math.sin(this.yaw * 0.5);
    const qw = Math.cos(this.yaw * 0.5);

    // TF: map -> odom (identity) & odom -> base_link
    this.cb.onTF([
      { parent: 'map', child: 'odom', x: 0, y: 0, z: 0, qx: 0, qy: 0, qz: 0, qw: 1 },
      { parent: 'odom', child: 'base_link', x: this.x, y: this.y, z: 0.36, qx: 0, qy: 0, qz, qw },
    ]);

    this.cb.onOdom({
      topic: '/aft_mapped_to_init',
      frame_id: 'odom',
      child_frame_id: 'base_link',
      stamp: performance.now() * 1e-3,
      pose: { x: this.x, y: this.y, z: 0.36, qx: 0, qy: 0, qz, qw },
      twist: { vx: 0, vy: 0, vz: 0, wx: 0, wy: 0, wz: 0 },
    });

    if (
      this.trail.length === 0 ||
      Math.hypot(
        this.x - this.trail[this.trail.length - 1][0],
        this.y - this.trail[this.trail.length - 1][1]
      ) > 0.08
    ) {
      this.trail.push([this.x, this.y, 0.08]);
      if (this.trail.length > 600) this.trail.shift();
      this.cb.onPath({ topic: '/path', frame_id: 'odom', points: this.trail });
    }

    // Generate live Mid-360-like registered scan around robot
    const scanPts: number[] = [];
    for (let i = 0; i < 650; i++) {
      const ang = (i / 650) * Math.PI * 2 + this.tickCount * 0.13;
      const r = 1.2 + Math.random() * 5.2;
      let px = this.x + Math.cos(ang) * r;
      let py = this.y + Math.sin(ang) * r;
      let pz = 0.02 + Math.random() * 0.04;
      let intensity = 25 + Math.random() * 25;

      // Snap some rays to arena walls
      if (Math.abs(px) >= 5.85 || Math.abs(py) >= 3.85) {
        px = Math.max(-6, Math.min(6, px));
        py = Math.max(-4, Math.min(4, py));
        pz = 0.1 + Math.random() * 1.6;
        intensity = 70 + pz * 30;
      }
      scanPts.push(px, py, pz, intensity);
    }
    this.cb.onPointCloud({
      topic: '/cloud_registered',
      frame_id: 'odom',
      stamp: performance.now() * 1e-3,
      count: scanPts.length / 4,
      stride: 4,
      data: new Float32Array(scanPts),
    });

    if (this.tickCount % 10 === 1) {
      this.cb.onVisionBlocks({
        topic: '/vision/blocks_4d',
        frame_id: 'map',
        blocks: [
          {
            class_id: 0,
            class_name: 'earth_blue',
            edge_m: 0.35,
            overall_pose_state: 'CLEAR_4D',
            pose_4d: { x_m: 2.4, y_m: -0.9, z_m: 0.175, yaw_rad: 0.35, yaw_deg: 20.1 },
          },
          {
            class_id: 3,
            class_name: 'sky_red_up',
            edge_m: 0.35,
            overall_pose_state: 'SINGLE_PLANE_4D',
            pose_4d: { x_m: 2.4, y_m: -0.9, z_m: 0.525, yaw_rad: 0.35, yaw_deg: 20.1 },
          },
        ],
      });
      this.cb.onMcuStatus(
        `[Mock 16B] cur=(${this.x.toFixed(2)}, ${this.y.toFixed(2)}, ${((this.yaw * 180) / Math.PI).toFixed(0)}°) tgt=${this.goal ? `(${this.goal.x.toFixed(2)},${this.goal.y.toFixed(2)})` : 'NONE'} | port_open=True`
      );
    }
  }
}
