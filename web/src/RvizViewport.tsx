import React, { useEffect, useImperativeHandle, useRef, forwardRef } from 'react';
import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import {
  DisplayConfig,
  MapPacket,
  OdomPacket,
  PathPacket,
  PointCloudPacket,
  PosePacket,
  TFItem,
  ToolMode,
  VisionBlocksPacket,
} from './types';
import { TFTree } from './tfTree';
import { hexToRgb01, occupancyToRgba, rvizRainbow } from './colormaps';

const VISION_CLASS_RGB: Record<number, number> = {
  0: 0x2673ff, // earth_blue
  1: 0xf23833, // earth_red
  2: 0x26d1ff, // sky_blue_up
  3: 0xff8526, // sky_red_up
  4: 0xd947f2, // sky_sideways
};

export interface RvizViewportHandle {
  pushPointCloud: (pkt: PointCloudPacket) => void;
  pushMap: (pkt: MapPacket) => void;
  pushOdom: (pkt: OdomPacket) => void;
  pushPath: (pkt: PathPacket) => void;
  pushPose: (pkt: PosePacket) => void;
  pushTF: (items: TFItem[]) => void;
  pushVisionBlocks: (pkt: VisionBlocksPacket) => void;
  clearLiveCloud: () => void;
  clearAll: () => void;
  resetView: () => void;
  setTopDownView: () => void;
  getAvailableFrames: () => string[];
  getCameraOffsetInBase: () => { x: number; y: number } | null;
}

interface Props {
  config: DisplayConfig;
  toolMode: ToolMode;
  onGoalPose: (x: number, y: number, yaw: number) => void;
  onInitialPose: (x: number, y: number, yaw: number) => void;
  onBlockSelected: (blockIndex: number, worldCenter: { x: number; y: number; z: number }) => void;
  onCursorMove: (pos: { x: number; y: number } | null) => void;
  onFpsUpdate: (fps: number) => void;
  onFramesDiscovered: (frames: string[]) => void;
}

interface CloudScanChunk {
  time: number;
  frameId: string;
  data: Float32Array;
  count: number;
}

function makePoseArrow(colorHex: string, length: number): THREE.Group {
  const group = new THREE.Group();
  const color = new THREE.Color(colorHex);
  const shaftLen = length * 0.72;
  const headLen = length * 0.28;

  const shaftGeo = new THREE.CylinderGeometry(0.035, 0.035, shaftLen, 10);
  shaftGeo.rotateZ(-Math.PI / 2);
  shaftGeo.translate(shaftLen / 2, 0, 0);
  const mat = new THREE.MeshStandardMaterial({ color, roughness: 0.4, metalness: 0.1 });
  const shaft = new THREE.Mesh(shaftGeo, mat);

  const headGeo = new THREE.ConeGeometry(0.095, headLen, 12);
  headGeo.rotateZ(-Math.PI / 2);
  headGeo.translate(shaftLen + headLen / 2, 0, 0);
  const head = new THREE.Mesh(headGeo, mat);

  group.add(shaft, head);
  return group;
}

function makeTfAxes(scale: number): THREE.Group {
  const group = new THREE.Group();
  const radius = 0.015 * Math.max(0.5, scale);
  const len = scale;

  const makeAxis = (color: number, rotAxis: 'x' | 'y' | 'z') => {
    const geo = new THREE.CylinderGeometry(radius, radius, len, 8);
    const mat = new THREE.MeshBasicMaterial({ color });
    if (rotAxis === 'x') {
      geo.rotateZ(-Math.PI / 2);
      geo.translate(len / 2, 0, 0);
    } else if (rotAxis === 'y') {
      geo.translate(0, len / 2, 0);
    } else {
      geo.rotateX(Math.PI / 2);
      geo.translate(0, 0, len / 2);
    }
    return new THREE.Mesh(geo, mat);
  };

  // RViz2 TF colors: X=Red, Y=Green, Z=Blue
  group.add(makeAxis(0xff2020, 'x'));
  group.add(makeAxis(0x20ff20, 'y'));
  group.add(makeAxis(0x2080ff, 'z'));
  return group;
}

export const RvizViewport = forwardRef<RvizViewportHandle, Props>(
  (
    {
      config,
      toolMode,
      onGoalPose,
      onInitialPose,
      onBlockSelected,
      onCursorMove,
      onFpsUpdate,
      onFramesDiscovered,
    },
    ref
  ) => {
    const containerRef = useRef<HTMLDivElement>(null);
    const configRef = useRef(config);
    configRef.current = config;

    const toolModeRef = useRef(toolMode);
    toolModeRef.current = toolMode;

    const cbRef = useRef({
      onGoalPose,
      onInitialPose,
      onBlockSelected,
      onCursorMove,
      onFpsUpdate,
      onFramesDiscovered,
    });
    cbRef.current = {
      onGoalPose,
      onInitialPose,
      onBlockSelected,
      onCursorMove,
      onFpsUpdate,
      onFramesDiscovered,
    };

    const tfTreeRef = useRef(new TFTree());
    // Pre-allocated zero-GC ring buffer for live pointcloud (80k points)
    const RING_CAP = 80000;
    const ringPosRef = useRef<Float32Array>(new Float32Array(RING_CAP * 3));
    const ringColRef = useRef<Float32Array>(new Float32Array(RING_CAP * 3));
    const ringHeadRef = useRef<number>(0);
    const ringCountRef = useRef<number>(0);
    const lastPriorPktRef = useRef<PointCloudPacket | null>(null);
    const lastVisualSubMapPktRef = useRef<PointCloudPacket | null>(null);
    const lastMapPktRef = useRef<MapPacket | null>(null);

    // Three.js mutable handles
    const sceneRef = useRef<THREE.Scene | null>(null);
    const cameraRef = useRef<THREE.PerspectiveCamera | null>(null);
    const controlsRef = useRef<OrbitControls | null>(null);
    const gridRef = useRef<THREE.GridHelper | null>(null);
    const tfGroupRef = useRef<THREE.Group | null>(null);
    const tfMeshesRef = useRef<Map<string, THREE.Group>>(new Map());

    const livePointsRef = useRef<THREE.Points | null>(null);
    const priorPointsRef = useRef<THREE.Points | null>(null);
    const visualSubMapPointsRef = useRef<THREE.Points | null>(null);
    const mapMeshRef = useRef<THREE.Mesh | null>(null);

    const odomArrowRef = useRef<THREE.Group | null>(null);
    const footprintRef = useRef<THREE.Group | null>(null);
    const visionGroupRef = useRef<THREE.Group | null>(null);
    const targetArrowRef = useRef<THREE.Group | null>(null);
    const dragArrowRef = useRef<THREE.Group | null>(null);
    const pathLinesRef = useRef<Map<string, THREE.Line>>(new Map());

    const lastOdomRef = useRef<OdomPacket | null>(null);
    const lastTargetRef = useRef<PosePacket | null>(null);
    const lastVisionRef = useRef<VisionBlocksPacket | null>(null);
    const lastPathsRef = useRef<Map<string, PathPacket>>(new Map());

    const appendLiveCloudToRing = (pkt: PointCloudPacket) => {
      const ptsObj = livePointsRef.current;
      if (!ptsObj) return;
      const cfg = configRef.current;
      const posArr = ringPosRef.current;
      const colArr = ringColRef.current;
      const mat = tfTreeRef.current.lookup(cfg.fixedFrame, pkt.frame_id);
      const useMat = mat !== null;
      const d = pkt.data;
      const rgb: [number, number, number] = [1, 1, 1];
      const flat = hexToRgb01(cfg.liveCloud.flatColor);
      const minV = cfg.liveCloud.minVal;
      const span = Math.max(1e-4, cfg.liveCloud.maxVal - minV);
      const mode = cfg.liveCloud.colorMode;
      const vec = new THREE.Vector3();

      // If decaySec == 0, show only the latest scan (reset ring head)
      if (cfg.liveCloud.decaySec <= 0) {
        ringHeadRef.current = 0;
        ringCountRef.current = 0;
      }

      const cap = Math.min(RING_CAP, Math.max(2000, cfg.liveCloud.maxPoints));
      let head = ringHeadRef.current % cap;
      let count = Math.min(ringCountRef.current, cap);

      for (let i = 0; i < pkt.count; i++) {
        const base = i * 4;
        vec.set(d[base], d[base + 1], d[base + 2]);
        if (useMat) vec.applyMatrix4(mat!);
        const o3 = head * 3;
        posArr[o3] = vec.x;
        posArr[o3 + 1] = vec.y;
        posArr[o3 + 2] = vec.z;

        if (mode === 'RGB8' && pkt.hasRgb) {
          const rgbInt = Math.round(d[base + 3]);
          colArr[o3] = ((rgbInt >> 16) & 255) / 255;
          colArr[o3 + 1] = ((rgbInt >> 8) & 255) / 255;
          colArr[o3 + 2] = (rgbInt & 255) / 255;
        } else if (mode === 'FlatColor') {
          colArr[o3] = flat[0];
          colArr[o3 + 1] = flat[1];
          colArr[o3 + 2] = flat[2];
        } else {
          const val = mode === 'AxisColorZ' || mode === 'RGB8' ? vec.z : d[base + 3];
          rvizRainbow((val - minV) / span, rgb);
          colArr[o3] = rgb[0];
          colArr[o3 + 1] = rgb[1];
          colArr[o3 + 2] = rgb[2];
        }

        head++;
        if (head >= cap) head = 0;
        if (count < cap) count++;
      }

      ringHeadRef.current = head;
      ringCountRef.current = count;

      const geo = ptsObj.geometry;
      (geo.getAttribute('position') as THREE.BufferAttribute).needsUpdate = true;
      (geo.getAttribute('color') as THREE.BufferAttribute).needsUpdate = true;
      geo.setDrawRange(0, count);
    };

    const clearLiveRing = () => {
      ringHeadRef.current = 0;
      ringCountRef.current = 0;
      const ptsObj = livePointsRef.current;
      if (ptsObj) {
        ptsObj.geometry.setDrawRange(0, 0);
      }
    };

    const rebuildPriorCloud = () => {
      const ptsObj = priorPointsRef.current;
      const pkt = lastPriorPktRef.current;
      if (!ptsObj || !pkt) return;
      const cfg = configRef.current;
      const mat = tfTreeRef.current.lookup(cfg.fixedFrame, pkt.frame_id);

      const posArr = new Float32Array(pkt.count * 3);
      const colArr = new Float32Array(pkt.count * 3);
      const rgb: [number, number, number] = [1, 1, 1];
      const flat = hexToRgb01(cfg.priorCloud.flatColor);
      const minV = cfg.priorCloud.minVal;
      const span = Math.max(1e-4, cfg.priorCloud.maxVal - minV);
      const mode = cfg.priorCloud.colorMode;
      const vec = new THREE.Vector3();

      for (let i = 0; i < pkt.count; i++) {
        const base = i * 4;
        vec.set(pkt.data[base], pkt.data[base + 1], pkt.data[base + 2]);
        if (mat) vec.applyMatrix4(mat);
        posArr[i * 3] = vec.x;
        posArr[i * 3 + 1] = vec.y;
        posArr[i * 3 + 2] = vec.z;

        if (mode === 'FlatColor') {
          colArr[i * 3] = flat[0];
          colArr[i * 3 + 1] = flat[1];
          colArr[i * 3 + 2] = flat[2];
        } else {
          const val = mode === 'AxisColorZ' ? vec.z : pkt.data[base + 3];
          rvizRainbow((val - minV) / span, rgb);
          colArr[i * 3] = rgb[0];
          colArr[i * 3 + 1] = rgb[1];
          colArr[i * 3 + 2] = rgb[2];
        }
      }

      const geo = ptsObj.geometry;
      geo.setAttribute('position', new THREE.BufferAttribute(posArr, 3));
      geo.setAttribute('color', new THREE.BufferAttribute(colArr, 3));
      geo.setDrawRange(0, pkt.count);
      geo.computeBoundingSphere();
    };

    const rebuildVisualSubMap = () => {
      const ptsObj = visualSubMapPointsRef.current;
      const pkt = lastVisualSubMapPktRef.current;
      if (!ptsObj || !pkt) return;
      const cfg = configRef.current;
      const mat = tfTreeRef.current.lookup(cfg.fixedFrame, pkt.frame_id);

      const posArr = new Float32Array(pkt.count * 3);
      const colArr = new Float32Array(pkt.count * 3);
      const flat = hexToRgb01(cfg.visualSubMap.color);
      const vec = new THREE.Vector3();

      for (let i = 0; i < pkt.count; i++) {
        const base = i * 4;
        vec.set(pkt.data[base], pkt.data[base + 1], pkt.data[base + 2]);
        if (mat) vec.applyMatrix4(mat);
        posArr[i * 3] = vec.x;
        posArr[i * 3 + 1] = vec.y;
        posArr[i * 3 + 2] = vec.z;
        colArr[i * 3] = flat[0];
        colArr[i * 3 + 1] = flat[1];
        colArr[i * 3 + 2] = flat[2];
      }

      const geo = ptsObj.geometry;
      geo.setAttribute('position', new THREE.BufferAttribute(posArr, 3));
      geo.setAttribute('color', new THREE.BufferAttribute(colArr, 3));
      geo.setDrawRange(0, pkt.count);
      geo.computeBoundingSphere();
    };

    const rebuildMapMesh = () => {
      const scene = sceneRef.current;
      const pkt = lastMapPktRef.current;
      if (!scene || !pkt) return;
      const cfg = configRef.current;

      if (mapMeshRef.current) {
        scene.remove(mapMeshRef.current);
        mapMeshRef.current.geometry.dispose();
        const m = mapMeshRef.current.material as THREE.MeshBasicMaterial;
        m.map?.dispose();
        m.dispose();
        mapMeshRef.current = null;
      }

      const rgba = new Uint8Array(pkt.width * pkt.height * 4);
      const alphaByte = Math.round(cfg.map.alpha * 255);
      for (let i = 0; i < pkt.width * pkt.height; i++) {
        const [r, g, b, a] = occupancyToRgba(pkt.data[i], alphaByte);
        rgba[i * 4] = r;
        rgba[i * 4 + 1] = g;
        rgba[i * 4 + 2] = b;
        rgba[i * 4 + 3] = a;
      }

      const tex = new THREE.DataTexture(rgba, pkt.width, pkt.height, THREE.RGBAFormat);
      tex.magFilter = THREE.NearestFilter;
      tex.minFilter = THREE.LinearFilter;
      tex.needsUpdate = true;

      const wWorld = pkt.width * pkt.resolution;
      const hWorld = pkt.height * pkt.resolution;
      const geo = new THREE.PlaneGeometry(wWorld, hWorld);
      // PlaneGeometry is centered at (0,0); shift so bottom-left is at origin (0,0)
      geo.translate(wWorld / 2, hWorld / 2, -0.01);

      const mat = new THREE.MeshBasicMaterial({
        map: tex,
        transparent: true,
        side: THREE.DoubleSide,
        depthWrite: false,
      });

      const mesh = new THREE.Mesh(geo, mat);
      const originMat = new THREE.Matrix4().compose(
        new THREE.Vector3(pkt.origin.x, pkt.origin.y, pkt.origin.z),
        new THREE.Quaternion(pkt.origin.qx, pkt.origin.qy, pkt.origin.qz, pkt.origin.qw),
        new THREE.Vector3(1, 1, 1)
      );
      const tfMat = tfTreeRef.current.lookup(cfg.fixedFrame, pkt.frame_id);
      const finalMat = tfMat ? tfMat.clone().multiply(originMat) : originMat;
      mesh.matrixAutoUpdate = false;
      mesh.matrix.copy(finalMat);
      mesh.visible = cfg.map.enabled;

      scene.add(mesh);
      mapMeshRef.current = mesh;
    };

    const updatePoseObject = (
      obj: THREE.Group | null,
      pkt: { frame_id: string; pose: OdomPacket['pose'] } | null,
      visible: boolean
    ) => {
      if (!obj) return;
      if (!pkt || !visible) {
        obj.visible = false;
        return;
      }
      const cfg = configRef.current;
      const poseMat = new THREE.Matrix4().compose(
        new THREE.Vector3(pkt.pose.x, pkt.pose.y, pkt.pose.z),
        new THREE.Quaternion(pkt.pose.qx, pkt.pose.qy, pkt.pose.qz, pkt.pose.qw).normalize(),
        new THREE.Vector3(1, 1, 1)
      );
      const tfMat = tfTreeRef.current.lookup(cfg.fixedFrame, pkt.frame_id);
      const finalMat = tfMat ? tfMat.clone().multiply(poseMat) : poseMat;
      obj.matrixAutoUpdate = false;
      obj.matrix.copy(finalMat);
      obj.visible = true;
    };

    const updatePathLine = (pkt: PathPacket) => {
      const scene = sceneRef.current;
      if (!scene) return;
      const cfg = configRef.current;

      let line = pathLinesRef.current.get(pkt.topic);
      const colorHex =
        pkt.topic === cfg.path.topic
          ? cfg.path.color
          : pkt.topic === cfg.globalPlan.topic
            ? cfg.globalPlan.color
            : cfg.localPlan.color;

      if (!line) {
        const geo = new THREE.BufferGeometry();
        const mat = new THREE.LineBasicMaterial({ color: new THREE.Color(colorHex), linewidth: 2 });
        line = new THREE.Line(geo, mat);
        scene.add(line);
        pathLinesRef.current.set(pkt.topic, line);
      }

      const tfMat = tfTreeRef.current.lookup(cfg.fixedFrame, pkt.frame_id);
      const arr = new Float32Array(pkt.points.length * 3);
      const vec = new THREE.Vector3();
      for (let i = 0; i < pkt.points.length; i++) {
        vec.set(pkt.points[i][0], pkt.points[i][1], pkt.points[i][2]);
        if (tfMat) vec.applyMatrix4(tfMat);
        arr[i * 3] = vec.x;
        arr[i * 3 + 1] = vec.y;
        arr[i * 3 + 2] = vec.z;
      }
      line.geometry.setAttribute('position', new THREE.BufferAttribute(arr, 3));
      line.geometry.computeBoundingSphere();
      (line.material as THREE.LineBasicMaterial).color.set(colorHex);

      const enabled =
        (pkt.topic === cfg.path.topic && cfg.path.enabled) ||
        (pkt.topic === cfg.globalPlan.topic && cfg.globalPlan.enabled) ||
        (pkt.topic === cfg.localPlan.topic && cfg.localPlan.enabled);
      line.visible = enabled && pkt.points.length > 1;
    };

    const updateVisionBlocks = () => {
      const group = visionGroupRef.current;
      const pkt = lastVisionRef.current;
      if (!group) return;
      while (group.children.length > 0) {
        const ch = group.children.pop()!;
        group.remove(ch);
      }
      const cfg = configRef.current;
      if (!pkt || !cfg.visionBlocks.enabled) {
        group.visible = false;
        return;
      }
      const tfMat = tfTreeRef.current.lookup(cfg.fixedFrame, pkt.frame_id);
      pkt.blocks.forEach((blk, blkIdx) => {
        const p4 = blk.pose_4d;
        if (!p4 || p4.x_m == null || p4.y_m == null || p4.z_m == null) return;
        const edge = Number(blk.edge_m ?? 0.35);
        const cid = Number(blk.class_id ?? 0);
        const state = String(blk.overall_pose_state ?? 'UNCLEAR_4D');
        const yaw = Number(p4.yaw_rad ?? 0);
        const color = VISION_CLASS_RGB[cid] ?? 0xcccccc;
        const alpha = state === 'CLEAR_4D' ? 0.78 : state === 'SINGLE_PLANE_4D' ? 0.45 : 0.25;

        const holder = new THREE.Group();
        const geo = new THREE.BoxGeometry(edge, edge, edge);
        const mat = new THREE.MeshStandardMaterial({
          color,
          transparent: true,
          opacity: alpha,
          roughness: 0.45,
        });
        const mesh = new THREE.Mesh(geo, mat);
        const edges = new THREE.LineSegments(
          new THREE.EdgesGeometry(geo),
          new THREE.LineBasicMaterial({ color: 0xffffff, transparent: true, opacity: 0.75 })
        );
        holder.add(mesh, edges);

        // Yaw orientation indicator arrow on top of cube
        const dirArrow = makePoseArrow('#ffffff', edge * 0.85);
        dirArrow.position.set(0, 0, edge * 0.52);
        holder.add(dirArrow);

        const localMat = new THREE.Matrix4().compose(
          new THREE.Vector3(p4.x_m, p4.y_m, p4.z_m),
          new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 0, 1), yaw),
          new THREE.Vector3(1, 1, 1)
        );
        const finalMat = tfMat ? tfMat.clone().multiply(localMat) : localMat;
        const worldCenter = new THREE.Vector3().setFromMatrixPosition(finalMat);
        mesh.userData = {
          blockIndex: blkIdx,
          worldCenter: { x: worldCenter.x, y: worldCenter.y, z: worldCenter.z },
        };
        holder.matrixAutoUpdate = false;
        holder.matrix.copy(finalMat);
        group.add(holder);
      });
      group.visible = true;
    };

    const updateTfVisuals = () => {
      const group = tfGroupRef.current;
      if (!group) return;
      const cfg = configRef.current;
      group.visible = cfg.tf.enabled;
      if (cfg.tf.enabled) {
        const frames = tfTreeRef.current.getFrames();
        for (const frame of frames) {
          const mat = tfTreeRef.current.lookup(cfg.fixedFrame, frame);
          let axes = tfMeshesRef.current.get(frame);
          if (!mat) {
            if (axes) axes.visible = false;
            continue;
          }
          if (!axes) {
            axes = makeTfAxes(cfg.tf.axisScale);
            axes.matrixAutoUpdate = false;
            group.add(axes);
            tfMeshesRef.current.set(frame, axes);
          }
          axes.matrix.copy(mat);
          axes.visible = true;
        }
      }

      // Sync 0.6m x 0.6m RobotFootprint to base_link TF (or odom fallback)
      const fp = footprintRef.current;
      if (fp) {
        if (!cfg.footprint.enabled) {
          fp.visible = false;
        } else {
          const baseMat = tfTreeRef.current.lookup(cfg.fixedFrame, 'base_link');
          if (baseMat) {
            fp.matrixAutoUpdate = false;
            fp.matrix.copy(baseMat);
            fp.visible = true;
          } else if (lastOdomRef.current) {
            updatePoseObject(fp, lastOdomRef.current, true);
          } else {
            fp.visible = false;
          }
        }
      }
    };

    // Imperative API for parent component
    useImperativeHandle(ref, () => ({
      pushPointCloud(pkt) {
        if (pkt.topic === configRef.current.priorCloud.topic) {
          lastPriorPktRef.current = pkt;
          rebuildPriorCloud();
        } else if (pkt.topic === configRef.current.visualSubMap.topic) {
          lastVisualSubMapPktRef.current = pkt;
          rebuildVisualSubMap();
        } else {
          appendLiveCloudToRing(pkt);
        }
      },
      pushMap(pkt) {
        lastMapPktRef.current = pkt;
        rebuildMapMesh();
      },
      pushOdom(pkt) {
        lastOdomRef.current = pkt;
        updatePoseObject(odomArrowRef.current, pkt, configRef.current.odom.enabled);
        updateTfVisuals();
      },
      pushPath(pkt) {
        lastPathsRef.current.set(pkt.topic, pkt);
        updatePathLine(pkt);
      },
      pushPose(pkt) {
        lastTargetRef.current = pkt;
        updatePoseObject(targetArrowRef.current, pkt, configRef.current.targetPose.enabled);
      },
      pushTF(items) {
        const prevCount = tfTreeRef.current.getFrames().length;
        tfTreeRef.current.update(items);
        const frames = tfTreeRef.current.getFrames();
        if (frames.length !== prevCount) {
          cbRef.current.onFramesDiscovered(frames);
        }
        updateTfVisuals();
      },
      pushVisionBlocks(pkt) {
        lastVisionRef.current = pkt;
        updateVisionBlocks();
      },
      clearLiveCloud() {
        clearLiveRing();
      },
      clearAll() {
        clearLiveRing();
        lastPriorPktRef.current = null;
        if (priorPointsRef.current) {
          priorPointsRef.current.geometry.setDrawRange(0, 0);
        }
        lastVisualSubMapPktRef.current = null;
        if (visualSubMapPointsRef.current) {
          visualSubMapPointsRef.current.geometry.setDrawRange(0, 0);
        }
        lastMapPktRef.current = null;
        if (mapMeshRef.current && sceneRef.current) {
          sceneRef.current.remove(mapMeshRef.current);
          mapMeshRef.current = null;
        }
        lastOdomRef.current = null;
        if (odomArrowRef.current) odomArrowRef.current.visible = false;
        if (footprintRef.current) footprintRef.current.visible = false;
        lastTargetRef.current = null;
        if (targetArrowRef.current) targetArrowRef.current.visible = false;
        lastVisionRef.current = null;
        updateVisionBlocks();
        lastPathsRef.current.clear();
        for (const line of pathLinesRef.current.values()) {
          line.visible = false;
        }
        tfTreeRef.current.clear();
        for (const axes of tfMeshesRef.current.values()) {
          axes.visible = false;
        }
      },
      resetView() {
        const cam = cameraRef.current;
        const ctrl = controlsRef.current;
        if (!cam || !ctrl) return;
        cam.position.set(-8, -8, 9);
        ctrl.target.set(0, 0, 0);
        ctrl.update();
      },
      setTopDownView() {
        const cam = cameraRef.current;
        const ctrl = controlsRef.current;
        if (!cam || !ctrl) return;
        const tx = ctrl.target.x;
        const ty = ctrl.target.y;
        cam.position.set(tx, ty - 0.01, 16);
        ctrl.target.set(tx, ty, 0);
        ctrl.update();
      },
      getAvailableFrames() {
        return tfTreeRef.current.getFrames();
      },
      getCameraOffsetInBase() {
        const mat = tfTreeRef.current.lookup('base_link', 'camera_color_optical_frame');
        if (!mat) return null;
        const pos = new THREE.Vector3().setFromMatrixPosition(mat);
        return { x: pos.x, y: pos.y };
      },
    }));

    // Initialize Three.js scene once
    useEffect(() => {
      const el = containerRef.current;
      if (!el) return;

      const scene = new THREE.Scene();
      scene.background = new THREE.Color(configRef.current.backgroundColor);
      sceneRef.current = scene;

      // ROS right-handed Z-up camera
      const camera = new THREE.PerspectiveCamera(
        50,
        el.clientWidth / Math.max(1, el.clientHeight),
        0.05,
        500
      );
      camera.up.set(0, 0, 1);
      camera.position.set(-8, -8, 9);
      cameraRef.current = camera;

      const renderer = new THREE.WebGLRenderer({ antialias: true, powerPreference: 'high-performance' });
      renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
      renderer.setSize(el.clientWidth, el.clientHeight);
      el.appendChild(renderer.domElement);

      const controls = new OrbitControls(camera, renderer.domElement);
      controls.enableDamping = true;
      controls.dampingFactor = 0.08;
      controls.screenSpacePanning = false;
      controls.maxDistance = 180;
      controls.target.set(0, 0, 0);
      controls.update();
      controlsRef.current = controls;

      // Lighting
      scene.add(new THREE.AmbientLight(0xffffff, 0.8));
      const dirLight = new THREE.DirectionalLight(0xffffff, 0.7);
      dirLight.position.set(10, 10, 20);
      scene.add(dirLight);

      // RViz2 Grid on XY plane (rotate GridHelper from XZ to XY)
      const grid = new THREE.GridHelper(
        configRef.current.grid.cellCount * configRef.current.grid.cellSize,
        configRef.current.grid.cellCount,
        configRef.current.grid.color,
        configRef.current.grid.color
      );
      grid.rotation.x = Math.PI / 2;
      (grid.material as THREE.Material).transparent = true;
      (grid.material as THREE.Material).opacity = 0.55;
      scene.add(grid);
      gridRef.current = grid;

      // Origin axes
      const originAxes = new THREE.AxesHelper(0.8);
      scene.add(originAxes);

      // TF group
      const tfGroup = new THREE.Group();
      scene.add(tfGroup);
      tfGroupRef.current = tfGroup;

      // PriorMapCloud Points
      const priorGeo = new THREE.BufferGeometry();
      const priorMat = new THREE.PointsMaterial({
        size: configRef.current.priorCloud.size,
        vertexColors: true,
        sizeAttenuation: true,
      });
      const priorPts = new THREE.Points(priorGeo, priorMat);
      priorPts.frustumCulled = false;
      scene.add(priorPts);
      priorPointsRef.current = priorPts;

      // LiveCloud Points (pre-allocated zero-GC ring buffer)
      const liveGeo = new THREE.BufferGeometry();
      const posAttr = new THREE.BufferAttribute(ringPosRef.current, 3);
      posAttr.setUsage(THREE.DynamicDrawUsage);
      const colAttr = new THREE.BufferAttribute(ringColRef.current, 3);
      colAttr.setUsage(THREE.DynamicDrawUsage);
      liveGeo.setAttribute('position', posAttr);
      liveGeo.setAttribute('color', colAttr);
      liveGeo.setDrawRange(0, 0);
      const liveMat = new THREE.PointsMaterial({
        size: configRef.current.liveCloud.size,
        vertexColors: true,
        sizeAttenuation: true,
      });
      const livePts = new THREE.Points(liveGeo, liveMat);
      livePts.frustumCulled = false;
      scene.add(livePts);
      livePointsRef.current = livePts;

      // FAST-LIVO2 Visual SubMap Points (/cloud_visual_sub_map_before)
      const visSubGeo = new THREE.BufferGeometry();
      const visSubMat = new THREE.PointsMaterial({
        size: configRef.current.visualSubMap.size,
        vertexColors: true,
        sizeAttenuation: true,
      });
      const visSubPts = new THREE.Points(visSubGeo, visSubMat);
      visSubPts.frustumCulled = false;
      scene.add(visSubPts);
      visualSubMapPointsRef.current = visSubPts;

      // Odometry arrow
      const odomArrow = makePoseArrow(
        configRef.current.odom.color,
        configRef.current.odom.arrowLength
      );
      odomArrow.visible = false;
      scene.add(odomArrow);
      odomArrowRef.current = odomArrow;

      // 0.6m x 0.6m Robot Footprint outline attached to base_link
      const fpGroup = new THREE.Group();
      const fpSize = configRef.current.footprint.size;
      const fpGeo = new THREE.EdgesGeometry(new THREE.BoxGeometry(fpSize, fpSize, 0.04));
      const fpLine = new THREE.LineSegments(
        fpGeo,
        new THREE.LineBasicMaterial({ color: new THREE.Color(configRef.current.footprint.color) })
      );
      const fpFill = new THREE.Mesh(
        new THREE.PlaneGeometry(fpSize, fpSize),
        new THREE.MeshBasicMaterial({
          color: new THREE.Color(configRef.current.footprint.color),
          transparent: true,
          opacity: 0.14,
          side: THREE.DoubleSide,
          depthWrite: false,
        })
      );
      fpGroup.add(fpLine, fpFill);
      fpGroup.visible = false;
      scene.add(fpGroup);
      footprintRef.current = fpGroup;

      // Vision 4D blocks group (/vision/blocks_4d)
      const visionGroup = new THREE.Group();
      scene.add(visionGroup);
      visionGroupRef.current = visionGroup;

      // Target pose arrow (/mcu_bridge/target_pose)
      const targetArrow = makePoseArrow(configRef.current.targetPose.color, 0.75);
      targetArrow.visible = false;
      scene.add(targetArrow);
      targetArrowRef.current = targetArrow;

      // Interactive drag arrow for 2D Nav Goal / 2D Pose Estimate
      const dragArrow = makePoseArrow('#00ff66', 1.1);
      dragArrow.visible = false;
      scene.add(dragArrow);
      dragArrowRef.current = dragArrow;

      // Raycasting on z = 0 ground plane
      const raycaster = new THREE.Raycaster();
      const groundPlane = new THREE.Plane(new THREE.Vector3(0, 0, 1), 0);
      const hitPt = new THREE.Vector3();

      const getGroundHit = (ev: MouseEvent): THREE.Vector3 | null => {
        const rect = renderer.domElement.getBoundingClientRect();
        const ndc = new THREE.Vector2(
          ((ev.clientX - rect.left) / rect.width) * 2 - 1,
          -((ev.clientY - rect.top) / rect.height) * 2 + 1
        );
        raycaster.setFromCamera(ndc, camera);
        return raycaster.ray.intersectPlane(groundPlane, hitPt) ? hitPt.clone() : null;
      };

      let draggingPose = false;
      let startPt: THREE.Vector3 | null = null;
      let currentYaw = 0;

      const onPointerDown = (ev: MouseEvent) => {
        if (ev.button !== 0) return;
        const mode = toolModeRef.current;
        if (mode === 'interact') return;

        if (mode === 'select_block') {
          const vGroup = visionGroupRef.current;
          if (!vGroup || !vGroup.visible) return;
          const rect = renderer.domElement.getBoundingClientRect();
          const ndc = new THREE.Vector2(
            ((ev.clientX - rect.left) / rect.width) * 2 - 1,
            -((ev.clientY - rect.top) / rect.height) * 2 + 1
          );
          raycaster.setFromCamera(ndc, camera);
          const hits = raycaster.intersectObjects(vGroup.children, true);
          for (const h of hits) {
            const ud = h.object.userData;
            if (ud && typeof ud.blockIndex === 'number' && ud.worldCenter) {
              cbRef.current.onBlockSelected(ud.blockIndex, ud.worldCenter);
              return;
            }
          }
          return;
        }

        const pt = getGroundHit(ev);
        if (!pt) return;
        draggingPose = true;
        startPt = pt;
        currentYaw = 0;
        controls.enabled = false;
        dragArrow.position.set(pt.x, pt.y, 0.05);
        dragArrow.rotation.set(0, 0, 0);
        // Pink/magenta for 2D Nav Goal, bright green for 2D Pose Estimate (RViz2 style)
        const c = mode === 'nav_goal' ? '#ff2a9d' : '#00ff66';
        dragArrow.traverse((child) => {
          if (child instanceof THREE.Mesh) {
            (child.material as THREE.MeshStandardMaterial).color.set(c);
          }
        });
        dragArrow.visible = true;
      };

      const onPointerMove = (ev: MouseEvent) => {
        const pt = getGroundHit(ev);
        cbRef.current.onCursorMove(pt ? { x: pt.x, y: pt.y } : null);
        if (!draggingPose || !startPt || !pt) return;
        const dx = pt.x - startPt.x;
        const dy = pt.y - startPt.y;
        if (Math.hypot(dx, dy) > 0.05) {
          currentYaw = Math.atan2(dy, dx);
          dragArrow.rotation.set(0, 0, currentYaw);
        }
      };

      const onPointerUp = () => {
        if (!draggingPose || !startPt) return;
        draggingPose = false;
        controls.enabled = true;
        dragArrow.visible = false;
        const mode = toolModeRef.current;
        if (mode === 'nav_goal') {
          cbRef.current.onGoalPose(startPt.x, startPt.y, currentYaw);
        } else if (mode === 'pose_estimate') {
          cbRef.current.onInitialPose(startPt.x, startPt.y, currentYaw);
        }
        startPt = null;
      };

      renderer.domElement.addEventListener('mousedown', onPointerDown);
      window.addEventListener('mousemove', onPointerMove);
      window.addEventListener('mouseup', onPointerUp);

      // Resize observer
      const ro = new ResizeObserver(() => {
        if (!el) return;
        const w = el.clientWidth;
        const h = Math.max(1, el.clientHeight);
        camera.aspect = w / h;
        camera.updateProjectionMatrix();
        renderer.setSize(w, h);
      });
      ro.observe(el);

      // Render loop
      let rafId = 0;
      let frameCount = 0;
      let lastFpsTime = performance.now();

      const animate = () => {
        rafId = requestAnimationFrame(animate);
        controls.update();
        renderer.render(scene, camera);
        frameCount++;
        const now = performance.now();
        if (now - lastFpsTime >= 600) {
          const fps = Math.round((frameCount * 1000) / (now - lastFpsTime));
          cbRef.current.onFpsUpdate(fps);
          frameCount = 0;
          lastFpsTime = now;
        }
      };
      animate();

      return () => {
        cancelAnimationFrame(rafId);
        ro.disconnect();
        renderer.domElement.removeEventListener('mousedown', onPointerDown);
        window.removeEventListener('mousemove', onPointerMove);
        window.removeEventListener('mouseup', onPointerUp);
        controls.dispose();
        renderer.dispose();
        if (renderer.domElement.parentNode === el) {
          el.removeChild(renderer.domElement);
        }
      };
    }, []);

    // React to DisplayConfig changes without tearing down WebGL
    useEffect(() => {
      if (sceneRef.current) {
        sceneRef.current.background = new THREE.Color(config.backgroundColor);
      }
      if (gridRef.current && sceneRef.current) {
        sceneRef.current.remove(gridRef.current);
        gridRef.current.geometry.dispose();
        const grid = new THREE.GridHelper(
          config.grid.cellCount * config.grid.cellSize,
          config.grid.cellCount,
          config.grid.color,
          config.grid.color
        );
        grid.rotation.x = Math.PI / 2;
        (grid.material as THREE.Material).transparent = true;
        (grid.material as THREE.Material).opacity = 0.55;
        grid.visible = config.grid.enabled;
        sceneRef.current.add(grid);
        gridRef.current = grid;
      }
      if (priorPointsRef.current) {
        priorPointsRef.current.visible = config.priorCloud.enabled;
        (priorPointsRef.current.material as THREE.PointsMaterial).size = config.priorCloud.size;
        rebuildPriorCloud();
      }
      if (livePointsRef.current) {
        livePointsRef.current.visible = config.liveCloud.enabled;
        (livePointsRef.current.material as THREE.PointsMaterial).size = config.liveCloud.size;
      }
      if (visualSubMapPointsRef.current) {
        visualSubMapPointsRef.current.visible = config.visualSubMap.enabled;
        (visualSubMapPointsRef.current.material as THREE.PointsMaterial).size =
          config.visualSubMap.size;
        rebuildVisualSubMap();
      }
      if (mapMeshRef.current) {
        rebuildMapMesh();
      }
      updatePoseObject(odomArrowRef.current, lastOdomRef.current, config.odom.enabled);
      updatePoseObject(targetArrowRef.current, lastTargetRef.current, config.targetPose.enabled);
      updateVisionBlocks();
      for (const pkt of lastPathsRef.current.values()) {
        updatePathLine(pkt);
      }
      updateTfVisuals();
    }, [config]);

    const cursorClass =
      toolMode === 'interact' ? 'cursor-grab' : 'cursor-crosshair';

    return <div ref={containerRef} className={`rviz-viewport ${cursorClass}`} />;
  }
);
