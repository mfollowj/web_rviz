import * as THREE from 'three';
import { TFItem } from './types';

interface Edge {
  to: string;
  matrix: THREE.Matrix4; // transforms point from `to` into `from` (i.e. T_from_to)
}

/**
 * Lightweight ROS TF tree supporting arbitrary chains and inverse lookups.
 */
export class TFTree {
  private edges = new Map<string, Map<string, THREE.Matrix4>>();
  private frames = new Set<string>();

  update(items: TFItem[]): void {
    for (const t of items) {
      const parent = t.parent.replace(/^\/+/, '');
      const child = t.child.replace(/^\/+/, '');
      if (!parent || !child || parent === child) continue;

      const mat = new THREE.Matrix4();
      const pos = new THREE.Vector3(t.x, t.y, t.z);
      const quat = new THREE.Quaternion(t.qx, t.qy, t.qz, t.qw).normalize();
      mat.compose(pos, quat, new THREE.Vector3(1, 1, 1));

      const inv = mat.clone().invert();

      this.setEdge(parent, child, mat);
      this.setEdge(child, parent, inv);
      this.frames.add(parent);
      this.frames.add(child);
    }
  }

  private setEdge(from: string, to: string, mat: THREE.Matrix4): void {
    let neighbors = this.edges.get(from);
    if (!neighbors) {
      neighbors = new Map<string, THREE.Matrix4>();
      this.edges.set(from, neighbors);
    }
    neighbors.set(to, mat);
  }

  getFrames(): string[] {
    return Array.from(this.frames).sort();
  }

  clear(): void {
    this.edges.clear();
    this.frames.clear();
  }

  /**
   * Returns 4x4 matrix T_target_source such that p_target = T_target_source * p_source.
   * Returns identity if source === target, or null if disconnected.
   */
  lookup(targetFrame: string, sourceFrame: string): THREE.Matrix4 | null {
    const target = targetFrame.replace(/^\/+/, '');
    const source = sourceFrame.replace(/^\/+/, '');
    if (!target || !source || target === source) {
      return new THREE.Matrix4();
    }
    if (!this.edges.has(target)) return null;

    // BFS from target -> source multiplying T_target_curr * T_curr_next
    const visited = new Set<string>([target]);
    const queue: Edge[] = [{ to: target, matrix: new THREE.Matrix4() }];

    while (queue.length > 0) {
      const curr = queue.shift()!;
      const neighbors = this.edges.get(curr.to);
      if (!neighbors) continue;

      for (const [nextFrame, stepMat] of neighbors.entries()) {
        if (visited.has(nextFrame)) continue;
        const combined = curr.matrix.clone().multiply(stepMat);
        if (nextFrame === source) {
          return combined;
        }
        visited.add(nextFrame);
        queue.push({ to: nextFrame, matrix: combined });
      }
    }
    return null;
  }
}
