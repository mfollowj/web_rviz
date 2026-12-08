/**
 * RViz2-style Rainbow colormap (normalized t in [0, 1]).
 * Matches RViz2 PointCloud2 AxisColor / Intensity Rainbow:
 * 0.0 -> Red/Violet depending on invert; here standard RViz2 Rainbow (Blue -> Cyan -> Green -> Yellow -> Red).
 */
export function rvizRainbow(t: number, out: [number, number, number]): void {
  const v = Math.max(0, Math.min(1, t));
  const h = (1.0 - v) * 240.0; // 240 (blue) -> 0 (red)
  const c = 1.0;
  const x = 1.0 - Math.abs(((h / 60.0) % 2) - 1.0);
  let r = 0;
  let g = 0;
  let b = 0;
  if (h < 60) {
    r = c;
    g = x;
  } else if (h < 120) {
    r = x;
    g = c;
  } else if (h < 180) {
    g = c;
    b = x;
  } else if (h < 240) {
    g = x;
    b = c;
  } else {
    r = x;
    b = c;
  }
  out[0] = r;
  out[1] = g;
  out[2] = b;
}

export function hexToRgb01(hex: string): [number, number, number] {
  const clean = hex.replace('#', '');
  const num = parseInt(clean.length === 3 ? clean.replace(/(.)/g, '$1$1') : clean, 16);
  if (Number.isNaN(num)) return [1, 1, 1];
  return [((num >> 16) & 255) / 255, ((num >> 8) & 255) / 255, (num & 255) / 255];
}

/**
 * RViz2 standard OccupancyGrid color scheme:
 * -1 (unknown): muted teal-gray (#46585c)
 *  0 (free):    light gray (#dcdcdc)
 * 100 (occ):    black (#000000)
 */
export function occupancyToRgba(val: number, alphaByte: number): [number, number, number, number] {
  if (val < 0) {
    return [70, 88, 92, Math.round(alphaByte * 0.65)];
  }
  const clamped = Math.max(0, Math.min(100, val));
  if (clamped >= 65) {
    return [18, 18, 18, alphaByte];
  }
  const gray = Math.round(220 - (clamped / 100) * 200);
  return [gray, gray, gray, alphaByte];
}
