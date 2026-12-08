/**
 * Map-frame geometry. World frame is metres, y-up (ROS map convention).
 * web_node.py grid_png(): /api/map.png row 0 = BOTTOM of the map (y = oy),
 * exactly as in the OccupancyGrid message — the image is NOT flipped.
 */
import type { MapMeta, Vec2 } from "./robotState";

export const pixelToWorld = (m: MapMeta, col: number, row: number): Vec2 => [m.ox + col * m.res, m.oy + row * m.res];
export const worldToPixel = (m: MapMeta, x: number, y: number): Vec2 => [(x - m.ox) / m.res, (y - m.oy) / m.res];

/** Heading is expected in radians; values clearly outside ±2π are treated as degrees. */
export const headingRad = (h: number) => (Math.abs(h) > 2 * Math.PI + 0.01 ? (h * Math.PI) / 180 : h);

/** Robot-relative LiDAR point (mm, x forward, y left) -> map frame metres. */
export function lidarToMap(pose: { x: number; y: number; heading: number }, p: Vec2): Vec2 {
  const th = headingRad(pose.heading);
  const lx = p[0] / 1000,
    ly = p[1] / 1000;
  const c = Math.cos(th),
    s = Math.sin(th);
  return [pose.x + c * lx - s * ly, pose.y + s * lx + c * ly];
}

export interface View {
  cx: number;
  cy: number;
  scale: number;
  rot: number;
} // scale = px per metre

export function worldToScreen(v: View, w: number, h: number, x: number, y: number): Vec2 {
  const dx = (x - v.cx) * v.scale,
    dy = (y - v.cy) * v.scale;
  const c = Math.cos(v.rot),
    s = Math.sin(v.rot);
  return [w / 2 + c * dx - s * dy, h / 2 - (s * dx + c * dy)];
}
export function screenToWorld(v: View, w: number, h: number, sx: number, sy: number): Vec2 {
  const dx = sx - w / 2,
    dy = -(sy - h / 2);
  const c = Math.cos(-v.rot),
    s = Math.sin(-v.rot);
  return [v.cx + (c * dx - s * dy) / v.scale, v.cy + (s * dx + c * dy) / v.scale];
}
export function fitView(m: MapMeta, w: number, h: number, rot = 0): View {
  const mw = m.width * m.res,
    mh = m.height * m.res;
  const scale = Math.max(1, Math.min(w / mw, h / mh) * 0.92);
  return { cx: m.ox + mw / 2, cy: m.oy + mh / 2, scale, rot };
}
/** Zoom keeping world point under (sx,sy) fixed. */
export function zoomAt(
  v: View,
  w: number,
  h: number,
  sx: number,
  sy: number,
  factor: number,
  min = 2,
  max = 2000,
): View {
  const scale = Math.min(max, Math.max(min, v.scale * factor));
  const [wx, wy] = screenToWorld(v, w, h, sx, sy);
  const nv = { ...v, scale };
  const [ax, ay] = screenToWorld(nv, w, h, sx, sy);
  return { ...nv, cx: nv.cx + (wx - ax), cy: nv.cy + (wy - ay) };
}
/** Grid step in metres giving >= minPx spacing. */
export function gridStep(scale: number, minPx = 48) {
  for (const s of [0.1, 0.25, 0.5, 1, 2, 5, 10, 20, 50]) if (s * scale >= minPx) return s;
  return 100;
}
