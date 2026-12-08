import type { Vec2 } from "./robotState";

export type Side = "front" | "left" | "right" | "rear";
/** Obstacle-alert distance in metres; slightly above web_node.py's 0.30 m front stop so the warning comes first. */
export const ALERT_M = 0.35;

/** Nearest LiDAR return per side, metres. pts are robot-relative mm [x forward, y left]. */
export function nearestBySide(pts: Vec2[]): Record<Side, number | null> {
  const out: Record<Side, number | null> = { front: null, left: null, right: null, rear: null };
  for (const [x, y] of pts) {
    const d = Math.hypot(x, y) / 1000;
    if (!(d > 0.01)) continue;
    const a = (Math.atan2(y, x) * 180) / Math.PI;
    const s: Side = Math.abs(a) <= 45 ? "front" : a > 45 && a < 135 ? "left" : a < -45 && a > -135 ? "right" : "rear";
    if (out[s] === null || d < (out[s] as number)) out[s] = d;
  }
  return out;
}

/** Robot-frame angle of each side's centre, radians. */
export const SIDE_ANGLE: Record<Side, number> = { front: 0, left: Math.PI / 2, rear: Math.PI, right: -Math.PI / 2 };

/** Compass bearing in degrees (0 = map +y "north", clockwise) from map-frame heading in radians. */
export const bearingDeg = (headingRadians: number) => (((90 - (headingRadians * 180) / Math.PI) % 360) + 360) % 360;
