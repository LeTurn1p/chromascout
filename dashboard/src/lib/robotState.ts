/**
 * Defensive parser for /api/state. Every field is optional: anything the robot
 * did not send stays null so the UI shows "—" instead of inventing values.
 */
export interface MapMeta {
  ver: number;
  width: number;
  height: number;
  res: number;
  ox: number;
  oy: number;
}
export type Vec2 = [number, number];

export interface RobotState {
  mode: string | null;
  speed: number | null;
  pose: { x: number; y: number; heading: number } | null;
  /** LiDAR points, robot-relative, millimetres [x forward, y left]. */
  pts: Vec2[];
  /** Trail in map frame, metres. */
  trail: Vec2[];
  start: Vec2 | null;
  home: Vec2 | null;
  mapMeta: MapMeta | null;
  lidarOk: boolean | null;
  odomOk: boolean | null;
  battery: number | null;
  currentMap: string | null;
  recognizedMap: string | null;
  fitScore: number | null;
  maps: string[];
  busy: boolean;
  status: string | null;
  msg: string | null;
  blocked: boolean | null;
  pausing: boolean | null;
  front: number | null;
  homeDist: number | null;
  /** Click-to-go target (map frame, metres) while mode is goto. */
  goal: Vec2 | null;
  /** Object waypoints found by the camera (map frame, metres). */
  objects: Vec2[];
  scanHz: number | null;
  action: string | null;
  /** Gyro attitude in degrees, only if the robot reports it. */
  attitude: { roll: number; pitch: number } | null;
  /** Accelerometer (m/s² or g, robot frame), only if the robot reports it. */
  accel: { x: number; y: number; z: number } | null;
  /** True when attitude or accelerometer say the rover is upside down; null when unknown. */
  flipped: boolean | null;
  raw: Record<string, unknown>;
}

const num = (v: unknown): number | null =>
  typeof v === "number" && Number.isFinite(v)
    ? v
    : typeof v === "string" && v.trim() !== "" && Number.isFinite(+v)
      ? +v
      : null;
const str = (v: unknown): string | null => (typeof v === "string" && v.length ? v : null);
const bool = (v: unknown): boolean | null => (typeof v === "boolean" ? v : typeof v === "number" ? v !== 0 : null);
const pick = (o: Record<string, unknown>, ...keys: string[]) => {
  for (const k of keys) if (o[k] !== undefined && o[k] !== null) return o[k];
  return undefined;
};

export function toVec(p: unknown): Vec2 | null {
  if (Array.isArray(p) && p.length >= 2) {
    const x = num(p[0]),
      y = num(p[1]);
    return x === null || y === null ? null : [x, y];
  }
  if (p && typeof p === "object") {
    const o = p as Record<string, unknown>;
    const x = num(o.x),
      y = num(o.y);
    return x === null || y === null ? null : [x, y];
  }
  return null;
}
const vecs = (v: unknown): Vec2[] => (Array.isArray(v) ? (v.map(toVec).filter(Boolean) as Vec2[]) : []);

export function parseState(raw: Record<string, unknown>): RobotState {
  const poseRaw = pick(raw, "pose");
  let pose: RobotState["pose"] = null;
  if (Array.isArray(poseRaw) && poseRaw.length >= 3) {
    const [x, y, h] = poseRaw.map(num);
    if (x !== null && y !== null && h !== null) pose = { x, y, heading: h };
  } else if (poseRaw && typeof poseRaw === "object") {
    const o = poseRaw as Record<string, unknown>;
    const x = num(o.x),
      y = num(o.y),
      h = num(pick(o, "heading", "theta", "yaw"));
    if (x !== null && y !== null && h !== null) pose = { x, y, heading: h };
  }
  const mm = pick(raw, "map_meta") as Record<string, unknown> | undefined;
  let mapMeta: MapMeta | null = null;
  if (mm && typeof mm === "object") {
    const m = {
      ver: num(mm.ver),
      width: num(mm.width),
      height: num(mm.height),
      res: num(mm.res),
      ox: num(mm.ox),
      oy: num(mm.oy),
    };
    if (Object.values(m).every((v) => v !== null) && m.width! > 0 && m.height! > 0 && m.res! > 0)
      mapMeta = m as MapMeta;
  }
  // web_node.py nests map manager info under "map": {status, current, recognized:{name,score}, maps, busy}
  const mi = (raw.map && typeof raw.map === "object" && !Array.isArray(raw.map) ? raw.map : {}) as Record<
    string,
    unknown
  >;
  const rec = pick(mi, "recognized") ?? pick(raw, "recognized", "recognized_map");
  const recObj = rec && typeof rec === "object" && !Array.isArray(rec) ? (rec as Record<string, unknown>) : null;
  const mapsRaw = pick(mi, "maps") ?? pick(raw, "maps", "saved_maps");
  const attitude = parseAttitude(raw);
  const accel = parseAccel(raw);
  return {
    mode: str(pick(raw, "mode")),
    speed: num(pick(raw, "speed")),
    pose,
    pts: vecs(pick(raw, "pts", "lidar")),
    trail: vecs(pick(raw, "trail_map")),
    start: toVec(pick(raw, "start", "start_map")),
    home: toVec(pick(raw, "home")),
    mapMeta,
    lidarOk: bool(pick(raw, "lidar_ok", "lidar")),
    odomOk: bool(pick(raw, "odom_ok", "odom")),
    battery: num(pick(raw, "volt", "battery", "voltage")),
    currentMap: str(pick(mi, "current") ?? pick(raw, "map_name", "current_map")),
    recognizedMap: recObj ? str(recObj.name) : str(rec),
    fitScore: num(recObj ? pick(recObj, "score", "fit") : pick(raw, "fit_score", "fit", "score")),
    maps: Array.isArray(mapsRaw) ? mapsRaw.filter((m): m is string => typeof m === "string") : [],
    busy: bool(pick(mi, "busy") ?? pick(raw, "busy")) ?? false,
    status: str(pick(mi, "status") ?? pick(raw, "status")),
    msg: str(pick(raw, "msg")),
    blocked: bool(pick(raw, "blocked")),
    pausing: bool(pick(raw, "pausing")),
    front: num(pick(raw, "front")),
    homeDist: num(pick(raw, "home_dist")),
    goal: toVec(pick(raw, "goal")),
    objects: Array.isArray(raw.objects)
      ? (raw.objects as unknown[]).map(toVec).filter((v): v is Vec2 => v !== null)
      : [],
    scanHz: num(pick(raw, "scan_hz")),
    action: str(pick(raw, "action")),
    attitude,
    accel,
    flipped: computeFlipped(attitude, accel),
    raw,
  };
}

function parseAttitude(raw: Record<string, unknown>): RobotState["attitude"] {
  const src = pick(raw, "imu", "gyro", "attitude");
  const o = src && typeof src === "object" && !Array.isArray(src) ? (src as Record<string, unknown>) : raw;
  const roll = num(o.roll),
    pitch = num(o.pitch);
  return roll === null || pitch === null ? null : { roll, pitch };
}

function parseAccel(raw: Record<string, unknown>): RobotState["accel"] {
  const src = pick(raw, "imu", "gyro", "accel", "accelerometer");
  const o = src && typeof src === "object" && !Array.isArray(src) ? (src as Record<string, unknown>) : raw;
  const v = pick(o, "accel", "acceleration", "linear_acceleration");
  if (Array.isArray(v) && v.length >= 3) {
    const [x, y, z] = v.map(num);
    if (x !== null && y !== null && z !== null) return { x, y, z };
  } else if (v && typeof v === "object") {
    const a = v as Record<string, unknown>;
    const x = num(a.x),
      y = num(a.y),
      z = num(a.z);
    if (x !== null && y !== null && z !== null) return { x, y, z };
  }
  const x = num(pick(o, "ax", "accel_x")),
    y = num(pick(o, "ay", "accel_y")),
    z = num(pick(o, "az", "accel_z"));
  return x === null || y === null || z === null ? null : { x, y, z };
}

/**
 * Flip detection from real IMU data only. Attitude past ±90° means upside down;
 * otherwise the gravity vector's z component points "up" through the floor when flipped.
 * Returns null when there is no usable signal (no data, free fall, noise).
 */
export function computeFlipped(att: RobotState["attitude"], accel: RobotState["accel"]): boolean | null {
  if (att) return Math.abs(att.roll) > 90 || Math.abs(att.pitch) > 90;
  if (accel) {
    const mag = Math.hypot(accel.x, accel.y, accel.z);
    const nearGravity = (mag > 4 && mag < 20) || (mag > 0.4 && mag < 2.5); // m/s² or g units
    return nearGravity ? accel.z < -0.45 * mag : null;
  }
  return null;
}
