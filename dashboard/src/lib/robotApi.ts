/**
 * ChromaScout robot API client. Mirrors the robot's HTTP contract only:
 *   web_node.py:  GET  /api/state, /api/map.png, /api/snapshot.jpg
 *                 POST /api/cmd {action}, /api/mode {mode}, /api/map {action,name}, /api/speed {speed},
 *                      /api/goal {x,y} | {cancel}
 *   robot_hub.py: GET  /hub/status   POST /hub/start, /hub/stop   (robot power, always reachable)
 * No telemetry is ever synthesised here — callers only see what the robot returned.
 */
export type DriveAction = "forward" | "backward" | "left" | "right" | "stop";
export type RobotMode = "manual" | "auto" | "find" | "home" | "sethome" | "goto";
export type MapAction = "save" | "load" | "recognize" | "new";

export const SPEED_MIN = 0.03;
export const SPEED_MAX = 0.25;
export const clampSpeed = (v: number) =>
  Math.round(Math.min(SPEED_MAX, Math.max(SPEED_MIN, Number.isFinite(v) ? v : SPEED_MIN)) * 1000) / 1000;

const URL_KEY = "chromascout.robotUrl";
export const getBaseUrl = () => {
  try {
    return (localStorage.getItem(URL_KEY) ?? "").trim().replace(/\/+$/, "");
  } catch {
    return "";
  }
};
export const setBaseUrl = (u: string) => {
  try {
    localStorage.setItem(URL_KEY, u.trim().replace(/\/+$/, ""));
  } catch {
    /* ignore */
  }
};
// Camera is NOT part of web_node.py: camera_stream.py serves MJPEG on port 8080 of the robot.
// Until the operator sets an address, the robot's own camera is used; an empty address = no camera.
const CAM_KEY = "chromascout.cameraUrl";
const CAMERA_PORT = 8080;
export const defaultCameraUrl = (base = getBaseUrl()) => {
  try {
    const u = new URL(base || window.location.href);
    return u.hostname ? `${u.protocol}//${u.hostname}:${CAMERA_PORT}/stream.mjpg` : "";
  } catch {
    return "";
  }
};
export const getCameraUrl = () => {
  try {
    const v = localStorage.getItem(CAM_KEY);
    return v === null ? defaultCameraUrl() : v.trim();
  } catch {
    return defaultCameraUrl();
  }
};
export const setCameraUrl = (u: string) => {
  try {
    localStorage.setItem(CAM_KEY, u.trim());
  } catch {
    /* ignore */
  }
};
export const apiUrl = (path: string, base = getBaseUrl()) => `${base}${path}`;

export class ApiError extends Error {
  constructor(
    message: string,
    public status?: number,
  ) {
    super(message);
  }
}

async function request<T>(path: string, init: RequestInit = {}, timeoutMs = 2000): Promise<T> {
  const ctrl = new AbortController();
  const t = setTimeout(() => ctrl.abort(), timeoutMs);
  try {
    const url = /^https?:\/\//.test(path) ? path : apiUrl(path); // full URL = another server (the camera)
    const res = await fetch(url, { cache: "no-store", ...init, signal: ctrl.signal });
    const text = await res.text();
    let body: unknown;
    try {
      body = text ? JSON.parse(text) : {};
    } catch {
      throw new ApiError("Robot did not answer with JSON (is the robot URL correct?)", res.status);
    }
    if (!res.ok) {
      const msg = (body as { error?: string; msg?: string })?.error ?? (body as { msg?: string })?.msg;
      throw new ApiError(msg || `HTTP ${res.status}`, res.status);
    }
    return body as T;
  } catch (e) {
    if (e instanceof ApiError) throw e;
    if ((e as Error).name === "AbortError") throw new ApiError("Request timed out");
    throw new ApiError("Robot unreachable (network or CORS)");
  } finally {
    clearTimeout(t);
  }
}

const post = <T = Record<string, unknown>>(path: string, body: unknown, timeoutMs?: number) =>
  // No Content-Type header: web_node.py reads the raw JSON body, and a plain POST avoids a CORS preflight it cannot answer.
  request<T>(path, { method: "POST", body: JSON.stringify(body) }, timeoutMs);

/** camera_stream.py base address, from the camera stream URL (".../stream.mjpg" removed). */
export const cameraBase = (cam = getCameraUrl()) => cam.replace(/\/stream\.mjpg.*$/, "").replace(/\/+$/, "");

/** taught: only in the answer to teachSave - the saved (cleaned) name, or null if nothing was saved. */
export type TargetInfo = { targets: string[]; active: string | null; teach_mode: boolean; taught?: string | null };

/** Taught objects on camera_stream.py: teach one, pick which one "find" searches for. */
export const cameraApi = {
  targets: () => request<TargetInfo>(`${cameraBase()}/targets`, {}, 1500),
  teachStart: () => post<TargetInfo>(`${cameraBase()}/teach/start`, {}),
  teachSave: (name: string) => post<TargetInfo>(`${cameraBase()}/teach/save`, { name }, 4000),
  teachCancel: () => post<TargetInfo>(`${cameraBase()}/teach/cancel`, {}),
  select: (name: string | null) => post<TargetInfo>(`${cameraBase()}/target/select`, { name }),
  remove: (name: string) => post<TargetInfo>(`${cameraBase()}/target/delete`, { name }),
};

export type HubState = "running" | "starting" | "stopping" | "stopped";
export type HubStatus = { state: HubState; message: string; error: boolean };

export const robotApi = {
  state: () => request<Record<string, unknown>>("/api/state", {}, 1500),
  cmd: (action: DriveAction) => post("/api/cmd", { action }, 1000),
  mode: (mode: RobotMode) => post("/api/mode", { mode }),
  map: (action: MapAction, name = "") => post("/api/map", { action, name }, 15000),
  speed: (speed: number) => post("/api/speed", { speed: clampSpeed(speed) }),
  /** Click-to-go: drive to a map-frame point along a planned route. */
  goal: (x: number, y: number) => post("/api/goal", { x, y }),
  cancelGoal: () => post("/api/goal", { cancel: true }),
  snapshotUrl: () => apiUrl(`/api/snapshot.jpg?t=${Date.now()}`),
  mapPngUrl: (ver: number | string) => apiUrl(`/api/map.png?v=${encodeURIComponent(String(ver))}&t=${Date.now()}`),
  hubStatus: () => request<HubStatus>("/hub/status", {}, 1500),
  hubStart: () => post("/hub/start", {}),
  hubStop: () => post("/hub/stop", {}),
};
