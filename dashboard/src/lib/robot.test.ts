import { describe, it, expect } from "vitest";
import { clampSpeed } from "./robotApi";
import { lidarToMap, pixelToWorld, worldToPixel, worldToScreen, screenToWorld, zoomAt } from "./mapGeometry";
import { parseState } from "./robotState";

const meta = { ver: 1, width: 200, height: 100, res: 0.05, ox: -5, oy: -2.5 };

describe("speed limits", () => {
  it("clamps to 0.03–0.25 m/s", () => {
    expect(clampSpeed(0.5)).toBe(0.25);
    expect(clampSpeed(0)).toBe(0.03);
    expect(clampSpeed(0.12)).toBe(0.12);
  });
});

describe("map geometry", () => {
  it("map origin is bottom-left pixel corner", () => {
    // web_node.py: PNG row 0 = bottom of the map
    expect(pixelToWorld(meta, 0, 0)).toEqual([-5, -2.5]);
    expect(worldToPixel(meta, -5, 2.5)).toEqual([0, 100]);
  });
  it("lidar mm robot-relative rotates by heading", () => {
    const [x, y] = lidarToMap({ x: 1, y: 2, heading: Math.PI / 2 }, [1000, 0]);
    expect(x).toBeCloseTo(1);
    expect(y).toBeCloseTo(3);
  });
  it("screen<->world round trips with rotation", () => {
    const v = { cx: 1, cy: 2, scale: 40, rot: 0.7 };
    const [sx, sy] = worldToScreen(v, 800, 600, 3, -1);
    const [x, y] = screenToWorld(v, 800, 600, sx, sy);
    expect(x).toBeCloseTo(3);
    expect(y).toBeCloseTo(-1);
  });
  it("zoom keeps the cursor point fixed", () => {
    const v = { cx: 0, cy: 0, scale: 40, rot: 0.3 };
    const before = screenToWorld(v, 800, 600, 100, 50);
    const after = screenToWorld(zoomAt(v, 800, 600, 100, 50, 2), 800, 600, 100, 50);
    expect(after[0]).toBeCloseTo(before[0]);
    expect(after[1]).toBeCloseTo(before[1]);
  });
});

describe("state parsing", () => {
  it("never invents missing telemetry", () => {
    const s = parseState({});
    expect(s.pose).toBeNull();
    expect(s.mapMeta).toBeNull();
    expect(s.pts).toEqual([]);
    expect(s.battery).toBeNull();
  });
  it("reads pose array and map_meta", () => {
    const s = parseState({
      pose: [1, 2, 0.5],
      map_meta: meta,
      trail_map: [
        [0, 0],
        [1, 1],
      ],
    });
    expect(s.pose).toEqual({ x: 1, y: 2, heading: 0.5 });
    expect(s.mapMeta?.res).toBe(0.05);
    expect(s.trail.length).toBe(2);
  });
});

import { classify } from "./mapPalette";
describe("map occupancy classes", () => {
  it("maps web_node.py palette to classes", () => {
    expect(classify(0, 0, 0, 0)).toBe("unknown");
    expect(classify(24, 29, 38)).toBe("free");
    expect(classify(60, 255, 120)).toBe("occupied");
    expect(classify(34, 110, 62)).toBe("uncertain");
  });
  it("reads web_node.py nested map info and volt", () => {
    const s = parseState({
      volt: 11.8,
      map: { current: "lab", recognized: { name: "lab", score: 0.8 }, maps: ["lab"], busy: true, status: "ok" },
    });
    expect(s.battery).toBe(11.8);
    expect(s.currentMap).toBe("lab");
    expect(s.fitScore).toBe(0.8);
    expect(s.maps).toEqual(["lab"]);
    expect(s.busy).toBe(true);
    expect(s.status).toBe("ok");
  });
});

describe("gyro attitude", () => {
  it("reads nested imu roll/pitch", () => {
    expect(parseState({ imu: { roll: 3, pitch: -2 } }).attitude).toEqual({ roll: 3, pitch: -2 });
  });
  it("stays null when gyro is missing", () => {
    expect(parseState({}).attitude).toBeNull();
  });
});

describe("flip detection", () => {
  it("flags attitude past ±90° as flipped", () => {
    expect(parseState({ imu: { roll: 120, pitch: 0 } }).flipped).toBe(true);
    expect(parseState({ imu: { roll: 0, pitch: -100 } }).flipped).toBe(true);
  });
  it("treats small tilt as upright", () => {
    expect(parseState({ imu: { roll: 10, pitch: -5 } }).flipped).toBe(false);
  });
  it("reads accelerometer gravity upside down (m/s² and g)", () => {
    expect(parseState({ imu: { accel: [0, 0, -9.8] } }).flipped).toBe(true);
    expect(parseState({ imu: { accel: [0, 0, 9.8] } }).flipped).toBe(false);
    expect(parseState({ imu: { ax: 0, ay: 0, az: -1 } }).flipped).toBe(true);
  });
  it("stays unknown without usable signal", () => {
    expect(parseState({}).flipped).toBeNull();
    expect(parseState({ imu: { accel: [0, 0, 0] } }).flipped).toBeNull(); // free fall / noise
  });
});

import { nearestBySide, bearingDeg, ALERT_M } from "./mapHud";
describe("map HUD", () => {
  it("assigns lidar returns to sides and keeps nearest in metres", () => {
    const n = nearestBySide([
      [300, 0],
      [500, 10],
      [0, 250],
      [0, -800],
      [-400, 0],
    ]);
    expect(n).toEqual({ front: 0.3, left: 0.25, right: 0.8, rear: 0.4 });
  });
  it("alerts before the 0.30 m front stop", () => {
    expect(ALERT_M).toBeGreaterThan(0.3);
  });
  it("bearing: +y is north, +x is east", () => {
    expect(bearingDeg(Math.PI / 2)).toBe(0);
    expect(bearingDeg(0)).toBe(90);
    expect(bearingDeg(Math.PI)).toBe(270);
  });
});

import { parseState as _ps } from "./robotState";
import { describe as _d, it as _i, expect as _e } from "vitest";
_d("find object markers", () => {
  _i("parses found objects from /api/state", () => {
    _e(_ps({ objects: [[1.5, -0.25], { x: 2, y: 3 }] }).objects).toEqual([
      [1.5, -0.25],
      [2, 3],
    ]);
  });
  _i("no objects field means no markers", () => {
    _e(_ps({}).objects).toEqual([]);
  });
});
