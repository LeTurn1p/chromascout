import { describe, expect, it } from "vitest";
import { apiUrl, clampSpeed, defaultCameraUrl } from "./robotApi";

describe("robot API helpers", () => {
  it("builds API addresses from the robot base URL", () => {
    expect(apiUrl("/api/state", "")).toBe("/api/state");
    expect(apiUrl("/api/state", "http://10.0.0.5:5000")).toBe("http://10.0.0.5:5000/api/state");
  });
  it("defaults the camera to port 8080 on the robot", () => {
    expect(defaultCameraUrl("http://10.0.0.5:5000")).toBe("http://10.0.0.5:8080/stream.mjpg");
  });
  it("keeps the speed inside the robot's limits", () => {
    expect(clampSpeed(1)).toBe(0.25);
    expect(clampSpeed(0)).toBe(0.03);
    expect(clampSpeed(Number.NaN)).toBe(0.03);
  });
});
