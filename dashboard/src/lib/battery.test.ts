import { describe, expect, it } from "vitest";
import { batteryLevel, BATTERY } from "./battery";

describe("battery levels (12 V full, 10.2 V warn, under 10 V dead)", () => {
  it("limits", () => {
    expect(BATTERY.full).toBe(12);
    expect(BATTERY.low).toBe(10.2);
    expect(BATTERY.empty).toBe(10);
  });
  it("11.5 V is ok", () => expect(batteryLevel(11.5)).toBe("ok"));
  it("10.2 V warns", () => expect(batteryLevel(10.2)).toBe("low"));
  it("10.0 V still low, not dead", () => expect(batteryLevel(10.0)).toBe("low"));
  it("9.9 V is dead", () => expect(batteryLevel(9.9)).toBe("critical"));
  it("no reading stays null", () => expect(batteryLevel(null)).toBeNull());
});
