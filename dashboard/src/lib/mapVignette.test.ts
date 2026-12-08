import { describe, expect, it } from "vitest";
import { borderDistance, vignetteAlpha } from "./mapVignette";

const W = 100,
  H = 100,
  R = 20,
  F = 30;

/** Point p inside the border, at the middle of an edge. */
const sidePoint = (p: number): [number, number] => [W / 2, p];

/** Point p inside the border, in the top-left corner (along the diagonal from the corner arc centre). */
const cornerPoint = (p: number): [number, number] => [R - (R - p) / Math.SQRT2, R - (R - p) / Math.SQRT2];

describe("minimap edge fade is even on every side and corner", () => {
  it("keeps the centre fully opaque and erases the border", () => {
    expect(vignetteAlpha(W / 2, H / 2, W, H, R, F)).toBe(1);
    expect(vignetteAlpha(W / 2, 0, W, H, R, F)).toBe(0);
    expect(vignetteAlpha(0, 0, W, H, R, F)).toBe(0);
  });

  it("fades by the same amount at the same distance from a side and from a corner", () => {
    // only valid while the corner sample is still inside the corner arc (p <= radius)
    for (const p of [1, 5, 10, 15, 20]) {
      const [sx, sy] = sidePoint(p);
      const [cx, cy] = cornerPoint(p);
      expect(vignetteAlpha(sx, sy, W, H, R, F)).toBeCloseTo(vignetteAlpha(cx, cy, W, H, R, F), 6);
    }
  });

  it("treats all four sides identically", () => {
    const p = 8;
    const alphas = [
      vignetteAlpha(W / 2, p, W, H, R, F),
      vignetteAlpha(W / 2, H - p, W, H, R, F),
      vignetteAlpha(p, H / 2, W, H, R, F),
      vignetteAlpha(W - p, H / 2, W, H, R, F),
    ];
    for (const a of alphas) expect(a).toBeCloseTo(alphas[0], 6);
  });

  it("reaches full opacity exactly one feather in and never goes backwards", () => {
    expect(vignetteAlpha(W / 2, F, W, H, R, F)).toBeCloseTo(1, 6);
    let prev = -1;
    for (let p = 0; p <= F + 5; p += 2) {
      const a = vignetteAlpha(W / 2, p, W, H, R, F);
      expect(a).toBeGreaterThanOrEqual(prev);
      prev = a;
    }
  });

  it("measures inward distance as a positive number past the border", () => {
    expect(borderDistance(W / 2, 0, W, H, R)).toBeCloseTo(0, 6);
    expect(borderDistance(W / 2, 10, W, H, R)).toBeCloseTo(-10, 6);
    expect(borderDistance(W / 2, -4, W, H, R)).toBeCloseTo(4, 6);
  });
});
