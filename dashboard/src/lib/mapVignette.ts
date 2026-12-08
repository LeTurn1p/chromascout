/**
 * Even edge fade for minimaps.
 *
 * Opacity is a function of the distance to the rounded-rectangle border, so the
 * fade is identical on every side and in every corner (a blurred shape or a
 * radial gradient always fades the corners faster than the edges).
 */

export interface VignetteOpts {
  radius: number;
  feather: number;
}

const smoothstep = (t: number) => t * t * (3 - 2 * t);

/** Signed distance to the border of a rounded rect (negative inside). */
export function borderDistance(x: number, y: number, w: number, h: number, radius: number): number {
  const r = Math.max(0, Math.min(radius, Math.min(w, h) / 2));
  const dx = Math.abs(x - w / 2) - (w / 2 - r);
  const dy = Math.abs(y - h / 2) - (h / 2 - r);
  return Math.hypot(Math.max(dx, 0), Math.max(dy, 0)) + Math.min(Math.max(dx, dy), 0) - r;
}

/** Opacity kept at (x, y): 1 well inside the map, 0 at the border, even on sides and corners. */
export function vignetteAlpha(x: number, y: number, w: number, h: number, radius: number, feather: number): number {
  if (feather <= 0) return 1;
  const inward = -borderDistance(x, y, w, h, radius);
  return smoothstep(Math.max(0, Math.min(1, inward / feather)));
}

const cache = new Map<string, HTMLCanvasElement>();

/** Canvas holding the erase mask (alpha = 1 - kept opacity) for use with "destination-out". */
export function vignetteMask(w: number, h: number, radius: number, feather: number): HTMLCanvasElement {
  const cw = Math.max(1, Math.round(w)),
    ch = Math.max(1, Math.round(h));
  const key = `${cw}x${ch}|r${radius}|f${feather}`;
  const hit = cache.get(key);
  if (hit) return hit;
  const c = document.createElement("canvas");
  c.width = cw;
  c.height = ch;
  const ctx = c.getContext("2d");
  if (!ctx) return c;
  const img = ctx.createImageData(cw, ch);
  const d = img.data;
  for (let y = 0; y < ch; y++) {
    for (let x = 0; x < cw; x++) {
      const i = (y * cw + x) * 4;
      const a = Math.round((1 - vignetteAlpha(x + 0.5, y + 0.5, cw, ch, radius, feather)) * 255);
      d[i] = 255;
      d[i + 1] = 255;
      d[i + 2] = 255;
      d[i + 3] = a;
    }
  }
  ctx.putImageData(img, 0, 0);
  cache.set(key, c);
  return c;
}
