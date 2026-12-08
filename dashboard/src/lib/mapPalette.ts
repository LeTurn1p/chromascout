/**
 * Recolours /api/map.png into the console palette. web_node.py grid_png() writes a
 * 4-entry palette PNG: 0 unknown = transparent, 1 free = rgb(24,29,38),
 * 2 wall = rgb(60,255,120), 3 uncertain = rgb(34,110,62). Purely per-pixel.
 */
export type Cell = "occupied" | "free" | "unknown" | "uncertain";
export function classify(_r: number, g: number, _b: number, a = 255): Cell {
  if (a < 16) return "unknown";
  if (g >= 200) return "occupied";
  if (g >= 80) return "uncertain";
  return "free";
}
export type RGB = [number, number, number];
export function recolor(data: Uint8ClampedArray, pal: Record<Cell, RGB>) {
  for (let i = 0; i < data.length; i += 4) {
    const c = pal[classify(data[i], data[i + 1], data[i + 2], data[i + 3])];
    data[i] = c[0];
    data[i + 1] = c[1];
    data[i + 2] = c[2];
    data[i + 3] = 255;
  }
}
/** "h s% l%" token -> RGB */
export function hslToRgb(token: string): RGB {
  const [h, s, l] = token.replace(/%/g, "").split(/\s+/).map(Number);
  const S = s / 100,
    L = l / 100,
    k = (n: number) => (n + h / 30) % 12,
    a = S * Math.min(L, 1 - L);
  const f = (n: number) => L - a * Math.max(-1, Math.min(k(n) - 3, Math.min(9 - k(n), 1)));
  return [Math.round(f(0) * 255), Math.round(f(8) * 255), Math.round(f(4) * 255)];
}
