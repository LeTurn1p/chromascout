const cache = new Map<string, string>();
/** Resolve a design token (e.g. "--lidar") to a canvas colour string. */
export function tok(name: string, alpha = 1) {
  let v = cache.get(name);
  if (v === undefined) {
    v = getComputedStyle(document.documentElement).getPropertyValue(name).trim();
    cache.set(name, v);
  }
  return alpha === 1 ? `hsl(${v})` : `hsl(${v} / ${alpha})`;
}
