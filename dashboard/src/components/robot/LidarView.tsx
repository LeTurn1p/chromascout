import { useEffect, useRef } from "react";
import type { Vec2 } from "@/lib/robotState";
import { tok } from "@/lib/cssColor";

/** Robot-centred LiDAR scan, forward = up. Points in mm, robot frame. */
export default function LidarView({ pts, live }: { pts: Vec2[]; live: boolean }) {
  const ref = useRef<HTMLCanvasElement>(null);
  const RANGE = 8; // metres shown — LiDAR max range
  useEffect(() => {
    const c = ref.current;
    if (!c) return;
    const dpr = window.devicePixelRatio || 1,
      size = Math.min(c.clientWidth, c.clientHeight || c.clientWidth);
    if (c.width !== size * dpr) {
      c.width = size * dpr;
      c.height = size * dpr;
    }
    const ctx = c.getContext("2d")!;
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    const r = size / 2,
      k = (r - 8) / RANGE;
    ctx.fillStyle = tok("--map-bg");
    ctx.fillRect(0, 0, size, size);
    ctx.strokeStyle = tok("--map-grid", 0.1);
    ctx.lineWidth = 1;
    ctx.fillStyle = tok("--muted-foreground");
    ctx.font = "10px 'JetBrains Mono'";
    for (let m = 1; m <= RANGE; m++) {
      ctx.beginPath();
      ctx.arc(r, r, m * k, 0, Math.PI * 2);
      ctx.stroke();
      if (m % 2 === 0) ctx.fillText(`${m}m`, r + 3, r - m * k + 11);
    }
    ctx.beginPath();
    ctx.moveTo(r, 4);
    ctx.lineTo(r, size - 4);
    ctx.moveTo(4, r);
    ctx.lineTo(size - 4, r);
    ctx.stroke();
    if (live) {
      ctx.fillStyle = tok("--lidar", 0.95);
      for (const [x, y] of pts) {
        const d = Math.hypot(x, y) / 1000;
        if (d > RANGE) continue;
        ctx.fillRect(r - (y / 1000) * k - 1.25, r - (x / 1000) * k - 1.25, 2.5, 2.5);
      }
    }
    ctx.fillStyle = tok("--trail");
    ctx.beginPath();
    ctx.moveTo(r, r - 8);
    ctx.lineTo(r - 5, r + 5);
    ctx.lineTo(r + 5, r + 5);
    ctx.closePath();
    ctx.fill();
  }, [pts, live]);
  return (
    <div className="relative grid h-full w-full place-items-center">
      <canvas
        ref={ref}
        className="aspect-square max-h-full w-full max-w-full rounded-xl"
        style={{ width: "min(100%, 100vh)" }}
        aria-label="LiDAR scan"
      />
      {!live && (
        <div className="absolute inset-0 grid place-items-center text-xs text-muted-foreground">No live scan</div>
      )}
      <div className="eyebrow absolute right-2 top-2">8 m range{live ? ` · ${pts.length} pts` : ""}</div>
    </div>
  );
}
