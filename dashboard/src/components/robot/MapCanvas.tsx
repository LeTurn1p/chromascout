import { useCallback, useEffect, useRef, useState } from "react";
import { Crosshair, Maximize, Minus, Plus, RotateCw, Navigation, MapPinOff, Target } from "lucide-react";
import { robotApi } from "@/lib/robotApi";
import type { RobotState, Vec2 } from "@/lib/robotState";
import {
  fitView,
  gridStep,
  headingRad,
  lidarToMap,
  screenToWorld,
  worldToScreen,
  zoomAt,
  type View,
} from "@/lib/mapGeometry";
import { tok } from "@/lib/cssColor";
import { hslToRgb, recolor } from "@/lib/mapPalette";
import { cn } from "@/lib/utils";
import { ALERT_M, SIDE_ANGLE, bearingDeg, nearestBySide, type Side } from "@/lib/mapHud";
import { vignetteMask } from "@/lib/mapVignette";

interface Props {
  state: RobotState | null;
  fresh: boolean;
  baseUrl: string;
  minimap?: boolean;
  round?: boolean;
  onGoal?: (x: number, y: number) => void;
}

const ROBOT_LEN = 0.26,
  ROBOT_WID = 0.2; // GoPiGo footprint, metres

export default function MapCanvas({ state, fresh, baseUrl, minimap = false, round = false, onGoal }: Props) {
  const [arm, setArm] = useState(false);
  const armRef = useRef(false);
  armRef.current = arm;
  const downAt = useRef<[number, number] | null>(null);
  const wrapRef = useRef<HTMLDivElement>(null);
  const canvasRef = useRef<HTMLCanvasElement>(null);
  const imgRef = useRef<CanvasImageSource | null>(null);
  const loadedVer = useRef<string | null>(null);
  const [retry, setRetry] = useState(0);
  const [imgReady, setImgReady] = useState(false);
  const [imgError, setImgError] = useState(false);
  const size = useRef({ w: 0, h: 0 });
  const view = useRef<View>({ cx: 0, cy: 0, scale: 40, rot: 0 });
  const [follow, setFollow] = useState(true);
  const [rotate, setRotate] = useState(minimap);
  const [cursor, setCursor] = useState<[number, number] | null>(null);
  const [scaleBar, setScaleBar] = useState({ m: 1, px: 40 });
  const stateRef = useRef(state);
  stateRef.current = state;
  const freshRef = useRef(fresh);
  freshRef.current = fresh;
  const followRef = useRef(follow);
  followRef.current = follow || minimap;
  const rotateRef = useRef(rotate);
  rotateRef.current = rotate || minimap;
  const fitted = useRef(false);
  const dirty = useRef(true);

  const meta = state?.mapMeta ?? null;
  const verKey = meta ? `${baseUrl}|${meta.ver}` : null;

  // Load map.png once per map_meta.ver (not on every poll). Keep the old image until the new one decodes.
  useEffect(() => {
    if (!verKey || verKey === loadedVer.current) return;
    const ver = verKey.slice(verKey.lastIndexOf("|") + 1);
    let retryTimer: number | undefined;
    const img = new Image();
    img.crossOrigin = "anonymous";
    img.onload = () => {
      let src: CanvasImageSource = img;
      try {
        const off = document.createElement("canvas");
        off.width = img.naturalWidth;
        off.height = img.naturalHeight;
        const octx = off.getContext("2d")!;
        octx.drawImage(img, 0, 0);
        const id = octx.getImageData(0, 0, off.width, off.height);
        const css = getComputedStyle(document.documentElement),
          g = (n: string) => hslToRgb(css.getPropertyValue(n).trim());
        recolor(id.data, {
          occupied: g("--map-occ"),
          free: g("--map-free"),
          unknown: g("--map-unknown"),
          uncertain: g("--map-uncertain"),
        });
        octx.putImageData(id, 0, 0);
        src = off;
      } catch {
        /* cross-origin taint: draw original pixels */
      }
      imgRef.current = src;
      loadedVer.current = verKey;
      setImgReady(true);
      setImgError(false);
      dirty.current = true;
    };
    img.onerror = () => {
      setImgError(true);
      retryTimer = window.setTimeout(() => setRetry((n) => n + 1), 2000); // try again in a moment, not every poll
    };
    img.src = robotApi.mapPngUrl(ver);
    return () => {
      img.onload = img.onerror = null;                // a newer version or unmount: drop this load
      clearTimeout(retryTimer);
    };
  }, [verKey, retry]);

  useEffect(() => {
    imgRef.current = null;
    loadedVer.current = null;
    setImgReady(false);
    fitted.current = false;
  }, [baseUrl]);

  const draw = useCallback(() => {
    const c = canvasRef.current;
    if (!c) return;
    const ctx = c.getContext("2d");
    if (!ctx) return;
    const { w, h } = size.current;
    if (!w || !h) return;
    const dpr = window.devicePixelRatio || 1;
    const s = stateRef.current,
      m = s?.mapMeta ?? null,
      pose = s?.pose ?? null;
    const v = view.current;

    if (m && !fitted.current) {
      view.current = fitView(m, w, h, v.rot);
      fitted.current = true;
    }
    if (pose && followRef.current) {
      v.cx = pose.x;
      v.cy = pose.y;
    }
    v.rot = rotateRef.current && pose ? Math.PI / 2 - headingRad(pose.heading) : 0;

    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.fillStyle = tok("--map-bg");
    ctx.fillRect(0, 0, w, h);

    // World transform (y-up)
    ctx.save();
    ctx.translate(w / 2, h / 2);
    ctx.rotate(-v.rot);
    ctx.scale(v.scale, -v.scale);
    ctx.translate(-v.cx, -v.cy);

    const img = imgRef.current;
    if (m && img) {
      ctx.save();
      ctx.imageSmoothingEnabled = false;
      // web_node.py: PNG row 0 = bottom (y = oy), so rows grow toward +y in the y-up world frame.
      ctx.translate(m.ox, m.oy);
      ctx.scale(m.res, m.res);
      ctx.drawImage(img, 0, 0, m.width, m.height);
      ctx.restore();
    }

    // Metric grid over the visible area
    const corners = [
      [0, 0],
      [w, 0],
      [0, h],
      [w, h],
    ].map(([x, y]) => screenToWorld(v, w, h, x, y));
    const xs = corners.map((p) => p[0]),
      ys = corners.map((p) => p[1]);
    const step = gridStep(v.scale);
    ctx.lineWidth = 1 / v.scale;
    for (let gx = Math.floor(Math.min(...xs) / step) * step; gx <= Math.max(...xs); gx += step) {
      ctx.strokeStyle = tok("--map-grid", Math.abs(gx) < 1e-6 ? 0.2 : 0.045);
      ctx.beginPath();
      ctx.moveTo(gx, Math.min(...ys));
      ctx.lineTo(gx, Math.max(...ys));
      ctx.stroke();
    }
    for (let gy = Math.floor(Math.min(...ys) / step) * step; gy <= Math.max(...ys); gy += step) {
      ctx.strokeStyle = tok("--map-grid", Math.abs(gy) < 1e-6 ? 0.2 : 0.045);
      ctx.beginPath();
      ctx.moveTo(Math.min(...xs), gy);
      ctx.lineTo(Math.max(...xs), gy);
      ctx.stroke();
    }

    // Trail (map frame metres)
    const trail = s?.trail ?? [];
    if (trail.length > 1) {
      ctx.lineJoin = "round";
      ctx.lineCap = "round";
      const a = tok("--trail-from").slice(4, -1).split(" ").map(parseFloat),
        b = tok("--trail").slice(4, -1).split(" ").map(parseFloat);
      if (b[0] < a[0]) b[0] += 360;
      const chunks = Math.min(24, trail.length - 1),
        per = (trail.length - 1) / chunks;
      for (const [w, al] of [
        [6, 0.12],
        [2.2, 0.95],
      ] as const) {
        ctx.lineWidth = w / v.scale;
        for (let k = 0; k < chunks; k++) {
          const t = chunks === 1 ? 1 : k / (chunks - 1),
            mix = (i: number) => a[i] + (b[i] - a[i]) * t;
          ctx.strokeStyle = `hsl(${mix(0)} ${mix(1)}% ${mix(2)}% / ${al * (0.35 + 0.65 * t)})`;
          const i0 = Math.floor(k * per),
            i1 = Math.min(trail.length - 1, Math.ceil((k + 1) * per));
          ctx.beginPath();
          ctx.moveTo(trail[i0][0], trail[i0][1]);
          for (let i = i0 + 1; i <= i1; i++) ctx.lineTo(trail[i][0], trail[i][1]);
          ctx.stroke();
        }
      }
    }
    // Start point
    const start = s?.start ?? s?.home ?? (trail.length ? trail[0] : null);
    const goal = s?.goal ?? null;
    if (goal) {
      ctx.strokeStyle = tok("--cyan");
      ctx.lineWidth = 2 / v.scale;
      for (const rr of [5, 10]) {
        ctx.beginPath();
        ctx.arc(goal[0], goal[1], rr / v.scale, 0, Math.PI * 2);
        ctx.stroke();
      }
    }
    for (const o of s?.objects ?? []) {
      ctx.fillStyle = tok("--success");
      ctx.strokeStyle = tok("--map-bg");
      ctx.lineWidth = 2 / v.scale;
      const r = 7 / v.scale;
      ctx.beginPath();
      ctx.moveTo(o[0], o[1] + r);
      ctx.lineTo(o[0] + r, o[1]);
      ctx.lineTo(o[0], o[1] - r);
      ctx.lineTo(o[0] - r, o[1]);
      ctx.closePath();
      ctx.fill();
      ctx.stroke();
      ctx.strokeStyle = tok("--success", 0.5);
      ctx.beginPath();
      ctx.arc(o[0], o[1], 13 / v.scale, 0, Math.PI * 2);
      ctx.stroke();
    }
    if (start) {
      ctx.fillStyle = tok("--start");
      ctx.strokeStyle = tok("--map-bg");
      ctx.lineWidth = 2 / v.scale;
      ctx.beginPath();
      ctx.arc(start[0], start[1], 6 / v.scale, 0, Math.PI * 2);
      ctx.fill();
      ctx.stroke();
    }

    if (pose) {
      const live = freshRef.current;
      // LiDAR points transformed to map frame
      if (live && s && s.pts.length) {
        ctx.fillStyle = tok("--lidar", 0.9);
        const r = Math.max(1.5, Math.min(3, v.scale * 0.02)) / v.scale;
        for (const p of s.pts) {
          const [x, y] = lidarToMap(pose, p);
          ctx.fillRect(x - r, y - r, r * 2, r * 2);
        }
      }
      // Robot footprint
      ctx.save();
      ctx.translate(pose.x, pose.y);
      ctx.rotate(headingRad(pose.heading));
      ctx.globalAlpha = live ? 1 : 0.45;
      ctx.fillStyle = tok("--robot", 0.14);
      ctx.beginPath();
      ctx.arc(0, 0, ROBOT_LEN * 0.8, 0, Math.PI * 2);
      ctx.fill();
      ctx.fillStyle = tok("--robot", 0.22);
      ctx.strokeStyle = tok("--robot");
      ctx.lineWidth = 1.8 / v.scale;
      ctx.beginPath();
      ctx.rect(-ROBOT_LEN / 2, -ROBOT_WID / 2, ROBOT_LEN, ROBOT_WID);
      ctx.fill();
      ctx.stroke();
      ctx.fillStyle = tok("--robot");
      ctx.beginPath();
      ctx.moveTo(ROBOT_LEN / 2 + 0.06, 0);
      ctx.lineTo(ROBOT_LEN / 2 - 0.04, 0.07);
      ctx.lineTo(ROBOT_LEN / 2 - 0.04, -0.07);
      ctx.closePath();
      ctx.fill();
      ctx.restore();
    }
    ctx.restore();

    // ── Game-style HUD (screen space) ──
    if (pose) {
      const th = headingRad(pose.heading);
      const [rx, ry] = worldToScreen(v, w, h, pose.x, pose.y);
      const dirOf = (a: number): Vec2 => {
        const [px, py] = worldToScreen(v, w, h, pose.x + Math.cos(a), pose.y + Math.sin(a));
        const l = Math.hypot(px - rx, py - ry) || 1;
        return [(px - rx) / l, (py - ry) / l];
      };
      // Obstacle edge glow: the side of the box facing a close return lights up red.
      if (freshRef.current && s) {
        const near = nearestBySide(s.pts);
        (Object.keys(near) as Side[]).forEach((side) => {
          const d = near[side];
          if (d === null || d > ALERT_M) return;
          const [dx, dy] = dirOf(th + SIDE_ANGLE[side]);
          const k = Math.min(1, (ALERT_M - d) / 0.2 + 0.35),
            depth = Math.min(w, h) * 0.16;
          const horiz = Math.abs(dx) > Math.abs(dy);
          const x0 = horiz ? (dx > 0 ? w : 0) : 0,
            y0 = horiz ? 0 : dy > 0 ? h : 0;
          const g = horiz
            ? ctx.createLinearGradient(x0, 0, dx > 0 ? w - depth : depth, 0)
            : ctx.createLinearGradient(0, y0, 0, dy > 0 ? h - depth : depth);
          g.addColorStop(0, tok("--destructive", 0.55 * k));
          g.addColorStop(1, tok("--destructive", 0));
          ctx.fillStyle = g;
          if (horiz) ctx.fillRect(dx > 0 ? w - depth : 0, 0, depth, h);
          else ctx.fillRect(0, dy > 0 ? h - depth : 0, w, depth);
        });
      }
      // Home arrow: when the start point is off-screen, pin an arrow to the edge pointing at it.
      const home = s?.start ?? s?.home ?? null;
      if (home) {
        const [hx, hy] = worldToScreen(v, w, h, home[0], home[1]);
        const pad = 22;
        const cx = w / 2,
          cy = h / 2,
          R = Math.min(w, h) / 2 - pad;
        const off = round ? Math.hypot(hx - cx, hy - cy) > R : hx < pad || hx > w - pad || hy < pad || hy > h - pad;
        if (off) {
          const ax = hx - cx,
            ay = hy - cy;
          const t = round
            ? R / Math.hypot(ax, ay)
            : Math.min((w / 2 - pad) / Math.abs(ax || 1e-9), (h / 2 - pad) / Math.abs(ay || 1e-9));
          const ex = cx + ax * t,
            ey = cy + ay * t,
            ang = Math.atan2(ay, ax);
          ctx.save();
          ctx.translate(ex, ey);
          ctx.rotate(ang);
          ctx.fillStyle = tok("--start");
          ctx.strokeStyle = tok("--map-bg");
          ctx.lineWidth = 2;
          ctx.beginPath();
          ctx.moveTo(12, 0);
          ctx.lineTo(-8, 9);
          ctx.lineTo(-4, 0);
          ctx.lineTo(-8, -9);
          ctx.closePath();
          ctx.fill();
          ctx.stroke();
          ctx.restore();
          const dist = Math.hypot(home[0] - pose.x, home[1] - pose.y);
          const label = `HOME ${dist < 10 ? dist.toFixed(1) : dist.toFixed(0)} m`;
          ctx.font = "600 10px 'JetBrains Mono', monospace";
          const tw = ctx.measureText(label).width;
          const lx = Math.max(4, Math.min(w - tw - 12, ex - Math.cos(ang) * 30 - tw / 2 - 4));
          const ly = Math.max(4, Math.min(h - 20, ey - Math.sin(ang) * 22 - 8));
          ctx.fillStyle = tok("--map-bg", 0.8);
          ctx.fillRect(lx, ly, tw + 8, 16);
          ctx.fillStyle = tok("--start");
          ctx.fillText(label, lx + 4, ly + 11.5);
        }
      }
    }

    // scale bar
    const px = step * v.scale;
    setScaleBar((sb) => (sb.m === step && Math.abs(sb.px - px) < 0.5 ? sb : { m: step, px }));

    // Minimap edge fade: opacity drops at a constant distance from every side and corner.
    if (minimap && !round) {
      ctx.save();
      ctx.globalCompositeOperation = "destination-out";
      ctx.drawImage(vignetteMask(w, h, 26, Math.min(w, h) * 0.22), 0, 0, w, h);
      ctx.restore();
    }
  }, [minimap, round]);

  // Render loop: redraw at most once per frame when data/view changed.
  useEffect(() => {
    dirty.current = true;
  }, [state, fresh, follow, rotate, imgReady]);
  useEffect(() => {
    let raf = 0;
    const loop = () => {
      if (dirty.current) {
        dirty.current = false;
        draw();
      }
      raf = requestAnimationFrame(loop);
    };
    raf = requestAnimationFrame(loop);
    return () => cancelAnimationFrame(raf);
  }, [draw]);

  // Resize with DPR
  useEffect(() => {
    const el = wrapRef.current,
      c = canvasRef.current;
    if (!el || !c) return;
    const ro = new ResizeObserver(([e]) => {
      const { width, height } = e.contentRect,
        dpr = window.devicePixelRatio || 1;
      size.current = { w: width, h: height };
      c.width = Math.round(width * dpr);
      c.height = Math.round(height * dpr);
      dirty.current = true;
    });
    ro.observe(el);
    return () => ro.disconnect();
  }, []);

  // Wheel zoom (native non-passive)
  useEffect(() => {
    const c = canvasRef.current;
    if (!c) return;
    const onWheel = (e: WheelEvent) => {
      e.preventDefault();
      const r = c.getBoundingClientRect();
      const dy = e.deltaY * (e.deltaMode === 1 ? 16 : e.deltaMode === 2 ? 100 : 1);
      const ax = followRef.current ? r.width / 2 : e.clientX - r.left,
        ay = followRef.current ? r.height / 2 : e.clientY - r.top;
      view.current = zoomAt(view.current, r.width, r.height, ax, ay, Math.exp(-dy * 0.0015));
      dirty.current = true;
    };
    c.addEventListener("wheel", onWheel, { passive: false });
    return () => c.removeEventListener("wheel", onWheel);
  }, []);

  // Drag to pan
  const drag = useRef<{ x: number; y: number; id: number } | null>(null);
  const onPointerDown = (e: React.PointerEvent) => {
    drag.current = { x: e.clientX, y: e.clientY, id: e.pointerId };
    downAt.current = [e.clientX, e.clientY];
    (e.target as Element).setPointerCapture(e.pointerId);
  };
  const onPointerMove = (e: React.PointerEvent) => {
    const r = canvasRef.current!.getBoundingClientRect();
    setCursor(screenToWorld(view.current, r.width, r.height, e.clientX - r.left, e.clientY - r.top));
    if (!drag.current) return;
    const v = view.current;
    const [ax, ay] = screenToWorld(v, r.width, r.height, drag.current.x - r.left, drag.current.y - r.top);
    const [bx, by] = screenToWorld(v, r.width, r.height, e.clientX - r.left, e.clientY - r.top);
    if (followRef.current && Math.abs(e.clientX - drag.current.x) + Math.abs(e.clientY - drag.current.y) > 3) {
      if (!minimap) setFollow(false);
    }
    view.current = { ...v, cx: v.cx - (bx - ax), cy: v.cy - (by - ay) };
    drag.current = { ...drag.current, x: e.clientX, y: e.clientY };
    dirty.current = true;
  };
  const endDrag = () => {
    drag.current = null;
    downAt.current = null;
  };
  const onPointerUp = (e: React.PointerEvent) => {
    const d = downAt.current;
    if (armRef.current && onGoal && d && Math.abs(e.clientX - d[0]) + Math.abs(e.clientY - d[1]) < 6) {
      const r = canvasRef.current!.getBoundingClientRect();
      const [x, y] = screenToWorld(view.current, r.width, r.height, e.clientX - r.left, e.clientY - r.top);
      onGoal(x, y);
      setArm(false);
    }
    endDrag();
  };

  const zoomBtn = (f: number) => {
    const { w, h } = size.current;
    view.current = zoomAt(view.current, w, h, w / 2, h / 2, f);
    dirty.current = true;
  };
  const fit = () => {
    const m = stateRef.current?.mapMeta;
    if (!m) return;
    {
      if (!minimap) setFollow(false);
    }
    view.current = fitView(m, size.current.w, size.current.h, view.current.rot);
    dirty.current = true;
  };

  const pose = state?.pose ?? null;
  const ctrl =
    "grid h-8 w-8 place-items-center rounded-lg text-muted-foreground transition-all hover:bg-accent hover:text-foreground active:scale-90 disabled:opacity-30";

  return (
    <div className={cn("panel relative flex h-full flex-col overflow-hidden", !minimap && "min-h-[420px]")}>
      <div ref={wrapRef} className="relative flex-1">
        <canvas
          ref={canvasRef}
          className={cn(
            "absolute inset-0 h-full w-full touch-none",
            arm ? "cursor-crosshair" : "cursor-grab active:cursor-grabbing",
          )}
          onPointerDown={onPointerDown}
          onPointerMove={onPointerMove}
          onPointerUp={onPointerUp}
          onPointerCancel={endDrag}
          onPointerLeave={() => setCursor(null)}
          aria-label="SLAM map"
        />

        {(!meta || !imgReady) && (
          <div className="pointer-events-none absolute inset-0 grid place-items-center">
            <div className="flex flex-col items-center gap-2 text-center">
              <MapPinOff className="h-6 w-6 text-muted-foreground" />
              <p className="text-sm font-medium">
                {!state
                  ? "Waiting for robot"
                  : !meta
                    ? "Robot has not published a map yet"
                    : imgError
                      ? "Map image could not be loaded"
                      : "Loading map image…"}
              </p>
              <p className="eyebrow">
                {!state ? "no /api/state response" : !meta ? "map_meta missing" : "/api/map.png"}
              </p>
            </div>
          </div>
        )}
        {state && !pose && (
          <div className="absolute left-3 top-3 rounded-full border border-warning/40 bg-card/80 backdrop-blur px-2.5 py-1 text-xs text-warning">
            No pose — robot position unknown
          </div>
        )}
        {pose && !fresh && (
          <div className="absolute left-3 top-3 rounded-full border border-warning/40 bg-card/80 backdrop-blur px-2.5 py-1 text-xs text-warning">
            Stale — last known position shown
          </div>
        )}

        {!minimap && (meta || cursor) && (
          <div className="pointer-events-none absolute bottom-14 right-3 rounded-lg border bg-card/70 px-2.5 py-1 readout text-[11px] text-muted-foreground backdrop-blur">
            {cursor
              ? `${cursor[0].toFixed(2)}, ${cursor[1].toFixed(2)} m`
              : meta
                ? `v${meta.ver} · ${(meta.res * 100).toFixed(1)} cm/px`
                : ""}
          </div>
        )}
        {!minimap && pose && <CompassStrip bearing={bearingDeg(headingRad(pose.heading))} />}
        <div
          className={cn(
            "absolute right-3 top-3 flex flex-col gap-0.5 rounded-xl border bg-card/75 p-1 shadow-lg backdrop-blur-md",
            minimap && "hidden",
          )}
        >
          <button
            className={cn(ctrl, follow && "bg-primary/15 text-primary")}
            onClick={() => {
              setFollow((f) => !f);
              dirty.current = true;
            }}
            disabled={!pose}
            title="Follow robot"
            aria-pressed={follow}
          >
            <Crosshair className="h-4 w-4" />
          </button>
          <button
            className={cn(ctrl, rotate && "bg-primary/15 text-primary")}
            onClick={() => setRotate((r) => !r)}
            disabled={!pose}
            title="Rotate with heading"
            aria-pressed={rotate}
          >
            <Navigation className="h-4 w-4" />
          </button>
          {onGoal && !minimap && (
            <button
              className={cn(ctrl, arm && "bg-cyan/20 text-cyan")}
              onClick={() => setArm((a) => !a)}
              disabled={!pose || !fresh}
              title="Click map to drive there"
              aria-pressed={arm}
            >
              <Target className="h-4 w-4" />
            </button>
          )}
          <button className={ctrl} onClick={fit} disabled={!meta} title="Fit map">
            <Maximize className="h-4 w-4" />
          </button>
          <button className={ctrl} onClick={() => zoomBtn(1.3)} title="Zoom in">
            <Plus className="h-4 w-4" />
          </button>
          <button className={ctrl} onClick={() => zoomBtn(1 / 1.3)} title="Zoom out">
            <Minus className="h-4 w-4" />
          </button>
          <button
            className={ctrl}
            onClick={() => {
              setRotate(false);
              dirty.current = true;
            }}
            disabled={!rotate}
            title="North up"
          >
            <RotateCw className="h-4 w-4" />
          </button>
        </div>

        <div className={cn("pointer-events-none absolute bottom-3 left-3 flex flex-col gap-2", minimap && "hidden")}>
          <div className="flex items-end gap-2">
            <div className="h-2 border-x-2 border-b-2 border-primary/80" style={{ width: scaleBar.px }} />
            <span className="readout text-[11px] text-foreground/80">
              {scaleBar.m < 1 ? `${scaleBar.m * 100} cm` : `${scaleBar.m} m`}
            </span>
          </div>
          <div className="flex flex-wrap gap-x-3 gap-y-1 rounded-lg border bg-card/75 px-2.5 py-1.5 text-[11px] text-muted-foreground backdrop-blur">
            <Legend swatch="bg-[hsl(var(--map-unknown))] border border-border" label="Unknown" />
            <Legend swatch="bg-[hsl(var(--map-free))]" label="Free" />
            <Legend swatch="bg-[hsl(var(--map-occ))]" label="Wall" />
            <Legend swatch="bg-[hsl(var(--map-uncertain))]" label="Unsure" />
            <Legend swatch="bg-[hsl(var(--lidar))]" label="LiDAR" />
            <Legend swatch="brand-line" label="Trail" />
            <Legend swatch="bg-[hsl(var(--robot))]" label="Rover" />
            <Legend swatch="bg-[hsl(var(--start))] rounded-full" label="Start" />
          </div>
        </div>
        {pose && !minimap && (
          <div className="readout pointer-events-none absolute bottom-3 right-3 rounded-lg border bg-card/75 px-2.5 py-1.5 text-[11px] backdrop-blur">
            x {pose.x.toFixed(2)} · y {pose.y.toFixed(2)} · θ {((headingRad(pose.heading) * 180) / Math.PI).toFixed(0)}°
          </div>
        )}
      </div>
    </div>
  );
}

const Legend = ({ swatch, label }: { swatch: string; label: string }) => (
  <span className="flex items-center gap-1.5">
    <span className={cn("h-2.5 w-2.5 rounded-sm", swatch)} />
    {label}
  </span>
);

const CARD: Record<number, string> = { 0: "N", 45: "NE", 90: "E", 135: "SE", 180: "S", 225: "SW", 270: "W", 315: "NW" };
/** Open-world-game style heading tape. Bearing: 0 = map +y, clockwise. */
function CompassStrip({ bearing }: { bearing: number }) {
  const PX = 3,
    W = 300; // px per degree, strip width
  const ticks: number[] = [];
  for (let d = Math.floor((bearing - 55) / 15) * 15; d <= bearing + 55; d += 15) ticks.push(d);
  return (
    <div
      className="pointer-events-none absolute left-1/2 top-3 -translate-x-1/2"
      aria-label={`Heading ${Math.round(bearing)} degrees`}
    >
      <div
        className="relative h-9 overflow-hidden rounded-xl border bg-card/70 backdrop-blur-md"
        style={{
          width: W,
          maskImage: "linear-gradient(90deg,transparent,#000 18%,#000 82%,transparent)",
          WebkitMaskImage: "linear-gradient(90deg,transparent,#000 18%,#000 82%,transparent)",
        }}
      >
        {ticks.map((d) => {
          const n = ((d % 360) + 360) % 360,
            c = CARD[n];
          return (
            <div
              key={d}
              className="absolute top-0 flex h-full flex-col items-center"
              style={{ left: W / 2 + (d - bearing) * PX, transform: "translateX(-50%)" }}
            >
              <div className={cn("w-px", c ? "h-2.5 bg-foreground/70" : "h-1.5 bg-muted-foreground/50")} />
              {c && (
                <span
                  className={cn(
                    "readout mt-0.5 text-[11px] font-semibold",
                    n === 0 ? "text-primary" : "text-foreground/85",
                  )}
                >
                  {c}
                </span>
              )}
            </div>
          );
        })}
      </div>
      <div className="absolute left-1/2 top-0 h-0 w-0 -translate-x-1/2 border-x-[5px] border-t-[6px] border-x-transparent border-t-primary" />
      <div className="readout mx-auto mt-1 w-fit rounded-md bg-card/70 px-1.5 text-[10px] text-primary backdrop-blur">
        {String(Math.round(bearing) % 360).padStart(3, "0")}°
      </div>
    </div>
  );
}
