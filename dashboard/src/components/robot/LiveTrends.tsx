import { useEffect, useRef, useState } from "react";
import type { RobotState } from "@/lib/robotState";
import { BATTERY } from "@/lib/battery";

type Pt = { t: number; v: number | null; f: number | null; rtt: number | null };
const WINDOW = 180; // samples at 1 Hz = 3 min

/** Rolling 1 Hz buffer of real /api/state readings; gaps stay gaps, nothing interpolated. */
export default function LiveTrends({
  state,
  live,
  rtt,
}: {
  state: RobotState | null;
  live: boolean;
  rtt: number | null;
}) {
  const [pts, setPts] = useState<Pt[]>([]);
  const [dist, setDist] = useState(0);
  const ref = useRef({ state, live, rtt });
  ref.current = { state, live, rtt };
  const last = useRef<{ x: number; y: number } | null>(null);
  useEffect(() => {
    const id = window.setInterval(() => {
      const { state: s, live: l, rtt: r } = ref.current;
      const p: Pt = {
        t: Date.now(),
        v: l ? (s?.battery ?? null) : null,
        f: l ? (s?.front ?? null) : null,
        rtt: l ? r : null,
      };
      setPts((a) => [...a, p].slice(-WINDOW));
      const pose = l ? s?.pose : null;
      if (pose) {
        if (last.current) {
          const d = Math.hypot(pose.x - last.current.x, pose.y - last.current.y);
          if (d < 1) setDist((x) => x + d);
        }
        last.current = { x: pose.x, y: pose.y };
      } else last.current = null;
    }, 1000);
    return () => clearInterval(id);
  }, []);
  const latest = (k: keyof Pt) => {
    for (let i = pts.length - 1; i >= 0; i--) if (pts[i][k] != null) return pts[i][k] as number;
    return null;
  };
  return (
    <div className="panel grid gap-4 p-4 md:grid-cols-[1fr_1fr_1fr_180px]">
      <Spark
        title="Battery"
        unit="V"
        digits={1}
        data={pts.map((p) => p.v)}
        min={BATTERY.empty}
        max={BATTERY.full}
        tone="success"
        now={latest("v")}
      />
      <Spark
        title="Clearance ahead"
        unit="m"
        digits={2}
        data={pts.map((p) => p.f)}
        min={0}
        max={2}
        tone="cyan"
        now={latest("f")}
      />
      <Spark
        title="Control delay"
        unit="ms"
        digits={0}
        data={pts.map((p) => p.rtt)}
        min={0}
        max={500}
        tone="warning"
        now={latest("rtt")}
      />
      <div className="flex flex-col justify-between gap-2 md:border-l md:pl-4">
        <div className="eyebrow">This session</div>
        <div>
          <div className="readout font-display text-3xl text-foreground">
            {dist.toFixed(2)}
            <span className="ml-1 text-sm text-muted-foreground">m</span>
          </div>
          <div className="text-[11px] text-muted-foreground">driven (from pose)</div>
        </div>
        <div className="text-[11px] text-muted-foreground">Last 3 min · 1 sample/s</div>
      </div>
    </div>
  );
}

function Spark({
  title,
  unit,
  data,
  min,
  max,
  tone,
  now,
  digits,
}: {
  title: string;
  unit: string;
  data: (number | null)[];
  min: number;
  max: number;
  tone: string;
  now: number | null;
  digits: number;
}) {
  const W = 300,
    H = 70,
    n = WINDOW;
  const segs: string[] = [];
  let cur = "";
  data.forEach((v, i) => {
    const x = ((i + n - data.length) / (n - 1)) * W;
    if (v == null) {
      if (cur) segs.push(cur);
      cur = "";
      return;
    }
    const y = H - (Math.max(0, Math.min(1, (v - min) / (max - min))) * (H - 6) + 3);
    cur += `${cur ? "L" : "M"}${x.toFixed(1)},${y.toFixed(1)}`;
  });
  if (cur) segs.push(cur);
  const c = `hsl(var(--${tone}))`;
  return (
    <div className="min-w-0">
      <div className="mb-1 flex items-baseline justify-between">
        <span className="eyebrow">{title}</span>
        <span className="readout text-lg text-foreground">
          {now != null ? now.toFixed(digits) : "—"}
          <span className="ml-1 text-[11px] text-muted-foreground">{unit}</span>
        </span>
      </div>
      <svg
        viewBox={`0 0 ${W} ${H}`}
        preserveAspectRatio="none"
        className="h-16 w-full rounded-lg bg-background/40 ring-1 ring-border"
      >
        {[0.25, 0.5, 0.75].map((g) => (
          <line key={g} x1="0" x2={W} y1={H * g} y2={H * g} stroke="hsl(var(--border))" strokeDasharray="2 4" />
        ))}
        {segs.map((d, i) => (
          <path
            key={i}
            d={d}
            fill="none"
            stroke={c}
            strokeWidth="2"
            vectorEffect="non-scaling-stroke"
            style={{ filter: `drop-shadow(0 0 4px ${c})` }}
          />
        ))}
        {!segs.length && (
          <text x={W / 2} y={H / 2 + 4} textAnchor="middle" fontSize="11" fill="hsl(var(--muted-foreground))">
            waiting for readings
          </text>
        )}
      </svg>
    </div>
  );
}
