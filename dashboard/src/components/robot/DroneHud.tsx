import { useEffect, useState } from "react";
import type { RobotState } from "@/lib/robotState";
import { batteryLevel, BATTERY } from "@/lib/battery";
import { cn } from "@/lib/utils";
import type { Link } from "@/hooks/useRobotState";

const num = (v: unknown) => (typeof v === "number" && Number.isFinite(v) ? v : null);
const Dot = ({ ok, label }: { ok: boolean | null | undefined; label: string }) => (
  <span
    className={cn(
      "flex items-center gap-1",
      ok ? "text-foreground/90" : ok === false ? "text-destructive" : "text-muted-foreground",
    )}
  >
    <span className={cn("h-1.5 w-1.5 rounded-full", ok ? "bg-success" : "bg-current")} />
    {label}
  </span>
);
const Lbl = ({ children }: { children: React.ReactNode }) => (
  <div className="text-[10px] uppercase tracking-[0.3em] text-foreground/55">{children}</div>
);

/** Recon-drone style FPV overlay (reticle, REC bar, battery cells). Real /api/state only; missing → "—". */
export default function DroneHud({
  state,
  live,
  link,
  rtt,
}: {
  state: RobotState | null;
  live: boolean;
  link: Link;
  rtt: number | null;
}) {
  const s = live ? state : null;
  const [now, setNow] = useState(() => new Date());
  useEffect(() => {
    const id = setInterval(() => setNow(new Date()), 1000);
    return () => clearInterval(id);
  }, []);
  const front = s?.front ?? null;
  const danger = front != null && front < 0.3,
    warn = front != null && front < 0.5;
  const v = s?.battery ?? null,
    lvl = batteryLevel(v);
  const cells =
    v == null ? 0 : Math.max(0, Math.min(10, Math.round(((v - BATTERY.empty) / (BATTERY.full - BATTERY.empty)) * 10)));
  const hdg = typeof s?.raw.heading === "number" ? (((s.raw.heading as number) % 360) + 360) % 360 : null;
  return (
    <div className="pointer-events-none absolute inset-0 overflow-hidden">
      {/* vignette + grain */}
      {/* top bar */}
      <div className="readout absolute left-1/2 top-4 flex -translate-x-1/2 items-center gap-3 text-[11px] uppercase tracking-[0.3em] text-foreground/90">
        <span className={cn("flex items-center gap-1.5", live ? "text-destructive" : "text-muted-foreground")}>
          <span className={cn("h-2 w-2 rounded-full bg-current", live && "animate-pulse")} />
          {live ? "REC" : "NO SIGNAL"}
        </span>
        <span className="h-3 w-px bg-foreground/30" />
        <span>DRONE · SCOUT-01</span>
        <span className="h-3 w-px bg-foreground/30" />
        <span className="tabular-nums">{now.toLocaleTimeString([], { hour12: false })}</span>
      </div>
      <div className="readout absolute left-1/2 top-10 flex -translate-x-1/2 items-center gap-3 text-[10px] uppercase tracking-[0.25em]">
        <Dot ok={live} label={live ? "Link" : link} />
        <Dot ok={s?.lidarOk} label="Lidar" />
        <Dot ok={s?.odomOk} label="Odom" />
        <span className="text-primary">Mode {s?.mode ?? "—"}</span>
      </div>
      {/* top-right: signal */}
      <div className="readout absolute right-5 top-5 space-y-2 text-right">
        <div>
          <Lbl>Lidar</Lbl>
          <div className="text-lg tabular-nums text-foreground">
            {s?.scanHz != null ? s.scanHz.toFixed(1) : "—"}
            <span className="ml-1 text-[10px] text-foreground/60">scans/s</span>
          </div>
        </div>
        <div>
          <Lbl>Ctrl delay</Lbl>
          <div className={cn("text-lg tabular-nums", rtt != null && rtt > 250 ? "text-warning" : "text-foreground")}>
            {live && rtt != null ? rtt : "—"}
            <span className="ml-1 text-[10px] text-foreground/60">ms</span>
          </div>
        </div>
      </div>
      {/* under the radar: home */}
      <div className="readout absolute left-5" style={{ top: "calc(1rem + clamp(180px, 38%, 340px) + 10px)" }}>
        <Lbl>Home</Lbl>
        <div className="text-lg tabular-nums text-success">
          {s?.homeDist != null ? `${s.homeDist.toFixed(1)}` : "—"}
          <span className="ml-1 text-[10px] text-foreground/60">m</span>
        </div>
      </div>
      {/* reticle */}
      <div className="absolute inset-0 grid place-items-center">
        <div className="relative grid place-items-center">
          <svg
            viewBox="-110 -110 220 220"
            className={cn(
              "h-56 w-56 transition-colors",
              danger ? "text-destructive" : warn ? "text-warning" : "text-foreground/80",
            )}
          >
            {[0, 90, 180, 270].map((a) => (
              <path
                key={a}
                transform={`rotate(${a})`}
                d="M -72 -72 A 102 102 0 0 1 72 -72"
                fill="none"
                stroke="currentColor"
                strokeWidth="1.2"
                strokeDasharray="0 18 999"
              />
            ))}
            <circle r="100" fill="none" stroke="currentColor" strokeOpacity="0.25" strokeWidth="0.6" />
            {Array.from({ length: 36 }, (_, i) => (
              <line
                key={i}
                transform={`rotate(${i * 10})`}
                x1="0"
                y1={-100}
                x2="0"
                y2={i % 9 === 0 ? -88 : -95}
                stroke="currentColor"
                strokeOpacity={i % 9 === 0 ? 0.9 : 0.4}
                strokeWidth="1"
              />
            ))}
            <path d="M-26 0H-10M10 0H26M0 -26V-10M0 10V26" stroke="currentColor" strokeWidth="1.4" />
            <circle r="2" fill="currentColor" />
          </svg>
          <div
            className={cn(
              "readout absolute top-[calc(100%+6px)] text-center uppercase",
              danger ? "text-destructive" : warn ? "text-warning" : "text-foreground",
            )}
          >
            <div className="text-2xl tabular-nums tracking-wider">
              {front != null ? front.toFixed(2) : "—"}
              <span className="ml-1 text-xs">m</span>
            </div>
            <div className="text-[10px] tracking-[0.3em] text-foreground/60">
              {danger ? "▲ Too close" : "Range ahead"}
            </div>
            {s?.blocked && (
              <div className="mt-1 text-xs font-bold tracking-[0.2em] text-destructive">Forward blocked</div>
            )}
            {s?.flipped && (
              <div className="mt-1 animate-pulse text-xs font-bold tracking-[0.2em] text-destructive">
                Rover flipped
              </div>
            )}
          </div>
        </div>
      </div>
      {/* bottom-left heading */}
      <div className="readout absolute bottom-4 left-4 space-y-2 text-foreground/90">
        <div>
          <Lbl>Map pos</Lbl>
          <div className="text-sm tabular-nums">{s?.pose ? `${s.pose.x.toFixed(2)}, ${s.pose.y.toFixed(2)}` : "—"}</div>
        </div>
        <div>
          <Lbl>Wheels</Lbl>
          <div className="text-sm tabular-nums">
            {num(s?.raw.x) != null && num(s?.raw.y) != null
              ? `${num(s?.raw.x)!.toFixed(2)}, ${num(s?.raw.y)!.toFixed(2)}`
              : "—"}
          </div>
        </div>
        <div className="text-[10px] uppercase tracking-[0.3em] text-foreground/55">Heading</div>
        <div className="text-xl tabular-nums">
          {hdg != null ? `${Math.round(hdg).toString().padStart(3, "0")}°` : "—"}
        </div>
      </div>
      {/* bottom-center battery cells */}
      <div className="readout absolute bottom-4 left-1/2 flex -translate-x-1/2 flex-col items-center gap-1.5">
        <div className="flex gap-1">
          {Array.from({ length: 10 }, (_, i) => (
            <span
              key={i}
              className={cn(
                "h-3 w-5 skew-x-[-20deg] border",
                i < cells
                  ? lvl === "critical"
                    ? "border-destructive bg-destructive"
                    : lvl === "low"
                      ? "border-warning bg-warning"
                      : "border-foreground/80 bg-foreground/80"
                  : "border-foreground/30",
              )}
            />
          ))}
        </div>
        <div
          className={cn(
            "text-[11px] uppercase tracking-[0.3em]",
            lvl === "critical" ? "text-destructive" : lvl === "low" ? "text-warning" : "text-foreground/80",
          )}
        >
          Power {v != null ? `${v.toFixed(1)} V` : "—"}
          {lvl === "critical" ? " · Critical" : lvl === "low" ? " · Low" : ""}
        </div>
      </div>
    </div>
  );
}
