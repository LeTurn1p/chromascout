import type { ReactNode } from "react";
import type { RobotState } from "@/lib/robotState";
import { batteryLevel, BATTERY } from "@/lib/battery";
import { cn } from "@/lib/utils";

/** Open-world style Camera POV HUD: round radar bottom-left with status bars, street-name bar, damage flash. */
export default function GtaHud({
  state,
  live,
  minimap,
}: {
  state: RobotState | null;
  live: boolean;
  minimap: ReactNode;
}) {
  const s = live ? state : null;
  const v = s?.battery ?? null,
    lvl = batteryLevel(v);
  const batPct = v == null ? 0 : Math.max(0, Math.min(1, (v - BATTERY.empty) / (BATTERY.full - BATTERY.empty)));
  const front = s?.front ?? null;
  const clearPct = front == null ? 0 : Math.max(0, Math.min(1, front / 2));
  const mode = s?.mode
    ? s.mode === "home"
      ? "Returning"
      : s.mode === "auto"
        ? "Exploring"
        : s.mode === "goto"
          ? "En route"
          : s.mode
    : null;
  const hit = live && front != null && front < 0.3;
  const near = live && front != null && front < 0.5;
  const place = s?.currentMap || (live ? "Unmapped" : null);
  return (
    <>
      {/* damage flash: red pulse when something is right in front, amber glow when close */}
      {(hit || near) && <div className={cn("pointer-events-none absolute inset-0", hit ? "gta-damage" : "gta-warn")} />}
      {/* street-name style bar, top right */}
      {place && (
        <div className="pointer-events-none absolute right-4 top-4 flex flex-col items-end gap-0.5 text-right">
          <div className="gta-num text-xl uppercase text-foreground/95">{place}</div>
          {mode && <div className="gta-num text-sm uppercase text-warning">{mode}</div>}
        </div>
      )}
      {/* round radar + bars */}
      <div className="absolute bottom-4 left-4 flex w-[34%] min-w-[220px] max-w-[380px] flex-col items-start gap-1.5">
        <div className="aspect-square w-full overflow-hidden rounded-[26px] shadow-2xl ring-4 ring-background/80">
          <div className="h-full w-full">{minimap}</div>
        </div>
        <div className="grid w-full grid-cols-[1fr_1fr] gap-1 px-2">
          <div className="h-2 rounded-sm bg-background/70 p-px" title="Battery">
            <div
              className={cn(
                "h-full rounded-sm transition-all",
                lvl === "critical" ? "animate-pulse bg-destructive" : lvl === "low" ? "bg-warning" : "bg-success",
              )}
              style={{ width: `${batPct * 100}%` }}
            />
          </div>
          <div className="h-2 rounded-sm bg-background/70 p-px" title="Clearance ahead">
            <div
              className={cn(
                "h-full rounded-sm bg-cyan transition-all",
                front != null && front < 0.3 && "bg-destructive",
              )}
              style={{ width: `${clearPct * 100}%` }}
            />
          </div>
        </div>
      </div>
    </>
  );
}
