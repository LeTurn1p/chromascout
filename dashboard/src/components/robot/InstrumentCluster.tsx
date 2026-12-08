import { BATTERY } from "@/lib/battery";
import { AlertTriangle, PauseCircle } from "lucide-react";
import type { RobotState } from "@/lib/robotState";
import { SPEED_MAX } from "@/lib/robotApi";
import Gauge from "./Gauge";

/** Real /api/state values only; missing fields render as "—". Ranges are display scales, not data. */
export default function InstrumentCluster({
  state,
  live,
  compact,
}: {
  state: RobotState | null;
  live: boolean;
  compact?: boolean;
}) {
  const s = live ? state : null;
  const front = s?.front ?? null;
  const frontTone = front == null ? "cyan" : front < 0.25 ? "destructive" : front < 0.5 ? "warning" : "cyan";
  if (compact)
    return (
      <div className="panel grid grid-cols-3 gap-2 p-3">
        <Gauge label="Speed set" value={s?.speed ?? null} min={0} max={SPEED_MAX} unit="m/s" />
        <Gauge
          label="Battery"
          value={s?.battery ?? null}
          min={BATTERY.empty}
          max={BATTERY.full}
          unit="volts"
          digits={1}
          tone="success"
        />
        <Gauge label="LiDAR" value={s?.scanHz ?? null} min={0} max={10} unit="scans/s" digits={1} tone="cyan" />
      </div>
    );
  return (
    <div className="panel flex flex-col gap-3 p-4 md:flex-row md:items-center">
      <div className="grid flex-1 grid-cols-2 gap-2 sm:grid-cols-4">
        <Gauge label="Speed set" value={s?.speed ?? null} min={0} max={SPEED_MAX} unit="m/s" />
        <Gauge label="Clearance" value={front} min={0} max={2} unit="m ahead" tone={frontTone} />
        <Gauge
          label="Battery"
          value={s?.battery ?? null}
          min={BATTERY.empty}
          max={BATTERY.full}
          unit="volts"
          digits={1}
          tone="success"
        />
        <Gauge label="LiDAR" value={s?.scanHz ?? null} min={0} max={10} unit="scans/s" digits={1} tone="cyan" />
      </div>
      <div className="flex min-w-[220px] flex-col gap-2 md:border-l md:pl-4">
        <div className="eyebrow">Rover says</div>
        {s?.flipped && (
          <div className="flex items-center gap-2 rounded-lg border border-destructive/50 bg-destructive/15 px-2.5 py-1.5 text-xs font-semibold text-destructive">
            <AlertTriangle className="h-3.5 w-3.5" />
            Rover flipped — recovery needed
          </div>
        )}
        {s?.blocked && (
          <div className="flex items-center gap-2 rounded-lg border border-destructive/50 bg-destructive/10 px-2.5 py-1.5 text-xs text-destructive">
            <AlertTriangle className="h-3.5 w-3.5" />
            Forward blocked — obstacle
          </div>
        )}
        {s?.pausing && (
          <div className="flex items-center gap-2 rounded-lg border border-warning/50 bg-warning/10 px-2.5 py-1.5 text-xs text-warning">
            <PauseCircle className="h-3.5 w-3.5" />
            Pausing at turn
          </div>
        )}
        <p className="readout min-h-[2.5em] text-xs leading-relaxed text-foreground/85">
          {s?.msg ?? (live ? "No message" : "Offline")}
        </p>
        <div className="readout grid grid-cols-2 gap-x-3 text-[11px] text-muted-foreground">
          <span>To start</span>
          <span className="text-right text-foreground">{s?.homeDist != null ? `${s.homeDist.toFixed(2)} m` : "—"}</span>
          <span>Action</span>
          <span className="text-right uppercase text-foreground">{s?.action ?? "—"}</span>
        </div>
      </div>
    </div>
  );
}
