import { OctagonX, Settings2 } from "lucide-react";
import type { Link } from "@/hooks/useRobotState";
import type { RobotState } from "@/lib/robotState";
import StatusPill, { type Tone } from "./StatusPill";
import logo from "@/assets/logo.webp";

const linkTone: Record<Link, Tone> = { online: "ok", stale: "warn", offline: "bad", connecting: "idle" };

export default function Header({
  link,
  state,
  onStop,
  onSettings,
  baseUrl,
}: {
  link: Link;
  state: RobotState | null;
  onStop: () => void;
  onSettings: () => void;
  baseUrl: string;
}) {
  const live = link === "online";
  const flag = (v: boolean | null | undefined, on: string, off: string): [string, Tone] =>
    !live || v == null ? ["—", "idle"] : v ? [on, "ok"] : [off, "bad"];
  const [lid, lidT] =
    live && state?.lidarOk == null && state
      ? state.pts.length
        ? ["scanning", "ok" as Tone]
        : ["no points", "warn" as Tone]
      : flag(state?.lidarOk, "ok", "fault");
  const [odo, odoT] =
    live && state?.odomOk == null && state
      ? state.pose
        ? ["tracking", "ok" as Tone]
        : ["no pose", "warn" as Tone]
      : flag(state?.odomOk, "ok", "fault");
  return (
    <header className="panel flex flex-wrap items-center gap-4 overflow-hidden px-5 py-4">
      <div className="brand-line absolute inset-x-6 top-0 h-[2px] rounded-full opacity-90 blur-[0.5px]" />
      <div className="pointer-events-none absolute -top-10 left-1/2 h-24 w-[60%] -translate-x-1/2 rounded-full bg-primary/20 blur-3xl" />
      <div className="pointer-events-none absolute -top-24 left-1/3 h-40 w-2/3 rounded-full bg-primary/10 blur-3xl" />
      <div className="mr-2 flex items-center gap-3">
        <img src={logo} alt="" className="h-14 w-auto drop-shadow-[0_6px_18px_hsl(var(--primary)/0.25)] sm:h-[68px]" />
        <div className="hidden sm:block">
          <h1 className="sr-only">ChromaScout</h1>
          <div className="eyebrow">GoPiGo · SLAM exploration cockpit</div>
        </div>
      </div>
      <div className="order-last flex w-full flex-wrap items-center gap-2 sm:order-none sm:w-auto sm:flex-1">
        <StatusPill label="Link" value={link === "connecting" ? "connecting" : link} tone={linkTone[link]} />
        <StatusPill label="LiDAR" value={lid} tone={lidT} />
        <StatusPill label="Odom" value={odo} tone={odoT} />
        <StatusPill
          label="Mode"
          value={live && state?.mode ? state.mode.toUpperCase() : "—"}
          tone={live && state?.mode ? (state.mode === "manual" ? "ok" : "warn") : "idle"}
        />
        {live && state?.flipped === true && <StatusPill label="Rover" value="FLIPPED" tone="bad" />}
        <button
          onClick={onSettings}
          className="readout ml-1 flex items-center gap-1.5 rounded-full px-3 py-1.5 text-xs text-muted-foreground transition-colors hover:bg-accent hover:text-foreground"
          title="Robot connection"
        >
          <Settings2 className="h-3.5 w-3.5" />
          {baseUrl || "same origin"}
        </button>
      </div>
      <button
        onClick={onStop}
        className="relative ml-auto flex h-12 items-center gap-2.5 rounded-2xl bg-gradient-to-b from-destructive to-destructive/80 px-6 text-sm font-bold uppercase tracking-[0.16em] text-destructive-foreground shadow-[0_0_0_1px_hsl(var(--destructive)/0.6),0_8px_24px_-8px_hsl(var(--destructive)/0.7)] transition-transform active:scale-95"
        aria-label="Emergency stop (Space)"
      >
        <OctagonX className="h-5 w-5" /> Stop{" "}
        <kbd className="readout rounded bg-destructive-foreground/20 px-1.5 text-[10px] font-normal">SPACE</kbd>
      </button>
    </header>
  );
}
