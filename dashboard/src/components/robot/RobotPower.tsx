import { useEffect, useRef, useState } from "react";
import { Power } from "lucide-react";
import { ApiError, robotApi, type HubStatus } from "@/lib/robotApi";
import { cn } from "@/lib/utils";

const POLL_MS = 1500;
const CONFIRM_MS = 3000;

/**
 * Robot ON/OFF (robot_hub.py starts and stops lidar, SLAM, camera and motors).
 * Hidden when the page is not served by the hub (e.g. talking to web_node.py directly).
 */
export default function RobotPower() {
  const [status, setStatus] = useState<HubStatus | null>(null);
  const [hidden, setHidden] = useState(false);
  const [confirmUntil, setConfirmUntil] = useState(0);
  const [sending, setSending] = useState(false);
  const alive = useRef(true);

  const poll = () =>
    robotApi
      .hubStatus()
      .then((s) => alive.current && setStatus(s))
      .catch((e) => {
        if (!alive.current) return;
        if (e instanceof ApiError && e.status === 404) setHidden(true);
        else setStatus(null);
      });

  useEffect(() => {
    alive.current = true;
    poll();
    const id = window.setInterval(poll, POLL_MS);
    return () => {
      alive.current = false;
      clearInterval(id);
    };
  }, []);

  useEffect(() => {
    if (!confirmUntil) return;
    const id = window.setTimeout(() => setConfirmUntil(0), CONFIRM_MS);
    return () => clearTimeout(id);
  }, [confirmUntil]);

  if (hidden) return null;

  const state = status?.state;
  const running = state === "running";
  const busy = state === "starting" || state === "stopping" || sending;
  const confirming = running && confirmUntil > 0;

  const click = async () => {
    if (running && !confirming) {
      setConfirmUntil(Date.now() + CONFIRM_MS);
      return;
    }
    setConfirmUntil(0);
    setSending(true);
    try {
      await (running ? robotApi.hubStop() : robotApi.hubStart());
    } catch {
      /* the next poll shows what happened */
    } finally {
      setSending(false);
      poll();
    }
  };

  const label = !status
    ? "NO LINK"
    : state === "starting"
      ? "STARTING"
      : state === "stopping"
        ? "STOPPING"
        : running
          ? "ROBOT ON"
          : "ROBOT OFF";

  return (
    <div
      title={status?.message ?? "Robot hub not reachable"}
      className="flex flex-1 flex-col items-center gap-1.5 rounded-xl border bg-secondary/40 px-1.5 py-2 lg:flex-none"
    >
      <span className="readout flex items-center gap-1.5 whitespace-nowrap text-[9px] font-semibold tracking-wide text-muted-foreground">
        <span
          className={cn(
            "h-2 w-2 rounded-full bg-muted-foreground",
            running && "bg-success shadow-[0_0_8px_hsl(var(--success))]",
            busy && "animate-pulse bg-warning",
            status?.error && !running && !busy && "bg-destructive",
          )}
        />
        {label}
      </span>
      <button
        onClick={click}
        disabled={!status || busy}
        className={cn(
          "readout flex w-full items-center justify-center gap-1 rounded-full border px-2 py-1.5 text-[10px] font-semibold tracking-wider transition-colors disabled:opacity-40",
          confirming
            ? "border-destructive bg-destructive text-destructive-foreground"
            : running
              ? "text-foreground hover:bg-accent"
              : "border-primary/60 bg-primary text-primary-foreground hover:bg-primary/90",
        )}
      >
        <Power className="h-3 w-3" />
        {busy ? "…" : confirming ? "STOP?" : running ? "STOP" : "START"}
      </button>
    </div>
  );
}
