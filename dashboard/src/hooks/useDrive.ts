import { useCallback, useEffect, useRef, useState } from "react";
import { robotApi, type DriveAction } from "@/lib/robotApi";

type Dir = Exclude<DriveAction, "stop">;
const KEYMAP: Record<string, Dir> = {
  KeyW: "forward",
  ArrowUp: "forward",
  KeyS: "backward",
  ArrowDown: "backward",
  KeyA: "left",
  ArrowLeft: "left",
  KeyD: "right",
  ArrowRight: "right",
};
const HEARTBEAT_MS = 100; // web_node.py resends every 100 ms; robot stops after 0.4 s of silence

export const isTypingTarget = (t: EventTarget | null) => {
  const el = t as HTMLElement | null;
  if (!el) return false;
  const tag = el.tagName;
  return tag === "INPUT" || tag === "TEXTAREA" || tag === "SELECT" || el.isContentEditable;
};

/**
 * Press-and-hold driving. Held sources (keys / pointer) are tracked in an
 * ordered list; the most recent held direction wins. While held the command is
 * re-sent as a heartbeat. Releasing everything sends STOP immediately.
 * Movement commands are single-flight (latest wins); STOP always bypasses.
 */
export function useDrive(opts: { enabled: boolean; onEmergency: () => void }) {
  const held = useRef<{ src: string; dir: Dir }[]>([]);
  const inFlight = useRef(false);
  const pending = useRef<Dir | null>(null);
  const [active, setActive] = useState<Dir | null>(null);
  const [lastError, setLastError] = useState<string | null>(null);
  const enabledRef = useRef(opts.enabled);
  enabledRef.current = opts.enabled;
  const emergencyRef = useRef(opts.onEmergency);
  emergencyRef.current = opts.onEmergency;

  const current = () => held.current[held.current.length - 1]?.dir ?? null;

  const sendMove = useCallback((dir: Dir) => {
    if (inFlight.current) {
      pending.current = dir;
      return;
    }
    inFlight.current = true;
    robotApi
      .cmd(dir)
      .then(() => setLastError(null))
      .catch((e) => setLastError(e.message))
      .finally(() => {
        inFlight.current = false;
        const next = pending.current;
        pending.current = null;
        if (next && current() === next) sendMove(next);
        // released while this move was on its way: it may reach the robot after the STOP, so stop again
        else if (current() === null) robotApi.cmd("stop").catch(() => {});
      });
  }, []);

  const sendStop = useCallback(() => {
    pending.current = null;
    robotApi
      .cmd("stop")
      .then(() => setLastError(null))
      .catch((e) => setLastError(e.message));
  }, []);

  const update = useCallback(() => {
    const d = current();
    setActive(d);
    if (d) {
      if (enabledRef.current) sendMove(d);
    } else sendStop();
  }, [sendMove, sendStop]);

  const press = useCallback(
    (src: string, dir: Dir) => {
      if (held.current.some((h) => h.src === src)) return;
      held.current = [...held.current, { src, dir }];
      update();
    },
    [update],
  );

  const release = useCallback(
    (src: string) => {
      const before = held.current.length;
      held.current = held.current.filter((h) => h.src !== src);
      if (held.current.length !== before) update();
    },
    [update],
  );

  const releaseAll = useCallback(() => {
    const had = held.current.length > 0;
    held.current = [];
    setActive(null);
    if (had) sendStop();
  }, [sendStop]);

  const emergencyStop = useCallback(() => {
    held.current = [];
    setActive(null);
    sendStop();
    emergencyRef.current();
  }, [sendStop]);

  // Heartbeat while held
  useEffect(() => {
    const t = window.setInterval(() => {
      const d = current();
      if (d && enabledRef.current) sendMove(d);
    }, HEARTBEAT_MS);
    return () => clearInterval(t);
  }, [sendMove]);

  useEffect(() => {
    const down = (e: KeyboardEvent) => {
      if (isTypingTarget(e.target)) return;
      if (e.code === "Space") {
        e.preventDefault();
        if (!e.repeat) emergencyStop();
        return;
      }
      const dir = KEYMAP[e.code];
      if (!dir) return;
      e.preventDefault();
      if (!e.repeat) press(`key:${e.code}`, dir);
    };
    const up = (e: KeyboardEvent) => {
      if (KEYMAP[e.code]) release(`key:${e.code}`);
    };
    const lost = () => releaseAll();
    const vis = () => {
      if (document.hidden) releaseAll();
    };
    window.addEventListener("keydown", down);
    window.addEventListener("keyup", up);
    window.addEventListener("blur", lost);
    document.addEventListener("visibilitychange", vis);
    return () => {
      window.removeEventListener("keydown", down);
      window.removeEventListener("keyup", up);
      window.removeEventListener("blur", lost);
      document.removeEventListener("visibilitychange", vis);
      if (held.current.length) {
        held.current = [];
        robotApi.cmd("stop").catch(() => {});
      }
    };
  }, [press, release, releaseAll, emergencyStop]);

  return { active, press, release, releaseAll, emergencyStop, lastError };
}
