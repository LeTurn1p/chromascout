import { useEffect, useRef, useState } from "react";
import { robotApi } from "@/lib/robotApi";
import { parseState, type RobotState } from "@/lib/robotState";

export type Link = "connecting" | "online" | "stale" | "offline";
const POLL_MS = 110; // ~9 Hz
const STALE_MS = 1200;

/** Polls /api/state sequentially (never overlapping). Link is only "online" after a real response. */
export function useRobotState(baseUrl: string) {
  const [state, setState] = useState<RobotState | null>(null);
  const [link, setLink] = useState<Link>("connecting");
  const [error, setError] = useState<string | null>(null);
  const [lastOk, setLastOk] = useState<number | null>(null);
  const lastOkRef = useRef<number | null>(null);
  const fails = useRef(0);
  const [rtt, setRtt] = useState<number | null>(null);

  useEffect(() => {
    let alive = true,
      timer: number | undefined;
    setState(null);
    setLink("connecting");
    setError(null);
    lastOkRef.current = null;
    setLastOk(null);
    fails.current = 0;
    const tick = async () => {
      if (document.hidden) {
        // nothing to show in a hidden tab: do not spend the hotspot's data, look again shortly
        timer = window.setTimeout(tick, 500);
        return;
      }
      try {
        const t0 = performance.now();
        const raw = await robotApi.state();
        const dt = Math.round(performance.now() - t0);
        if (!alive) return;
        const now = Date.now();
        lastOkRef.current = now;
        setLastOk(now);
        fails.current = 0;
        setState(parseState(raw));
        setLink("online");
        setError(null);
        setRtt(dt);
      } catch (e) {
        if (!alive) return;
        fails.current++;
        setError((e as Error).message);
        const age = lastOkRef.current ? Date.now() - lastOkRef.current : Infinity;
        setLink(age < 5000 ? "stale" : "offline");
        setRtt(null);
      }
      if (!alive) return;
      const backoff = fails.current > 3 ? Math.min(2000, 250 * fails.current) : POLL_MS;
      timer = window.setTimeout(tick, backoff);
    };
    tick();
    const staleCheck = window.setInterval(() => {
      if (!document.hidden && lastOkRef.current && Date.now() - lastOkRef.current > STALE_MS)
        setLink((l) => (l === "online" ? "stale" : l));
    }, 300);
    return () => {
      alive = false;
      clearTimeout(timer);
      clearInterval(staleCheck);
    };
  }, [baseUrl]);

  /** rtt: measured round-trip of the last /api/state request (ms) — the real control delay. */
  return { state, link, error, lastOk, rtt };
}
