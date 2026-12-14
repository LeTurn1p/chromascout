import { useEffect, useRef, useState } from "react";
import { createPortal } from "react-dom";
import { ArrowDown, ArrowLeft, ArrowRight, ArrowUp, Square, X, ArrowLeftRight } from "lucide-react";
import { cn, isTouchDevice } from "@/lib/utils";
import type { DriveAction } from "@/lib/robotApi";
import { isTypingTarget } from "@/hooks/useDrive";

type Dir = Exclude<DriveAction, "stop">;
interface Props {
  active: Dir | null;
  disabled: boolean;
  press: (src: string, d: Dir) => void;
  release: (src: string) => void;
  onStop: () => void;
  container?: Element | null;
  speed?: number | null;
  pinned: boolean;
  onPinned: (p: boolean) => void;
}

const CODES: Record<string, string> = {
  KeyW: "W",
  KeyA: "A",
  KeyS: "S",
  KeyD: "D",
  ArrowUp: "↑",
  ArrowLeft: "←",
  ArrowDown: "↓",
  ArrowRight: "→",
  Space: "SPACE",
};

/**
 * Floating key overlay. Display-only key tracking (commands still go through useDrive).
 * Appears while a drive key/Space is held, or when summoned for touch/mouse use.
 */
export default function DriveHud({
  active,
  disabled,
  press,
  release,
  onStop,
  container,
  speed,
  pinned,
  onPinned: setPinned,
}: Props) {
  const [keys, setKeys] = useState<Set<string>>(new Set());
  const [linger, setLinger] = useState(false);
  const t = useRef<number>();

  useEffect(() => {
    const down = (e: KeyboardEvent) => {
      if (isTypingTarget(e.target) || !CODES[e.code]) return;
      setKeys((k) => new Set(k).add(e.code));
    };
    const up = (e: KeyboardEvent) =>
      setKeys((k) => {
        if (!k.has(e.code)) return k;
        const n = new Set(k);
        n.delete(e.code);
        return n;
      });
    const clear = () => setKeys(new Set());
    window.addEventListener("keydown", down);
    window.addEventListener("keyup", up);
    window.addEventListener("blur", clear);
    return () => {
      window.removeEventListener("keydown", down);
      window.removeEventListener("keyup", up);
      window.removeEventListener("blur", clear);
    };
  }, []);

  const busy = keys.size > 0 || !!active;
  useEffect(() => {
    if (busy) {
      clearTimeout(t.current);
      setLinger(true);
    } else t.current = window.setTimeout(() => setLinger(false), 600);
    return () => clearTimeout(t.current);
  }, [busy]);
  const show = pinned || busy || linger;

  const lit = (dir: Dir, code: string, alt: string) => active === dir || keys.has(code) || keys.has(alt);
  const key = (dir: Dir, Icon: typeof ArrowUp, label: string, code: string, alt: string) => {
    const src = `hud:${dir}`;
    return (
      <button
        className={cn(
          "relative grid h-16 w-16 sm:h-14 sm:w-14 place-items-center rounded-2xl border bg-gradient-to-b from-secondary to-secondary/40 text-foreground transition-all duration-100 select-none touch-none disabled:opacity-35",
          lit(dir, code, alt)
            ? "glow-primary scale-95 border-primary/80 from-primary/40 to-primary/15 text-primary"
            : "hover:bg-accent",
        )}
        disabled={disabled}
        onPointerDown={(e) => {
          e.preventDefault();
          (e.currentTarget as Element).setPointerCapture(e.pointerId);
          press(src, dir);
        }}
        onPointerUp={() => release(src)}
        onPointerCancel={() => release(src)}
        onLostPointerCapture={() => release(src)}
        onContextMenu={(e) => e.preventDefault()}
        aria-label={`Drive ${dir} (${label})`}
      >
        <Icon className="h-5 w-5" />
        <span className="readout absolute bottom-1 right-1.5 text-[9px] opacity-70">{label}</span>
      </button>
    );
  };

  const [swap, setSwap] = useState(() => {
    try {
      return localStorage.getItem("chromascout.touchSwap") === "1";
    } catch {
      return false;
    }
  });
  const flip = () =>
    setSwap((v) => {
      try {
        localStorage.setItem("chromascout.touchSwap", v ? "0" : "1");
      } catch {
        /* ignore */
      }
      return !v;
    });
  const pedal = (dir: Dir, Icon: typeof ArrowUp, label: string, cls = "h-24 w-24") => {
    const src = `touch:${dir}`;
    return (
      <button
        disabled={disabled}
        aria-label={label}
        className={cn(
          "grid place-items-center rounded-3xl border-2 bg-background/50 backdrop-blur-md select-none touch-none transition-all duration-100 disabled:opacity-35",
          cls,
          active === dir
            ? "glow-primary scale-95 border-primary/80 bg-primary/30 text-primary"
            : "border-border text-foreground",
        )}
        onPointerDown={(e) => {
          e.preventDefault();
          (e.currentTarget as Element).setPointerCapture(e.pointerId);
          press(src, dir);
        }}
        onPointerUp={() => release(src)}
        onPointerCancel={() => release(src)}
        onLostPointerCapture={() => release(src)}
        onContextMenu={(e) => e.preventDefault()}
      >
        <span className="flex flex-col items-center gap-1">
          <Icon className="h-8 w-8" />
          <span className="text-[10px] font-semibold uppercase tracking-widest">{label}</span>
        </span>
      </button>
    );
  };
  if (isTouchDevice()) {
    const steer = (
      <div className={cn("flex gap-3", pinned && "pointer-events-auto")}>
        {pedal("left", ArrowLeft, "Left")}
        {pedal("right", ArrowRight, "Right")}
      </div>
    );
    const pedals = (
      <div className={cn("flex flex-col gap-3", pinned && "pointer-events-auto")}>
        {pedal("forward", ArrowUp, "Gas", "h-28 w-24")}
        {pedal("backward", ArrowDown, "Reverse", "h-20 w-24")}
      </div>
    );
    const touch = (
      <div
        aria-hidden={!pinned}
        className={cn(
          "pointer-events-none fixed inset-x-0 bottom-4 z-40 flex items-end justify-between px-4 transition-all duration-300",
          pinned ? "opacity-100" : "translate-y-6 opacity-0",
        )}
      >
        {swap ? pedals : steer}
        <div className="pointer-events-auto flex flex-col items-center gap-2">
          <button
            onClick={flip}
            aria-label="Swap control sides"
            className="panel grid h-10 w-10 place-items-center rounded-full text-muted-foreground"
          >
            <ArrowLeftRight className="h-4 w-4" />
          </button>
          <button
            onClick={onStop}
            aria-label="Stop"
            className="grid h-16 w-16 place-items-center rounded-full border-2 border-destructive/70 bg-destructive/20 text-destructive"
          >
            <Square className="h-5 w-5 fill-current" />
          </button>
          <button
            onClick={() => setPinned(false)}
            aria-label="Hide drive controls"
            className="panel grid h-8 w-8 place-items-center rounded-full text-muted-foreground"
          >
            <X className="h-4 w-4" />
          </button>
        </div>
        {swap ? steer : pedals}
      </div>
    );
    return container ? createPortal(touch, container) : touch;
  }
  const ui = (
    <>
      <div
        aria-hidden={!show}
        className={cn(
          "pointer-events-none fixed inset-x-0 bottom-6 z-40 flex justify-center transition-all duration-300",
          show ? "translate-y-0 opacity-100" : "translate-y-6 opacity-0",
        )}
      >
        <div className={cn("panel flex items-end gap-3 p-3 shadow-2xl", show && "pointer-events-auto")}>
          <div className="grid grid-cols-3 gap-1.5">
            <div />
            {key("forward", ArrowUp, "W", "KeyW", "ArrowUp")}
            <div />
            {key("left", ArrowLeft, "A", "KeyA", "ArrowLeft")}
            {key("backward", ArrowDown, "S", "KeyS", "ArrowDown")}
            {key("right", ArrowRight, "D", "KeyD", "ArrowRight")}
          </div>
          <button
            onClick={onStop}
            aria-label="Stop (Space)"
            className={cn(
              "flex h-16 sm:h-14 items-center gap-2 rounded-2xl border-2 border-destructive/60 bg-destructive/15 px-4 text-destructive transition-transform hover:bg-destructive/25",
              keys.has("Space") && "scale-95 bg-destructive text-destructive-foreground",
            )}
          >
            <Square className="h-4 w-4 fill-current" />
            <span className="readout text-xs">SPACE</span>
          </button>
          <div className="readout hidden flex-col items-center gap-0.5 text-[10px] text-muted-foreground sm:flex">
            <span className="text-sm text-foreground">{speed != null ? speed.toFixed(2) : "—"}</span>m/s
          </div>
          {pinned && (
            <button
              onClick={() => setPinned(false)}
              className="grid h-8 w-8 place-items-center rounded-full border text-muted-foreground hover:text-foreground"
              aria-label="Hide drive controls"
            >
              <X className="h-4 w-4" />
            </button>
          )}
        </div>
      </div>
    </>
  );
  return container ? createPortal(ui, container) : ui;
}
