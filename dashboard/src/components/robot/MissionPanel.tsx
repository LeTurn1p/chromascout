import { useEffect, useMemo, useRef, useState } from "react";
import { Circle, Download, Play, Square, Trash2 } from "lucide-react";
import { Button } from "@/components/ui/button";
import { Slider } from "@/components/ui/slider";
import { Section } from "@/components/robot/ControlRail";
import { tok } from "@/lib/cssColor";
import { alertsOf, type Mission } from "@/lib/missions";
import { BATTERY } from "@/lib/battery";
import { cn } from "@/lib/utils";

interface Props {
  missions: Mission[];
  recording: boolean;
  samples: number;
  canRecord: boolean;
  onToggle: () => void;
  onDelete: (id: string) => void;
}

/** Mission recorder + replay. Shows only recorded real samples (path, battery, alerts). */
export default function MissionPanel({ missions, recording, samples, canRecord, onToggle, onDelete }: Props) {
  const [sel, setSel] = useState<string | null>(null);
  const m = missions.find((x) => x.id === sel) ?? null;
  return (
    <Section
      title="Missions"
      right={
        recording ? (
          <span className="readout flex items-center gap-1 text-[11px] text-destructive">
            <Circle className="h-2.5 w-2.5 animate-pulse fill-current" />
            REC {samples}
          </span>
        ) : undefined
      }
    >
      <div className="flex flex-col gap-3">
        <Button
          onClick={onToggle}
          disabled={!recording && !canRecord}
          variant={recording ? "destructive" : "secondary"}
          className="gap-2"
        >
          {recording ? (
            <>
              <Square className="h-4 w-4 fill-current" />
              Stop recording
            </>
          ) : (
            <>
              <Circle className="h-4 w-4 fill-current text-destructive" />
              Record mission
            </>
          )}
        </Button>
        {!missions.length && (
          <p className="text-xs text-muted-foreground">
            No recorded missions yet. Recording saves position, battery and alerts once a second.
          </p>
        )}
        <ul className="flex max-h-48 flex-col gap-1 overflow-y-auto">
          {missions.map((x) => (
            <li
              key={x.id}
              className={cn(
                "flex items-center gap-2 rounded-lg border px-2 py-1.5 text-xs",
                sel === x.id && "border-primary/60 bg-primary/10",
              )}
            >
              <button className="flex-1 text-left" onClick={() => setSel(x.id)}>
                <div className="font-semibold">{x.name}</div>
                <div className="readout text-[10px] text-muted-foreground">
                  {Math.round((x.end - x.start) / 1000)} s · {x.samples.length} pts
                </div>
              </button>
              <button
                aria-label="Download"
                className="text-muted-foreground hover:text-foreground"
                onClick={() => {
                  const a = document.createElement("a");
                  a.href = URL.createObjectURL(new Blob([JSON.stringify(x)], { type: "application/json" }));
                  a.download = `${x.name}.json`;
                  a.click();
                }}
              >
                <Download className="h-3.5 w-3.5" />
              </button>
              <button
                aria-label="Delete"
                className="text-muted-foreground hover:text-destructive"
                onClick={() => {
                  onDelete(x.id);
                  if (sel === x.id) setSel(null);
                }}
              >
                <Trash2 className="h-3.5 w-3.5" />
              </button>
            </li>
          ))}
        </ul>
        {m && <Replay key={m.id} m={m} />}
      </div>
    </Section>
  );
}

function Replay({ m }: { m: Mission }) {
  const [i, setI] = useState(m.samples.length - 1);
  const [playing, setPlaying] = useState(false);
  const ref = useRef<HTMLCanvasElement>(null);
  const alerts = useMemo(() => alertsOf(m), [m]);
  useEffect(() => {
    if (!playing) return;
    const id = window.setInterval(
      () =>
        setI((n) => {
          if (n >= m.samples.length - 1) {
            setPlaying(false);
            return n;
          }
          return n + 1;
        }),
      100,
    );
    return () => clearInterval(id);
  }, [playing, m.samples.length]);
  useEffect(() => {
    const c = ref.current;
    if (!c) return;
    const dpr = window.devicePixelRatio || 1,
      W = c.clientWidth,
      H = c.clientHeight;
    c.width = W * dpr;
    c.height = H * dpr;
    const ctx = c.getContext("2d")!;
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.fillStyle = tok("--map-bg");
    ctx.fillRect(0, 0, W, H);
    const pts = m.samples.filter((s) => s.x != null && s.y != null) as (Mission["samples"][number] & {
      x: number;
      y: number;
    })[];
    const ph = H * 0.7;
    if (pts.length) {
      const xs = pts.map((p) => p.x),
        ys = pts.map((p) => p.y);
      const minX = Math.min(...xs),
        maxX = Math.max(...xs),
        minY = Math.min(...ys),
        maxY = Math.max(...ys);
      const k = Math.min((W - 20) / Math.max(0.5, maxX - minX), (ph - 20) / Math.max(0.5, maxY - minY));
      const P = (x: number, y: number) => [10 + (x - minX) * k, ph - 10 - (y - minY) * k];
      const tNow = m.samples[i]?.t ?? 0;
      ctx.lineWidth = 2;
      ctx.strokeStyle = tok("--trail", 0.35);
      ctx.beginPath();
      pts.forEach((p, j) => {
        const [a, b] = P(p.x, p.y);
        if (j) ctx.lineTo(a, b);
        else ctx.moveTo(a, b);
      });
      ctx.stroke();
      ctx.strokeStyle = tok("--trail");
      ctx.beginPath();
      pts
        .filter((p) => p.t <= tNow)
        .forEach((p, j) => {
          const [a, b] = P(p.x, p.y);
          if (j) ctx.lineTo(a, b);
          else ctx.moveTo(a, b);
        });
      ctx.stroke();
      const cur = [...pts].reverse().find((p) => p.t <= tNow);
      if (cur) {
        const [a, b] = P(cur.x, cur.y);
        ctx.fillStyle = tok("--primary");
        ctx.beginPath();
        ctx.arc(a, b, 5, 0, Math.PI * 2);
        ctx.fill();
      }
    } else {
      ctx.fillStyle = tok("--muted-foreground");
      ctx.font = "11px Manrope";
      ctx.fillText("No position recorded", 10, 20);
    }
    // battery strip
    const top = ph + 6,
      bh = H - top - 4,
      n = m.samples.length;
    ctx.strokeStyle = tok("--success");
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    let st = false;
    m.samples.forEach((s, j) => {
      if (s.v == null) {
        st = false;
        return;
      }
      const x = (j / Math.max(1, n - 1)) * W;
      const y = top + bh - ((s.v - BATTERY.empty) / (BATTERY.full - BATTERY.empty)) * bh;
      if (st) ctx.lineTo(x, y);
      else ctx.moveTo(x, y);
      st = true;
    });
    ctx.stroke();
    ctx.fillStyle = tok("--foreground", 0.6);
    ctx.fillRect((i / Math.max(1, n - 1)) * W, top, 1, bh);
  }, [m, i]);
  const s = m.samples[i];
  return (
    <div className="flex flex-col gap-2">
      <canvas ref={ref} className="h-56 w-full rounded-xl" aria-label="Mission replay" />
      <div className="flex items-center gap-2">
        <Button
          size="icon"
          variant="secondary"
          className="h-8 w-8"
          onClick={() => {
            if (i >= m.samples.length - 1) setI(0);
            setPlaying((p) => !p);
          }}
          aria-label={playing ? "Pause" : "Play"}
        >
          {playing ? <Square className="h-3.5 w-3.5" /> : <Play className="h-3.5 w-3.5" />}
        </Button>
        <Slider
          value={[i]}
          min={0}
          max={Math.max(0, m.samples.length - 1)}
          step={1}
          onValueChange={([v]) => {
            setPlaying(false);
            setI(v);
          }}
        />
      </div>
      <div className="readout grid grid-cols-3 text-[11px] text-muted-foreground">
        <span>{s ? `${Math.round((s.t - m.start) / 1000)} s` : "—"}</span>
        <span className="text-center">{s?.v != null ? `${s.v.toFixed(1)} V` : "—"}</span>
        <span className="text-right">{s?.mode ?? "—"}</span>
      </div>
      {!!alerts.length && (
        <ul className="max-h-24 overflow-y-auto text-[11px]">
          {alerts.map((a, j) => (
            <li key={j}>
              <button
                className="hover:text-primary"
                onClick={() =>
                  setI(
                    Math.max(
                      0,
                      m.samples.findIndex((x) => x.t >= a.t),
                    ),
                  )
                }
              >
                <span className="readout text-muted-foreground">{Math.round((a.t - m.start) / 1000)}s</span> {a.text}
              </button>
            </li>
          ))}
        </ul>
      )}
    </div>
  );
}
