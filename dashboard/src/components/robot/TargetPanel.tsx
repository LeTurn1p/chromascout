import { useCallback, useEffect, useState } from "react";
import { GraduationCap, Loader2, Save, Trash2, X } from "lucide-react";
import { toast } from "sonner";
import { Input } from "@/components/ui/input";
import { Section } from "@/components/robot/ControlRail";
import { cameraApi, type TargetInfo } from "@/lib/robotApi";
import { cn } from "@/lib/utils";

const COLOUR_RANGE = ""; // select value meaning "no taught target: use the HSV range from settings.yaml"

/** Teach the camera an object and choose which one FIND searches for. */
export default function TargetPanel() {
  const [info, setInfo] = useState<TargetInfo | null>(null);
  const [name, setName] = useState("");
  const [busy, setBusy] = useState(false);

  const call = useCallback(async (fn: () => Promise<TargetInfo>, ok?: string) => {
    setBusy(true);
    try {
      setInfo(await fn());
      if (ok) toast.success(ok);
    } catch (e) {
      toast.error(`Camera: ${(e as Error).message}`);
    } finally {
      setBusy(false);
    }
  }, []);

  useEffect(() => {
    if (info) return;
    // the camera runs only while the robot is started: keep asking until it answers
    const ask = () => cameraApi.targets().then(setInfo).catch(() => undefined);
    ask();
    const id = setInterval(ask, 5000);
    return () => clearInterval(id);
  }, [info]);

  if (!info) {
    return (
      <Section title="Target">
        <p className="text-xs text-muted-foreground">Camera not reachable — start the robot first.</p>
      </Section>
    );
  }

  const btn =
    "flex items-center justify-center gap-1.5 rounded-lg border bg-secondary/70 px-2 py-2 text-xs font-medium transition-colors hover:bg-accent disabled:opacity-40";

  return (
    <Section title="Target" right={busy ? <Loader2 className="h-3.5 w-3.5 animate-spin" /> : undefined}>
      {info.teach_mode ? (
        <div className="flex flex-col gap-2">
          <p className="text-xs text-muted-foreground">
            Hold the object so that it fills the box in the camera view, then save.
          </p>
          <Input value={name} onChange={(e) => setName(e.target.value)} placeholder="Name, e.g. monster_pink" />
          <div className="grid grid-cols-2 gap-2">
            <button
              className={btn}
              disabled={busy || !name.trim()}
              onClick={() => call(() => cameraApi.teachSave(name.trim()), `Taught "${name.trim()}"`)}
            >
              <Save className="h-3.5 w-3.5" /> Save
            </button>
            <button className={btn} disabled={busy} onClick={() => call(cameraApi.teachCancel)}>
              <X className="h-3.5 w-3.5" /> Cancel
            </button>
          </div>
        </div>
      ) : (
        <div className="flex flex-col gap-2">
          <label className="text-xs text-muted-foreground" htmlFor="target-select">
            FIND searches for
          </label>
          <select
            id="target-select"
            value={info.active ?? COLOUR_RANGE}
            disabled={busy}
            onChange={(e) => call(() => cameraApi.select(e.target.value || null))}
            className={cn("h-9 rounded-md border border-input bg-background px-2 text-sm")}
          >
            <option value={COLOUR_RANGE}>Colour range (settings)</option>
            {info.targets.map((t) => (
              <option key={t} value={t}>
                {t}
              </option>
            ))}
          </select>
          <div className="grid grid-cols-2 gap-2">
            <button className={btn} disabled={busy} onClick={() => call(cameraApi.teachStart)}>
              <GraduationCap className="h-3.5 w-3.5" /> Teach new
            </button>
            <button
              className={btn}
              disabled={busy || !info.active}
              onClick={() => info.active && call(() => cameraApi.remove(info.active!), `Deleted "${info.active}"`)}
            >
              <Trash2 className="h-3.5 w-3.5" /> Delete
            </button>
          </div>
        </div>
      )}
    </Section>
  );
}
