import { useState } from "react";
import { Loader2, Save, FolderOpen, ScanSearch, FilePlus2 } from "lucide-react";
import { Input } from "@/components/ui/input";
import { robotApi, type MapAction } from "@/lib/robotApi";
import type { RobotState } from "@/lib/robotState";
import { useRobotAction } from "@/hooks/useRobotAction";

export const Section = ({
  title,
  right,
  children,
}: {
  title: string;
  right?: React.ReactNode;
  children: React.ReactNode;
}) => (
  <section className="panel p-4">
    <div className="mb-3.5 flex items-center justify-between">
      <h2 className="flex items-center gap-2 font-sans text-[11px] font-semibold uppercase tracking-[0.22em] text-foreground/80">
        <span className="brand-line h-3 w-[3px] rounded-full" />
        {title}
      </h2>
      {right}
    </div>
    {children}
  </section>
);

export function MapsPanel({ state, live }: { state: RobotState | null; live: boolean }) {
  const { busy, run } = useRobotAction();
  const [name, setName] = useState("");
  const working = !!busy || (live && !!state?.busy);
  const act = (a: MapAction, label: string, needsName: boolean) => (
    <button
      disabled={!live || working || (needsName && !name.trim())}
      onClick={() => run(a, label, () => robotApi.map(a, name.trim()))}
      className="flex items-center justify-center gap-1.5 rounded-lg border bg-secondary/70 px-2 py-2 text-xs transition-colors font-medium hover:bg-accent disabled:opacity-40"
    >
      {busy === a ? <Loader2 className="h-3.5 w-3.5 animate-spin" /> : icons[a]}
      {label}
    </button>
  );
  const fit = live ? state?.fitScore : null;
  return (
    <Section
      title="Maps"
      right={
        working ? (
          <span className="flex items-center gap-1 text-[11px] text-warning">
            <Loader2 className="h-3 w-3 animate-spin" />
            busy
          </span>
        ) : null
      }
    >
      <dl className="mb-3 grid grid-cols-[auto_1fr] gap-x-3 gap-y-1 text-xs">
        <dt className="text-muted-foreground">Current</dt>
        <dd className="readout truncate">{live ? (state?.currentMap ?? "unsaved") : "—"}</dd>
        <dt className="text-muted-foreground">Recognised</dt>
        <dd className="readout truncate">{live ? (state?.recognizedMap ?? "none") : "—"}</dd>
        <dt className="text-muted-foreground">Fit score</dt>
        <dd className="flex items-center gap-2">
          {fit != null ? (
            <>
              <div className="h-1.5 flex-1 overflow-hidden rounded bg-secondary">
                <div
                  className="h-full bg-gradient-to-r from-cyan to-success"
                  style={{ width: `${Math.min(100, fit <= 1 ? fit * 100 : fit)}%` }}
                />
              </div>
              <span className="readout">{fit <= 1 ? (fit * 100).toFixed(0) + "%" : fit.toFixed(1)}</span>
            </>
          ) : (
            <span className="readout">—</span>
          )}
        </dd>
      </dl>
      <Input
        value={name}
        onChange={(e) => setName(e.target.value)}
        placeholder="Map name"
        list="saved-maps"
        className="mb-2 h-9 bg-secondary readout text-xs"
        disabled={!live}
      />
      <datalist id="saved-maps">
        {state?.maps.map((m) => (
          <option key={m} value={m} />
        ))}
      </datalist>
      <div className="grid grid-cols-2 gap-2">
        {act("save", "Save", true)}
        {act("load", "Load", true)}
        {act("recognize", "Recognise", false)}
        {act("new", "New map", false)}
      </div>
      {live && state?.status && (
        <p className="readout mt-3 border-t pt-2 text-[11px] text-muted-foreground">{state.status}</p>
      )}
    </Section>
  );
}
const icons: Record<MapAction, React.ReactNode> = {
  save: <Save className="h-3.5 w-3.5" />,
  load: <FolderOpen className="h-3.5 w-3.5" />,
  recognize: <ScanSearch className="h-3.5 w-3.5" />,
  new: <FilePlus2 className="h-3.5 w-3.5" />,
};
