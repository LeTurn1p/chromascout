import { cn } from "@/lib/utils";
export type Tone = "ok" | "warn" | "bad" | "idle";
const dot: Record<Tone, string> = {
  ok: "bg-success",
  warn: "bg-warning",
  bad: "bg-destructive",
  idle: "bg-muted-foreground/50",
};
export default function StatusPill({ label, value, tone }: { label: string; value: string; tone: Tone }) {
  return (
    <div className="chip">
      <span className="relative flex h-2 w-2">
        {tone === "ok" && <span className="animate-pulse-ring absolute inset-0 rounded-full bg-success" />}
        <span className={cn("relative h-2 w-2 rounded-full", dot[tone])} />
      </span>
      <span className="eyebrow">{label}</span>
      <span className="readout text-xs">{value}</span>
    </div>
  );
}
