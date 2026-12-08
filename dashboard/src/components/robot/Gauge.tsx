import { cn } from "@/lib/utils";

/** Arc gauge. value null = no data from the robot (shows "—", empty arc). */
export default function Gauge({
  label,
  value,
  min,
  max,
  unit,
  digits = 2,
  tone = "primary",
  sub,
}: {
  label: string;
  value: number | null;
  min: number;
  max: number;
  unit: string;
  digits?: number;
  tone?: "primary" | "cyan" | "success" | "warning" | "destructive";
  sub?: string;
}) {
  const R = 38,
    C = Math.PI * R * 1.5; // 270° arc
  const t = value == null ? 0 : Math.max(0, Math.min(1, (value - min) / (max - min)));
  const stroke = {
    primary: "hsl(var(--primary))",
    cyan: "hsl(var(--cyan))",
    success: "hsl(var(--success))",
    warning: "hsl(var(--warning))",
    destructive: "hsl(var(--destructive))",
  }[tone];
  return (
    <div className="relative flex flex-col items-center">
      <svg viewBox="0 0 100 100" className="h-24 w-24 -rotate-[135deg]">
        <circle
          cx="50"
          cy="50"
          r={R}
          fill="none"
          stroke="hsl(var(--secondary))"
          strokeWidth="6"
          strokeLinecap="round"
          strokeDasharray={`${C} 999`}
        />
        {Array.from({ length: 10 }, (_, i) => {
          const a = (i / 9) * 1.5 * Math.PI;
          return (
            <line
              key={i}
              x1={50 + 46 * Math.cos(a)}
              y1={50 + 46 * Math.sin(a)}
              x2={50 + 43 * Math.cos(a)}
              y2={50 + 43 * Math.sin(a)}
              stroke="hsl(var(--muted-foreground) / 0.35)"
              strokeWidth="1"
            />
          );
        })}
        <circle
          cx="50"
          cy="50"
          r={R}
          fill="none"
          stroke={stroke}
          strokeWidth="6"
          strokeLinecap="round"
          strokeDasharray={`${C * t} 999`}
          style={{ filter: `drop-shadow(0 0 4px ${stroke})`, transition: "stroke-dasharray .4s ease" }}
        />
      </svg>
      <div className="absolute inset-x-0 top-[30px] flex flex-col items-center">
        <span className={cn("font-display text-[17px] leading-none", value == null && "text-muted-foreground")}>
          {value == null ? "—" : value.toFixed(digits)}
        </span>
        <span className="readout mt-1 text-[9px] uppercase tracking-widest text-muted-foreground">{unit}</span>
      </div>
      <span className="eyebrow -mt-2">{label}</span>
      {sub && <span className="readout mt-0.5 text-[10px] text-muted-foreground">{sub}</span>}
    </div>
  );
}
