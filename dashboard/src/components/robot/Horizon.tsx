/** Artificial horizon from real gyro roll/pitch (degrees). Null → level, dimmed, "—". */
export default function Horizon({
  att,
  flipped,
  size = "h-24 w-24",
}: {
  att: { roll: number; pitch: number } | null;
  flipped?: boolean | null;
  size?: string;
}) {
  const roll = att?.roll ?? 0,
    pitch = Math.max(-40, Math.min(40, att?.pitch ?? 0));
  const shift = pitch * 1.2;
  return (
    <div className="flex flex-col items-center gap-1">
      <svg viewBox="-50 -50 100 100" className={size + " " + (att ? "" : "opacity-40")} aria-label="Attitude indicator">
        <defs>
          <clipPath id="hz">
            <circle r="44" />
          </clipPath>
        </defs>
        <g clipPath="url(#hz)">
          <g transform={`rotate(${-roll}) translate(0 ${shift})`}>
            <rect x="-90" y="-90" width="180" height="90" fill="hsl(var(--cyan) / 0.22)" />
            <rect x="-90" y="0" width="180" height="90" fill="hsl(var(--primary) / 0.22)" />
            <line x1="-90" x2="90" y1="0" y2="0" stroke="hsl(var(--foreground))" strokeWidth="1" />
            {[-20, -10, 10, 20].map((d) => (
              <line
                key={d}
                x1={-Math.abs(d) / 1.5}
                x2={Math.abs(d) / 1.5}
                y1={-d * 1.2}
                y2={-d * 1.2}
                stroke="hsl(var(--foreground) / 0.5)"
                strokeWidth="0.6"
              />
            ))}
          </g>
        </g>
        <circle r="44" fill="none" stroke="hsl(var(--border))" strokeWidth="2" />
        <path
          d="M-22 0 H-8 L0 6 L8 0 H22"
          fill="none"
          stroke="hsl(var(--warning))"
          strokeWidth="2"
          strokeLinecap="round"
        />
      </svg>
      <div className="readout text-[11px] text-muted-foreground">
        R {att ? `${att.roll.toFixed(1)}°` : "—"} · P {att ? `${att.pitch.toFixed(1)}°` : "—"}
      </div>
      {flipped && (
        <div className="readout rounded-full bg-destructive/15 px-2 py-0.5 text-[10px] font-bold uppercase tracking-wider text-destructive">
          Flipped
        </div>
      )}
    </div>
  );
}
