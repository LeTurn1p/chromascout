/** Mission recordings: real /api/state samples only, stored locally in the browser. */
export interface Sample {
  t: number;
  x: number | null;
  y: number | null;
  v: number | null;
  mode: string | null;
  blocked: boolean;
  flipped: boolean;
  msg: string | null;
}
export interface Mission {
  id: string;
  name: string;
  start: number;
  end: number;
  samples: Sample[];
}
const KEY = "chromascout.missions";
const MAX = 20;
export const loadMissions = (): Mission[] => {
  try {
    return JSON.parse(localStorage.getItem(KEY) ?? "[]");
  } catch {
    return [];
  }
};
export const saveMissions = (m: Mission[]) => {
  try {
    localStorage.setItem(KEY, JSON.stringify(m.slice(0, MAX)));
  } catch {
    /* storage full */
  }
};
export function alertsOf(m: Mission) {
  const out: { t: number; text: string }[] = [];
  let pb = false,
    pf = false,
    pm: string | null = null;
  for (const s of m.samples) {
    if (s.blocked && !pb) out.push({ t: s.t, text: "Forward blocked" });
    if (s.flipped && !pf) out.push({ t: s.t, text: "Rover flipped" });
    if (s.msg && s.msg !== pm) out.push({ t: s.t, text: s.msg });
    pb = s.blocked;
    pf = s.flipped;
    pm = s.msg;
  }
  return out;
}
