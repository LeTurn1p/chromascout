/** Battery thresholds (volts). Operator-given pack limits. Only real readings are classified; null stays null. */
export const BATTERY = { full: 12.0, low: 10.2, empty: 10.0 } as const;
export type BatteryLevel = "ok" | "low" | "critical";
export function batteryLevel(v: number | null | undefined): BatteryLevel | null {
  if (v == null || !Number.isFinite(v)) return null;
  if (v < BATTERY.empty) return "critical";
  if (v <= BATTERY.low) return "low";
  return "ok";
}
