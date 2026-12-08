import { useCallback, useState } from "react";
import { toast } from "sonner";

/** Runs one backend action at a time per key; success is only reported after the robot confirms. */
export function useRobotAction() {
  const [busy, setBusy] = useState<string | null>(null);
  const run = useCallback(
    async (key: string, label: string, fn: () => Promise<Record<string, unknown>>) => {
      if (busy) return;
      setBusy(key);
      try {
        const res = await fn();
        if (res && (res.ok === false || typeof res.error === "string"))
          throw new Error(String(res.error ?? res.msg ?? "Rejected by robot"));
        toast.success(label, { description: typeof res?.msg === "string" ? res.msg : "Confirmed by robot" });
      } catch (e) {
        toast.error(`${label} failed`, { description: (e as Error).message });
      } finally {
        setBusy(null);
      }
    },
    [busy],
  );
  return { busy, run };
}
