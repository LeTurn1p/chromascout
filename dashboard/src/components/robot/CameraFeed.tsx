import { useEffect, useState } from "react";
import { VideoOff } from "lucide-react";
import { cn } from "@/lib/utils";

/** Live MJPEG/HTTP camera stream. Never shows a fake picture: no URL or a failed stream shows an offline card. */
export default function CameraFeed({
  url,
  className,
  compact,
}: {
  url: string;
  className?: string;
  compact?: boolean;
}) {
  const [err, setErr] = useState(false);
  const [nonce, setNonce] = useState(0);
  useEffect(() => {
    setErr(false);
  }, [url]);
  useEffect(() => {
    if (!err || !url) return;
    const t = setTimeout(() => {
      setErr(false);
      setNonce((n) => n + 1);
    }, 4000);
    return () => clearTimeout(t);
  }, [err, url]);
  // A stream that stops sending (camera restarted) does not always fire onError: ask the camera itself
  // every 2 s and reload the stream when it comes back, so an old frame is never shown as live.
  useEffect(() => {
    if (!url || !/\/stream\.mjpg/.test(url)) return;
    const status = url.replace(/\/stream\.mjpg.*$/, "/status.json");
    let down = false;
    const check = () => {
      if (document.hidden) return;
      const ctrl = new AbortController();
      const t = setTimeout(() => ctrl.abort(), 1500);
      fetch(status, { cache: "no-store", signal: ctrl.signal })
        .then(async (r) => {
          if (!r.ok) throw new Error();
          const st = (await r.json()) as { age_s?: number | null };
          if (typeof st.age_s === "number" && st.age_s > 3) throw new Error(); // answering, but no new pictures
          if (down) {
            down = false;
            setErr(false);
            setNonce((n) => n + 1);
          }
        })
        .catch(() => {
          down = true;
          setErr(true);
        })
        .finally(() => clearTimeout(t));
    };
    const id = setInterval(check, 2000);
    return () => clearInterval(id);
  }, [url]);
  const ok = !!url && !err;
  return (
    <div className={cn("relative overflow-hidden rounded-2xl border bg-background", className)}>
      {ok ? (
        <img
          key={nonce}
          src={url}
          alt="Rover camera"
          className="absolute inset-0 h-full w-full object-cover"
          onError={() => setErr(true)}
        />
      ) : (
        <div className="absolute inset-0 grid place-items-center p-3 text-center">
          <div className="flex flex-col items-center gap-1.5 text-muted-foreground">
            <VideoOff className={compact ? "h-4 w-4" : "h-7 w-7"} />
            <span className="text-xs">{url ? "No camera signal — retrying" : "Camera not set up"}</span>
            {!compact && !url && (
              <span className="text-[11px]">Add the camera stream address in connection settings.</span>
            )}
          </div>
        </div>
      )}
      {ok && (
        <span className="readout absolute left-2 top-2 flex items-center gap-1.5 rounded-full bg-background/70 px-2 py-0.5 text-[10px] text-destructive backdrop-blur">
          <span className="h-1.5 w-1.5 animate-pulse rounded-full bg-destructive" />
          CAM
        </span>
      )}
    </div>
  );
}
