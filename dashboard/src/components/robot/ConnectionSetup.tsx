import { useState } from "react";
import { PlugZap } from "lucide-react";
import { Dialog, DialogContent, DialogDescription, DialogHeader, DialogTitle } from "@/components/ui/dialog";
import { Input } from "@/components/ui/input";
import { Button } from "@/components/ui/button";

export function ConnectionForm({ baseUrl, onSave }: { baseUrl: string; onSave: (u: string) => void }) {
  const [v, setV] = useState(baseUrl);
  return (
    <form
      className="space-y-3"
      onSubmit={(e) => {
        e.preventDefault();
        onSave(v);
      }}
    >
      <label className="eyebrow block">Robot base URL</label>
      <div className="flex gap-2">
        <Input
          value={v}
          onChange={(e) => setV(e.target.value)}
          placeholder="http://192.168.1.42:5000  (blank = same origin)"
          className="readout bg-secondary text-xs"
        />
        <Button type="submit">Connect</Button>
      </div>
      <p className="text-xs leading-relaxed text-muted-foreground">
        Leave blank when this page is served by the robot itself. When it is opened from somewhere else, the robot must
        allow cross-origin requests (send <code className="readout text-foreground">Access-Control-Allow-Origin</code>{" "}
        for this page), otherwise the browser blocks every call. Pages on https cannot reach an http robot.
      </p>
    </form>
  );
}

function CameraForm({ cameraUrl, onSave }: { cameraUrl: string; onSave: (u: string) => void }) {
  const [v, setV] = useState(cameraUrl);
  return (
    <form
      className="space-y-2 border-t pt-4"
      onSubmit={(e) => {
        e.preventDefault();
        onSave(v);
      }}
    >
      <label className="eyebrow block">Camera stream URL</label>
      <div className="flex gap-2">
        <Input
          value={v}
          onChange={(e) => setV(e.target.value)}
          placeholder="http://192.168.1.42:8080/stream.mjpg"
          className="readout bg-secondary text-xs"
        />
        <Button type="submit" variant="secondary">
          Save
        </Button>
      </div>
      <p className="text-xs text-muted-foreground">
        MJPEG stream address (default: the robot's own camera). Leave blank if no camera is fitted.
      </p>
    </form>
  );
}

export function ConnectionDialog({
  open,
  onOpenChange,
  baseUrl,
  onSave,
  cameraUrl,
  onSaveCamera,
}: {
  open: boolean;
  onOpenChange: (o: boolean) => void;
  baseUrl: string;
  onSave: (u: string) => void;
  cameraUrl: string;
  onSaveCamera: (u: string) => void;
}) {
  return (
    <Dialog open={open} onOpenChange={onOpenChange}>
      <DialogContent>
        <DialogHeader>
          <DialogTitle>Robot connection</DialogTitle>
          <DialogDescription>Where ChromaScout's web node is reachable.</DialogDescription>
        </DialogHeader>
        <ConnectionForm
          baseUrl={baseUrl}
          onSave={(u) => {
            onSave(u);
            onOpenChange(false);
          }}
        />
        <CameraForm
          cameraUrl={cameraUrl}
          onSave={(u) => {
            onSaveCamera(u);
            onOpenChange(false);
          }}
        />
      </DialogContent>
    </Dialog>
  );
}

export function OfflineCard({
  error,
  baseUrl,
  onSave,
}: {
  error: string | null;
  baseUrl: string;
  onSave: (u: string) => void;
}) {
  return (
    <div className="panel fade-up mx-auto grid w-full max-w-3xl items-center gap-6 overflow-hidden p-6 md:grid-cols-[200px_1fr]">
      <div className="relative mx-auto aspect-square w-40 md:w-full" aria-hidden>
        <div className="absolute inset-0 rounded-full ring-1 ring-cyan/30" />
        <div className="absolute inset-[18%] rounded-full ring-1 ring-cyan/20" />
        <div className="absolute inset-[36%] rounded-full ring-1 ring-cyan/15" />
        <div className="absolute left-1/2 top-0 h-full w-px bg-cyan/10" />
        <div className="absolute top-1/2 left-0 h-px w-full bg-cyan/10" />
        <div
          className="animate-sweep absolute inset-0 rounded-full"
          style={{ background: "conic-gradient(from 0deg, hsl(var(--cyan) / 0.35), transparent 22%)" }}
        />
        <div className="absolute left-1/2 top-1/2 h-2.5 w-2.5 -translate-x-1/2 -translate-y-1/2 rounded-full bg-primary shadow-[0_0_12px_hsl(var(--primary))]" />
        <div className="animate-pulse-ring absolute left-1/2 top-1/2 -ml-3 -mt-3 h-6 w-6 rounded-full ring-2 ring-primary/60" />
      </div>
      <div>
        <div className="eyebrow mb-1 flex items-center gap-2">
          <PlugZap className="h-3.5 w-3.5 text-warning" />
          Searching for rover
        </div>
        <h2 className="font-display text-xl tracking-wide">Waiting for SCOUT-01</h2>
        <p className="readout mb-4 mt-1 text-xs text-muted-foreground">
          {error ?? "No response from /api/state"} · retrying automatically
        </p>
        <ConnectionForm baseUrl={baseUrl} onSave={onSave} />
      </div>
    </div>
  );
}
