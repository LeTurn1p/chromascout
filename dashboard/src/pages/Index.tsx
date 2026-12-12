import { useCallback, useEffect, useRef, useState } from "react";
import { getBaseUrl, getCameraUrl, robotApi, setBaseUrl, setCameraUrl } from "@/lib/robotApi";
import { batteryLevel, BATTERY } from "@/lib/battery";
import { loadMissions, saveMissions, type Mission, type Sample } from "@/lib/missions";
import GtaHud from "@/components/robot/GtaHud";
import DroneHud from "@/components/robot/DroneHud";
import {
  DropdownMenu,
  DropdownMenuContent,
  DropdownMenuItem,
  DropdownMenuTrigger,
} from "@/components/ui/dropdown-menu";
import LiveTrends from "@/components/robot/LiveTrends";
import MissionPanel from "@/components/robot/MissionPanel";
import TargetPanel from "@/components/robot/TargetPanel";
import { toast } from "sonner";
import { useRobotState } from "@/hooks/useRobotState";
import { useDrive } from "@/hooks/useDrive";
import Header from "@/components/robot/Header";
import MapCanvas from "@/components/robot/MapCanvas";
import LidarView from "@/components/robot/LidarView";
import DriveHud from "@/components/robot/DriveHud";
import CameraFeed from "@/components/robot/CameraFeed";
import { cn, isTouchDevice } from "@/lib/utils";
import Horizon from "@/components/robot/Horizon";
import RobotPower from "@/components/robot/RobotPower";
import {
  Gauge as GaugeIcon,
  Map as MapIcon,
  Activity,
  AlertTriangle,
  PauseCircle,
  Maximize2,
  Minimize2,
  Gamepad2,
  Layers,
  ChevronDown,
  WifiOff,
  Camera,
  BatteryWarning,
  Bot,
  MapPin,
} from "lucide-react";

type Page = "cockpit" | "maps" | "telemetry";
const PAGES: { id: Page; label: string; icon: typeof MapIcon }[] = [
  { id: "cockpit", label: "Cockpit", icon: GaugeIcon },
  { id: "maps", label: "Maps", icon: MapIcon },
  { id: "telemetry", label: "Telemetry", icon: Activity },
];

type View = "map" | "lidar" | "split" | "pov" | "fpv";
const VIEWS: { id: View; label: string }[] = [
  { id: "map", label: "Map" },
  { id: "lidar", label: "LiDAR" },
  { id: "split", label: "Split" },
  { id: "pov", label: "Camera POV" },
  { id: "fpv", label: "FPV HUD" },
];
import { MapsPanel, Section } from "@/components/robot/ControlRail";
import { MODES } from "@/lib/modes";
import InstrumentCluster from "@/components/robot/InstrumentCluster";
import { ConnectionDialog, OfflineCard } from "@/components/robot/ConnectionSetup";

const Index = () => {
  const [baseUrl, setUrl] = useState(getBaseUrl);
  const [settings, setSettings] = useState(false);
  const [cam, setCam] = useState(getCameraUrl);
  const [view, setView] = useState<View>(() => (localStorage.getItem("chromascout.view") as View) || "map");
  const pickView = (v: View) => {
    setView(v);
    try {
      localStorage.setItem("chromascout.view", v);
    } catch {
      /* ignore */
    }
  };
  const [page, setPage] = useState<Page>("cockpit");
  const { state, link, error, lastOk, rtt } = useRobotState(baseUrl);
  const live = link === "online";
  const viewRef = useRef<HTMLDivElement>(null);
  const [full, setFull] = useState(false);
  const [pinned, setPinned] = useState(isTouchDevice);
  const [focus, setFocus] = useState(false);
  useEffect(() => {
    const f = () => setFull(document.fullscreenElement === viewRef.current);
    document.addEventListener("fullscreenchange", f);
    return () => document.removeEventListener("fullscreenchange", f);
  }, []);
  const toggleFull = () => {
    if (document.fullscreenElement) document.exitFullscreen().catch(() => {});
    else viewRef.current?.requestFullscreen?.().catch(() => {});
  };
  // F toggles full screen on the camera/map view (ignored while typing).
  const setHome = useCallback(() => {
    robotApi
      .mode("sethome")
      .then((r) => {
        if (r?.ok === false) throw new Error(String(r.error ?? "Rejected by robot"));
        toast.success("Home set", { description: typeof r?.msg === "string" ? r.msg : "This spot is now home" });
      })
      .catch((e) => toast.error(`Set home failed: ${(e as Error).message}`));
  }, []);
  useEffect(() => {
    const onKey = (e: KeyboardEvent) => {
      const k = e.key.toLowerCase();
      if ((k !== "f" && k !== "h" && k !== "b") || e.repeat || e.ctrlKey || e.metaKey || e.altKey) return;
      const t = e.target as HTMLElement | null;
      if (t && (t.tagName === "INPUT" || t.tagName === "TEXTAREA" || t.tagName === "SELECT" || t.isContentEditable))
        return;
      e.preventDefault();
      if (k === "h") setFocus((x) => !x);
      else if (k === "b") setHome();
      else toggleFull();
    };
    window.addEventListener("keydown", onKey);
    return () => window.removeEventListener("keydown", onKey);
  }, []); // eslint-disable-line react-hooks/exhaustive-deps

  // E-stop: manual mode is what stops AUTO / FIND / HOME / GOTO, so it must get through. Retry, then say so.
  const onEmergency = useCallback(async () => {
    for (let i = 0; i < 3; i++) {
      try {
        const r = await robotApi.mode("manual");
        if (r?.ok !== false) return;
      } catch {
        /* network error: try again */
      }
      await new Promise((r) => setTimeout(r, 300));
    }
    toast.error("STOP not confirmed", { description: "The robot did not answer - press STOP again" });
  }, []);
  const drive = useDrive({ enabled: live, onEmergency });
  const objCount = useRef<number | null>(null);
  useEffect(() => {
    const n = state?.objects.length;
    if (n == null) return;
    if (objCount.current != null && n > objCount.current)
      toast.success("Object found!", {
        description: state?.mode === "goto" ? "Marked on the map — rover is driving to it" : "Marked on the map",
      });
    objCount.current = n;
  }, [state?.objects.length]); // eslint-disable-line react-hooks/exhaustive-deps
  const save = (u: string) => {
    setBaseUrl(u);
    setUrl(getBaseUrl());
  };

  // Link-lost lockout: we had a link and lost it. useDrive is already disabled when not live.
  const linkLost = !!state && !live;
  // Only manual driving is stopped: a short blip (or unlocking the phone) must not cancel a mission.
  useEffect(() => {
    if (linkLost) drive.releaseAll();
  }, [linkLost]); // eslint-disable-line react-hooks/exhaustive-deps

  // Low battery: warn once per level change (real readings only).
  const batt = live ? batteryLevel(state?.battery) : null;
  const lastBatt = useRef<string | null>(null);
  useEffect(() => {
    if (batt && batt !== "ok" && batt !== lastBatt.current) {
      if (batt === "critical")
        toast.error(`Battery empty (under ${BATTERY.empty} V) — park the rover now`, { duration: 10000 });
      else toast.warning(`Battery low (${state?.battery?.toFixed(1)} V) — head back soon`, { duration: 8000 });
    }
    if (batt) lastBatt.current = batt;
  }, [batt]); // eslint-disable-line react-hooks/exhaustive-deps

  // Click-to-go
  const onGoal = useCallback((x: number, y: number) => {
    robotApi
      .goal(x, y)
      .then(() => toast(`Driving to ${x.toFixed(2)}, ${y.toFixed(2)} m`))
      .catch((e) => toast.error(`Go-to failed: ${(e as Error).message}`));
  }, []);

  // Snapshot with position
  const snapshot = async () => {
    try {
      const res = await fetch(robotApi.snapshotUrl(), { cache: "no-store" });
      if (!res.ok) throw new Error(`HTTP ${res.status}`);
      const blob = await res.blob();
      const p = state?.pose;
      const tag = p ? `_x${p.x.toFixed(2)}_y${p.y.toFixed(2)}` : "_nopos";
      const a = document.createElement("a");
      a.href = URL.createObjectURL(blob);
      a.download = `chromascout_${new Date().toISOString().replace(/[:.]/g, "-")}${tag}.jpg`;
      a.click();
      toast.success(p ? `Snapshot saved at ${p.x.toFixed(2)}, ${p.y.toFixed(2)} m` : "Snapshot saved (no position)");
    } catch (e) {
      toast.error(`Snapshot failed: ${(e as Error).message}`);
    }
  };

  // Mission recording (1 Hz real samples)
  const [missions, setMissions] = useState<Mission[]>(loadMissions);
  const [rec, setRec] = useState<Mission | null>(null);
  const stateRef = useRef(state);
  stateRef.current = state;
  const liveRef = useRef(live);
  liveRef.current = live;
  useEffect(() => {
    if (!rec) return;
    const id = window.setInterval(() => {
      const s = stateRef.current;
      if (!s || !liveRef.current) return;
      const smp: Sample = {
        t: Date.now(),
        x: s.pose?.x ?? null,
        y: s.pose?.y ?? null,
        v: s.battery,
        mode: s.mode,
        blocked: !!s.blocked,
        flipped: !!s.flipped,
        msg: s.msg,
      };
      setRec((r) => (r ? { ...r, end: smp.t, samples: [...r.samples, smp] } : r));
    }, 1000);
    return () => clearInterval(id);
  }, [!!rec]); // eslint-disable-line react-hooks/exhaustive-deps
  const toggleRec = () => {
    if (rec) {
      const next = [rec, ...missions];
      setMissions(next);
      saveMissions(next);
      setRec(null);
      toast.success(`Saved ${rec.name}`);
    } else {
      const now = Date.now();
      setRec({ id: String(now), name: `Mission ${new Date(now).toLocaleString()}`, start: now, end: now, samples: [] });
    }
  };
  const delMission = (id: string) => {
    const next = missions.filter((m) => m.id !== id);
    setMissions(next);
    saveMissions(next);
  };

  const neverConnected = !state && (link === "offline" || (link === "connecting" && !!error));

  return (
    <div className="min-h-screen p-3 md:p-4">
      <div className="mx-auto flex max-w-[1800px] flex-col gap-3">
        <Header
          link={link}
          state={state}
          onStop={drive.emergencyStop}
          onSettings={() => setSettings(true)}
          baseUrl={baseUrl}
        />

        {neverConnected && <OfflineCard error={error} baseUrl={baseUrl} onSave={save} />}

        <div className="flex flex-col gap-3 lg:flex-row">
          {!focus && (
            <nav
              aria-label="Sections"
              className="panel flex shrink-0 gap-1 p-1.5 lg:w-[84px] lg:flex-col lg:self-start"
            >
              {PAGES.map((p) => (
                <button
                  key={p.id}
                  onClick={() => setPage(p.id)}
                  aria-current={page === p.id ? "page" : undefined}
                  className={cn(
                    "flex flex-1 flex-col items-center gap-1 rounded-xl px-2 py-2.5 text-[11px] transition-colors lg:flex-none",
                    page === p.id
                      ? "bg-primary/15 text-primary"
                      : "text-muted-foreground hover:bg-accent hover:text-foreground",
                  )}
                >
                  <p.icon className="h-5 w-5" />
                  {p.label}
                </button>
              ))}
              <RobotPower />
            </nav>
          )}
          <div className="min-w-0 flex-1">
            {page === "cockpit" && (
              <main key="cockpit" className={cn("fade-up grid gap-3")}>
                <div className="flex flex-col gap-3">
                  <div
                    ref={viewRef}
                    className={cn("flex flex-col gap-2", full && "h-screen w-screen bg-background p-2")}
                  >
                    <div className="flex shrink-0 items-center justify-center gap-2">
                      <button
                        onClick={() => setPinned(!pinned)}
                        aria-pressed={pinned}
                        className={cn(
                          "panel flex items-center gap-2 rounded-full px-4 py-2 text-xs transition-colors",
                          pinned ? "text-primary" : "text-muted-foreground hover:text-foreground",
                        )}
                      >
                        <Gamepad2 className="h-4 w-4 text-primary" />
                        {pinned ? "Hide drive controls" : "Drive controls"}
                      </button>
                      <DropdownMenu>
                        <DropdownMenuTrigger
                          disabled={!live}
                          className="panel flex items-center gap-2 rounded-full px-4 py-2 text-xs text-foreground hover:text-primary disabled:opacity-40"
                          aria-label="Change mission mode"
                        >
                          <Bot className="h-4 w-4 text-primary" />
                          Mission:{" "}
                          {MODES.find((x) => x.mode === state?.mode)?.label ??
                            (state?.mode === "goto" ? "Go to point" : "—")}
                          <ChevronDown className="h-3.5 w-3.5 text-muted-foreground" />
                        </DropdownMenuTrigger>
                        <DropdownMenuContent align="center" container={full ? viewRef.current : undefined}>
                          {MODES.filter((m) => m.mode !== "sethome").map((m) => (
                            <DropdownMenuItem
                              key={m.mode}
                              onSelect={() =>
                                robotApi
                                  .mode(m.mode)
                                  .then((r) => {
                                    if (r?.ok === false) throw new Error(String(r.error ?? "Rejected by robot"));
                                    toast(m.label);
                                  })
                                  .catch((e) => toast.error(`${m.label} failed: ${(e as Error).message}`))
                              }
                              className={cn("gap-2", state?.mode === m.mode && "text-primary")}
                            >
                              <m.Icon className="h-4 w-4" />
                              {m.label}
                            </DropdownMenuItem>
                          ))}
                        </DropdownMenuContent>
                      </DropdownMenu>
                      <button
                        onClick={setHome}
                        disabled={!live}
                        title="Set home here (B)"
                        className="panel flex items-center gap-2 rounded-full px-4 py-2 text-xs text-foreground hover:text-primary disabled:opacity-40"
                      >
                        <MapPin className="h-4 w-4 text-success" />
                        Set home<span className="key">B</span>
                      </button>
                      <DropdownMenu>
                        <DropdownMenuTrigger
                          className="panel flex items-center gap-2 rounded-full px-4 py-2 text-xs text-foreground hover:text-primary"
                          aria-label="Change view"
                        >
                          <Layers className="h-4 w-4 text-primary" />
                          View: {VIEWS.find((x) => x.id === view)?.label}
                          <ChevronDown className="h-3.5 w-3.5 text-muted-foreground" />
                        </DropdownMenuTrigger>
                        <DropdownMenuContent align="center" container={full ? viewRef.current : undefined}>
                          {VIEWS.map((v) => (
                            <DropdownMenuItem
                              key={v.id}
                              onSelect={() => pickView(v.id)}
                              className={cn(view === v.id && "text-primary")}
                            >
                              {v.label}
                            </DropdownMenuItem>
                          ))}
                        </DropdownMenuContent>
                      </DropdownMenu>
                      {cam && view !== "map" && view !== "lidar" && (
                        <button
                          onClick={snapshot}
                          disabled={!live}
                          aria-label="Save camera snapshot"
                          title="Snapshot (saves position in filename)"
                          className="panel grid h-9 w-9 place-items-center rounded-full bg-background/60 text-foreground ring-1 ring-border backdrop-blur-sm hover:bg-background/80 disabled:opacity-40"
                        >
                          <Camera className="h-4 w-4" />
                        </button>
                      )}
                      <button
                        onClick={() => setFocus(!focus)}
                        aria-pressed={focus}
                        title="Focus mode (H)"
                        className={cn(
                          "panel hidden rounded-full px-3 py-2 text-xs lg:block",
                          focus ? "text-primary" : "text-muted-foreground hover:text-foreground",
                        )}
                      >
                        {focus ? "Exit focus" : "Focus"}
                      </button>
                      <button
                        onClick={toggleFull}
                        aria-label={full ? "Exit full screen" : "Full screen"}
                        title={full ? "Exit full screen (F)" : "Full screen (F)"}
                        className="panel grid h-9 w-9 place-items-center rounded-full bg-background/60 text-foreground ring-1 ring-border backdrop-blur-sm hover:bg-background/80"
                      >
                        {full ? <Minimize2 className="h-4 w-4" /> : <Maximize2 className="h-4 w-4" />}
                      </button>
                    </div>
                    <div
                      className={cn(
                        "relative bg-background",
                        full ? "min-h-0 flex-1" : "h-[58vh] lg:h-[calc(100vh-110px-210px)] lg:min-h-[420px]",
                      )}
                    >
                      {view === "map" && (
                        <>
                          <MapCanvas state={state} fresh={live} baseUrl={baseUrl} onGoal={onGoal} />
                          {cam && (
                            <button
                              onClick={() => pickView("pov")}
                              aria-label="Switch to camera view"
                              className="absolute bottom-3 left-3 h-28 w-44 overflow-hidden rounded-2xl shadow-2xl ring-1 ring-border"
                            >
                              <CameraFeed url={cam} compact className="h-full w-full" />
                            </button>
                          )}
                        </>
                      )}
                      {view === "lidar" && (
                        <div className="panel h-full p-3">
                          <LidarView pts={state?.pts ?? []} live={live && !!state?.pts.length} />
                        </div>
                      )}
                      {view === "pov" && (
                        <>
                          <CameraFeed url={cam} className="h-full w-full" />
                          <GtaHud
                            state={state}
                            live={live}
                            minimap={<MapCanvas state={state} fresh={live} baseUrl={baseUrl} minimap />}
                          />
                        </>
                      )}
                      {view === "split" && (
                        <div className="grid h-full gap-3 md:grid-cols-2">
                          <CameraFeed url={cam} className="h-full min-h-[200px]" />
                          <MapCanvas state={state} fresh={live} baseUrl={baseUrl} onGoal={onGoal} />
                        </div>
                      )}
                      {view === "fpv" && (
                        <>
                          <CameraFeed url={cam} className="h-full w-full" />
                          <DroneHud state={state} live={live} link={link} rtt={rtt} />
                          <div className="absolute left-4 top-4 aspect-square h-[38%] min-h-[180px] max-h-[340px] overflow-hidden rounded-full opacity-80 ring-1 ring-foreground/40 transition-opacity hover:opacity-100">
                            <MapCanvas state={state} fresh={live} baseUrl={baseUrl} minimap round />
                          </div>
                        </>
                      )}
                      {view === "fpv" && (
                        <div className="pointer-events-none absolute bottom-3 right-3 rounded-2xl bg-background/55 p-2 ring-1 ring-border backdrop-blur-sm">
                          <Horizon
                            att={live ? (state?.attitude ?? null) : null}
                            flipped={live ? (state?.flipped ?? null) : null}
                            size="h-20 w-20"
                          />
                        </div>
                      )}
                      {linkLost && (
                        <div
                          role="alert"
                          className="absolute inset-0 z-20 grid place-items-center bg-background/60 backdrop-blur-sm"
                        >
                          <div className="flex flex-col items-center gap-2 rounded-2xl border-2 border-destructive/70 bg-destructive/15 px-8 py-5 text-destructive">
                            <WifiOff className="h-8 w-8" />
                            <div className="font-display text-lg tracking-wide">LINK LOST</div>
                            <div className="text-xs text-foreground/80">
                              Drive keys locked · stop sent · reconnecting…
                            </div>
                          </div>
                        </div>
                      )}
                      {batt && batt !== "ok" && (
                        <div
                          role="alert"
                          className={cn(
                            "pointer-events-none absolute left-1/2 top-24 z-10 flex -translate-x-1/2 items-center gap-2 rounded-full px-4 py-1.5 text-xs font-semibold",
                            batt === "critical"
                              ? "animate-pulse bg-destructive text-destructive-foreground"
                              : "bg-warning/90 text-background",
                          )}
                        >
                          <BatteryWarning className="h-4 w-4" />
                          {batt === "critical" ? "BATTERY EMPTY" : "BATTERY LOW"} · {state?.battery?.toFixed(1)} V
                        </div>
                      )}
                      {live && (state?.blocked || state?.pausing) && (
                        <div className="pointer-events-none absolute left-1/2 top-12 flex -translate-x-1/2 gap-2">
                          {state?.blocked && (
                            <span className="flex items-center gap-1.5 rounded-full bg-destructive/85 px-3 py-1 text-xs font-semibold text-destructive-foreground">
                              <AlertTriangle className="h-3.5 w-3.5" />
                              Forward blocked
                            </span>
                          )}
                          {state?.pausing && (
                            <span className="flex items-center gap-1.5 rounded-full bg-warning/85 px-3 py-1 text-xs font-semibold text-background">
                              <PauseCircle className="h-3.5 w-3.5" />
                              Pausing at turn
                            </span>
                          )}
                        </div>
                      )}
                    </div>
                  </div>
                  <InstrumentCluster state={state} live={live} compact />
                  <TargetPanel />
                  <p className="px-2 text-[11px] text-muted-foreground">
                    <span className="key">B</span> set home · <span className="key">H</span> focus mode ·{" "}
                    <span className="key">F</span> full screen
                  </p>
                </div>
              </main>
            )}
            {page === "maps" && (
              <main key="maps" className="fade-up grid gap-3 lg:grid-cols-[340px_minmax(0,1fr)]">
                <MapsPanel state={state} live={live} />
                <div className="h-[60vh] lg:h-[calc(100vh-110px)]">
                  <MapCanvas state={state} fresh={live} baseUrl={baseUrl} onGoal={onGoal} />
                </div>
              </main>
            )}
            {page === "telemetry" && (
              <main key="telemetry" className="fade-up flex flex-col gap-3">
                <InstrumentCluster state={state} live={live} />
                <LiveTrends state={state} live={live} rtt={rtt} />
                <MissionPanel
                  missions={missions}
                  recording={!!rec}
                  samples={rec?.samples.length ?? 0}
                  canRecord={live}
                  onToggle={toggleRec}
                  onDelete={delMission}
                />
                <div className="grid gap-3 md:grid-cols-2">
                  <Section title="Telemetry">
                    <dl className="readout grid grid-cols-2 gap-x-3 gap-y-1.5 text-xs">
                      <dt className="text-muted-foreground">Wheel pos</dt>
                      <dd className="text-right">
                        {live && typeof state?.raw.x === "number" && typeof state?.raw.y === "number"
                          ? `${(state.raw.x as number).toFixed(2)}, ${(state.raw.y as number).toFixed(2)} m`
                          : "—"}
                      </dd>
                      <dt className="text-muted-foreground">Heading</dt>
                      <dd className="text-right">
                        {live && typeof state?.raw.heading === "number"
                          ? `${(state.raw.heading as number).toFixed(0)}°`
                          : "—"}
                      </dd>
                      <dt className="text-muted-foreground">Trail pts</dt>
                      <dd className="text-right">{live ? (state?.trail.length ?? "—") : "—"}</dd>
                      <dt className="text-muted-foreground">Last update</dt>
                      <dd className="text-right">{lastOk ? new Date(lastOk).toLocaleTimeString() : "never"}</dd>
                    </dl>
                  </Section>
                  <Section
                    title="Drive"
                    right={
                      <span
                        className={
                          drive.active
                            ? "readout rounded-full bg-primary/15 px-2 py-0.5 text-[11px] text-primary"
                            : "readout text-[11px] text-muted-foreground"
                        }
                      >
                        {drive.active ? drive.active.toUpperCase() : "idle"}
                      </span>
                    }
                  >
                    <p className="flex flex-wrap items-center gap-1 text-[11px] text-muted-foreground">
                      <span className="key">W</span>
                      <span className="key">A</span>
                      <span className="key">S</span>
                      <span className="key">D</span> or arrows to drive · <span className="key px-2">SPACE</span> stop
                    </p>
                    {drive.lastError && <p className="mt-1 text-xs text-destructive">{drive.lastError}</p>}
                  </Section>
                </div>
              </main>
            )}
          </div>
        </div>
      </div>
      <ConnectionDialog
        open={settings}
        onOpenChange={setSettings}
        baseUrl={baseUrl}
        onSave={save}
        cameraUrl={cam}
        onSaveCamera={(u) => {
          setCameraUrl(u);
          setCam(getCameraUrl());
        }}
      />
      <DriveHud
        pinned={pinned}
        onPinned={setPinned}
        container={full ? viewRef.current : null}
        speed={live ? (state?.speed ?? null) : null}
        active={drive.active}
        disabled={!live}
        press={drive.press}
        release={drive.release}
        onStop={drive.emergencyStop}
      />
    </div>
  );
};

export default Index;
