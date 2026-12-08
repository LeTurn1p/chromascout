import { Bot, Crosshair, Hand, Home, MapPin } from "lucide-react";
import type { RobotMode } from "./robotApi";

/** Mission modes offered in the dashboard (the robot's /api/mode values). */
export const MODES: { mode: RobotMode; label: string; hint: string; Icon: typeof Bot }[] = [
  { mode: "manual", label: "Manual", hint: "WASD / pad", Icon: Hand },
  { mode: "auto", label: "Auto explore", hint: "maps the room by itself", Icon: Bot },
  { mode: "find", label: "Find object", hint: "stops at the coloured object", Icon: Crosshair },
  { mode: "home", label: "Return", hint: "drives back to the start", Icon: Home },
  { mode: "sethome", label: "Set home", hint: "here = home", Icon: MapPin },
];
