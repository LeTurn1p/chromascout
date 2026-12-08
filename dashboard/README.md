# ChromaScout dashboard

React + TypeScript + Tailwind (Vite). The build goes to `../robot/dashboard/`, where `robot_hub.py` serves it.

```sh
npm install
npm run dev          # http://localhost:8081, API calls go to ROBOT=http://ROBOT-IP:5000 (default localhost:5000)
npm run build        # -> ../robot/dashboard/
npm test             # unit tests (vitest)
npm run lint && npm run typecheck
```

Without a robot: `python3 tests/sim/demo_robot.py` and `python3 robot/robot_hub.py` in the repository root,
then `npm run dev` (or open http://localhost:5000).

## Structure

- `src/lib/robotApi.ts` – the only place that talks to the robot (`/api/...`, `/hub/...`).
- `src/lib/robotState.ts` – parses `/api/state`; missing fields stay `null`, nothing is made up.
- `src/lib/mapGeometry.ts`, `mapPalette.ts`, `mapVignette.ts` – map pixels ↔ metres, map colours, minimap fade.
- `src/hooks/useDrive.ts` – driving keys and buttons (held keys, heartbeat, STOP always goes through).
- `src/components/robot/` – the screens: map, lidar, camera views, HUDs, maps panel, robot power button.
- Colours are CSS variables in `src/index.css`, matched to the logo (pink `#FF5EC1`, sky blue `#38B6FF`).
