# Continuous test drive (planning-simulation)

Drives the ego around the sample map without stopping, so a consumer of
`/vehicle/status/*` (for example sdv-bridge) sees every gear, speed and
indicator state.

Each lap:

1. Manual phase on lanelet 137 (AD API manual-local mode, about 51 s):
   park with hazard on, forward, stop, park, reverse, stop, left with left
   indicator, right with right indicator, stop, park.
2. AUTO tour, about 2.4 km in two legs (137 -> 106 -> 137), up to `max_vel`
   (see `../config/planning-common.param.yaml`).

Helpers that run alongside the loop:

- `all_green.py` publishes every traffic light as green.
- `vtl_approve.py` approves every virtual traffic light the planner asks for.

## Run

Start planning-simulation first, then on the host:

```bash
cd deployments/planning-simulation
./scripts/start-loop.sh
docker exec autoware-map tail -f /opt/oak-drive/loop_drive.log
./scripts/stop-loop.sh
```

The scripts live in the container under `/opt/oak-drive` and stop when the
container is recreated; run `start-loop.sh` again.

## Change the scenario

- Maneuver steps (duration, gear, speed, steering, indicator): `STEPS` in `maneuvers.py`.
- Tour waypoints: `legs` in `start-loop.sh`. To plan a new tour, run inside the
  container: `python3 tour_plan.py /autoware_map/lanelet2_map.osm 137 35`.

## Other tools

| Script | Use |
|---|---|
| `lane_pose.py` | `list`, `init <id> [frac]`, `goal <id> [frac]` on lanelet centres |
| `status_log.py` | log `/vehicle/status/*`, route and mode changes with times |
| `map_survey.py`, `map_scc.py`, `lane_info.py` | map extent, loopable network, lanelet neighbours |
