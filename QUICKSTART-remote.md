# Quick start: Open AD Kit + CARLA on a remote GPU server

Run Autoware closed-loop against CARLA on a remote GPU server (tested with an
RTX 3060), and drive it from a browser on your own computer. Tested on
2026-10-16.

Server-specific values (host, login, repo path) live in a git-ignored `.env`
at the repo root; copy `.env.example` to `.env` and fill it in. The commands
below use those variables, so load them first with `set -a; . ./.env; set +a`.

For how the repo works, see [openad-make-easy.md](openad-make-easy.md).

---

## 0. One-time setup

- Repo: `$OAK_REPO_DIR` on the server.
- Images pulled: `ghcr.io/autowarefoundation/openadkit:*-amd64-humble` (9 images) plus `carlasim/carla:0.9.16`.
- Docker, the NVIDIA runtime and the `docker` group were already set up. **Don't run `./openadkit setup`**: it uses sudo and can restart Docker.
- Your `~/.ssh/config` on your computer needs:

  ```text
  Host <OAK_SERVER>
    HostName <OAK_SERVER_HOST>
    User <OAK_SERVER_USER>
  ```

## 1. Check the server is free

CARLA needs the GPU and ports 2000–2002. Other users sometimes run their own CARLA there.

```bash
ssh "$OAK_SERVER" 'nvidia-smi --query-compute-apps=pid,process_name,used_memory --format=csv; ss -ltn | grep -E ":200[0-2]|:6080"'
```

If the output is empty, the server is free. If another CARLA is running, agree with its owner before stopping it.

## 2. Start the stack (on the server)

```bash
ssh "$OAK_SERVER"
cd "$OAK_REPO_DIR"
./openadkit run carla-simulation --gpu
```

- The first run downloads the Town01 map to `~/autoware_data/maps/Town01`.
- The command returns once all 12 containers are up, about 30–60 s when the images are already pulled. It ends with `running: carla-simulation`.

## 3. Open the view on your computer

noVNC only listens on the server's own localhost, so tunnel to it:

```bash
ssh -f -N -L 6080:localhost:6080 "$OAK_SERVER"
```

Then browse to **<https://localhost:6080/vnc.html>**:

- Password: `openadkit`.
- Accept the self-signed certificate warning.

What you see is RViz running on the server, streamed to the browser. Nothing needs to be installed locally. CARLA runs headless, so there's no CARLA window.

## 4. Drive

1. Wait until the car appears on the Town01 map in RViz, about 10–20 s after startup.
2. Toolbar → **2D Goal Pose** → click and drag on a road ahead of the car. A route appears.
3. **OperationMode** panel (left) → **AUTO**. The car drives itself in CARLA.

To drive again, set a new goal pose, then press AUTO.

**If no route appears**, the goal was rejected. A goal is valid only if the whole car outline fits inside the lane: lanes are 4 m wide and the car about 1.9 m. Zoom in, click in the **middle of one lane** on a straight stretch, and drag **parallel to the lane lines** in the direction of traffic. To see why a goal was refused:

```bash
docker logs --since 1m autoware-planning 2>&1 | grep mission_planner   # e.g. "Goal's footprint exceeds lane!"
```

To clear a route: RViz → AutowareStatePanel → Routing → **Clear Route**, or:

```bash
docker exec autoware-map bash -lc 'source /opt/autoware/setup.bash
ros2 service call /api/operation_mode/change_to_stop autoware_adapi_v1_msgs/srv/ChangeOperationMode {}
ros2 service call /api/routing/clear_route autoware_adapi_v1_msgs/srv/ClearRoute {}'
```

## 4b. Change the speed limit

The cap is `max_vel` in Autoware's planning config.

- Upstream default: 4.17 m/s (15 km/h).
- This repo's CARLA deployment: **8.33 m/s (30 km/h)**.

It's set through an override file that the `planning` service mounts over the image's copy. See `deployments/carla-simulation/docker-compose.yaml`.

**Raise or lower the ceiling (needs a restart):**

1. Edit `max_vel` in `deployments/carla-simulation/config/planning-common.param.yaml` (in m/s: km/h ÷ 3.6). Acceleration limits (`max_acc`, `min_acc`) are in the same file.
2. Restart:

   ```bash
   ./openadkit stop carla-simulation && ./openadkit run carla-simulation --gpu
   ```

   The car returns to its spawn point and the route is cleared.
3. Check it:

   ```bash
   docker exec autoware-map bash -lc 'source /opt/autoware/setup.bash
   ros2 topic echo --once /planning/scenario_planning/current_max_velocity | grep "^max_velocity"'
   ```

**Lower it temporarily (no restart):** values above `max_vel` are capped, so this can only slow the car down.

```bash
docker exec autoware-map bash -lc 'source /opt/autoware/setup.bash
ros2 topic pub --once -w 1 /planning/scenario_planning/max_velocity_default \
  autoware_internal_planning_msgs/msg/VelocityLimit "{max_velocity: 3.0, sender: manual}"'
```

Publish the `max_vel` value again to go back to full speed. The car still slows for curves, junctions and obstacles, so it won't hold the cap everywhere.

## 5. Check it's healthy

```bash
./openadkit status carla-simulation              # all containers Up
./openadkit logs carla-simulation --follow       # all logs
docker logs -f autoware-planning                 # one component
```

Check that data flows (run on the server):

```bash
docker exec autoware-map bash -lc 'source /opt/ros/humble/setup.bash
for t in /clock /sensing/lidar/concatenated/pointcloud /localization/kinematic_state /perception/object_recognition/objects; do
  printf "%-45s " $t; timeout 6 ros2 topic hz $t | grep -m1 average || echo NO_DATA
done'
```

Expected: `/clock` and `kinematic_state` about 20 Hz; the pointcloud and objects about 10 Hz.

## 6. Stop

```bash
./openadkit stop carla-simulation               # on the server: stops and removes all containers
pkill -f "ssh -f -N -L 6080:localhost:6080"     # on your computer: closes the tunnel
```

## Other deployments

Run these the same way: `run`, then the tunnel, then the browser. Only run one deployment at a time; they all use port 6080.

| Command | What it shows |
|---|---|
| `./openadkit run planning-simulation` | Planning and control on a sample map with a dummy vehicle (no CARLA, no GPU) |
| `./openadkit run logging-simulation --gpu` | Replay a recorded rosbag through sensing, perception and localization |
| `./openadkit run scenario-simulation` | Run a Scenario Simulator v2 test, with results in `deployments/scenario-simulation/output/` |

## Troubleshooting

| Symptom | Fix |
|---|---|
| Browser can't connect | The tunnel isn't open, or something else holds local port 6080. Check with `ss -ltnp \| grep 6080`. |
| `bind: address already in use` on 6080 when opening the tunnel | An old tunnel is still open: `pkill -f "L 6080:localhost:6080"`, then reopen it. |
| `carla-e2e` unhealthy or keeps restarting | Another CARLA is holding port 2000, or the GPU is full. Check with step 1. |
| Car doesn't appear in RViz | Wait 20 s. Then `docker logs autoware-carla-interface` and `docker logs carla-map-loader`. |
| AUTO button greyed out | No route yet: set a 2D Goal Pose first. |
| Goal set but no route appears | The goal was rejected (`Goal's footprint exceeds lane!`). See "If no route appears" in step 4. |
| Car never goes faster than 15 km/h | The `max_vel` override isn't mounted, or the stack wasn't restarted after editing it. See step 4b. |
| Want a clean restart | `./openadkit stop carla-simulation && ./openadkit run carla-simulation --gpu` |
