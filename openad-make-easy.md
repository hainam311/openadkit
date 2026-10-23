# Open AD Kit, made easy

A plain-language tour of this repository: what it is, how its pieces fit,
and how to run it. Read top to bottom the first time; after that, jump to
[How to use it](#5-how-to-use-it).

---

## 1. What is Open AD Kit, in one paragraph

[Autoware](https://github.com/autowarefoundation/autoware) is a large ROS 2
autonomous-driving stack (hundreds of packages). Open AD Kit takes Autoware
and **cuts it into a handful of Docker images, one per functional block**
(planning, perception, vehicle interface, ...), then provides **ready-made
Docker Compose "deployments"** that wire those images together for a given
use case (planning sim, rosbag replay, CARLA, ...), plus a **small CLI**
(`./openadkit`) that downloads data, pulls images, starts the stack and waits
until it is healthy. It is the Autoware Foundation's
[SOAFEE](https://www.soafee.io/) blueprint: "Autoware as cloud/edge-ready
containers".

Mental model:

```text
   Autoware source  ──build──►  component images  ──wired by──►  deployments  ──driven by──►  ./openadkit CLI
   (upstream repos)             (components/)                    (deployments/)               (openadkit + cli/)
```

Everything else (CI, release, docs, `platforms/`) supports or extends that
chain.

---

## 2. Repository map

```text
openadkit/
├── openadkit              Bash entry point: install/upgrade release bundles, then hands off to cli/main.py
├── openadkit.json         Root manifest: image name map + list of curated deployments
├── cli/                   The Python CLI (no third-party deps)
│   ├── main.py            argparse commands: list, validate, fetch, run, status, logs, stop, version
│   ├── manifest.py        Loads/validates openadkit.json + each deployment.json, picks images
│   ├── data.py            Downloads maps/rosbags/models, checks sha256, publishes atomically
│   ├── compose.py         Builds and runs the `docker compose ...` command lines
│   └── setup.sh           `openadkit setup`: installs Docker / NVIDIA toolkit on Ubuntu (uses sudo)
├── components/            HOW IMAGES ARE BUILT
│   ├── docker-bake.hcl    The build graph (docker buildx bake)
│   ├── universe-common/   Shared base layer for all components
│   ├── <component>/       One Dockerfile per component image
│   └── runtime-cleanup.sh Shrinks runtime images
├── deployments/           HOW IMAGES ARE RUN
│   ├── base/              Shared compose services + DDS config + runtime env
│   ├── planning-simulation/
│   ├── logging-simulation/
│   ├── scenario-simulation/
│   ├── carla-simulation/
│   └── zenoh-bridge/      Standalone (not driven by the CLI)
├── platforms/autosd/      Running Open AD Kit on Red Hat AutoSD (Podman + Quadlet, no Docker)
│   ├── planning-simulator/  Reference AutoSD image running the planning sim
│   └── x5h/               Big hardware port: Renesas R-Car X5H board (see section 8)
├── docs/                  MkDocs site source (published to GitHub Pages)
├── .github/               CI: image builds, release pipeline, lint, security scan, docs deploy
└── mkdocs.yaml, .hadolint.yaml, .yamllint.yaml, ...   tooling config
```

---

## 3. Architecture

### 3.1 Layer 1: component images (`components/`)

Autoware is split by **function**, not by package. Each image holds the
packages for one block of the driving pipeline:

| Image (`ghcr.io/autowarefoundation/openadkit:<name>`) | What's inside | Used as compose service(s) |
|---|---|---|
| `universe-common` | Shared base: deps and common libs used by every component | (base only, not run) |
| `localization-mapping` | Map loading, NDT localization, EKF | `map`, `localization` |
| `planning-control` | Behavior/motion planning, MPC/PID control | `planning`, `control` |
| `vehicle-system` | Vehicle interface, system monitor, diagnostics | `vehicle`, `system` |
| `sensing-perception` | LiDAR/camera preprocessing, object detection (CPU) | `sensing`, `perception` |
| `sensing-perception-cuda` | Same, built with CUDA/TensorRT (amd64 only) | same, with `--gpu` |
| `simulator` | Autoware's built-in dummy simulator, scenario adapters | `simulator` |
| `api` | AD API (the external control interface) | `api` |
| `visualizer` | RViz inside a VNC desktop, exposed through noVNC in your browser | `visualizer` |
| `carla-interface` | ROS 2 ↔ CARLA bridge (built on top of `simulator`) | `carla-interface` |

**Build graph.** Nothing is built from scratch. Upstream Autoware publishes
base images (`ghcr.io/autowarefoundation/autoware:core-devel-humble-<tag>`,
etc.); Open AD Kit builds on top of them:

```text
upstream autoware core-devel ──► universe-common-devel ──► <component>-devel   (colcon build of that component's packages)
                                                                  │
upstream autoware runtime base ──► universe-common ──────────────►└─► <component>   (runtime: copy install/, drop build deps)
```

Every component Dockerfile has two stages: a `-devel` stage that compiles
the component's packages (`colcon build --base-paths ...`), and a slim
runtime stage that copies only `install/` onto `universe-common`.
`docker-bake.hcl` defines the targets and groups (`default`, `component`,
`planning`, ...). `UPSTREAM_TAG` pins which Autoware release the images
match. ROS distros: **Humble (default)** and **Jazzy**.

All images install Autoware under **`/opt/autoware/...`**, and the compose
files refer to those paths. That's why an arbitrary Autoware image (for
example one with its install under `/home/aw/autoware/install`) can't simply
be dropped in as a replacement.

**Tags** (details in `docs/getting-started/container-images.md`):

| Tag | Meaning |
|---|---|
| `planning-control-humble-v2.0.0` | Immutable release: use for reproducibility |
| `planning-control-humble` / `planning-control` | Latest stable alias (`planning-control` = default distro) |
| `planning-control-amd64-humble` | Mutable per-arch CI tag: **this is what a source checkout uses** |
| `sensing-perception-cuda-humble` | CUDA variant, amd64 only |

### 3.2 Layer 2: deployments (`deployments/`)

A deployment = **a Compose file + a `config.env` + a `deployment.json`**.

**Base + overlay pattern.** `deployments/base/docker-compose.yaml` defines
the shared Autoware services once. Each deployment `include:`s the base and
adds or overrides only what differs:

```text
deployments/base/docker-compose.yaml
  map-check   one-shot: fail fast if the map files are missing
  map         tier4_map_component.launch.xml        (localization-mapping image)
  planning    tier4_planning_component.launch.xml   (planning-control image)
  control     tier4_control_component.launch.xml    (planning-control image)
  vehicle     tier4_vehicle_launch vehicle.launch.xml (vehicle-system image)
  system      tier4_system_component.launch.xml     (vehicle-system image)
  api         tier4_autoware_api_component.launch.xml (api image)
  visualizer  RViz + VNC + noVNC                     (visualizer image)
        ▲
        │ include:
deployments/planning-simulation/docker-compose.yaml
  + simulator tier4_simulator_component.launch.xml  (simulator image)
```

Each service runs **one Autoware "component launch file"**
(`autoware_launch/.../tier4_*_component.launch.xml`). Together they are the
same thing as the monolithic `autoware.launch.xml`, just split across
containers.

**How the containers talk.** Every service uses:

- `network_mode: host`: ROS 2 DDS traffic goes over the host network stack.
- `ipc: host`: shared memory is available across containers.
- `pid: service:map`: all services share the `map` container's PID namespace.
- `runtime.env`: `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`, **`ROS_DOMAIN_ID=1`**,
  and **`CYCLONEDDS_NETWORK_INTERFACE=lo`**. By default DDS stays on loopback,
  so the stack is single-host and doesn't leak onto, or pick up traffic from,
  the LAN.
- `cyclonedds.xml`: the CycloneDDS tuning, mounted read-only into each container.

**Two env files, two jobs:**

| File | Read by | Contains |
|---|---|---|
| `<deployment>/config.env` | Compose variable interpolation (`${MAP_PATH}`, `${VEHICLE_MODEL}`, ...) | Launch arguments, map paths, feature flags |
| `base/runtime.env` | Inside each container (`env_file:`) | Only ROS/DDS runtime variables |

**`deployment.json`** tells the CLI what this deployment needs: which compose
files (plus GPU overlay files), which services to start, a `waitTimeout`,
supported architectures, distros and GPU policy, and the **data** to download
(URL, sha256, the env var that names its destination, required files).

**The curated deployments:**

| Deployment | What it shows | Services (beyond the base) | GPU | Data downloaded |
|---|---|---|---|---|
| `planning-simulation` | Plan and drive on a map against a dummy vehicle; set goals in RViz | `simulator` | none | `sample-map-planning` |
| `logging-simulation` | Replay a recorded rosbag through sensing → perception → localization | `sensing`, `perception`, `localization`, `rosbag` | optional (`--gpu` → CUDA perception) | sample map, sample rosbag, CenterPoint model |
| `scenario-simulation` | Run a Scenario Simulator v2 scenario against Autoware, junit result | `simulator`, `scenario_simulator` | none | Kashiwanoha map |
| `carla-simulation` | Closed loop with CARLA 0.9.16: full sensing→control | `carla`, `carla-interface`, `carla-map-loader`, `sensing`, `perception`, `localization` | **required** (amd64, Humble only) | Town01 map |
| `zenoh-bridge` | Edge ↔ cloud: bridge two isolated ROS networks over Zenoh, remote viz/teleop | edge: `autoware` (upstream monolithic image), `scenario_simulator`, `edge_zenoh_bridge`; cloud: `visualizer`, `cloud_zenoh_bridge`, `teleop` (separate Docker networks, does not use the base) | none | (reuses the scenario map) |

`zenoh-bridge` is **not** in `openadkit.json`. You run it with its own
`cloud.sh` / `edge.sh` scripts, not with `./openadkit run`.

### 3.3 Layer 3: the CLI (`openadkit` + `cli/`)

```text
./openadkit <cmd>
   │
   ├─ install / upgrade / setup   → handled in Bash (release download, sha256 check, apt/Docker/NVIDIA setup)
   └─ everything else             → python3 cli/main.py
```

**What `./openadkit run planning-simulation` actually does:**

1. **Load manifests.** Reads `openadkit.json` and `deployments/planning-simulation/deployment.json`,
   validates them strictly (unknown keys are rejected), and warns if you've
   locally modified a deployment's files.
2. **Select.** Picks the ROS distro (`--ros-distro`, default `humble`), the
   host architecture, and GPU mode (`--gpu`). Checks these against the
   deployment's requirements.
3. **Resolve images.** Sets `PLANNING_CONTROL_IMAGE=...`, `VISUALIZER_IMAGE=...`, etc.
   - In a **source checkout** these are `ghcr.io/autowarefoundation/openadkit:<target>-<arch>-<distro>`.
   - In a **release bundle** they're the exact pinned tags for that release.
4. **Render.** Runs `docker compose ... config` to prove the files are valid
   (this step is the whole of `validate`).
5. **Fetch data.** Downloads the map (and anything else listed), checks its
   sha256, validates the archive layout, and publishes it atomically to the
   path in `config.env` (for example `$HOME/autoware_map/sample-map-planning`).
   It skips the download if valid data is already there. Use `--force` to
   replace existing data.
6. **Pull images** (`--pull missing|always|never`, default `missing`).
7. **Start.** Resets one-shot services, then runs
   `docker compose up --detach --wait --wait-timeout <waitTimeout>`.
   The CLI returns only after every container is healthy, or fails.
8. **Save state.** Remembers the distro and GPU choice so `status`, `logs`
   and `stop` reuse them.

The Compose project name is `openadkit-<deployment>`, so you can always fall
back to plain `docker compose -p openadkit-planning-simulation ...`.

### 3.4 Layer 4: CI and releases (`.github/`)

- **`build-all-images.yaml` / `build-single-image.yaml`**: build every bake
  group per distro and architecture, push per-arch tags to GHCR, then combine
  them into multi-arch manifests.
- **`release.yaml`** + `.github/scripts/release_plan.py` and friends: a
  release doesn't rebuild anything. It **promotes** already-built images to
  `vX.Y.Z` tags and packages a **release bundle** (CLI + deployments with the
  image tags pinned) for each distro. The bundle is what `openadkit install`
  downloads.
- **`lint.yaml`**: shellcheck, hadolint, yamllint, markdownlint, actionlint, pytest.
  **`scan.yaml`**: Trivy security scan.
  **`deploy-docs.yaml`**: publishes the MkDocs site.

### 3.5 Layer 5: platforms (`platforms/`)

The same idea (Autoware split into containers), but on **Red Hat AutoSD**,
an automotive Linux. There, containers are run by **Podman under systemd
through Quadlet `.container` units**, not by Docker Compose, and the OS image
is built with `automotive-image-builder` (`aib/*.aib.yml`). See section 8.

---

## 4. One picture of a running planning simulation

```text
                          host network, DDS domain 1, CycloneDDS on loopback (lo)
 ┌────────────────────────────────────────────────────────────────────────────────────┐
 │  autoware-map ◄── pid namespace shared by all ───────────────────────────────┐    │
 │  (map server)                                                                 │    │
 │       │ /map/*                                                                │    │
 │       ▼                                                                       │    │
 │  autoware-planning ──trajectory──► autoware-control ──control_cmd──►          │    │
 │       ▲                                                   autoware-vehicle    │    │
 │       │ objects, ego pose                                       │             │    │
 │  autoware-simulator (dummy vehicle + dummy perception) ◄────────┘             │    │
 │                                                                               │    │
 │  autoware-system (diagnostics, MRM)     autoware-api (AD API)                 │    │
 │                                                                               │    │
 │  autoware-visualizer: RViz → VNC :5999 → websockify/noVNC :6080 ─────────────┘    │
 └────────────────────────────────────────────────────────────────────────────────────┘
                                          │
                       browser: https://localhost:6080/vnc.html  (password: openadkit)
```

---

## 5. How to use it

### 5.1 Prerequisites

- Ubuntu 22.04 or 24.04, amd64 or arm64.
- Docker with the Compose plugin; your user in the `docker` group.
- For GPU deployments: an NVIDIA driver plus the NVIDIA Container Toolkit
  (`docker info` must list the `nvidia` runtime).
- `./openadkit setup [--gpu] --verify` installs all of this with sudo. **Skip
  it if Docker and NVIDIA are already set up.** On a shared machine it can
  edit sysctl files and restart Docker.

### 5.2 Day-to-day commands (from a source checkout)

```bash
./openadkit list                                # what can I run?
./openadkit validate planning-simulation        # check config without starting anything
./openadkit fetch planning-simulation           # only download the data
./openadkit run planning-simulation             # fetch + pull + start + wait for healthy
./openadkit status planning-simulation          # container states
./openadkit logs planning-simulation --follow   # stream logs
./openadkit stop planning-simulation            # stop and remove containers

# variants
./openadkit run logging-simulation --gpu        # CUDA perception overlay
./openadkit run planning-simulation --ros-distro jazzy
./openadkit run planning-simulation --pull always   # refresh images
```

Then open **`https://localhost:6080/vnc.html`** (password `openadkit`, and
accept the self-signed certificate). In RViz, set a **2D Goal Pose** and
engage. In `planning-simulation` the vehicle starts engaged
(`INITIAL_ENGAGE_STATE=true`).

### 5.3 Running on a remote server

noVNC binds to **`127.0.0.1` only** (`WEBSOCKIFY_BIND` defaults to
`127.0.0.1`), so tunnel to it rather than browsing to the server's IP:

```bash
ssh -L 6080:localhost:6080 "$OAK_SERVER"   # keep this open
# on the server:
cd "$OAK_REPO_DIR" && ./openadkit run planning-simulation
# on your laptop: https://localhost:6080/vnc.html
```

Server values (`OAK_SERVER`, `OAK_REPO_DIR`, ...) come from the git-ignored
`.env` (see `.env.example`). Notes from the test server, checked on 2026-10-16:

- RTX 3060 12 GB and the NVIDIA runtime are present, and it has internet
  access to ghcr.io.
- On a shared server, a CARLA started by someone else may already use
  **port 2000** and GPU memory. `carla-simulation` would collide with it:
  check first, or move ours with `CARLA_RPC_PORT`/`CARLA_WORLD_PORT` in
  `deployments/carla-simulation/config.env`.
- `planning-simulation` and `scenario-simulation` need no GPU, and DDS
  stays on `lo` / domain 1, so they're isolated from other people's ROS
  traffic.
- An existing in-house `.../autoware:3.0` image can't replace the
  component images, because it uses different install paths (see 3.1).

### 5.4 Where data goes

| Deployment | Path on the host |
|---|---|
| planning-simulation | `~/autoware_map/sample-map-planning` |
| logging-simulation | `~/autoware_map/sample-map-rosbag`, `~/autoware_map/sample-rosbag`, `~/autoware_data/lidar_centerpoint` |
| scenario-simulation | `~/autoware_map/kashiwanoha_map`; results go to `deployments/scenario-simulation/output/` |
| carla-simulation | `~/autoware_data/maps/Town01` |

These come from `MAP_PATH` / `DATA_PATH` / `ROSBAG_PATH` in each `config.env`.

---

## 6. Customizing

| I want to... | Do this |
|---|---|
| Change a launch flag (vehicle model, controller, perception on or off) | Edit `deployments/<name>/config.env`. The CLI warns that the deployment was modified, and that's expected. |
| Use a different image for one component | Export the variable before running, e.g. `PLANNING_CONTROL_IMAGE=myrepo/pc:dev ./openadkit run ...`. The image must keep Autoware under `/opt/autoware`. |
| Use my own map | Point `MAP_PATH` at a folder containing `lanelet2_map.osm` and `pointcloud_map.pcd` (the names are set by `LANELET2_MAP_FILE`, `POINTCLOUD_MAP_FILE`). |
| Talk to the stack from another machine | Set `CYCLONEDDS_NETWORK_INTERFACE` in `deployments/base/runtime.env` to a real interface (e.g. `eth0`), and use `ROS_DOMAIN_ID=1` on the other side. |
| Build images from my own Autoware source | `docker buildx bake -f components/docker-bake.hcl planning` (see `docs/development/build-from-source.md`), then run with the local tags. |
| Add a new deployment | Create `deployments/<new>/` with a compose file that `include:`s `../base/docker-compose.yaml`, plus a complete `config.env` and a `deployment.json`, and register it in `openadkit.json` (see `docs/deployments/custom-deployment.md`). |
| Bypass the CLI | `docker compose -p openadkit-<name> --env-file deployments/<name>/config.env -f deployments/<name>/docker-compose.yaml up -d` |

---

## 7. Troubleshooting quick hits

- **`map-check: missing or empty ...`**: the map isn't where `MAP_PATH`
  points. Run `./openadkit fetch <deployment>`.
- **`run` times out waiting**: look at `./openadkit logs <deployment>`.
  The usual causes are a slow first start or a crash-looping service
  (all services use `restart: on-failure`).
- **Blank RViz or noVNC unreachable**: on a remote host, use the SSH tunnel
  (5.3). Check that nothing else is using port 6080.
- **`requires --gpu`**: that deployment's `deployment.json` has
  `"gpu": "required"`.
- **No topics visible from your own terminal**: you need `ROS_DOMAIN_ID=1`,
  CycloneDDS, and loopback, the same as `base/runtime.env`.

---

## 8. The AutoSD / R-Car X5H platform (most recent work)

`platforms/autosd/x5h/` ports Open AD Kit to a real automotive SoC, the
**Renesas R-Car X5H**, running **AutoSD 10**. It's a separate world from
the Docker deployments above: no Compose and no CLI. It uses a custom OS
image, Podman/Quadlet units, and board scripts. The pieces:

```text
                 R-Car X5H SoC
 ┌──────────────────────────────────────────┐        ┌───────────────────────────┐
 │ Cortex-A cores: AutoSD 10 Linux           │        │ Companion host (x86 + GPU) │
 │  ├─ Autoware / VisionPilot containers     │◄──LAN─►│  CARLA, ROS bridge,        │
 │  │   (Podman + Quadlet, DDS domain 1)     │        │  demo/orchestration scripts│
 │  ├─ domain_bridge  (domain 1 ⇄ domain 2)  │        └───────────────────────────┘
 │  ├─ NPU: VisionPilot via ONNX Runtime     │
 │  └─ rpmsg-eth: tap0 ── IP over RPMsg ──┐  │
 │                                        ▼  │
 │ Cortex-R52 (realtime): FreeRTOS "Safety  │
 │  Island": trajectory follower, DDS dom 2 │
 └──────────────────────────────────────────┘
```

| Topic | Doc | One-line idea |
|---|---|---|
| Kernel and OS image | `x5h/README.md` | Renesas BSP kernel 6.1.102 rebuilt as `6.1.102-autosd` (adds SELinux, nftables, ...), checked off-board by a QEMU gate |
| Realtime core | `rpmsg-dualboot.md` | FreeRTOS on the CR52; Linux talks to it over RPMsg; `rpmsg-eth` turns that into a normal network link (`tap0`) |
| Boot | `selfboot.md` | Boots from UFS storage; three sticky **roles**: `demo` (CES booth stack), `dev` (MRM stack, started by hand), `yocto` (vendor image). Switch with `x5h-role set <role> --reboot`. |
| MRM stack | `component-stack.md` | Five Quadlet units; Autoware plans, the CR52 follows the trajectory; `x5h-stack-smoke.sh drive` checks that the emergency stop (MRM) works |
| Before/after demo | `mrm-before-after-demo.md` | Same scenario on two CR52 firmware profiles, compared by stop distance |
| NPU | `npu-bringup.md`, `ai/README.md` | Running VisionPilot on the NPU (the vendor SDK is NDA material and isn't in the repo) |
| CES 2027 demo | `x5h/README.md` "CES 2027 demo role" | VisionPilot on the NPU + Safety Island on the CR52, fed by CARLA; operated with `x5h-ces2027-demo.sh` |
| S-CORE | `score/` | The Eclipse S-CORE launch manager supervises VisionPilot and switches to a fallback that latches the Safety Island fault |

Every board script prints exactly one result line (a **marker**), such as
`X5H_DRIVE_PASS ...` or `X5H_CES_DEMO_FAIL reason=<slug>`. That's how you
judge a run. Host-side tests: `bash platforms/autosd/x5h/tests/run.sh`
should print `ALL_TESTS_PASS`.

---

## 9. Glossary

| Term | Meaning |
|---|---|
| **Component** | One functional block of Autoware packaged as one image |
| **Deployment** | A compose + config + manifest that runs a set of components for one use case |
| **Base** | `deployments/base`: the services shared by every deployment |
| **Component launch** | `tier4_*_component.launch.xml`: the slice of Autoware one container runs |
| **Release bundle** | A tarball containing the CLI and deployments with pinned image tags, installed by `openadkit install` |
| **DDS domain** | ROS 2 isolation ID. Open AD Kit uses `1`. |
| **MRM** | Minimal Risk Maneuver: Autoware's emergency stop behavior |
| **AutoSD** | Red Hat's automotive Linux distribution (CentOS Stream based) |
| **Quadlet** | systemd generator that turns `.container` files into Podman services |
| **CR52** | The Cortex-R52 realtime core on the X5H ("Safety Island") |
| **SOAFEE** | Arm-led initiative for cloud-native automotive software; Open AD Kit is its first blueprint |

## 10. What to read next

1. `README.md`: quickstart.
2. `deployments/base/docker-compose.yaml` + `deployments/planning-simulation/`: the smallest complete example.
3. `cli/main.py` → `cli/compose.py`: how `run` works (about 600 lines in total).
4. `components/docker-bake.hcl` + `docs/development/build-from-source.md`: how images are built.
5. `docs/deployments/custom-deployment.md`: making your own deployment.
6. `platforms/autosd/x5h/README.md` → `selfboot.md` → `component-stack.md`: the hardware port.
