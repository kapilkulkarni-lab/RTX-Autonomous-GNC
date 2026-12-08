# AVC Mission Bird Dog – GNC Simulation

Simulation and offboard-control stack for the GNC team (path planning and drone control) for the 2026–27 Raytheon AVC. Everything runs on Ubuntu 24.04, either natively or in WSL2 on Windows. Stack: PX4 SITL + Gazebo Harmonic + ROS 2 Jazzy, bridged by the Micro XRCE-DDS agent.

## What's in here

| File | What it does |
|---|---|
| `setup_gnc_env.sh` | One-time setup. Builds the XRCE agent, the Python venv, and the ROS 2 workspace (px4_msgs, comms' avc_msgs, avc_interfaces, gnc_offboard), and adds the `gnc` shortcut. Safe to re-run. |
| `gnc.repos` | vcstool manifest pinning comms' `avc-comms-ws` (source of `avc_msgs`) to an exact commit. |
| `start_sim.sh` | Starts Gazebo, PX4, the agent and a dev shell in one tmux window. `-H` runs without the Gazebo window; `-M` also runs the mission (settings menu, then a second window with camera_fov, mission_manager, the state and a command shell). |
| `doctor.sh` | Health check. Run it while the sim is up and it reports what's working and what isn't: builds, processes, agent count, and whether ROS 2 can see PX4's topics. |
| `gnc_env.sh` | Loads ROS 2, the workspace and the venv in the right order. You normally just type `gnc`. |
| `generate_avc_world.py` | Builds a random AVC field (15×15 yd, start zone, dice, obstacles 5 ft apart) plus a JSON manifest of ground truth. |
| `gnc_offboard/` | ROS 2 package: `frames.py` (field ENU ↔ PX4 NED, tested), `trajectory.py` (time-defined smoothstep cubic guidance, GNC Notes 5.5, tested) `mission_manager` (the mission state machine, see [Flying mission_manager](#flying-mission_manager-sitl)), `guidance/px4_interface.py` (arming, offboard handshake, setpoints) and the search-pattern executables (`search_base.py`). Waypoint guidance defaults to `cubic`; `-p guidance:=carrot` gives the old constant-speed setpoint. See `docs/cubic_vs_carrot.png`. |
| `tools/plot_field.py` | Draws the field from the manifest; with `--waypoints` or `--path`, checks a path against inflated obstacles and marks violations. |
| `tools/plot_flight.py` | Plots a PX4 flight log (newest by default) on the field: path, altitude, speed, tracking error. Compare up to 3 logs. |
| `requirements-gnc.txt` | Python packages for the venv (numpy pinned below 2 for ROS 2 Jazzy). |

## Install (once per computer)

All commands go in an **Ubuntu (WSL) terminal**, not PowerShell. The prompt should look like `you@PC:~$`.

**Step 0, Windows only:** install WSL with Ubuntu 24.04 by running `wsl --install -d Ubuntu-24.04` in PowerShell, then reboot and open "Ubuntu" from the Start menu.

**Step 1: PX4 and Gazebo** (about 30–60 min, mostly downloading)
```bash
mkdir -p ~/dev && cd ~/dev
git clone https://github.com/PX4/PX4-Autopilot.git --recursive
bash ./PX4-Autopilot/Tools/setup/ubuntu.sh
```
Close and reopen the terminal afterwards. Then run `cd ~/dev/PX4-Autopilot && make px4_sitl gz_x500` once to check it works, and type `shutdown` at the `pxh>` prompt to exit.

**Step 2: ROS 2 Jazzy**
```bash
sudo apt update && sudo apt install -y software-properties-common curl
sudo add-apt-repository -y universe
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
  -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] \
http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" \
  | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null
sudo apt update
sudo apt install -y ros-jazzy-desktop ros-dev-tools
echo 'source /opt/ros/jazzy/setup.bash' >> ~/.bashrc
```

**Step 3: this repo**
```bash
cd ~/dev
git clone <THIS_REPO_URL> avc-gnc
cd avc-gnc
./setup_gnc_env.sh
```
The first run takes 10–20 min, most of it building px4_msgs. It ends by printing `OK: rclpy + px4_msgs + avc_msgs + avc_interfaces import`. Open a new terminal when it's done.

**Step 4: comms messages (`avc_msgs`)**

`setup_gnc_env.sh` already does this step; the commands are here so you can do it by hand or check it.
`avc_msgs` (Intent, MissionState, NfcResult, LlmHeartbeat) belongs to Comms and lives in the
`avc-comms-ws` repo on code.vt.edu. `gnc.repos` pins it to one commit (currently `366e2ba` on
`parser-bridge-quadrant-masks`). You need code.vt.edu access with your Git credentials cached;
never put a token in a file. Only `avc_msgs` is linked into the workspace, and it must be built
before `gnc_offboard`. **Never edit files in `avc_msgs`**; send field changes to Comms instead.
```bash
deactivate 2>/dev/null
vcs import ~/dev < ~/dev/avc-gnc/gnc.repos          # clones ~/dev/avc-comms-ws at the pinned commit
ln -sfn ~/dev/avc-comms-ws/src/avc_msgs   ~/dev/ros2_ws/src/avc_msgs
ln -sfn ~/dev/avc-gnc/avc_interfaces      ~/dev/ros2_ws/src/avc_interfaces
cd ~/dev/ros2_ws
colcon build --packages-select avc_msgs                       # first
colcon build --packages-select avc_interfaces gnc_offboard    # then GNC's packages
source install/setup.bash
ros2 interface show avc_msgs/msg/MissionState
```

## Daily use

```bash
~/dev/avc-gnc/start_sim.sh              # sim with the current world
~/dev/avc-gnc/start_sim.sh -H           # same, no Gazebo window (much lighter)
~/dev/avc-gnc/start_sim.sh -c 3 -s 12 -k ne   # new world: challenge 3, seed 12, NE start
~/dev/avc-gnc/start_sim.sh -M          # sim + mission: pick the run's settings, then fly
~/dev/avc-gnc/start_sim.sh -M -y       # same, with the last run's settings (no menu)
~/dev/avc-gnc/start_sim.sh stop         # shut everything down
gz sim -g                               # open the Gazebo window on a headless sim
```
**One-command mission run (`-M`).** A menu sets the world (keep, or new challenge / seed /
corner), the Gazebo window, the target color, whether to send the `retrieve` automatically,
`search_pattern`, `search_rows_along`, `search_altitude_m`, `cruise_speed_mps`, `max_accel_mps2`,
`descent_rate_mps`, `face_center` and `search_over_obstacles` (blank = `mission.yaml`'s value),
camera_fov's `wrong_color_first` and noise, and extra `-p` arguments for either node. Number
fields only take numbers and go to ROS as decimals (`1` becomes `1.0`). A new world with an empty
seed gets a random seed, shown in the menu and saved, so `-M -y` repeats the same world (the seed
also picks the start corner when that is random). Choices are saved in
`~/.config/avc_sim/mission.env` and shown next time; `-c/-s/-k/-H` on the command line override
the menu's world and Gazebo choices. A second tmux window, `mission`, then opens:

| Pane | Runs |
|---|---|
| top left | `camera_fov` (Perception stand-in), once PX4 is up |
| top right | `mission_manager` with the chosen parameters, once PX4 is up |
| bottom left | `/mission/state` echo |
| bottom right | command shell: sets `COM_RC_IN_MODE 4` in PX4, then sends `intent retrieve <target>` if auto-start is on |

Send intents from any `gnc` shell with `intent` (a menu) or directly: `intent retrieve blue`,
`intent update_only red`, `intent pause`, `intent resume`, `intent return_to_start`,
`intent abort`. It picks a fresh
`intent_id` each time. Each pane's command is typed into its shell, so Ctrl+C and then Up + Enter
restarts it (edit the line first to change a parameter). Ctrl+b n / p switches between the `sim`
and `mission` windows.

Without `-M`: once PX4's pane settles, fly from the dev pane (bottom right): `ros2 run gnc_offboard mission_manager`,
then start it with a `retrieve` intent (full steps in [Flying mission_manager](#flying-mission_manager-sitl)).
To fly a fixed search pattern instead: `ros2 run gnc_offboard mission_lawnmower` (see
[Comparing fixed search patterns](#comparing-fixed-search-patterns)).
Quick manual test in the PX4 pane: `commander takeoff`, then `commander land`.

**tmux keys:** Ctrl+b then an arrow key switches panes, Ctrl+b z zooms a pane, Ctrl+b d detaches (`tmux attach -t avc` to return). For mouse support: `echo 'set -g mouse on' >> ~/.tmux.conf`.

**After a `git pull`:** if `gnc_offboard` changed, rebuild it (takes seconds):
```bash
deactivate 2>/dev/null; cd ~/dev/ros2_ws && colcon build --packages-select gnc_offboard; gnc
```
If `gnc.repos` changed (new comms pin) or `avc_interfaces` changed, re-import and rebuild in order:
```bash
deactivate 2>/dev/null; vcs import ~/dev < ~/dev/avc-gnc/gnc.repos
cd ~/dev/ros2_ws && colcon build --packages-select avc_msgs avc_interfaces gnc_offboard; gnc
```

## Projected camera view and searched ground

### Quick start: run a mission with camera coverage

Run these commands in **Ubuntu/WSL terminals** after completing the installation
above. `gnc` loads ROS 2, the built workspace, the Python venv, and project paths
for the current terminal. RViz is not required.

1. **Build once after adding or updating the camera feature:**

   ```bash
   gnc
   deactivate 2>/dev/null
   cd ~/dev/ros2_ws
   colcon build --packages-select gnc_offboard --symlink-install
   gnc
   ```

2. **Start the simulator:**

   ```bash
   cd ~/dev/avc-gnc
   ./start_sim.sh
   ```

   Wait for PX4 to report `Ready for takeoff!`.

3. **Start the camera observer in a separate Ubuntu terminal:**

   ```bash
   gnc
   ros2 run gnc_offboard camera_fov
   ```

   Leave this running before and during the mission.

4. **Run the mission in the simulator's bottom-right dev pane:**

   ```bash
   ros2 run gnc_offboard mission_lawnmower
   ```

   Gazebo displays **cyan = down camera's current footprint**, **magenta = D455's
   current footprint** and **orange = searched ground** (either camera). For a headless sim (`./start_sim.sh -H`), open its viewer from
   another terminal with `gz sim -g`.

5. **After landing, press Ctrl+C in the camera terminal** to save the coverage
   JSON and full-map PNG. See the plot-access commands below. When finished,
   stop the simulator from another terminal:

   ```bash
   ~/dev/avc-gnc/start_sim.sh stop
   ```

### Added camera files

Paths below are relative to the repository root.

| File | Purpose |
|---|---|
| `gnc_offboard/config/cameras.yaml` | **The one camera config**: the D455 (forward-tilted) and the down camera, as `CameraModel` parameters. Read by `camera_fov` and `mission_manager` (`cameras_file`). |
| `gnc_offboard/gnc_offboard/camera_model.py` | Camera geometry in the `CameraModel` dataclass (its built-in defaults are only fallbacks). Projects the view onto the ground and accumulates searched cells (`CoverageGrid`, also the mission's coverage memory). Independent of ROS. |
| `gnc_offboard/gnc_offboard/camera_fov.py` | ROS 2 sim node. Reads PX4 odometry, projects both cameras, handles live parameters, publishes coverage, draws Gazebo markers, saves results, and stands in for Perception (dice map, target_relative, color check, obstacles, heartbeat). Does not send flight commands. |
| `gnc_offboard/gnc_offboard/coverage_plot.py` | Creates the north-up, bird's-eye PNG showing the full field and searched ground. |
| `tools/plot_camera_coverage.py` | Command-line tool to regenerate a PNG from saved coverage JSON. |
| `gnc_offboard/test/test_camera_model.py` | Tests projection geometry, attitude and mount transforms, clipping, coverage accumulation, and parameter validation. |

`gnc_offboard/setup.py` registers the `camera_fov` command, and
`gnc_offboard/package.xml` declares its dependencies.

### Camera defaults and configuration before a run

Camera geometry lives in **`gnc_offboard/config/cameras.yaml`**, one entry per camera
(`d455`, `down`); edit it (and rebuild) to change both `camera_fov` and `mission_manager`.
Startup/output defaults are in `camera_fov.py`.

| Parameter (per camera) | d455 | down | Meaning |
|---|---|---|---|
| `hfov_deg` | `90.0` | `120.0` (TBD) | Horizontal field of view, degrees |
| `vfov_deg` | `65.0` | `120.0` (TBD) | Vertical field of view, degrees |
| `pitch_down_deg` | `45.0` (TBD) | `90.0` | Camera pitch downward relative to the vehicle |
| `forward_m`, `right_m`, `down_m` | `0.0` (TBD) | `0.0` (TBD) | Mount translation, body FRD, metres |
| `yaw_right_deg`, `roll_deg` | `0.0` | `0.0` | Camera yaw right / roll, degrees |
| `max_range_m` | `6.0` (TBD) | `6.0` (TBD) | Horizontal range Perception detects dice at, metres |

Translations use vehicle body axes (forward, right, down). The model also applies
the vehicle's actual roll, pitch and yaw from PX4 odometry. To try other geometry for one
run, override per camera at startup (sim only; `mission_manager` keeps the file's values):

```bash
gnc
ros2 run gnc_offboard camera_fov --ros-args \
  -p down.hfov_deg:=100.0 -p down.vfov_deg:=100.0 -p d455.pitch_down_deg:=35.0
```

Other parameters must be set at startup: `cameras_file` ('' = installed cameras.yaml),
`resolution_m` (0.25 m grid),
`ground_z_m` (0 m field ENU), `manifest` (field manifest path),
`output` (JSON output path; PNG uses the same stem),
`odometry_topic` (`/fmu/out/vehicle_odometry`), and `gazebo_markers` (true).
For example, choose a finer grid and preserve this run under a distinct name:

```bash
ros2 run gnc_offboard camera_fov --ros-args \
  -p resolution_m:=0.1 \
  -p output:="$HOME/dev/avc-gnc/plots/camera_run_01.json"
```

### Inspect and edit settings during a run

With `camera_fov` running, open another Ubuntu terminal. All geometry parameters
in the table above can be changed live, per camera (`<camera>.<parameter>`), along with the
Perception stand-in switches `drop_detections` and `heartbeat`:

```bash
gnc
ros2 param list /camera_fov
ros2 param get /camera_fov down.hfov_deg
ros2 param set /camera_fov down.hfov_deg 100.0
ros2 param set /camera_fov d455.pitch_down_deg 55.0
ros2 param set /camera_fov d455.max_range_m 8.0
ros2 param set /camera_fov drop_detections true
```

These changes affect subsequent observations; existing searched coverage is
retained. Live changes affect `camera_fov` only, do not modify `cameras.yaml`, and do not
persist after a restart. FOV values must be greater than 0 and less than 179 degrees. Restart the
node to change grid/output settings or to begin with an empty coverage grid.

### Save and open the camera plot

After landing, **Ctrl+C in the camera terminal** exports:

- `~/dev/avc-gnc/plots/camera_coverage.png`: full-field, north-up bird's-eye map
  with searched ground highlighted, a blue dotted drone trajectory, obstacles,
  targets, and the start zone. The header reports covered area and percentage
  of the full arena, and whether the target centre entered an observed sensor
  footprint. This is geometric coverage, not image-based target recognition.
- `~/dev/avc-gnc/plots/camera_coverage.json`: searched cell coordinates, grid
  resolution, approximate searched area, field manifest, recorded vehicle
  trajectory (`trajectory_enu`), and exact footprint-based `target_found` status.

Older JSON files do not contain a trajectory or exact target observation. Their
plots state that the path was not recorded and label target coverage as a grid
estimate. New runs record the actual observed vehicle path; data gaps appear as
breaks in the dotted line. Coverage uses the full rectangular arena area as the
denominator, including obstacle footprints; edge cells are clipped to the arena.

The PNG is generated from coverage data, independently of the Gazebo window and
its viewing angle. In WSL, open the plots folder in Windows Explorer and
double-click `camera_coverage.png`:

```bash
cd ~/dev/avc-gnc/plots
explorer.exe .
```

Each camera-node session starts with empty coverage. Multiple missions during
one session accumulate together. Files are overwritten when that session stops;
while the node is running, existing files still contain the previous saved
session. Use a distinct `output` filename to retain separate runs.

Regenerate the PNG from an existing JSON without rerunning the simulation:

```bash
gnc
cd ~/dev/avc-gnc
python tools/plot_camera_coverage.py

# Or select a saved run and an output PNG:
python tools/plot_camera_coverage.py plots/camera_run_01.json \
  -o plots/camera_run_01.png
```

### ROS outputs and model limits

### Target detection interface

`avc_interfaces/msg/TargetDetection` is the shared message definition for the
simulated camera and future real perception. It contains `std_msgs/Header header`,
`bool found`, and `geometry_msgs/Point position`.

The camera node publishes `/camera/target_detection` at 2 Hz. Before the configured
target centre enters an observed footprint, `found` is false and position must be
ignored. After observation, `found` remains true and position contains the manifest
target ground location in field ENU metres (`header.frame_id = map`). The origin
is the field center. Position x is east, y is north, and z is up. The coverage
JSON saves each recorded die as `position_enu` in the same frame.
The timestamp is publication time, not first detection time. Restarting the camera
node resets detection and coverage. This is geometric detection without occlusion
or image recognition; no mission or trajectory commands are sent.

Publisher and future subscribers should use RELIABLE, TRANSIENT_LOCAL,
KEEP_LAST depth 1. A late subscriber receives the latest retained status while
the publisher is running. Detection uses each accepted odometry sample; status
publication can add up to approximately 0.5 seconds of delay.

For an existing installation, add the interface package to the workspace and build
both packages (Ubuntu/WSL):

```bash
gnc
deactivate 2>/dev/null
ln -sfn "$AVC_SIM_DIR/avc_interfaces" "$GNC_WS/src/avc_interfaces"
cd "$GNC_WS"
colcon build --packages-select avc_interfaces gnc_offboard --symlink-install
gnc
ros2 interface show avc_interfaces/msg/TargetDetection
```

Start the simulator and `camera_fov` as above, then inspect status in another terminal:

```bash
gnc
ros2 topic echo /camera/target_detection --qos-reliability reliable --qos-durability transient_local
```

New installations link both packages automatically through `setup_gnc_env.sh`.

### Footprint and coverage outputs

`/camera/footprint` is a `geometry_msgs/PolygonStamped` in field ENU (`map`).
`/camera/searched` is a `nav_msgs/OccupancyGrid`: 100 means searched, 0 means
not yet searched, and -1 means outside the field. To inspect their rates:

```bash
gnc
ros2 topic hz /camera/footprint
# Ctrl+C, then:
ros2 topic hz /camera/searched
```

Coverage and area are approximate, based on grid-cell centres and received
odometry samples. The footprint intersects a flat ground plane, clips to field
bounds and range, and handles views crossing the horizon. It does not model
lens distortion, terrain or obstacle occlusion, or add an image sensor to Gazebo.
Stale odometry clears the current footprint after one second; historical coverage
remains visible.

## Plotting

Run these in the dev pane (`gnc` active). PNGs go to `plots/` (git-ignored); add `--show` to open a window.

```bash
cd ~/dev/avc-gnc
tools/plot_field.py                                    # the current world
tools/plot_field.py --waypoints "-6.1,6.1, -3,2.5"     # check a path (field x,y pairs)
tools/plot_field.py --path my_path.json --inflate 0.6  # JSON [[x,y],...] or CSV; exit code 1 if it hits anything
tools/plot_flight.py                                   # newest SITL flight log
tools/plot_flight.py cubic.ulg carrot.ulg --labels cubic,carrot   # side by side
```

The same pieces are importable for planner work: `gnc_offboard.field_map.FieldMap` (obstacles,
`clearance(x, y)`, `path_violations(path, inflate)`), `gnc_offboard.flight_log.load_ulog`, and
`gnc_offboard.plotting.draw_field / draw_path`. `inflate` defaults to 0.5 m (x500 radius ~0.35 m
plus 0.15 m margin). Flight logs live in `~/dev/PX4-Autopilot/build/px4_sitl_default/rootfs/log/`;
copy ones worth keeping somewhere safe, since `make distclean` deletes them.

## Flying mission_manager (SITL)

`mission_manager` is the one node that flies the mission (spec: `docs/mission_manager_outline.md`).
It flies STANDBY → PREFLIGHT → TAKEOFF → SEARCHING → APPROACHING → DESCENDING → ON_DIE_TEST →
LIFTOFF → RETURNING → LANDING → RETURN_CONFIRMED, plus ABORTED and PAUSED. ON_DIE_TEST (stay on
the die `on_die_test_s`, then lift off and return) is **temporary** until the NFC states exist.
Parameters live in `gnc_offboard/config/mission.yaml`; override any with `-p name:=value`. In sim
the field frame comes from the world manifest; on hardware pass
`-p field_file:=.../config/field.yaml -p rangefinder_source:=dist_bottom`.

The SITL x500 has no rangefinder and PX4's DDS bridge does not publish `/fmu/out/distance_sensor`,
so `camera_fov` publishes a stand-in there (height above the ground from odometry). PX4 auto-disarms
about 2 s after touchdown (`COM_DISARM_LAND`, also in offboard); LIFTOFF re-arms.

Shortcut: `~/dev/avc-gnc/start_sim.sh -M` does steps 1–4 for you (see [Daily use](#daily-use)), and
`intent` replaces the `ros2 topic pub ... /mission/intent` lines below. The manual steps:

1. Start the sim (Gazebo + PX4 + XRCE agent + dev pane): `~/dev/avc-gnc/start_sim.sh -H`.
   Wait until PX4's pane says it is ready. If arming is denied for manual control, run
   `param set COM_RC_IN_MODE 4` in the PX4 pane.
2. Start the camera node, which also stands in for Perception (sim only; without it
   mission_manager aborts after takeoff on the Perception heartbeat check, unless
   `-p require_perception:=false`):
   ```bash
   ros2 run gnc_offboard camera_fov
   ```
   In the dev pane: `ros2 run gnc_offboard mission_manager`. It waits in STANDBY.
3. In another terminal (`gnc` first), watch the state:
   ```bash
   ros2 topic echo /mission/state --qos-reliability reliable --qos-durability transient_local
   ```
4. Start the mission with a `retrieve` intent (a new `intent_id` each time):
   ```bash
   ros2 topic pub --once -w 1 /mission/intent avc_msgs/msg/Intent "{intent_id: 1, action: retrieve, target_color: blue}"
   ```
5. To abort at any point (hover, then land in place):
   ```bash
   ros2 topic pub --once -w 1 /mission/intent avc_msgs/msg/Intent "{intent_id: 2, action: abort}"
   ```

6. Pause and resume (any time before the end; a new `intent_id` each time):
   ```bash
   ros2 topic pub --once -w 1 /mission/intent avc_msgs/msg/Intent "{intent_id: 3, action: pause}"
   ros2 topic pub --once -w 1 /mission/intent avc_msgs/msg/Intent "{intent_id: 4, action: resume}"
   ```
   While PAUSED the drone hovers where it is (on the ground: stays put; PREFLIGHT disarms) and
   `previous_state` shows the state it paused from. Resume goes back to that state, unless a
   `retrieve` or `update_only` arrived while paused (then SEARCHING).

7. Search and approach checks (the target colors are in `worlds/avc_field_manifest.json`):
   ```bash
   P='ros2 topic pub --once -w 1 /mission/intent avc_msgs/msg/Intent'
   ros2 topic echo /mission/target --qos-reliability reliable --qos-durability transient_local
   # Wrong color first: restart camera_fov so the first die seen is reported as the target color
   ros2 run gnc_offboard camera_fov --ros-args -p wrong_color_first:=red
   # Retarget mid-search (while SEARCHING): unseen color -> SEARCHING, seen color -> APPROACHING
   $P "{intent_id: 10, action: retrieve, target_color: yellow}"
   # Perception dropout: detections off (APPROACHING -> SEARCHING: target lost), then heartbeat off (ABORTED)
   ros2 param set /camera_fov drop_detections true
   ros2 param set /camera_fov heartbeat false
   ```
   By default (`search_over_obstacles: true`) the search pattern flies straight over obstacles at
   search altitude; `-p search_over_obstacles:=false` routes it around them. APPROACHING and
   RETURNING always route around obstacles.
   Compare search patterns with `-p search_pattern:=frontier` (or `inset_lawnmower`,
   `zone_sweep`; default `lawnmower`), saving each run's coverage with camera_fov's `output` parameter.

8. Descent and landing accuracy:
   ```bash
   # Force a descent retry: detections off mid-descent ("die lost: retry 1 of 2"), then back on
   ros2 param set /camera_fov drop_detections true
   ros2 param set /camera_fov drop_detections false
   # Or a noisier camera (restart camera_fov): -p target_relative_noise_m:=0.06
   # Landing accuracy: 20 touchdowns, then home. Start mission_manager with
   ros2 run gnc_offboard mission_manager --ros-args -p descent_test_count:=20 -p on_die_test_s:=3.0
   # and in another terminal (gnc), before sending the retrieve:
   python3 ~/dev/avc-gnc/tools/landing_accuracy.py
   ```

`require_pilot_arm:=true` makes PREFLIGHT wait for the pilot to arm (GNC never sends arm); use it
on hardware. After RETURN_CONFIRMED or ABORTED the node keeps publishing its final state; Ctrl+C
to exit.

## Conventions (read before writing planner code)

- **Frames.** The field frame is ENU with the origin at the field center (+x east, +y north). PX4 local is NED with the origin at the spawn point. Convert only through `gnc_offboard/frames.py`, never by hand.
- **State input.** Use `/fmu/out/vehicle_odometry` or `vehicle_local_position` in the local frame. Never use lat/lon: GPS is banned at competition, and when perception's VIO replaces sim GPS, local-frame code keeps working unchanged.
- **Topic names.** Some PX4 topics carry version suffixes (`_v1`). Use `resolve_topic()` (or `Px4Interface`) from `gnc_offboard/guidance/px4_interface.py`.
- **QoS.** PX4 topics need BEST_EFFORT + TRANSIENT_LOCAL, or subscribers silently get nothing. Use `qos.PX4` from `gnc_offboard/mission/qos.py` (every QoS profile lives there).
- **Venv.** The venv is for your Python scripts and nodes. Deactivate it before `colcon build`.

## Troubleshooting

| Symptom | Fix |
|---|---|
| Anything not working | Run `./doctor.sh` while the sim is up, and start with the first `[FAIL]` line. |
| `The term '...' is not recognized` (PowerShell-style error) | You're in PowerShell. Type `wsl` or open the Ubuntu terminal. |
| `Unable to find or download file` from `gz sim` | Wrong path to the world. Use `start_sim.sh`, which handles it. |
| `mission_manager` or a search mission: "No PX4 topics after 20 s" | `./start_sim.sh stop`, then start again. If it persists, run `wsl --shutdown` in PowerShell and relaunch. |
| PX4 hangs at "waiting for Gazebo world" | World name mismatch or Gazebo not up yet. Run `start_sim.sh stop`, then start again. |
| `Arming denied: manual control lost` | In the PX4 pane: `param set COM_RC_IN_MODE 4` |
| apt: `Network is unreachable` mid-install | Network dropped. Rerun with `sudo`. If it repeats: `echo 'Acquire::ForceIPv4 "true";' \| sudo tee /etc/apt/apt.conf.d/99force-ipv4` |
| colcon build `Killed` / `signal 9` | WSL ran out of RAM: `MAKEFLAGS="-j2" colcon build --executor sequential` |
| `ModuleNotFoundError: rclpy` in the venv | Rerun `./setup_gnc_env.sh`, which fixes the venv in place. |
| Everything sluggish | Check `glxinfo -B \| grep renderer`. If it shows `llvmpipe`, the GPU isn't used, so run with `-H`. |

## Open questions for our Raytheon mentor

1. May a UAV fly *over* obstacles, or must it avoid them in 2-D? The rules say obstacles are things "the UGV can not drive over" but also that all other objects "shall be avoided."
2. Real dimensions of the boxes, cones and buckets. `OBSTACLE_TYPES` in `generate_avc_world.py` uses estimates.


### Reading the sensing-time overlay

The live camera overlay keeps the current footprint cyan. Previously sensed cells
darken one shade for every accumulated real second in the projected footprint.
Revisits add to the same total. Time is measured between fresh odometry samples,
with gaps of one second or longer excluded. The saved PNG includes a seconds
legend. Both displays use the darkest shade at 30 seconds and above, while
`searched_cell_exposure_s` in the JSON preserves the full duration for each entry
in `searched_cell_centres`. Unshaded ground has no recorded coverage.


## Comparing fixed search patterns

Six separate executables share `search_base.WaypointMission`'s takeoff, guidance, and landing:
`mission_lawnmower`, `mission_spiral_out`, `mission_spiral_in`, `mission_frontier`,
`mission_zones`, and `mission_hybrid`. Each plans once before flight. Camera
sightings never change the route or end the search early. Frontier predicts coverage
before takeoff; hybrid flies every other row and then fills the remaining rows.

Build after adding these nodes (from the repository):

```bash
source /opt/ros/jazzy/setup.bash
source ~/dev/ros2_ws/install/setup.bash
colcon build --symlink-install --packages-select gnc_offboard
source install/setup.bash
```

With the simulator and XRCE agent running, start a fresh camera recorder in one
terminal before each flight. Use a different output filename for every pattern:

```bash
gnc
cd ~/dev/avc-gnc
source install/setup.bash
ros2 run gnc_offboard camera_fov --ros-args -p output:="$PWD/plots/lawnmower.json"
```

In a second terminal, run the selected mission:

```bash
gnc
cd ~/dev/avc-gnc
source install/setup.bash
ros2 run gnc_offboard mission_lawnmower --ros-args -p altitude:=1.5 -p speed:=1.0
```

After landing, stop the camera with Ctrl+C to save its JSON and PNG. Restart it
for the next pattern to clear prior sightings and coverage. Run one mission at a
time, starting landed at the same spawn position. Keep the world/seed, altitude,
speed, guidance, camera geometry, overlap, and recorder start/stop procedure the
same between runs. `return_home` defaults to true; false lands at the last point.

```bash
python tools/compare_search_runs.py plots/lawnmower.json plots/spiral_in.json
```

The comparison reports measured ground coverage, number of distinct dice observed,
target-found status, and recorded horizontal distance (excluding sample gaps).
These metrics include all odometry received while the recorder is running.
Use `tools/plot_flight.py` on the corresponding ULog for flight duration and tracking
metrics. The coverage PNG shows the actual recorded flight path.

Flight bounds come from the manifest inset by `margin` (default 1 m). Row spacing
uses `fov_deg` (70 degrees) and `overlap` (0.2), a downward-camera approximation;
actual coverage is measured by the independent camera model, whose default mount
is angled 45 degrees down. Full coverage is an experimental result, not guaranteed.
Optional `obstacles` are explicit `[x,y,radius,...]` circles; they are not loaded
from the manifest. Supplied obstacles route the return leg too, and a failed detour
rejects the mission before flight. Omitting them evaluates the raw search paths.


### Search regions and no-fly areas

All six search missions accept regions at launch through ROS parameters. For example,
search the north half and avoid a rectangle around the center:

```bash
ros2 run gnc_offboard mission_lawnmower --ros-args \
  -p region_names:="['north half']" \
  -p keepouts:="[-1.0, -1.0, 1.0, 1.0]" \
  -p clearance:=0.5
```

To search only the northeast and southwest quadrants, pass them to `region_names`:

```bash
ros2 run gnc_offboard mission_lawnmower --ros-args \
  -p region_names:="['ne quadrant', 'sw quadrant']"
```

To search the field while avoiding the northwest quadrant, pass it to `keepout_names`:

```bash
ros2 run gnc_offboard mission_lawnmower --ros-args \
  -p keepout_names:="['nw quadrant']"
```

The quadrant names are `ne quadrant`, `nw quadrant`, `se quadrant`, and
`sw quadrant`. Both parameters accept lists and can be used in the same command.

Use `regions` and `keepouts` for one or more rectangles, each specified by two
opposite corners as `[x0, y0, x1, y1, ...]` in field metres (east, north).
Use decimal values for ROS double arrays. `region_names` and `keepout_names`
accept field names such as `north half`, `se quadrant`, `east third`, and
`center`. Named and numeric rectangles can be combined. If you supply only
keepouts, the mission searches the full flyable area around them.

The planner clips the search rectangles to the flight bounds, removes buffered
keepouts, and applies the selected pattern to each remaining piece. The zones
mission applies its grid and zone settings separately to each piece. Transit
may cross unselected search areas. All planned legs, including return home,
are routed around the keepouts, and an unroutable leg rejects the mission
before arming. When region or keepout inputs are present, circular obstacles
are conservatively buffered as bounding rectangles so the same route clears
both types. Keepout checks apply to planned setpoints; actual clearance depends
on vehicle tracking.
