#!/usr/bin/env bash
# start_sim.sh - launch Gazebo world + PX4 SITL + XRCE agent + a dev shell in one tmux window.
#
#   ./start_sim.sh                     reuse the current world
#   ./start_sim.sh -c 3 -s 12 -k ne    regenerate: challenge 3, seed 12, NE start corner
#   ./start_sim.sh -H                  headless: no Gazebo window (combine with the above)
#   ./start_sim.sh -M                  also run the mission: menu of run settings (world,
#                                      target, search pattern, ...), then a second tmux window
#                                      with camera_fov, mission_manager, /mission/state and a
#                                      command shell (`intent` sends intents)
#   ./start_sim.sh -M -y               same, skipping the menu: reuse the last run's settings
#   ./start_sim.sh stop                shut everything down
#   gz sim -g                          open the Gazebo window on a running headless sim
#
# tmux keys: Ctrl+b then arrow = switch pane, Ctrl+b n / p = next / previous window,
#            Ctrl+b d = detach (sim keeps running), `tmux attach -t avc` = reattach.
# -c / -s / -k / -H given with -M override the menu's world and Gazebo choices.

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SESSION=avc
WORLD=avc_field

stop_all() {
    tmux kill-session -t "$SESSION" 2>/dev/null
    pkill -f MicroXRCEAgent 2>/dev/null
    pkill -f 'bin/px4' 2>/dev/null
    pkill -f 'gz sim' 2>/dev/null
    ros2 daemon stop >/dev/null 2>&1
    # Leftover Fast DDS shared-memory files from killed processes can block discovery.
    rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* /dev/shm/fast_datasharing* 2>/dev/null
    return 0
}

if [ "${1:-}" = "stop" ]; then
    stop_all
    echo "Simulation stopped."
    exit 0
fi

CHALLENGE="" SEED="" CORNER="" HEADLESS="" MISSION="" NO_MENU=""
while getopts "c:s:k:HMyh" opt; do
    case "$opt" in
        c) CHALLENGE="$OPTARG" ;;
        s) SEED="$OPTARG" ;;
        k) CORNER="$OPTARG" ;;
        H) HEADLESS=1 ;;
        M) MISSION=1 ;;
        y) NO_MENU=1 ;;
        *) sed -n '2,18p' "$0"; exit 0 ;;
    esac
done

export GNC_NO_VENV=1
# shellcheck disable=SC1091
source "$HERE/gnc_env.sh" >/dev/null

command -v tmux >/dev/null || { echo "tmux missing: sudo apt install tmux" >&2; exit 1; }
command -v gz >/dev/null || { echo "gz (Gazebo) not found on PATH" >&2; exit 1; }
[ -x "$XRCE_AGENT" ] || { echo "XRCE agent not found at $XRCE_AGENT" >&2; exit 1; }
[ -d "$PX4_DIR" ] || { echo "PX4 not found at $PX4_DIR" >&2; exit 1; }

# shellcheck source=tools/sim_lib.sh
source "$HERE/tools/sim_lib.sh"

# -M: the run's settings, from the menu (tools/sim_menu.sh) or as last saved (-y). They are
# read as M_<KEY> so they don't clash with the flags above.
RUN_FILE="${XDG_CONFIG_HOME:-$HOME/.config}/avc_sim/mission.env"
if [ -n "$MISSION" ]; then
    if [ -z "$NO_MENU" ]; then
        "$HERE/tools/sim_menu.sh" "$RUN_FILE" || { echo "Cancelled."; exit 0; }
    fi
    [ -f "$RUN_FILE" ] || "$HERE/tools/sim_menu.sh" "$RUN_FILE" || { echo "Cancelled."; exit 0; }
    while IFS= read -r line; do
        case "$line" in [A-Z_]*=*) eval "M_$line" ;; esac
    done <"$RUN_FILE"
    if [ -z "$CHALLENGE$SEED$CORNER" ] && [ "${M_WORLD:-keep}" = new ]; then
        if [ -z "${M_SEED:-}" ]; then           # hand-edited file: pick one and save it
            M_SEED=$(random_seed)
            sed -i "s/^SEED=.*/SEED=$M_SEED/" "$RUN_FILE"
        fi
        CHALLENGE="${M_CHALLENGE:-2}" SEED="$M_SEED" CORNER="${M_CORNER:-}"
        echo "New world: challenge $CHALLENGE, seed $SEED, corner ${CORNER:-from the seed}"
    fi
    # Numbers go to ROS as decimals (a double parameter rejects 1, takes 1.0).
    for k in SEARCH_ALT CRUISE_SPEED MAX_ACCEL DESCENT_RATE NOISE; do
        var="M_$k"
        d=$(as_decimal "${!var:-}") || { echo "$RUN_FILE: $k='${!var}' is not a number" >&2; exit 1; }
        printf -v "$var" '%s' "$d"
    done
    [ -z "$HEADLESS" ] && HEADLESS="${M_HEADLESS:-}"
fi

SDF="$AVC_SIM_DIR/worlds/$WORLD.sdf"
MANIFEST="$AVC_SIM_DIR/worlds/${WORLD}_manifest.json"

if [ -n "$CHALLENGE$SEED$CORNER" ] || [ ! -f "$SDF" ]; then
    args=(--out-dir "$AVC_SIM_DIR/worlds" --world-name "$WORLD")
    [ -n "$CHALLENGE" ] && args+=(--challenge "$CHALLENGE")
    [ -n "$SEED" ] && args+=(--seed "$SEED")
    [ -n "$CORNER" ] && args+=(--start-corner "$CORNER")
    /usr/bin/python3 "$AVC_SIM_DIR/generate_avc_world.py" "${args[@]}" || exit 1
fi

POSE="$(/usr/bin/python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["px4_spawn_pose"])' "$MANIFEST")" \
    || { echo "could not read spawn pose from $MANIFEST" >&2; exit 1; }

stop_all  # clean slate: no leftover PX4/Gazebo fighting over ports

ENV_CMD="export GNC_NO_VENV=1; source '$HERE/gnc_env.sh' >/dev/null"

# Pane 1: Gazebo (-s = physics server only, no GUI window)
GZ_FLAGS="-r"
[ -n "$HEADLESS" ] && GZ_FLAGS="-s -r"
tmux new-session -d -s "$SESSION" -n sim "$ENV_CMD; gz sim $GZ_FLAGS '$SDF'; exec bash"

echo -n "Waiting for Gazebo world '$WORLD'"
for _ in $(seq 60); do
    if gz topic -l 2>/dev/null | grep -q "/world/$WORLD/clock"; then break; fi
    echo -n "."; sleep 1
done
echo

# Pane 2: PX4 (attaches to the running world)
PX4_PANE=$(tmux split-window -t "$SESSION:sim" -h -P -F '#{pane_id}' \
    "$ENV_CMD; cd '$PX4_DIR' && PX4_GZ_STANDALONE=1 PX4_GZ_WORLD=$WORLD PX4_GZ_MODEL_POSE='$POSE' make px4_sitl gz_x500; exec bash")

# Pane 3: XRCE-DDS agent (PX4 <-> ROS 2 bridge). Started with a clean environment so it
# uses the DDS libraries it was built with, not ROS 2's copies.
tmux split-window -t "$SESSION:sim" -v \
    "env -i FASTRTPS_DEFAULT_PROFILES_FILE='$HERE/fastdds_localhost.xml' HOME='$HOME' TERM=xterm-256color PATH=/usr/local/bin:/usr/bin:/bin '$XRCE_AGENT' udp4 -p 8888; exec bash"

# Pane 4: your dev shell, with the venv active
tmux split-window -t "$SESSION:sim" -v "source '$HERE/gnc_env.sh'; exec bash"

tmux select-layout -t "$SESSION:sim" tiled
tmux select-pane -t "$SESSION:sim.3"

# -M: window 2, the mission. Each command is typed into its pane's shell, so Ctrl+C then
# Up arrow + Enter restarts it (e.g. camera_fov with other parameters).
if [ -n "$MISSION" ]; then
    TARGET="${M_TARGET:-world}"
    if [ "$TARGET" = world ]; then
        TARGET="$(/usr/bin/python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["scenario"]["initial_target"])' "$MANIFEST" 2>/dev/null || echo red)"
    fi
    CAM_CMD="ros2 run gnc_offboard camera_fov --ros-args -p target_relative_noise_m:=${M_NOISE:-0.02}"
    [ -n "${M_WRONG_COLOR_FIRST:-}" ] && CAM_CMD+=" -p wrong_color_first:=$M_WRONG_COLOR_FIRST"
    [ -n "${M_CAMERA_ARGS:-}" ] && CAM_CMD+=" $M_CAMERA_ARGS"
    MM_CMD="ros2 run gnc_offboard mission_manager --ros-args"
    MM_CMD+=" -p search_pattern:=${M_SEARCH_PATTERN:-lawnmower}"
    MM_CMD+=" -p search_rows_along:=${M_ROWS_ALONG:-x} -p search_altitude_m:=${M_SEARCH_ALT:-2.5}"
    [ -n "${M_CRUISE_SPEED:-}" ] && MM_CMD+=" -p cruise_speed_mps:=$M_CRUISE_SPEED"
    [ -n "${M_MAX_ACCEL:-}" ] && MM_CMD+=" -p max_accel_mps2:=$M_MAX_ACCEL"
    [ -n "${M_DESCENT_RATE:-}" ] && MM_CMD+=" -p descent_rate_mps:=$M_DESCENT_RATE"
    [ -n "${M_FACE_CENTER:-}" ] && MM_CMD+=" -p face_center:=$M_FACE_CENTER"
    [ -n "${M_SEARCH_OVER:-}" ] && MM_CMD+=" -p search_over_obstacles:=$M_SEARCH_OVER"
    [ -n "${M_MISSION_ARGS:-}" ] && MM_CMD+=" $M_MISSION_ARGS"
    STATE_CMD="ros2 topic echo /mission/state avc_msgs/msg/MissionState --qos-reliability reliable --qos-durability transient_local"
    # Command pane: once PX4 is up, allow arming without RC (SITL) and send the retrieve.
    GO_CMD="gnc_wait_px4 && tmux send-keys -t '$PX4_PANE' 'param set COM_RC_IN_MODE 4' Enter"
    GO_CMD+=" && intent reset"
    [ -n "${M_AUTO_START:-}" ] && GO_CMD+=" && intent retrieve $TARGET"
    GO_CMD+="; echo '[gnc] intent (menu) | intent retrieve COLOR | pause | resume | return_to_start | abort'"

    new_pane() {   # new_pane <tmux split/new-window args...> -> pane id, shell with gnc env
        local id
        id=$(tmux "$@" -P -F '#{pane_id}')
        tmux send-keys -t "$id" "source '$HERE/gnc_env.sh' >/dev/null; clear" Enter
        echo "$id"
    }
    P_CAM=$(new_pane new-window -t "$SESSION" -n mission)
    P_MM=$(new_pane split-window -t "$P_CAM" -h)
    P_STATE=$(new_pane split-window -t "$P_CAM" -v)
    P_GO=$(new_pane split-window -t "$P_MM" -v)
    tmux select-layout -t "$SESSION:mission" tiled
    tmux send-keys -t "$P_CAM" "gnc_wait_px4 && $CAM_CMD" Enter
    tmux send-keys -t "$P_MM" "gnc_wait_px4 && $MM_CMD" Enter
    tmux send-keys -t "$P_STATE" "$STATE_CMD" Enter
    tmux send-keys -t "$P_GO" "$GO_CMD" Enter
    tmux select-pane -t "$P_GO"
    echo "Mission: target $TARGET, ${M_SEARCH_PATTERN:-lawnmower} along ${M_ROWS_ALONG:-x}" \
         "at ${M_SEARCH_ALT:-2.5} m, speed ${M_CRUISE_SPEED:-default}, auto-start $([ -n "${M_AUTO_START:-}" ] && echo on || echo off)"
fi

echo "Spawn pose: $POSE"
if [ -n "${TMUX:-}" ]; then tmux switch-client -t "$SESSION"; else tmux attach -t "$SESSION"; fi
