# gnc_env.sh - GNC team shell environment. SOURCE this, don't run it:
#     source <repo>/gnc_env.sh      (after setup, just type: gnc)
#
# Order matters: ROS 2 first, then the venv, so the venv's python can still
# import rclpy / px4_msgs. Set GNC_NO_VENV=1 to skip the venv (used by the
# Gazebo/PX4/agent panes, since PX4's build expects the system python).
# Override any path below by exporting it before sourcing.

GNC_ROOT="${GNC_ROOT:-$HOME/dev}"
export PX4_DIR="${PX4_DIR:-$GNC_ROOT/PX4-Autopilot}"
export AVC_SIM_DIR="${AVC_SIM_DIR:-$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)}"  # this repo
export GNC_VENV="${GNC_VENV:-$GNC_ROOT/gnc-venv}"
export GNC_WS="${GNC_WS:-$GNC_ROOT/ros2_ws}"
GNC_ROS_DISTRO="${GNC_ROS_DISTRO:-jazzy}"

if command -v MicroXRCEAgent >/dev/null 2>&1; then
    export XRCE_AGENT="${XRCE_AGENT:-$(command -v MicroXRCEAgent)}"
else
    export XRCE_AGENT="${XRCE_AGENT:-$GNC_ROOT/Micro-XRCE-DDS-Agent/build/MicroXRCEAgent}"
fi

# Leave any active venv first so ROS is layered underneath cleanly.
if type deactivate >/dev/null 2>&1; then deactivate; fi

if [ -f "/opt/ros/$GNC_ROS_DISTRO/setup.bash" ]; then
    # shellcheck disable=SC1090
    source "/opt/ros/$GNC_ROS_DISTRO/setup.bash"
else
    echo "[gnc] warning: ROS 2 $GNC_ROS_DISTRO not found in /opt/ros" >&2
fi

# Your own ROS 2 workspace (px4_msgs, planner nodes) once it's built.
if [ -f "$GNC_WS/install/setup.bash" ]; then
    # shellcheck disable=SC1091
    source "$GNC_WS/install/setup.bash"
fi

# Let Gazebo find PX4's vehicle models (added once, even if sourced repeatedly).
_gnc_models="$PX4_DIR/Tools/simulation/gz/models"
case ":${GZ_SIM_RESOURCE_PATH:-}:" in
    *":$_gnc_models:"*) ;;
    *) export GZ_SIM_RESOURCE_PATH="$_gnc_models${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}" ;;
esac
unset _gnc_models

if [ -z "${GNC_NO_VENV:-}" ] && [ -f "$GNC_VENV/bin/activate" ]; then
    # shellcheck disable=SC1091
    source "$GNC_VENV/bin/activate"
fi

echo "[gnc] ROS 2 $GNC_ROS_DISTRO | venv: ${VIRTUAL_ENV:-off} | PX4: $PX4_DIR"

# WSL: DDS discovery over localhost UDP (no multicast / shared memory)
export FASTRTPS_DEFAULT_PROFILES_FILE="$AVC_SIM_DIR/fastdds_localhost.xml"
export FASTDDS_DEFAULT_PROFILES_FILE="$FASTRTPS_DEFAULT_PROFILES_FILE"

# ---- sim helpers ---------------------------------------------------------------------------

# gnc_wait_px4 [timeout_s]: wait until PX4's topics reach ROS 2 (agent and PX4 both up).
gnc_wait_px4() {
    local timeout="${1:-300}" t=0
    echo -n "[gnc] waiting for PX4 topics"
    until ros2 topic list 2>/dev/null | grep -q '^/fmu/out/vehicle_status'; do
        if [ "$t" -ge "$timeout" ]; then echo " timed out after ${timeout}s" >&2; return 1; fi
        echo -n "."; sleep 2; t=$((t + 2))
    done
    echo " ok"
}

# intent: send a mission intent on /mission/intent, with a fresh intent_id each time.
#   intent                      menu (action, then color when needed)
#   intent retrieve blue        intent update_only red
#   intent pause | resume | return_to_start | abort
#   intent reset                restart the ids at 1 (start_sim.sh -M does this; a new
#                               mission_manager accepts a lower id anyway, with a warning)
intent() {
    local idfile="${XDG_CACHE_HOME:-$HOME/.cache}/avc_sim/intent_id"
    local action="${1:-}" color="${2:-}" colors=(red blue black yellow) id items c
    mkdir -p "$(dirname "$idfile")"
    if [ -z "$action" ]; then
        command -v whiptail >/dev/null || { echo "usage: intent ACTION [COLOR]" >&2; return 2; }
        action=$(whiptail --title "Mission intent" --menu "Send which intent?" 17 60 7 \
            retrieve "go get a die (pick the color next)" \
            update_only "change the target color only" \
            pause "hover / hold where it is" \
            resume "back to the paused state" \
            return_to_start "fly home and land" \
            abort "hover, then land in place" 3>&1 1>&2 2>&3) || return 1
    fi
    case "$action" in
        reset) echo 0 >"$idfile"; echo "[gnc] intent ids reset"; return 0 ;;
        retrieve|update_only)
            if [ -z "$color" ]; then
                command -v whiptail >/dev/null || { echo "intent $action needs a color" >&2; return 2; }
                items=(); for c in "${colors[@]}"; do items+=("$c" ""); done
                color=$(whiptail --title "Mission intent" --menu "Target color for $action" \
                    14 40 4 "${items[@]}" 3>&1 1>&2 2>&3) || return 1
            fi ;;
        pause|resume|return_to_start|abort) color="" ;;
        *) echo "intent: unknown action '$action' (retrieve, update_only, pause, resume," \
                "return_to_start, abort, reset)" >&2
           return 2 ;;
    esac
    id=$(( $(cat "$idfile" 2>/dev/null || echo 0) + 1 ))
    echo "$id" >"$idfile"
    echo "[gnc] intent $id: $action${color:+ $color}"
    ros2 topic pub --once -w 1 /mission/intent avc_msgs/msg/Intent \
        "{intent_id: $id, action: $action, target_color: '$color'}"
}
