#!/usr/bin/env bash
# sim_menu.sh - choose the mission run's settings before start_sim.sh -M launches it.
#
#   tools/sim_menu.sh FILE     show the menu, starting from FILE's values, and save the
#                              choices back to FILE (KEY=value lines). Exit 0 = launch,
#                              1 = cancelled.
#
# start_sim.sh -M calls this; start_sim.sh -M -y skips it and reuses FILE as saved.

FILE="${1:?usage: sim_menu.sh FILE}"
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
MANIFEST="${AVC_SIM_DIR:-$HERE}/worlds/avc_field_manifest.json"

# Every setting, with its default. FILE (the last run's choices) overrides these.
WORLD=keep            # keep | new
CHALLENGE=2 SEED="" CORNER=""
HEADLESS=1
TARGET=world          # world (the manifest's initial target) or a color
AUTO_START=1          # send `intent retrieve TARGET` once mission_manager is up
SEARCH_PATTERN=lawnmower
ROWS_ALONG=x
SEARCH_ALT=2.5
CRUISE_SPEED=""       # empty = mission.yaml's value (cruise_speed_mps, max_accel_mps2,
MAX_ACCEL=""          #   descent_rate_mps)
DESCENT_RATE=""
FACE_CENTER=""        # empty = mission.yaml's value; true | false
SEARCH_OVER=""        # search_over_obstacles: empty = mission.yaml's value; true | false
WRONG_COLOR_FIRST=""  # camera_fov: report the first die seen as this color
NOISE=0.02            # camera_fov: target_relative_noise_m
MISSION_ARGS=""       # extra mission_manager args, e.g. -p wall_margin_m:=0.8
CAMERA_ARGS=""        # extra camera_fov args
KEYS=(WORLD CHALLENGE SEED CORNER HEADLESS TARGET AUTO_START SEARCH_PATTERN ROWS_ALONG
      SEARCH_ALT CRUISE_SPEED MAX_ACCEL DESCENT_RATE FACE_CENTER SEARCH_OVER WRONG_COLOR_FIRST NOISE MISSION_ARGS CAMERA_ARGS)
# shellcheck disable=SC1090
[ -f "$FILE" ] && source "$FILE"
# shellcheck source=sim_lib.sh
source "$HERE/tools/sim_lib.sh"
# A new world always shows (and saves) its seed.
if [ "$WORLD" = new ] && [ -z "$SEED" ]; then SEED=$(random_seed); fi

COLORS=(red blue black yellow)
PATTERNS=(lawnmower inset_lawnmower frontier zone_sweep)
if p=$(python3 -c 'from gnc_offboard.mission.search import PATTERNS; print(*PATTERNS)' 2>/dev/null); then
    read -r -a PATTERNS <<<"$p"          # the installed planner's list, when it imports
fi

command -v whiptail >/dev/null || { echo "whiptail missing: sudo apt install whiptail" >&2; exit 1; }

wt() { whiptail --title "AVC mission run" "$@" 3>&1 1>&2 2>&3; }

pick() {   # pick "question" current option... -> prints the choice
    local q="$1" cur="$2"; shift 2
    local items=() o
    for o in "$@"; do items+=("$o" "" "$([ "$o" = "$cur" ] && echo ON || echo OFF)"); done
    wt --radiolist "$q" 18 60 8 "${items[@]}"
}

ask() { wt --inputbox "$1" 10 70 "$2"; }

# ask_num "question" CURRENT [positive|nonneg] [empty-ok]: ask until the answer is a number.
ask_num() {
    local q="$1" cur="$2" kind="${3:-positive}" empty_ok="${4:-}" v d
    while true; do
        v=$(ask "$q" "$cur") || return 1
        v="${v// /}"
        if [ -z "$v" ] && [ -n "$empty_ok" ]; then echo ""; return 0; fi
        if d=$(as_decimal "$v") && [ -n "$d" ] \
           && { [ "$kind" = nonneg ] || awk -v x="$d" 'BEGIN { exit !(x > 0) }'; }; then
            echo "$d"; return 0
        fi
        wt --msgbox "'$v' is not a valid number$([ "$kind" = positive ] && echo ' above 0')." 8 60
        cur="$v"
    done
}

ask_seed() {
    local v
    while true; do
        v=$(ask "Seed, a whole number (empty = pick one at random now)" "$1") || return 1
        v="${v// /}"
        [ -z "$v" ] && v=$(random_seed)
        [[ "$v" =~ ^[0-9]+$ ]] && { echo "$v"; return 0; }
        wt --msgbox "'$v' is not a whole number." 8 50
    done
}

# true / false from a yes/no dialog; fails on Esc.
truefalse() {
    local v
    v=$(yesno "$1") || return 1
    [ -n "$v" ] && echo true || echo false
}

yesno() {   # prints 1 for Yes, nothing for No; fails on Esc
    wt --yesno "$1" 12 66
    case $? in 0) echo 1 ;; 1) echo "" ;; *) return 1 ;; esac
}

world_text() {
    if [ "$WORLD" = new ]; then
        echo "new: challenge $CHALLENGE, seed $SEED, corner ${CORNER:-from the seed}"
    elif [ -f "$MANIFEST" ]; then
        python3 -c 'import json,sys; m=json.load(open(sys.argv[1]))
print("current: challenge %s, seed %s, corner %s"
      % (m["challenge"], m["seed"], m["start_zone"]["corner"]))' \
            "$MANIFEST" 2>/dev/null || echo current
    else
        echo "current (none yet: one will be made)"
    fi
}

world_target() {
    python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["scenario"]["initial_target"])' \
        "$MANIFEST" 2>/dev/null || echo red
}

# mission.yaml's value of a mission_manager parameter (shown when the menu leaves it unset).
yaml_default() {
    python3 -c 'import sys, yaml
d = yaml.safe_load(open(sys.argv[1]))
print(next(iter(d.values()))["ros__parameters"][sys.argv[2]])' \
        "$HERE/gnc_offboard/config/mission.yaml" "$1" 2>/dev/null || echo "?"
}
DEF_SPEED=$(yaml_default cruise_speed_mps)
DEF_ACCEL=$(yaml_default max_accel_mps2)
DEF_DESCENT=$(yaml_default descent_rate_mps)
DEF_FACE=$(yaml_default face_center | tr '[:upper:]' '[:lower:]')
DEF_OVER=$(yaml_default search_over_obstacles | tr '[:upper:]' '[:lower:]')

shown() { [ -n "$1" ] && echo "$1" || echo "$2 (mission.yaml)"; }

onoff() { [ -n "$1" ] && echo yes || echo no; }

while true; do
    target_text="$TARGET"
    [ "$TARGET" = world ] && target_text="world's initial target"
    choice=$(wt --ok-button Select --cancel-button Quit --menu \
        "Pick a setting to change, then Launch. Choices are saved for next time." 28 78 19 \
        LAUNCH       ">>> Launch the sim and mission" \
        World        "$(world_text)" \
        Gazebo       "window: $(onoff "$([ -z "$HEADLESS" ] && echo 1)")" \
        Target       "$target_text" \
        AutoStart    "send retrieve when ready: $(onoff "$AUTO_START")" \
        Pattern      "search_pattern: $SEARCH_PATTERN" \
        Rows         "search_rows_along: $ROWS_ALONG" \
        Altitude     "search_altitude_m: $SEARCH_ALT" \
        Speed        "cruise_speed_mps: $(shown "$CRUISE_SPEED" "$DEF_SPEED")" \
        Accel        "max_accel_mps2: $(shown "$MAX_ACCEL" "$DEF_ACCEL")" \
        Descent      "descent_rate_mps: $(shown "$DESCENT_RATE" "$DEF_DESCENT")" \
        FaceCenter   "face_center: $(shown "$FACE_CENTER" "$DEF_FACE")" \
        OverObstacle "search_over_obstacles: $(shown "$SEARCH_OVER" "$DEF_OVER")" \
        WrongColor   "wrong_color_first: ${WRONG_COLOR_FIRST:-off}" \
        Noise        "target_relative_noise_m: $NOISE" \
        MissionArgs  "mission_manager extra: ${MISSION_ARGS:-none}" \
        CameraArgs   "camera_fov extra: ${CAMERA_ARGS:-none}") || exit 1
    case "$choice" in
        LAUNCH) break ;;
        World)
            v=$(pick "World" "$WORLD" keep new) || continue
            WORLD=$v
            if [ "$WORLD" = new ]; then
                v=$(pick "Challenge" "$CHALLENGE" 1 2 3) && CHALLENGE=$v
                v=$(ask_seed "$SEED") && SEED=$v
                [ -z "$SEED" ] && SEED=$(random_seed)
                v=$(pick "Start corner (random = from the seed)" "${CORNER:-random}" \
                         random sw se nw ne) && CORNER=$([ "$v" = random ] || echo "$v")
            fi ;;
        Gazebo) v=$(yesno 'Open the Gazebo window? (No = headless, lighter)') \
                    && HEADLESS=$([ -n "$v" ] || echo 1) ;;
        Target) v=$(pick "Target color (world = $(world_target) in the current world)" \
                         "$TARGET" world "${COLORS[@]}") && TARGET=$v ;;
        AutoStart) v=$(yesno "Send 'intent retrieve <target>' once mission_manager is up?") \
                       && AUTO_START=$v ;;
        Pattern) v=$(pick "search_pattern" "$SEARCH_PATTERN" "${PATTERNS[@]}") \
                     && SEARCH_PATTERN=$v ;;
        Rows) v=$(pick "search_rows_along" "$ROWS_ALONG" x y) && ROWS_ALONG=$v ;;
        Altitude) v=$(ask_num "search_altitude_m" "$SEARCH_ALT") && SEARCH_ALT=$v ;;
        Speed) v=$(ask_num "cruise_speed_mps: peak speed per leg (empty = mission.yaml, $DEF_SPEED)" \
                           "$CRUISE_SPEED" positive empty-ok) && CRUISE_SPEED=$v ;;
        Accel) v=$(ask_num "max_accel_mps2 (empty = mission.yaml, $DEF_ACCEL)" "$MAX_ACCEL" \
                           positive empty-ok) && MAX_ACCEL=$v ;;
        Descent) v=$(ask_num "descent_rate_mps: DESCENDING (empty = mission.yaml, $DEF_DESCENT)" \
                             "$DESCENT_RATE" positive empty-ok) && DESCENT_RATE=$v ;;
        FaceCenter) v=$(truefalse "face_center: keep the nose (D455) facing the field center?") \
                        && FACE_CENTER=$v ;;
        OverObstacle) v=$(truefalse "search_over_obstacles: fly the search pattern straight over obstacles? (No = route around them. APPROACHING and RETURNING always route around.)") \
                          && SEARCH_OVER=$v ;;
        WrongColor)
            v=$(pick "Report the first die seen as this color (camera_fov)" \
                     "${WRONG_COLOR_FIRST:-off}" off "${COLORS[@]}") || continue
            WRONG_COLOR_FIRST=$([ "$v" = off ] || echo "$v") ;;
        Noise) v=$(ask_num "camera_fov target_relative_noise_m" "$NOISE" nonneg) && NOISE=$v ;;
        MissionArgs) v=$(ask "Extra mission_manager args (e.g. -p wall_margin_m:=0.8)" \
                             "$MISSION_ARGS") && MISSION_ARGS=$v ;;
        CameraArgs) v=$(ask "Extra camera_fov args (e.g. -p heartbeat:=false)" \
                            "$CAMERA_ARGS") && CAMERA_ARGS=$v ;;
    esac
done

# A new world always has a seed (picked now if empty), so -M -y repeats the same world.
if [ "$WORLD" = new ] && [ -z "$SEED" ]; then SEED=$(random_seed); fi

mkdir -p "$(dirname "$FILE")"
for k in "${KEYS[@]}"; do printf '%s=%q\n' "$k" "${!k}"; done >"$FILE"
exit 0
