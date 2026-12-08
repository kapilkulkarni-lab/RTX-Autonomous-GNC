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
WRONG_COLOR_FIRST=""  # camera_fov: report the first die seen as this color
NOISE=0.02            # camera_fov: target_relative_noise_m
MISSION_ARGS=""       # extra mission_manager args, e.g. -p wall_margin_m:=0.8
CAMERA_ARGS=""        # extra camera_fov args
KEYS=(WORLD CHALLENGE SEED CORNER HEADLESS TARGET AUTO_START SEARCH_PATTERN ROWS_ALONG
      SEARCH_ALT CRUISE_SPEED MAX_ACCEL DESCENT_RATE WRONG_COLOR_FIRST NOISE MISSION_ARGS CAMERA_ARGS)
# shellcheck disable=SC1090
[ -f "$FILE" ] && source "$FILE"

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

yesno() {   # prints 1 for Yes, nothing for No; fails on Esc
    wt --yesno "$1" 10 60
    case $? in 0) echo 1 ;; 1) echo "" ;; *) return 1 ;; esac
}

world_text() {
    if [ "$WORLD" = new ]; then
        echo "new: challenge $CHALLENGE, seed ${SEED:-random}, corner ${CORNER:-random}"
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

shown() { [ -n "$1" ] && echo "$1" || echo "$2 (mission.yaml)"; }

onoff() { [ -n "$1" ] && echo yes || echo no; }

while true; do
    target_text="$TARGET"
    [ "$TARGET" = world ] && target_text="world's initial target"
    choice=$(wt --ok-button Select --cancel-button Quit --menu \
        "Pick a setting to change, then Launch. Choices are saved for next time." 26 78 17 \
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
                v=$(ask "Seed (empty = random)" "$SEED") && SEED=$v
                v=$(pick "Start corner" "${CORNER:-random}" random sw se nw ne) \
                    && CORNER=$([ "$v" = random ] || echo "$v")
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
        Altitude) v=$(ask "search_altitude_m" "$SEARCH_ALT") && SEARCH_ALT=$v ;;
        Speed) v=$(ask "cruise_speed_mps: peak speed per leg (empty = mission.yaml, $DEF_SPEED)" \
                       "$CRUISE_SPEED") && CRUISE_SPEED=$v ;;
        Accel) v=$(ask "max_accel_mps2 (empty = mission.yaml, $DEF_ACCEL)" "$MAX_ACCEL") \
                   && MAX_ACCEL=$v ;;
        Descent) v=$(ask "descent_rate_mps: DESCENDING (empty = mission.yaml, $DEF_DESCENT)" \
                         "$DESCENT_RATE") && DESCENT_RATE=$v ;;
        WrongColor)
            v=$(pick "Report the first die seen as this color (camera_fov)" \
                     "${WRONG_COLOR_FIRST:-off}" off "${COLORS[@]}") || continue
            WRONG_COLOR_FIRST=$([ "$v" = off ] || echo "$v") ;;
        Noise) v=$(ask "camera_fov target_relative_noise_m" "$NOISE") && NOISE=$v ;;
        MissionArgs) v=$(ask "Extra mission_manager args (e.g. -p wall_margin_m:=0.8)" \
                             "$MISSION_ARGS") && MISSION_ARGS=$v ;;
        CameraArgs) v=$(ask "Extra camera_fov args (e.g. -p heartbeat:=false)" \
                            "$CAMERA_ARGS") && CAMERA_ARGS=$v ;;
    esac
done

mkdir -p "$(dirname "$FILE")"
for k in "${KEYS[@]}"; do printf '%s=%q\n' "$k" "${!k}"; done >"$FILE"
exit 0
