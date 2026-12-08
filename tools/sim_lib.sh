# shellcheck shell=bash
# sim_lib.sh - helpers shared by start_sim.sh and tools/sim_menu.sh. Source it, don't run it.

# as_decimal VALUE: a number as ROS should get it for a double parameter (1 -> 1.0,
# .5 -> 0.5, 2. -> 2.0). Fails if VALUE is not a non-negative number. Empty stays empty.
as_decimal() {
    local v="$1"
    [ -z "$v" ] && return 0
    [[ "$v" =~ ^([0-9]+\.?[0-9]*|\.[0-9]+)$ ]] || return 1
    [[ "$v" == .* ]] && v="0$v"
    [[ "$v" == *. ]] && v="${v}0"
    [[ "$v" == *.* ]] || v="$v.0"
    echo "$v"
}

# random_seed: a world seed in the generator's own range. The seed also picks the start
# corner when that is left random, so a saved seed repeats the same world.
random_seed() { echo $(( (RANDOM * 32768 + RANDOM) % 1000000 )); }
