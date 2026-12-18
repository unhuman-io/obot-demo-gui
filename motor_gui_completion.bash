#!/usr/bin/env bash
# Tab completion for motor_gui. The interfaces come from motor_util, with the functions of
# its completion file (motor-realtime): without that there are no offers.
_motor_gui_completion() {
    local line typed
    declare -F _motor_util_offers > /dev/null || return
    _motor_util_words "$1"
    local option=""
    ((${#line[@]} > 1)) && option=${line[-2]}
    case $option in
        -e) _motor_util_offers motor_util --complete-value eth-interfaces "$typed" ;;
        -f) _motor_util_offers motor_util --complete-value can-interfaces "$typed" ;;
        -i) ;;
        *) mapfile -t COMPREPLY < <(compgen -W "-i -f -e -simulated -version -fullscreen" -- "$typed") ;;
    esac
}

complete -F _motor_gui_completion motor_gui
