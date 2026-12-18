#compdef motor_gui
# The interfaces come from motor_util (motor-realtime), as in motor_gui_completion.bash

local -a offers
case ${words[CURRENT-1]} in
    -e) offers=("${(@f)$(motor_util --complete-value eth-interfaces "$PREFIX" 2> /dev/null)}") ;;
    -f) offers=("${(@f)$(motor_util --complete-value can-interfaces "$PREFIX" 2> /dev/null)}") ;;
    -i) ;;
    *) offers=(-i -f -e -simulated -version -fullscreen) ;;
esac
# can0: and eth0- go on
local ret=1
compadd -S '' -- ${(M)offers:#*[-:]} && ret=0
compadd -- ${offers:#*[-:]} && ret=0
return ret
