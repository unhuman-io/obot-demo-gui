# The interfaces come from motor_util (motor-realtime), as in motor_gui_completion.bash

function __motor_gui_complete
    set -l words (commandline -opc)
    switch "$words[-1]"
        case -e
            motor_util --complete-value eth-interfaces (commandline -ct) 2>/dev/null
        case -f
            motor_util --complete-value can-interfaces (commandline -ct) 2>/dev/null
        case -i
        case '*'
            printf '%s\n' -i -f -e -simulated -version -fullscreen
    end
end

complete -c motor_gui -f -a '(__motor_gui_complete)'
