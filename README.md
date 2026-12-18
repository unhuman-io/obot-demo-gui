# obot-demo-gui

Possibly just do the install described at https://github.com/unhuman-io/obot

or

Build the python api as described here: https://github.com/unhuman-io/motor-realtime/blob/develop/doc/build_python_api.md

Python virtual environments are recommened. For example:
```shell
sudo apt install -y virtualenvwrapper
echo ". /usr/share/virtualenvwrapper/virtualenvwrapper.sh" >> ~/.bashrc
. ~/.bashrc
mkvirtualenv env1
add2virtualenv /usr/share/motor-realtime  # or motor_realtime/build/src for a local copy
```

Then in a python environment that has the module `motor`:
```shell
workon env1
pip install -r requirements.txt
python demo.py
```

## Tab completion

`motor_gui_completion.bash`, `.zsh` and `.fish` complete the options of `motor_gui`, and the
interfaces for `-e` (ethernet) and `-f` (CAN). The interfaces are asked from `motor_util`
(`motor_util --complete-value`), so it needs a motor-realtime that has that.
`install-obot.sh` installs the files where the shells load them from.

## Eth l2 motors without sudo

Eth l2 motors (`motor_gui -e [INTERFACE-]MAC`) use raw ethernet sockets, which need the
capability `cap_net_raw`. The installed `/usr/bin/motor_gui` is a small launcher
(`launcher/motor_gui_launcher.c`) that holds the capability and starts the pyinstaller
program with it. `install-obot.sh` installs it and sets the capability.

Anyone who can run `motor_gui` can then open raw sockets on this machine.
