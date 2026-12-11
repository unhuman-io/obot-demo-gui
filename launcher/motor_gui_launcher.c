// Starts motor_gui with CAP_NET_RAW, so it can open the raw ethernet sockets of eth l2
// motors without sudo.
//
// The capability cannot be set on the pyinstaller program itself. A program with file
// capabilities runs in the dynamic loader's secure mode, which ignores LD_LIBRARY_PATH,
// and the pyinstaller bootloader relies on that to find its bundled libraries. This
// launcher holds the file capability instead (setcap cap_net_raw+ep) and hands it on as
// an ambient capability, which a plain program keeps across exec without secure mode.
//
// The target is a fixed absolute path and not one relative to the launcher: a copy or
// hard link of the launcher somewhere else must not start some other program with the
// capability.
//
// The launcher runs in secure mode itself, and glibc (also a static one) then removes
// LD_PRELOAD, LD_LIBRARY_PATH and the like from the environment, so those of the caller
// do not reach motor_gui. That keeps a stray LD_LIBRARY_PATH out, it does not limit who
// gets the capability: motor_gui runs python code from PROJECT_PATH, so anyone who can
// run the launcher can use cap_net_raw. Where that matters, limit who can run it.
//
// Without the file capability (not installed with setcap, a nosuid filesystem) the
// launcher still starts motor_gui, only eth l2 then needs sudo as before.

#include <linux/capability.h>
#include <stdio.h>
#include <stdlib.h>
#include <sys/prctl.h>
#include <sys/syscall.h>
#include <unistd.h>

#ifndef MOTOR_GUI_PATH
#define MOTOR_GUI_PATH "/usr/bin/motor_gui_lib/motor_gui_bin"
#endif

// An ambient capability has to be in the permitted and the inheritable sets first. The
// file capability gives permitted, inheritable is added here.
static int raise_ambient(int cap) {
    struct __user_cap_header_struct header = {_LINUX_CAPABILITY_VERSION_3, 0};
    struct __user_cap_data_struct data[_LINUX_CAPABILITY_U32S_3];
    if (syscall(SYS_capget, &header, data) != 0) {
        return -1;
    }
    data[CAP_TO_INDEX(cap)].inheritable |= CAP_TO_MASK(cap);
    if (syscall(SYS_capset, &header, data) != 0) {
        return -1;
    }
    return prctl(PR_CAP_AMBIENT, PR_CAP_AMBIENT_RAISE, cap, 0, 0);
}

int main(int argc, char **argv) {
    char *default_argv[] = {MOTOR_GUI_PATH, NULL};
    if (argc < 1) {
        argv = default_argv;
    }
    if (raise_ambient(CAP_NET_RAW) != 0 && getenv("MOTOR_GUI_LAUNCHER_DEBUG")) {
        perror("motor_gui launcher: no cap_net_raw, eth l2 will need sudo");
    }
    execv(MOTOR_GUI_PATH, argv);
    perror("motor_gui launcher: could not start " MOTOR_GUI_PATH);
    return 127;
}
