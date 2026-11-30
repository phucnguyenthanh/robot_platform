/**
 * @file sim_main.c
 * @brief Runs the firmware on a PC as a virtual MCU, communicating over a fake serial port (pty).
 *
 *   make sim
 *   ./build/rc_sim hexapod        # prints the path, e.g. /dev/pts/5
 *   python3 tools/rc_cli.py -p /dev/pts/5 info
 *
 * This lets you write and try host / ROS 2 software before the hardware exists.
 */
#define _DEFAULT_SOURCE
#define _XOPEN_SOURCE 600
#include <fcntl.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <termios.h>
#include <unistd.h>

#include "diffdrive/diffdrive_config.h"
#include "hexapod/hexapod_config.h"
#include "rc/rc_core.h"
#include "rc/rc_osal.h"
#include "rc_port_posix.h"

static volatile sig_atomic_t s_run = 1;

static void on_sig(int s)
{
    (void)s;
    s_run = 0;
}

int main(int argc, char **argv)
{
    const char *which = (argc > 1) ? argv[1] : "hexapod";
    const rc_robot_desc_t *desc = strcmp(which, "diffdrive") == 0 ? &diffdrive_desc : &hexapod_desc;

    int m = posix_openpt(O_RDWR | O_NOCTTY);
    if (m < 0 || grantpt(m) != 0 || unlockpt(m) != 0) {
        perror("pty");
        return 1;
    }
    const char *slave = ptsname(m);
    int s = open(slave, O_RDWR | O_NOCTTY); /* keep it open and set raw mode */
    struct termios t;
    tcgetattr(s, &t);
    cfmakeraw(&t);
    tcsetattr(s, TCSANOW, &t);
    fcntl(m, F_SETFL, fcntl(m, F_GETFL) | O_NONBLOCK);

    sim_reset();
    rc_hal_register(&rc_sim_hal);
    if (desc == &diffdrive_desc) {
        sim_gpio[DIFFDRIVE_ESTOP_PIN] = true;
        float cps = 30.0f * 1320.0f / 6.2831853f;
        sim_motor_link(0, 0, 0, cps);
        sim_motor_link(1, 1, 1, cps);
    } else {
        for (int i = 0; i < 6; i++) {
            sim_gpio[i] = true; /* foot switches: not touching */
        }
    }
    sim_adc[0] = 0.55f; /* pin ~7.3 V */

    static rc_robot_t robot;
    rc_err_t err = rc_core_init(&robot, desc);
    if (err != RC_OK) {
        fprintf(stderr, "rc_core_init error %d\n", err);
        return 1;
    }
    printf("%s\n", slave);
    fflush(stdout);
    fprintf(stderr, "Virtual MCU '%s' ready at %s (Ctrl+C to quit)\n", desc->name, slave);

    signal(SIGINT, on_sig);
    signal(SIGTERM, on_sig);
    uint64_t last = rc_osal_time_us();
    uint8_t buf[512];
    while (s_run) {
        ssize_t n = read(m, buf, sizeof buf);
        if (n > 0) {
            sim_rx_push(buf, (size_t)n);
        }
        uint64_t now = rc_osal_time_us();
        sim_step((float)(now - last) * 1e-6f);
        last = now;
        rc_core_spin_once(&robot);
        size_t k;
        while ((k = sim_tx_take(buf, sizeof buf)) > 0) {
            ssize_t w = write(m, buf, k);
            (void)w;
        }
        usleep(300);
    }
    close(s);
    close(m);
    return 0;
}
