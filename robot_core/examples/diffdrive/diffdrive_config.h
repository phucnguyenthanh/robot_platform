#ifndef DIFFDRIVE_CONFIG_H
#define DIFFDRIVE_CONFIG_H

#include "rc/rc_robot.h"

extern const rc_robot_desc_t diffdrive_desc;

#define DIFFDRIVE_ESTOP_PIN 6 /* logical GPIO 6 = blue B1 button on the Nucleo (PC13) */

#endif
