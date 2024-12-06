#pragma once

#include <cyphal/cyphal.h>

#define CID_R 4
#define CID_L 2
#define CID_PWR 9
#define CID_S 8

static constexpr CanardPortID ANGLE_PORT = 6998;
static constexpr CanardPortID ANGULAR_VELOCITY_PORT = 7006;
static constexpr CanardPortID TORQUE_PORT = 1423;
static constexpr CanardPortID VOLTAGE_PORT = 3423;
