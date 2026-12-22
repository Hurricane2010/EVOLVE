
#ifndef MOTOR_H
#define MOTOR_H

#include "MotorConstants.h"

double calculateMotorRPM(
    double velocity,
    double wheelRadius,
    const MotorConstants& motor
);

double calculateMotorTorque(
    double motorRPM,
    const MotorConstants& motor
);

double calculateWheelTorque(
    double velocity,
    double throttle,
    double wheelRadius,
    const MotorConstants& motor
);

#endif
