#ifndef MOTOR_CONSTANTS_H
#define MOTOR_CONSTANTS_H

struct MotorConstants {
    double maxTorque = 250.0;           // Nm
    double maxPower = 100000.0;         // Watts
    double maxRPM = 10000.0;            // RPM
    double gearRatio = 9.0;             // unitless
    double drivetrainEfficiency = 0.92;  // 0 to 1
};

#endif
