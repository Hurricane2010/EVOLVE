
#include "Motor.h"

#include <algorithm>
#include <cmath>

// --------------------------------------------------
// Calculate motor RPM from vehicle velocity
// --------------------------------------------------

double calculateMotorRPM(
    double velocity,
    double wheelRadius,
    const MotorConstants& motor
) {
    if (wheelRadius <= 0.0) {
        return 0.0;
    }

    // Convert linear velocity into wheel angular velocity
    double wheelAngularVelocity = std::abs(velocity) / wheelRadius;

    // Apply gear ratio to obtain motor angular velocity
    double motorAngularVelocity = wheelAngularVelocity * motor.gearRatio;

    // Convert radians/second into RPM
    double motorRPM = motorAngularVelocity * (60.0 / (2.0 * M_PI));

    return motorRPM;
}


// --------------------------------------------------
// Calculate available motor torque
// --------------------------------------------------

double calculateMotorTorque(
    double motorRPM,
    const MotorConstants& motor
) {
    if (motorRPM < 0.0 || motor.maxTorque <= 0.0 ||
        motor.maxPower <= 0.0 || motor.maxRPM <= 0.0) {
        return 0.0;
    }

    // Motor cannot operate beyond its maximum RPM
    if (motorRPM >= motor.maxRPM) {
        return 0.0;
    }

    // Convert RPM into angular velocity (rad/s)
    double angularVelocity = motorRPM * (2.0 * M_PI / 60.0);

    // At approximately zero RPM, torque is torque-limited
    if (angularVelocity < 1e-6) {
        return motor.maxTorque;
    }

    // Calculate the torque permitted by the power limit
    double powerLimitedTorque = motor.maxPower / angularVelocity;

    // Motor torque is constrained by both limits
    return std::min(motor.maxTorque, powerLimitedTorque);
}


// --------------------------------------------------
// Calculate wheel torque from throttle input
// --------------------------------------------------

double calculateWheelTorque(
    double velocity,
    double throttle,
    double wheelRadius,
    const MotorConstants& motor
) {
    if (wheelRadius <= 0.0 ||
        motor.gearRatio <= 0.0 ||
        motor.drivetrainEfficiency <= 0.0) {
        return 0.0;
    }

    // Restrict throttle to the range [0, 1]
    if (throttle < 0.0) {
    throttle = 0.0;
    }
    else if (throttle > 1.0) {
        throttle = 1.0;
    }

    // Calculate motor speed
    double motorRPM = calculateMotorRPM(
        velocity,
        wheelRadius,
        motor
    );

    // Determine torque available at this RPM
    double motorTorque = calculateMotorTorque(
        motorRPM,
        motor
    );

    // Apply throttle
    double actualMotorTorque = motorTorque * throttle;

    // Convert motor torque into wheel torque
    double wheelTorque = actualMotorTorque
                       * motor.gearRatio
                       * motor.drivetrainEfficiency;

    return wheelTorque;
}
