#pragma once

#include "../Vehicle/CarConstants.h"
#include "../Vehicle/VehicleState.h"
#include "SimulationConstants.h"

class Simulation
{
private:
    CarConstants car;
    SimulationConstants sim;
    VehicleState state;

public:
    VehicleState step(
        VehicleState current,
        double throttle,
        double braking,
        double incline
    );
};