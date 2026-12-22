#include <iostream>
#include <iomanip>
#include <string>
#include <cctype>
#include <cstring>
#include <fstream> 
#include <string>
#include "Simulation.h"
#include "../Vehicle/Powertrain/Motor.h"
#include <cassert>
#include <cmath>
#include <variant>
#include <sstream>
#include <vector>
#include <algorithm>
using namespace std;

struct Forces {
    double drive;
    double drag;
    double rolling;
    double grade;
    double braking;
    double net;
    double acceleration;
};

double sign(double value) {
    if (value > 0.0) return 1.0;
    if (value < 0.0) return -1.0;
    return 0.0;
}


struct CyclePoint {
    double time;
    double targetSpeed;   // m/s
    double roadAngle;     // radians
};

vector<CyclePoint> loadDrivingCycle(const string& filename) {
    ifstream file(filename);
    if (!file.is_open()) {
        throw runtime_error("Could not open driving-cycle file: " + filename);
    }

    vector<CyclePoint> cycle;
    string line;
    getline(file, line); // skip CSV header

    while (getline(file, line)) {
        if (line.empty()) continue;
        stringstream ss(line);
        string timeText, speedText, angleText;

        if (!getline(ss, timeText, ',') ||
            !getline(ss, speedText, ',') ||
            !getline(ss, angleText, ',')) {
            throw runtime_error("Malformed driving-cycle CSV row: " + line);
        }

        double time = stod(timeText);
        double speed = stod(speedText);
        double angleDegrees = stod(angleText);

        cycle.push_back({time, speed, angleDegrees * (M_PI / 180.0)});
    }

    if (cycle.size() < 2) {
        throw runtime_error("Driving cycle must contain at least two data points.");
    }
    if (cycle.front().time < 0.0) {
        throw runtime_error("Driving-cycle time cannot be negative.");
    }
    for (size_t i = 1; i < cycle.size(); ++i) {
        if (cycle[i].time <= cycle[i - 1].time) {
            throw runtime_error("Driving-cycle timestamps must strictly increase.");
        }
        if (cycle[i].targetSpeed < 0.0) {
            throw runtime_error("Target speeds cannot be negative.");
        }
    }
    return cycle;
}

double interpolateCycle(const vector<CyclePoint>& cycle, double time, bool speedField) {
    if (time <= cycle.front().time) {
        return speedField ? cycle.front().targetSpeed : cycle.front().roadAngle;
    }
    if (time >= cycle.back().time) {
        return speedField ? cycle.back().targetSpeed : cycle.back().roadAngle;
    }

    for (size_t i = 1; i < cycle.size(); ++i) {
        if (time <= cycle[i].time) {
            const CyclePoint& a = cycle[i - 1];
            const CyclePoint& b = cycle[i];
            double fraction = (time - a.time) / (b.time - a.time);
            double va = speedField ? a.targetSpeed : a.roadAngle;
            double vb = speedField ? b.targetSpeed : b.roadAngle;
            return va + fraction * (vb - va);
        }
    }
    return 0.0;
}

Forces calculateForces( const CarConstants car, const VehicleState state, const SimulationConstants simulation) {
    // Calculate drive force
    double drive = state.wheelTorque / car.wheel_radius;

    // Calculate aerodynamic drag
    double drag = -0.5 * car.air_density * car.drag_coefficient * car.frontal_area * state.velocity * abs(state.velocity);

    // Calculate rolling resistance
    double rolling = -car.rolling_coefficient * car.mass * car.gravity * cos(simulation.roadAngle) * sign(state.velocity);

    // Calculate gravitational force along the road
    double grade = -car.mass * car.gravity * sin(simulation.roadAngle);

    // Calculate braking force
    double braking = -state.brakeForce * sign(state.velocity);

    // Calculate net force
    double net = drive + drag + rolling + grade + braking;

    // Calculate acceleration
    double acceleration = net / car.mass;

    return {
        drive,
        drag,
        rolling,
        grade,
        braking,
        net,
        acceleration
    };
}

Forces stepSimulation(CarConstants& car, VehicleState& state, SimulationConstants& simulation){
    Forces f = calculateForces(
        car,
        state,
        simulation
    );

    state.acceleration = f.acceleration;
    state.velocity = state.velocity + state.acceleration * simulation.timestep;
    state.position = state.position + state.velocity * simulation.timestep;
    simulation.time = simulation.time + simulation.timestep;

    // Console output is intentionally quiet; the CSV captures timestep data.
    return f;
}

void writeRow(std::ofstream& file, const vector<string>& row) {
    for (size_t i = 0; i < row.size(); ++i) {
        file << row[i];
        if (i < row.size() - 1) {
            file << ",";
        }
    }
    file << "\n";
}

void writeRow(ofstream& file, const vector<double>& row) {
    for (size_t i = 0; i < row.size(); ++i) {
        file << row[i];
        if (i < row.size() - 1) {
            file << ",";
        }
    }
    file << "\n";
}

void writeToCSV(const string& filename, const vector<string> headers, const vector<vector<double>>& data){
    ofstream file(filename, ios::out | ios::trunc);
    if (!file.is_open()) {
        std::cerr << "Error: Could not open file " << filename << "\n";
        return;
    }

    if (file.tellp() == 0) {
        writeRow(file, headers);
    }

    // Write all new data rows
    for (const auto& row : data) {
        writeRow(file, row);
    }

    file.close();
}

int main() {
    const string cycleFilename = "EVOLVE_driving_cycle.csv";
    const string outputFilename = "SimData.csv";

    vector<CyclePoint> cycle;
    try {
        cycle = loadDrivingCycle(cycleFilename);
    } catch (const exception& e) {
        cerr << "Driving-cycle error: " << e.what() << endl;
        return 1;
    }

    CarConstants car;
    VehicleState current;
    SimulationConstants sim;
    MotorConstants motor;

    current.velocity = 0.0;
    current.position = 0.0;
    current.brakeForce = 0.0;
    sim.roadAngle = cycle.front().roadAngle;

    // Simple proportional speed controller (prototype): converts speed error
    // into throttle or brake force. This is not yet a calibrated driver model.
    const double throttleGain = 0.20;       // per (m/s) speed error
    const double brakeGain = 1500.0;        // N per (m/s) speed error
    const double maxBrakeForce = 10000.0;   // N

    vector<string> headers = {
        "time_s", "position_m", "velocity_mps", "target_velocity_mps",
        "acceleration_mps2", "throttle", "brake_force_N", "road_angle_deg",
        "motor_rpm", "motor_torque_Nm", "wheel_torque_Nm",
        "drive_force_N", "drag_force_N", "rolling_force_N",
        "grade_force_N", "net_force_N"
    };
    vector<vector<double>> data;

    while (sim.time <= cycle.back().time) {
        double targetVelocity = interpolateCycle(cycle, sim.time, true);
        sim.roadAngle = interpolateCycle(cycle, sim.time, false);

        double speedError = targetVelocity - current.velocity;

        double throttle = 0.0;
        current.brakeForce = 0.0;

        if (speedError > 0.5)
        {
            throttle = speedError * throttleGain;

            if (throttle > 1.0)
                throttle = 1.0;
        }
        else if (speedError < -0.5)
        {
            current.brakeForce = -speedError * brakeGain;

            if (current.brakeForce > maxBrakeForce)
                current.brakeForce = maxBrakeForce;
        }
        // throttle = speedError * throttleGain;

        if (throttle > 1.0)
            throttle = 1.0;

        if (throttle < 0.0)
            throttle = 0.0;
        // current.brakeForce = speedError * brakeGain;

        if (current.brakeForce < 0.0)
            current.brakeForce = 0.0;
        if (current.brakeForce > maxBrakeForce)
            current.brakeForce = maxBrakeForce;

        double motorRPM = calculateMotorRPM(
            current.velocity, car.wheel_radius, motor
        );
        double availableMotorTorque = calculateMotorTorque(motorRPM, motor);
        double actualMotorTorque = availableMotorTorque * throttle;

        current.wheelTorque = calculateWheelTorque(
            current.velocity, throttle, car.wheel_radius, motor
        );

        // Calculate forces and log the pre-step state so each CSV row is
        // internally consistent with its RPM, target speed, and forces.
        Forces f = calculateForces(car, current, sim);
        data.push_back({
            sim.time,
            current.position,
            current.velocity,
            targetVelocity,
            f.acceleration,
            throttle,
            current.brakeForce,
            sim.roadAngle * (180.0 / M_PI),
            motorRPM,
            actualMotorTorque,
            current.wheelTorque,
            f.drive,
            f.drag,
            f.rolling,
            f.grade,
            f.net
        });

        stepSimulation(car, current, sim);
    }

    writeToCSV(outputFilename, headers, data);
    cout << "Simulation complete. Wrote " << data.size()
         << " rows to " << outputFilename << "." << endl;
    return 0;
}
