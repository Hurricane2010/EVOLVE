# EVOLVE
### Electric Vehicle Dynamics & Energy Simulation

**EVOLVE** is a modular electric vehicle simulation project exploring the relationship between vehicle dynamics, powertrain characteristics, and energy consumption.

Built with a C++ simulation engine and an interactive Python dashboard, the project models vehicle behavior across driving cycles and visualizes the effects of changing operating conditions.

---

## Overview

EVOLVE simulates the longitudinal dynamics of an electric vehicle under changing driving conditions. It models the forces acting on the vehicle, calculates motor output under powertrain constraints, and tracks vehicle behavior over time.

The project combines physics-based simulation with interactive visualization to investigate vehicle performance, power demand, and energy consumption.

## Features

- **Vehicle Dynamics:** Models acceleration, velocity, and position over time.
- **Force Modeling:** Accounts for aerodynamic drag, rolling resistance, road gradients, and braking.
- **Electric Powertrain:** Calculates motor RPM, torque limitations, gear reduction, and drivetrain efficiency.
- **Driving Cycle Simulation:** Processes time-based target velocity and road gradient data from CSV files.
- **Energy Analysis:** Estimates electrical power demand and cumulative energy consumption.
- **Interactive Dashboard:** Visualizes vehicle performance, force distributions, and energy behavior.
- **3D Track Visualization:** Displays an illustrative Laguna Seca-inspired circuit and elevation profile.

## Physical Model

EVOLVE uses a longitudinal vehicle dynamics model based on Newton's second law:

\[
F_{\text{net}} = F_{\text{drive}} + F_{\text{drag}} + F_{\text{rolling}} + F_{\text{grade}} + F_{\text{brake}}
\]

\[
a = \frac{F_{\text{net}}}{m}
\]

The simulation accounts for the following forces:

| Force | Model |
|---|---|
| Aerodynamic drag | \(F_d = -\frac{1}{2}\rho C_d A v\lvert v\rvert\) |
| Rolling resistance | \(F_r = -C_{rr}mg\cos(\theta)\operatorname{sign}(v)\) |
| Road gradient | \(F_g = -mg\sin(\theta)\) |
| Braking | Force opposing vehicle motion |
| Drive force | \(F_{\text{drive}} = T_{\text{wheel}}/r_{\text{wheel}}\) |

Where:

- \(m\) = vehicle mass
- \(v\) = vehicle velocity
- \(\rho\) = air density
- \(C_d\) = aerodynamic drag coefficient
- \(A\) = frontal area
- \(C_{rr}\) = rolling resistance coefficient
- \(\theta\) = road angle
- \(T_{\text{wheel}}\) = wheel torque

### Powertrain Model

The motor model calculates rotational speed from vehicle velocity, wheel radius, and gear ratio.

Available motor torque is constrained by maximum motor torque and maximum motor power. At higher motor speeds, torque is limited by the motor's maximum power output.

Wheel torque accounts for gear reduction and drivetrain efficiency:

\[
T_{\text{wheel}} = T_{\text{motor}}G\eta
\]

### Numerical Integration

Vehicle state is updated using a semi-implicit Euler integration method. Acceleration updates velocity, which is then used to update position at each simulation timestep.

## Dashboard

The Python dashboard provides an interactive interface for examining simulation output.

| Section | Visualizations |
|---|---|
| **Dynamics** | Velocity, acceleration, and position |
| **Forces** | Individual forces and net force |
| **Energy** | Estimated battery power and cumulative energy |
| **Track** | 3D circuit visualization and elevation profile |

Built with **Dash** and **Plotly**, the dashboard supports interactive graph exploration and 3D visualization.

## Technology Stack

| Component | Technology |
|---|---|
| Simulation engine | C++17 |
| Dashboard | Python, Dash |
| Data processing | Pandas, NumPy |
| Visualization | Plotly |
| Input / output | CSV |

## Project Structure

```text
EVOLVE/
│
├── Analysis/
│   ├── assets/
│   └── dashboard.py
│
├── Simulation/
│   ├── Simulation.cpp
│   ├── Simulation.h
│   └── SimulationConstants.h
│
├── Vehicle/
│   ├── CarConstants.h
│   ├── VehicleState.h
│   └── Powertrain/
│       ├── Motor.cpp
│       ├── Motor.h
│       └── MotorConstants.h
│
├── EVOLVE_driving_cycle.csv
├── SimData.csv
└── README.md
```

## Getting Started

### Requirements

- macOS with Apple Clang or another C++17-compatible compiler
- Python 3
- pip

### 1. Clone the Repository

```bash
git clone https://github.com/Hurricane2010/EVOLVE.git
cd EVOLVE
```

### 2. Install Python Dependencies

```bash
python3 -m pip install dash plotly pandas numpy
```

### 3. Compile the Simulation

From the project root, run:

```bash
clang++ -std=c++17 -O2 Simulation/Simulation.cpp Vehicle/Powertrain/Motor.cpp -o EVOLVE
```

### 4. Run the Simulation

```bash
./EVOLVE
```

The simulation reads `EVOLVE_driving_cycle.csv` and generates `SimData.csv` in the project root.

### 5. Launch the Dashboard

```bash
python3 Analysis/dashboard.py
```

Open the local address displayed in the terminal:

[http://127.0.0.1:8050/](http://127.0.0.1:8050/)

## Assumptions & Limitations

EVOLVE is an engineering simulation project, not a validated commercial vehicle simulator. Its current implementation uses several simplified models:

- Longitudinal vehicle dynamics are modeled; lateral handling, suspension, and tire dynamics are outside the current scope.
- The motor model uses torque and power constraints rather than a measured motor efficiency map.
- Energy consumption is estimated using assumed drivetrain efficiency and simplified auxiliary loads.
- Battery characteristics such as state of charge, thermal behavior, and voltage limitations are not fully modeled.
- Regenerative braking is not fully implemented.
- The driving-cycle controller tracks target velocity using a simplified proportional control strategy.
- The Laguna Seca-inspired driving cycle and track visualization use illustrative data rather than official vehicle telemetry or surveyed track geometry.

These assumptions make the project useful for exploring vehicle dynamics and comparative simulation, but its results should not be interpreted as validated real-world vehicle performance.

## Future Development

Potential extensions include:

- Vehicle parameter sensitivity analysis
- Motor efficiency mapping and regenerative braking
- Battery state-of-charge and thermal modeling
- Improved driving-cycle control strategies
- Vehicle parameter optimization for performance and energy efficiency
- Validation against real-world vehicle telemetry

---

*EVOLVE is an independent engineering project exploring electric vehicle simulation, powertrain modeling, and energy analysis.*