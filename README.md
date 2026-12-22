# EVOLVE
### Electric Vehicle Dynamics & Energy Simulation

**EVOLVE** is a modular electric vehicle simulation project built to explore the relationship between vehicle dynamics, powertrain characteristics, and energy consumption. It combines a C++ simulation engine with an interactive Python dashboard to model vehicle behavior across driving cycles and visualize performance.

---

## Overview

EVOLVE simulates the longitudinal dynamics of an electric vehicle under changing driving conditions. The simulation accounts for the forces acting on the vehicle, calculates motor output based on powertrain constraints, and tracks vehicle behavior over time.

The project also includes an interactive dashboard for exploring simulation results, comparing vehicle parameters, and visualizing performance across a Laguna Seca-inspired driving cycle.

## Features

- **Vehicle Dynamics:** Models acceleration, velocity, and position over time.
- **Force Modeling:** Accounts for aerodynamic drag, rolling resistance, road gradients, and braking.
- **Electric Powertrain:** Calculates motor RPM, torque limitations, gear reduction, and drivetrain losses.
- **Driving Cycle Simulation:** Processes time-based target velocity and road gradient data.
- **Energy Analysis:** Estimates power demand and cumulative energy consumption.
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
| Aerodynamic drag | \(F_d = -\frac{1}{2}\rho C_d A v\|v\|\) |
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

The motor model calculates rotational speed from vehicle velocity, wheel radius, and gear ratio. Available torque is constrained by maximum motor torque and maximum motor power.

At higher motor speeds, torque is limited by the motor's maximum power output. Wheel torque is then calculated using the gear ratio and drivetrain efficiency.

### Numerical Integration

Vehicle state is updated using a semi-implicit Euler integration method, allowing acceleration to update velocity before velocity is used to update position.

## Dashboard

The Python dashboard provides an interactive interface for examining simulation output.

| Dashboard | Visualizations |
|---|---|
| **Dynamics** | Velocity, acceleration, and position |
| **Forces** | Individual forces and net force |
| **Energy** | Estimated battery power and cumulative energy |
| **Track** | 3D circuit visualization and elevation profile |

The dashboard is built with **Dash** and **Plotly**, allowing graphs to be explored interactively.

## Technology Stack

- **C++17** — Core simulation engine and vehicle physics
- **Python** — Data processing and visualization
- **Dash** — Interactive dashboard
- **Plotly** — Dynamic graphs and 3D visualization
- **Pandas / NumPy** — Simulation data processing

## Project Structure

```text
EVOLVE/
│
├── Analysis/
│   └── dashboard.py
│
├── Simulation/
│   ├── Simulation.cpp
│   ├── Simulation.h
│   └── ...
│
├── Vehicle/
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

- C++17-compatible compiler
- Python 3
- Required Python packages: Dash, Plotly, Pandas, and NumPy

### Installation

Clone the repository:

```bash
git clone https://github.com/Hurricane2010/EVOLVE.git
cd EVOLVE
```

Install the Python dependencies:

```bash
pip install dash plotly pandas numpy
```

Compile the C++ simulation using a C++17-compatible compiler, ensuring that the source files and relative include paths are preserved.

Run the simulation to generate the output data, then launch the dashboard:

```bash
cd Analysis
python dashboard.py
```

Open the local address displayed in the terminal to view the dashboard.

## Assumptions & Limitations

EVOLVE is an evolving simulation project. Its current implementation uses several simplified models:

- Longitudinal vehicle dynamics are modeled; full vehicle handling and lateral dynamics are not included.
- The motor model uses torque and power constraints rather than a measured motor efficiency map.
- Energy consumption is estimated using drivetrain assumptions and simplified auxiliary loads.
- Battery characteristics such as state of charge, thermal behavior, and voltage limitations are not fully modeled.
- The Laguna Seca-inspired driving cycle and track visualization use estimated, illustrative data rather than official vehicle telemetry or surveyed track geometry.

These assumptions make the project useful for exploring vehicle dynamics and comparative simulation, but its results should not be interpreted as validated real-world vehicle performance.

## Future Development

Potential extensions include:

- Vehicle parameter sensitivity analysis
- Motor efficiency mapping and regenerative braking
- Battery state-of-charge and thermal modeling
- Improved driving-cycle control strategies
- Parameter optimization for performance and energy efficiency

---

*EVOLVE is an independent engineering project exploring electric vehicle simulation, powertrain modeling, and energy analysis.*