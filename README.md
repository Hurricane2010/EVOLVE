# EVOLVE
Electric Vehicle Dynamics & Energy Simulation
EVOLVE is a C++-based vehicle simulation and analysis platform designed
to investigate the relationship between vehicle parameters, driving
behavior, powertrain characteristics, and energy consumption.

The project combines a physics-based vehicle dynamics engine with a
simplified electric powertrain model and an interactive Python
dashboard. It supports driving-cycle simulations, analysis of vehicle
forces and motion, and estimated energy consumption under different
operating conditions.

The long-term objective is to provide a framework for evaluating how
engineering decisions---including vehicle mass, aerodynamic drag,
rolling resistance, and drivetrain efficiency---influence vehicle
performance and energy efficiency.
Features
Vehicle Dynamics Engine
- Developed in C++ with modular vehicle and simulation components.
- Calculates aerodynamic drag, rolling resistance, gravitational
  forces, drivetrain forces, and braking forces.
- Computes vehicle acceleration and updates velocity and position
  through numerical integration.
- Supports variable road gradients and driving conditions.
Electric Powertrain Model
- Simplified electric motor model incorporating torque and power
  limits.
- Calculates motor RPM from vehicle velocity, wheel radius, and gear
  ratio.
- Accounts for drivetrain gearing and mechanical efficiency.
- Models the relationship between motor output and vehicle propulsion.
Driving-Cycle Simulation
- Supports externally defined driving cycles through CSV input.
- Includes urban driving-cycle data and an illustrative Laguna
  Seca-inspired circuit driving profile.
- Uses a feedback controller to track target vehicle speeds.
- Records vehicle state, acceleration, forces, and other simulation
  variables for subsequent analysis.
Energy Analysis
- Estimates electrical energy demand from mechanical drivetrain power
  and assumed drivetrain efficiency.
- Calculates cumulative energy consumption and normalized consumption
  in kWh/100 km.
- Tracks average and peak estimated power demand.
- Supports investigation of how vehicle and powertrain parameters
  affect energy requirements.
Interactive Visualization Dashboard
Built using Python, Dash, and Plotly.
- Interactive, tabbed analysis interface.
- Vehicle velocity, acceleration, position, and force visualizations.
- Estimated battery power and cumulative energy analysis.
- Interactive 3D visualization of an illustrative Laguna Seca circuit.
- Simulation playback and adjustable analysis parameters.
Engineering & Mathematical Models
Longitudinal Vehicle Dynamics
The simulation calculates the longitudinal forces acting on the vehicle.

Aerodynamic drag

\(F_d=-`\frac{1}{2}`{=tex}`\rho `{=tex}C_d A v\|v\|\)

Rolling resistance
\[
F_r=-C\_{rr}mg`\cos`{=tex}(`\theta`{=tex})`\operatorname{sign}`{=tex}(v)
\]
Gravitational force along the road

\(F_g=-mg`\sin`{=tex}(`\theta`{=tex})\)

Vehicle acceleration

\(a=`\frac{F_{\text{net}}}{m}`{=tex}\)

Where:
- (m): vehicle mass
- (\rho{=tex}): air density
- (C_d): aerodynamic drag coefficient
- (A): vehicle frontal area
- (C_{rr}): rolling resistance coefficient
- (v): vehicle velocity
- (\theta{=tex}): road gradient
Vehicle state is updated using numerical time integration.
Motor and Drivetrain
Motor RPM is calculated using vehicle speed, wheel radius, and
drivetrain gear ratio.

The motor model applies torque and power constraints. Wheel torque is
calculated as:

\(T\_{`\text{wheel}`{=tex}}=T\_{`\text{motor}`{=tex}}G`\eta`{=tex}\)

Where (G) is the gear ratio and (\eta{=tex}) is drivetrain efficiency.

The resulting wheel torque is converted into longitudinal driving force:
\[
F\_{`\text{drive}`{=tex}}=`\frac{T_{\text{wheel}}}{r_{\text{wheel}}}`{=tex}
\]
Energy Estimation
Estimated mechanical power delivered to the wheels is:

\(P\_{`\text{mechanical}`{=tex}}=F\_{`\text{drive}`{=tex}}v\)

Estimated electrical power demand is calculated using an assumed
drivetrain efficiency, with an additional auxiliary power load.

Cumulative energy consumption is obtained by integrating estimated
electrical power over time.
Technology Stack
  Component              Technology
  Simulation engine      C++
Programming standard   C++17
Dashboard              Python, Dash
Data processing        NumPy, Pandas
Visualization          Plotly
Input/output           CSV
Project Structure
EVOLVE/
├── Simulation/
│   ├── Simulation.cpp
│   └── Simulation.h
├── Vehicle/
│   └── Powertrain/
│       ├── Motor.cpp
│       ├── Motor.h
│       └── MotorConstants.h
├── Analysis/
│   ├── dashboard.py
│   └── assets/
├── SimData.csv
└── README.md
The tree shows the principal components. Additional source files and
data files may be present in the repository.
Installation & Usage
Requirements
- C++17-compatible compiler
- Python 3
- pip
Install the Python dependencies:
python3 -m pip install dash plotly pandas numpy
Running the Simulation
Compile the C++ simulation using a C++17-compatible compiler and run the
resulting executable.

The simulation produces CSV output used by the analysis dashboard. Keep
the output file at the path expected by dashboard.py.
Running the Dashboard
Navigate to the Analysis directory:
cd Analysis
Launch the dashboard:
python3 dashboard.py
Open the local dashboard at:
http://127.0.0.1:8050/
Current Limitations
EVOLVE is an engineering simulation and analysis framework, not a
validated commercial vehicle simulator.

The current implementation uses simplified models and assumptions:
- Motor efficiency is represented using an assumed efficiency value
  rather than a detailed efficiency map.
- Battery behavior does not yet incorporate voltage limits, state of
  charge, thermal dynamics, or detailed electrical losses.
- Regenerative braking is not fully modeled.
- Tire dynamics, traction limits, suspension behavior, and lateral
  vehicle dynamics are outside the current model scope.
- The driving-cycle controller tracks target velocity rather than
  solving a complete vehicle trajectory optimization problem.
- The Laguna Seca visualization is illustrative geometry, not surveyed
  GPS or telemetry data.
These limitations define opportunities for further development and model
validation.
Future Development
Potential extensions include:
- Vehicle parameter sensitivity analysis.
- Automated vehicle parameter optimization.
- Detailed motor efficiency maps and battery models.
- Regenerative braking and energy recovery.
- Improved vehicle dynamics and tire models.
- Validation against real-world vehicle telemetry.
- Expanded driving-cycle comparisons.
Project Objective
EVOLVE explores how computational modeling can be used to understand and
evaluate electric vehicle engineering decisions.

By connecting vehicle physics, powertrain behavior, driving conditions,
and energy analysis in one simulation environment, the project provides
a foundation for investigating the trade-offs between vehicle
performance and efficiency.