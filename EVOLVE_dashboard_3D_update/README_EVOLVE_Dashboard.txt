EVOLVE DASHBOARD UPDATE

FILES
- dashboard.py
- assets/evolve_3d.js
- assets/evolve_3d.css

INSTALLATION
1. Put dashboard.py in EVOLVE/Analysis/.
2. Put the supplied assets folder beside dashboard.py, so the JavaScript and CSS
   files are in EVOLVE/Analysis/assets/.
3. Keep SimData.csv in the EVOLVE project root (one folder above Analysis/).
4. Install Python dependencies:
      python3 -m pip install dash plotly pandas numpy
5. From EVOLVE/Analysis, run:
      python3 dashboard.py

The Three.js libraries are loaded from a CDN, so the browser needs an internet
connection when the dashboard is opened.

WHAT CHANGED
- Three.js 3D car and approximate closed-loop Laguna Seca-like track rendering.
- The road's vertical profile is derived from road_angle_deg in SimData.csv.
- Plotly playback now appends only newly reached samples during forward playback.
  Full graph redraws happen only when scrubbing backwards.
- Plot updates are batched at roughly 15 updates per second; the 3D renderer animates
  independently in the browser.
- Added estimated battery power, cumulative energy, consumption, and average/peak
  power metrics, plus an adjustable motor/drivetrain efficiency assumption.

IMPORTANT MODEL LIMITATIONS
- The 3D plan-view track is approximate, not surveyed GPS geometry.
- The 3D car is a visual replay; it does not affect the C++ simulation physics.
- The energy model uses positive drive_force_N * velocity_mps, divides by the
  selected efficiency, and adds a placeholder 0.5 kW auxiliary load.
- Regenerative braking is not credited. Battery voltage, current limits, thermal
  effects, motor efficiency maps, and battery losses are not modeled.
- If drive_force_N is absent, the dashboard falls back to net_force_N, which is a
  rougher power estimate. Prefer including drive_force_N in the simulation CSV.
