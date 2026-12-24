import os
import json
import numpy as np
import pandas as pd
import plotly.graph_objects as go

from dash import Dash, dcc, html, Input, Output, State, ctx, no_update

# ==================================================
# DATA
# ==================================================

# dashboard.py lives in EVOLVE/Analysis; SimData.csv is in EVOLVE/.
BASE_DIR = os.path.dirname(os.path.abspath(__file__))
PROJECT_DIR = os.path.abspath(os.path.join(BASE_DIR, ".."))
CSV_FILE = os.path.join(PROJECT_DIR, "SimData.csv")

if not os.path.isfile(CSV_FILE):
    raise FileNotFoundError(
        "Could not find SimData.csv. Expected it at: " + CSV_FILE +
        "\nRun Simulation.cpp first so it writes SimData.csv into the EVOLVE project root."
    )

df = pd.read_csv(CSV_FILE)
REQUIRED_COLUMNS = ["time_s", "position_m", "velocity_mps", "acceleration_mps2"]
for column in REQUIRED_COLUMNS:
    if column not in df.columns:
        raise ValueError("Missing CSV column: " + column)
if df.empty:
    raise ValueError("Simulation CSV is empty.")

for column in df.columns:
    if column != "time_s":
        df[column] = pd.to_numeric(df[column], errors="coerce")
for column in REQUIRED_COLUMNS:
    if df[column].isnull().any():
        raise ValueError("Simulation CSV contains missing/non-numeric values in: " + column)

df = df.sort_values("time_s").reset_index(drop=True)
if len(df) > 1:
    DT = max(float(df["time_s"].iloc[1] - df["time_s"].iloc[0]), 0.001)
else:
    DT = 0.01

# The C++ output currently uses brake_force_N. Accept both spellings.
if "braking_force_N" not in df.columns and "brake_force_N" in df.columns:
    df["braking_force_N"] = df["brake_force_N"]

FORCES = [
    ("drive_force_N", "Drive"),
    ("drag_force_N", "Drag"),
    ("rolling_force_N", "Rolling"),
    ("grade_force_N", "Grade"),
    ("braking_force_N", "Braking"),
    ("net_force_N", "Net"),
]
FORCES = [(column, label) for column, label in FORCES if column in df.columns]

if "road_angle_deg" not in df.columns:
    df["road_angle_deg"] = 0.0
else:
    df["road_angle_deg"] = df["road_angle_deg"].fillna(0.0)

# Reconstruct the longitudinal elevation profile from the road grade.
road_x = df["position_m"].astype(float).to_numpy()
road_angle = np.radians(df["road_angle_deg"].astype(float).to_numpy())
road_y = np.zeros(len(df), dtype=float)
for i in range(1, len(df)):
    dx = road_x[i] - road_x[i - 1]
    if dx > 0:
        road_y[i] = road_y[i - 1] + 0.5 * (
            np.tan(road_angle[i - 1]) + np.tan(road_angle[i])
        ) * dx
    else:
        road_y[i] = road_y[i - 1]
# This is a relative profile, not absolute altitude. The synthetic grade trace
# has a small accumulated end-to-start drift; remove that linear drift so a
# closed circuit returns to its starting elevation.
if len(road_y) > 1:
    lap_distance = float(road_x[-1] - road_x[0])
    if lap_distance > 0:
        closure_drift = float(road_y[-1] - road_y[0])
        road_y = road_y - np.linspace(0.0, closure_drift, len(road_y))
df["road_elevation_m"] = road_y

# ==================================================
# ENERGY ESTIMATE
# ==================================================

# This is an estimate, not a battery model. Positive tractive power is divided
# by the assumed motor/drivetrain efficiency. No regenerative braking is credited.
# A constant 0.5 kW auxiliary load is included as a placeholder.
AUXILIARY_POWER_KW = 0.5
ENERGY_CACHE = {}

if "drive_force_N" in df.columns:
    tractive_force = df["drive_force_N"].fillna(0.0).to_numpy(dtype=float)
    ENERGY_SOURCE = "drive_force_N"
else:
    # Fallback only: net force is not the same as wheel tractive force.
    tractive_force = df["net_force_N"].fillna(0.0).to_numpy(dtype=float) if "net_force_N" in df.columns else np.zeros(len(df))
    ENERGY_SOURCE = "net_force_N fallback"

velocity = df["velocity_mps"].to_numpy(dtype=float)
time_values = df["time_s"].to_numpy(dtype=float)
mechanical_power_kw = np.maximum(tractive_force * velocity, 0.0) / 1000.0


def get_energy_arrays(efficiency):
    """Cached battery-power and cumulative-energy estimates for one efficiency."""
    efficiency = round(float(efficiency), 3)
    if efficiency not in ENERGY_CACHE:
        battery_power_kw = mechanical_power_kw / efficiency + AUXILIARY_POWER_KW
        cumulative_kwh = np.zeros(len(df), dtype=float)
        if len(df) > 1:
            energy_steps = 0.5 * (battery_power_kw[1:] + battery_power_kw[:-1]) * np.diff(time_values) / 3600.0
            cumulative_kwh[1:] = np.cumsum(energy_steps)
        ENERGY_CACHE[efficiency] = (battery_power_kw, cumulative_kwh)
    return ENERGY_CACHE[efficiency]


# ==================================================
# LAGUNA SECA TRACK GEOMETRY (ILLUSTRATIVE PLAN VIEW)
# ==================================================

# Control points follow the real circuit's corner sequence and broad layout:
# front straight -> T1/T2 -> infield T3-T5 -> T6/T7 -> Corkscrew -> Rainey
# Curve -> T10/T11. This is a visual reconstruction, not surveyed GPS data.
TRACK_LENGTH_M = max(float(df["position_m"].max() - df["position_m"].min()), 1.0)
TRACK_CONTROL_POINTS = np.array([
    [-110, -330], [80, -330], [250, -330], [330, -310],       # start/finish, T1
    [405, -250], [425, -185], [390, -135], [325, -130],      # T2 hairpin
    [280, -175], [285, -235], [235, -270],                   # T3
    [175, -245], [155, -180], [195, -125],                   # T4
    [270, -95], [335, -55], [365, 20],                       # T5 / T6
    [330, 95], [255, 145], [145, 165], [25, 165],            # T7 / Rahal straight
    [-95, 150], [-165, 115], [-190, 55], [-225, 10],         # T8 Corkscrew
    [-280, 5], [-325, 45], [-375, 75],                       # T8A / T9 Rainey
    [-425, 35], [-440, -35], [-410, -115],                   # T9
    [-355, -180], [-295, -225], [-245, -285], [-180, -320],  # T10 / T11
], dtype=float)


def catmull_rom_closed(points, samples_per_segment=24):
    """Smooth closed centerline through hand-positioned circuit control points."""
    result = []
    count = len(points)
    for i in range(count):
        p0 = points[(i - 1) % count]
        p1 = points[i]
        p2 = points[(i + 1) % count]
        p3 = points[(i + 2) % count]
        for j in range(samples_per_segment):
            t = float(j) / samples_per_segment
            t2, t3 = t * t, t * t * t
            point = 0.5 * ((2 * p1) + (-p0 + p2) * t +
                           (2*p0 - 5*p1 + 4*p2 - p3) * t2 +
                           (-p0 + 3*p1 - 3*p2 + p3) * t3)
            result.append(point)
    result.append(result[0])
    return np.asarray(result)


TRACK_XZ = catmull_rom_closed(TRACK_CONTROL_POINTS)
track_segment_lengths = np.sqrt(np.sum(np.diff(TRACK_XZ, axis=0) ** 2, axis=1))
track_cumulative = np.concatenate(([0.0], np.cumsum(track_segment_lengths)))
track_path_length = float(track_cumulative[-1])
track_scale = TRACK_LENGTH_M / max(track_path_length, 1.0)
TRACK_XZ *= track_scale
track_cumulative *= track_scale

# Map simulation distance onto the illustrative track centerline.
sim_distance = df["position_m"].astype(float).to_numpy()
sim_fraction = (sim_distance - sim_distance[0]) / max(float(sim_distance[-1] - sim_distance[0]), 1.0)
track_fraction_distance = sim_fraction * TRACK_LENGTH_M
df["track_x_m"] = np.interp(track_fraction_distance, track_cumulative, TRACK_XZ[:, 0])
df["track_z_m"] = np.interp(track_fraction_distance, track_cumulative, TRACK_XZ[:, 1])

# Turn labels are deliberately approximate, placed according to the official
# turn sequence and map orientation rather than claimed as GPS coordinates.
TURN_MARKERS = [
    ("T1", 315, -315), ("T2", 405, -185), ("T3", 275, -225),
    ("T4", 175, -180), ("T5", 335, -55), ("T6", 350, 45),
    ("T7", 145, 165), ("T8", -190, 55), ("8A", -280, 5),
    ("T9", -425, 35), ("T10", -355, -180), ("T11", -245, -285),
]
TURN_MARKERS = [(name, x * track_scale, z * track_scale) for name, x, z in TURN_MARKERS]

# ==================================================
# STYLING / PLOTLY FIGURES
# ==================================================

BG = "#171A1D"
PANEL = "#202428"
SURFACE = "#262B30"
TEXT = "#E5E8EA"
MUTED = "#9AA3AA"
ACCENT = "#B8C98A"
BLUE = "#8FAFC2"
ORANGE = "#D4A477"
GRID = "#353C42"
MAX_PLOT_POINTS = 1800

GRAPH_LAYOUT = dict(
    template="plotly_dark",
    paper_bgcolor=PANEL,
    plot_bgcolor=PANEL,
    font=dict(color=TEXT, family="Inter, -apple-system, BlinkMacSystemFont, Segoe UI, sans-serif", size=11),
    margin=dict(l=48, r=16, t=42, b=38),
    hovermode="x unified",
    uirevision="evolve",
    showlegend=False,
    xaxis=dict(gridcolor=GRID, zerolinecolor=GRID, title_font=dict(size=10, color=MUTED), tickfont=dict(size=9, color=MUTED), showline=True, linecolor=GRID),
    yaxis=dict(gridcolor=GRID, zerolinecolor=GRID, title_font=dict(size=10, color=MUTED), tickfont=dict(size=9, color=MUTED), showline=False),
)


def card_style(extra=None):
    style = {
        "backgroundColor": PANEL,
        "border": "1px solid #243247",
        "borderRadius": "12px",
        "padding": "10px 13px",
        "minWidth": 0,
    }
    if extra:
        style.update(extra)
    return style


def empty_figure(title, x_title, y_title):
    fig = go.Figure()
    fig.update_layout(
        **GRAPH_LAYOUT,
        title=dict(text=title, x=0.025, font=dict(size=14)),
        xaxis_title=x_title,
        yaxis_title=y_title,
    )
    return fig


def line_figure(column, title, y_label, unit, color):
    fig = empty_figure(title, "Time (s)", y_label + " (" + unit + ")")
    fig.add_trace(go.Scatter(
        x=[], y=[], mode="lines", line=dict(width=2.5, color=color), name=y_label
    ))
    return fig


def force_figure():
    fig = empty_figure("Force balance", "Time (s)", "Force (N)")
    palette = [ACCENT, BLUE, ORANGE, "#B59CFF", "#FF7C8A", TEXT]
    for i, (column, label) in enumerate(FORCES):
        fig.add_trace(go.Scatter(
            x=[], y=[], mode="lines",
            line=dict(width=2, color=palette[i % len(palette)]), name=label
        ))
    fig.update_layout(
        showlegend=True,
        legend=dict(orientation="h", y=1.02, x=0.0, font=dict(size=9)),
    )
    return fig


def road_figure():
    fig = empty_figure("Road profile & vehicle position", "Distance (m)", "Relative elevation (m)")
    fig.add_trace(go.Scatter(
        x=df["position_m"], y=df["road_elevation_m"], mode="lines",
        line=dict(color="#70869F", width=4),
        fill="tozeroy", fillcolor="rgba(102,217,194,0.08)", name="Road"
    ))
    fig.add_trace(go.Scatter(
        x=[], y=[], mode="markers+text",
        marker=dict(size=17, color=ACCENT, symbol="triangle-up",
                    line=dict(color="#071018", width=1)),
        text=[], textposition="top center", textfont=dict(size=10, color=TEXT),
        name="Vehicle"
    ))
    fig.update_layout(showlegend=False)
    return fig



def energy_figure(index, values, title, y_title, color):
    visible = sample_frame(df.iloc[:index + 1])
    fig = empty_figure(title, "Time (s)", y_title)
    fig.add_trace(go.Scatter(
        x=visible["time_s"], y=values[visible.index], mode="lines",
        line=dict(width=2.7, color=color), name=title,
    ))
    if len(visible):
        fig.add_trace(go.Scatter(
            x=[float(df["time_s"].iloc[index])], y=[float(values[index])],
            mode="markers", marker=dict(size=9, color=TEXT), name="Current",
        ))
    return fig


def track_3d_figure(index):
    # Build a 12 m-wide road ribbon around the closed centerline.
    dx = np.gradient(TRACK_XZ[:, 0])
    dz = np.gradient(TRACK_XZ[:, 1])
    norm = np.sqrt(dx * dx + dz * dz)
    norm[norm == 0] = 1.0
    half_width = 6.0 * track_scale
    side_x = dz / norm * half_width
    side_z = -dx / norm * half_width
    left_x, right_x = TRACK_XZ[:, 0] + side_x, TRACK_XZ[:, 0] - side_x
    left_z, right_z = TRACK_XZ[:, 1] + side_z, TRACK_XZ[:, 1] - side_z
    distance = np.linspace(0.0, TRACK_LENGTH_M, len(TRACK_XZ))
    # Vertical exaggeration makes the Corkscrew's drop visible in the 3D view.
    elevation = np.interp(distance, sim_distance, df["road_elevation_m"].to_numpy()) * 2.5
    xs = np.concatenate([left_x, right_x])
    ys = np.concatenate([elevation, elevation])
    zs = np.concatenate([left_z, right_z])
    n = len(TRACK_XZ)
    ii, jj, kk = [], [], []
    for k in range(n - 1):
        a, b, c, d = k, n + k, k + 1, n + k + 1
        ii.extend([a, b]); jj.extend([b, d]); kk.extend([c, c])
    fig = go.Figure()
    fig.add_trace(go.Mesh3d(
        x=xs, y=ys, z=zs, i=ii, j=jj, k=kk,
        color="#3A4655", opacity=0.98, flatshading=False,
        name="Track surface", hoverinfo="skip",
    ))
    fig.add_trace(go.Scatter3d(
        x=TRACK_XZ[:, 0], y=elevation + 0.25, z=TRACK_XZ[:, 1],
        mode="lines", line=dict(color="#B7C5D8", width=4),
        name="Centerline", hoverinfo="skip",
    ))
    turn_x, turn_z, turn_distances = [], [], []
    for name, tx, tz in TURN_MARKERS:
        turn_x.append(tx); turn_z.append(tz)
        nearest = int(np.argmin((TRACK_XZ[:, 0] - tx) ** 2 + (TRACK_XZ[:, 1] - tz) ** 2))
        turn_distances.append(float(track_cumulative[nearest]))
    turn_y = np.interp(turn_distances, sim_distance, df["road_elevation_m"].to_numpy()) * 2.5
    fig.add_trace(go.Scatter3d(
        x=turn_x, y=turn_y + 1.5, z=turn_z, mode="markers+text",
        text=[item[0] for item in TURN_MARKERS], textposition="top center",
        marker=dict(size=4, color="#F3B56B"), textfont=dict(color=TEXT, size=10),
        name="Turn markers",
    ))
    car_row = df.iloc[index]
    fig.add_trace(go.Scatter3d(
        x=[float(car_row["track_x_m"])],
        y=[float(car_row["road_elevation_m"]) * 2.5 + 2.0],
        z=[float(car_row["track_z_m"])],
        mode="markers", marker=dict(size=7, color=ACCENT, symbol="diamond"),
        name="Vehicle",
    ))
    layout = dict(GRAPH_LAYOUT)
    layout.update({
        "height": 620,
        "margin": dict(l=0, r=0, t=35, b=0),
        "title": dict(
            text="Laguna Seca · illustrative 3D circuit",
            x=0.025,
            font=dict(size=14)
        ),
        "showlegend": True,
        "legend": dict(
            orientation="h",
            y=0.99,
            x=0.02,
            font=dict(size=10)
        ),
        "scene": dict(
            # Keep the user's orbit/pan/zoom state when the vehicle marker updates.
            uirevision="evolve-track-camera",
            bgcolor=PANEL,
            xaxis=dict(visible=False),
            yaxis=dict(visible=False),
            zaxis=dict(visible=False),
            aspectmode="data",
            camera=dict(
                eye=dict(x=1.35, y=1.05, z=1.35)
            ),
        ),
    })

    fig.update_layout(**layout)
    return fig

def sample_frame(frame):
    if len(frame) <= MAX_PLOT_POINTS:
        return frame
    indices = np.linspace(0, len(frame) - 1, MAX_PLOT_POINTS, dtype=int)
    return frame.iloc[indices]


def build_prefix_figures(index):
    """Full redraw used when the user scrubs backwards in the timeline."""
    visible = sample_frame(df.iloc[:index + 1])
    figures = []
    for column, title, label, unit, color in [
        ("velocity_mps", "Velocity", "Velocity", "m/s", BLUE),
        ("acceleration_mps2", "Longitudinal acceleration", "Acceleration", "m/s²", ORANGE),
        ("position_m", "Vehicle position", "Position", "m", ACCENT),
    ]:
        fig = line_figure(column, title, label, unit, color)
        fig.data[0].x = visible["time_s"]
        fig.data[0].y = visible[column]
        figures.append(fig)
    force_fig = force_figure()
    for i, (column, label) in enumerate(FORCES):
        force_fig.data[i].x = visible["time_s"]
        force_fig.data[i].y = visible[column]
    figures.insert(2, force_fig)
    road_fig = road_figure()
    row = df.iloc[index]
    road_fig.data[1].x = [float(row["position_m"])]
    road_fig.data[1].y = [float(row["road_elevation_m"])]
    road_fig.data[1].text = ["CAR"]
    figures.append(road_fig)
    figures.append(track_3d_figure(index))
    return figures


def make_metric(label, value, unit=""):
    return html.Div([
        html.Div(label, style={"fontSize": "9px", "fontWeight": "650", "letterSpacing": "0.85px", "color": MUTED}),
        html.Div([
            html.Span(value, style={"fontSize": "21px", "fontWeight": "700"}),
            html.Span((" " + unit) if unit else "", style={"fontSize": "10px", "color": MUTED}),
        ], style={"marginTop": "4px"}),
    ], style=card_style({"padding": "8px 11px"}))


# ==================================================
# DASH APP
# ==================================================

app = Dash(__name__, assets_folder=os.path.join(BASE_DIR, "assets"))
app.title = "EVOLVE | Vehicle Simulation"
BUTTON_STYLE = {
    "border": "1px solid #30435A",
    "borderRadius": "8px",
    "padding": "9px 14px",
    "fontWeight": "bold",
    "cursor": "pointer",
    "backgroundColor": "#1B2A3B",
    "color": TEXT,
}

app.layout = html.Div(
    style={
        "backgroundColor": BG, "color": TEXT, "height": "100vh", "minHeight": "720px",
        "boxSizing": "border-box", "overflow": "hidden", "padding": "0",
        "fontFamily": "Inter, -apple-system, BlinkMacSystemFont, Segoe UI, sans-serif",
        "display": "flex", "flexDirection": "row",
    },
    children=[
        html.Aside(
            style={
                "width": "252px", "minWidth": "252px", "height": "100%",
                "boxSizing": "border-box", "backgroundColor": "#1D2125",
                "borderRight": "1px solid #353C42", "padding": "22px 17px",
                "display": "flex", "flexDirection": "column", "gap": "19px",
                "overflowY": "auto",
            },
            children=[
                html.Div([
                    html.Div("EVOLVE", style={"fontSize": "23px", "fontWeight": "750", "letterSpacing": "2.4px", "lineHeight": "1.1"}),
                    html.Div("VEHICLE DYNAMICS", style={"fontSize": "9px", "letterSpacing": "1.45px", "color": MUTED, "marginTop": "6px"}),
                ]),
                html.Div(style={"height": "1px", "backgroundColor": "#353C42"}),
                html.Div([
                    html.Div("SIMULATION CONTROL", style={"fontSize": "10px", "fontWeight": "700", "letterSpacing": "1.1px", "color": MUTED, "marginBottom": "10px"}),
                    html.Div([
                        html.Button("▶  PLAY", id="play-button", n_clicks=0, style={**BUTTON_STYLE, "backgroundColor": ACCENT, "color": "#171B16", "border": "1px solid " + ACCENT, "flex": "1"}),
                        html.Button("↺", id="reset-button", n_clicks=0, title="Reset simulation", style={**BUTTON_STYLE, "marginLeft": "6px", "width": "42px", "padding": "9px 0"}),
                    ], style={"display": "flex", "width": "100%"}),
                ]),
                html.Div([
                    html.Div("PLAYBACK SPEED", style={"fontSize": "9px", "fontWeight": "700", "letterSpacing": "0.9px", "color": MUTED, "marginBottom": "7px"}),
                    dcc.Dropdown(id="speed", options=[{"label": str(v) + "×", "value": v} for v in [0.25, 0.5, 1, 2, 5]], value=1, clearable=False, style={"color": "#202428", "fontSize": "12px"}),
                ]),
                html.Div([
                    html.Div("DRIVETRAIN EFFICIENCY", style={"fontSize": "9px", "fontWeight": "700", "letterSpacing": "0.8px", "color": MUTED, "marginBottom": "5px"}),
                    html.Div("Assumed motor + drivetrain efficiency", style={"fontSize": "10px", "color": MUTED, "lineHeight": "1.4", "marginBottom": "10px"}),
                    dcc.Slider(id="efficiency", min=0.75, max=0.98, step=0.01, value=0.90, marks={0.75: "75%", 0.9: "90%", 0.98: "98%"}, tooltip={"placement": "bottom", "always_visible": False}),
                ]),
                html.Div([
                    html.Div("SIMULATION TIMELINE", style={"fontSize": "9px", "fontWeight": "700", "letterSpacing": "0.9px", "color": MUTED, "marginBottom": "8px"}),
                    dcc.Slider(id="time-slider", min=0, max=len(df) - 1, step=1, value=0, marks=None, tooltip={"placement": "bottom", "always_visible": False}),
                    html.Div(id="time-display", style={"fontSize": "11px", "fontWeight": "600", "color": ACCENT, "fontVariantNumeric": "tabular-nums", "marginTop": "10px"}),
                ]),
                html.Div(style={"height": "1px", "backgroundColor": "#353C42"}),
                html.Div([
                    html.Div("DATASET", style={"fontSize": "9px", "fontWeight": "700", "letterSpacing": "1px", "color": MUTED, "marginBottom": "8px"}),
                    html.Div("Laguna Seca driving cycle", style={"fontSize": "12px", "fontWeight": "600"}),
                    html.Div("{:,} samples".format(len(df)), style={"fontSize": "10px", "color": MUTED, "marginTop": "4px"}),
                    html.Div("Δt  {:.3f} s".format(DT), style={"fontSize": "10px", "color": MUTED, "marginTop": "3px"}),
                    html.Div("Longitudinal model", style={"fontSize": "10px", "color": MUTED, "marginTop": "3px"}),
                ]),
                html.Div(style={"flex": "1"}),
                html.Div([
                    html.Div("MODEL STATUS", style={"fontSize": "9px", "fontWeight": "700", "letterSpacing": "1px", "color": MUTED, "marginBottom": "7px"}),
                    html.Div([html.Span(style={"display": "inline-block", "width": "7px", "height": "7px", "borderRadius": "50%", "backgroundColor": ACCENT, "marginRight": "7px"}), html.Span("RESULTS LOADED", style={"fontSize": "10px", "letterSpacing": "0.5px"})]),
                    html.Div("SimData.csv", style={"fontSize": "10px", "color": MUTED, "marginTop": "5px", "paddingLeft": "14px"}),
                ]),
            ],
        ),
        html.Main(
            style={"flex": "1", "minWidth": "0", "height": "100%", "boxSizing": "border-box", "padding": "20px 24px 18px", "display": "flex", "flexDirection": "column", "gap": "13px", "overflow": "hidden"},
            children=[
                html.Div(
                    style={"display": "flex", "justifyContent": "space-between", "alignItems": "flex-end", "flex": "0 0 auto"},
                    children=[
                        html.Div([
                            html.Div("ANALYSIS WORKSPACE", style={"fontSize": "9px", "fontWeight": "700", "letterSpacing": "1.3px", "color": MUTED, "marginBottom": "5px"}),
                            html.Div("Vehicle dynamics", style={"fontSize": "21px", "fontWeight": "650", "letterSpacing": "-0.35px"}),
                        ]),
                        html.Div([
                            html.Div("CYCLE  /  LAGUNA SECA", style={"fontSize": "9px", "fontWeight": "600", "letterSpacing": "0.8px", "color": MUTED, "textAlign": "right"}),
                            html.Div("SIMULATION RESULTS", style={"fontSize": "9px", "letterSpacing": "0.8px", "color": ACCENT, "textAlign": "right", "marginTop": "5px"}),
                        ]),
                    ],
                ),
                html.Div(id="metrics", style={"display": "grid", "gridTemplateColumns": "repeat(4, minmax(0, 1fr))", "gap": "7px", "flex": "0 0 auto"}),
                        dcc.Tabs(id="analysis-tabs", value="dynamics", parent_style={"flex": "1 1 auto", "minHeight": "0", "display": "flex", "flexDirection": "column"},
            content_style={"height": "100%", "minHeight": "0", "display": "flex", "flexDirection": "column"},
            colors={"border": "#243247", "primary": ACCENT, "background": PANEL},
            children=[
                dcc.Tab(label="DYNAMICS", value="dynamics", children=html.Div([
                    html.Div([
                        dcc.Graph(id="velocity-graph", figure=line_figure("velocity_mps", "Velocity", "Velocity", "m/s", BLUE), config={"displayModeBar": False, "responsive": True}, style={"height": "100%"}),
                        dcc.Graph(id="acceleration-graph", figure=line_figure("acceleration_mps2", "Longitudinal acceleration", "Acceleration", "m/s²", ORANGE), config={"displayModeBar": False, "responsive": True}, style={"height": "100%"}),
                        dcc.Graph(id="position-graph", figure=line_figure("position_m", "Vehicle position", "Position", "m", ACCENT), config={"displayModeBar": False, "responsive": True}, style={"height": "100%", "gridColumn": "span 2"}),
                    ], style={"display": "grid", "gridTemplateColumns": "repeat(2, minmax(0, 1fr))", "gridTemplateRows": "repeat(2, minmax(0, 1fr))", "gap": "8px", "height": "100%", "minHeight": "0"})
                ], style={"height": "100%", "minHeight": "0", "paddingTop": "8px"}), style={"height": "100%"}),
                dcc.Tab(label="FORCES", value="forces", children=html.Div([
                    dcc.Graph(id="force-graph", figure=force_figure(), config={"displayModeBar": False, "responsive": True}, style={"height": "100%"})
                ], style={"height": "100%", "paddingTop": "8px"}), style={"height": "100%"}),
                dcc.Tab(label="ENERGY", value="energy", children=html.Div([
                    html.Div([
                        dcc.Graph(id="battery-power-graph", figure=empty_figure("Battery power", "Time (s)", "Battery power (kW)"), config={"displayModeBar": False, "responsive": True}, style={"height": "100%"}),
                        dcc.Graph(id="energy-graph", figure=empty_figure("Cumulative energy", "Time (s)", "Energy used (kWh)"), config={"displayModeBar": False, "responsive": True}, style={"height": "100%"}),
                    ], style={"display": "grid", "gridTemplateColumns": "repeat(2, minmax(0, 1fr))", "gap": "8px", "height": "100%", "minHeight": "0"})
                ], style={"height": "100%", "paddingTop": "8px"}), style={"height": "100%"}),
                dcc.Tab(label="TRACK", value="track", children=html.Div([
                    html.Div([
                        dcc.Graph(id="track-3d-graph", figure=track_3d_figure(0), config={"displayModeBar": True, "responsive": True}, style={"height": "100%"}),
                        dcc.Graph(id="road-graph", figure=road_figure(), config={"displayModeBar": False, "responsive": True}, style={"height": "100%"}),
                    ], style={"display": "grid", "gridTemplateColumns": "minmax(0, 1.55fr) minmax(0, 1fr)", "gap": "8px", "height": "100%", "minHeight": "0"}),
                    html.Div("Track outline and turn locations are an illustrative reconstruction based on the published circuit layout, not GPS survey geometry. Elevation is relative to the start/finish point and vertically exaggerated 2.5× in this 3D view.", style={"fontSize": "10px", "color": MUTED, "padding": "3px 8px"}),
                ], style={"height": "100%", "paddingTop": "8px"}), style={"height": "100%"}),
            ]),,
            ],
        ),
        dcc.Interval(id="playback-interval", interval=66, n_intervals=0, disabled=True),
        dcc.Store(id="playing", data=False),
        dcc.Store(id="rendered-index", data=-1),
    ],
)


 ==================================================
# PLAY / PAUSE
# ==================================================

@app.callback(
    Output("playing", "data"),
    Output("play-button", "children"),
    Output("playback-interval", "disabled"),
    Input("play-button", "n_clicks"),
    Input("reset-button", "n_clicks"),
    State("playing", "data"),
    prevent_initial_call=True,
)
def toggle_play(play_clicks, reset_clicks, playing):
    if ctx.triggered_id == "reset-button":
        return False, "▶ PLAY", True
    if ctx.triggered_id == "play-button":
        new_state = not playing
        return new_state, ("Ⅱ PAUSE" if new_state else "▶ PLAY"), not new_state
    return playing, ("Ⅱ PAUSE" if playing else "▶ PLAY"), not playing


# ==================================================
# ADVANCE TIMELINE
# ==================================================

@app.callback(
    Output("time-slider", "value"),
    Input("playback-interval", "n_intervals"),
    Input("reset-button", "n_clicks"),
    State("time-slider", "value"),
    State("speed", "value"),
    State("playing", "data"),
    prevent_initial_call=True,
)
def advance_time(n_intervals, reset_clicks, current_index, speed, playing):
    if ctx.triggered_id == "reset-button":
        return 0
    if not playing:
        return current_index
    steps_per_tick = max(1, int(round((0.066 / DT) * float(speed or 1.0))))
    next_index = min(int(current_index or 0) + steps_per_tick, len(df) - 1)
    return next_index


# ==================================================
# INCREMENTAL DASHBOARD UPDATE
# ==================================================

@app.callback(
    Output("velocity-graph", "figure"), Output("velocity-graph", "extendData"),
    Output("acceleration-graph", "figure"), Output("acceleration-graph", "extendData"),
    Output("force-graph", "figure"), Output("force-graph", "extendData"),
    Output("position-graph", "figure"), Output("position-graph", "extendData"),
    Output("road-graph", "figure"), Output("road-graph", "extendData"),
    Output("track-3d-graph", "figure"), Output("track-3d-graph", "extendData"),
    Output("battery-power-graph", "figure"), Output("energy-graph", "figure"),
    Output("metrics", "children"), Output("time-display", "children"),
    Output("rendered-index", "data"),
    Input("time-slider", "value"),
    Input("efficiency", "value"),
    State("rendered-index", "data"),
)
def update_dashboard(index, efficiency, previous_index):
    index = max(0, min(int(index or 0), len(df) - 1))
    previous_index = int(previous_index if previous_index is not None else -1)
    row = df.iloc[index]
    battery_power_kw, cumulative_kwh = get_energy_arrays(efficiency or 0.90)
    battery_power_fig = energy_figure(index, battery_power_kw, "Battery power", "Battery power (kW)", ORANGE)
    energy_fig = energy_figure(index, cumulative_kwh, "Cumulative energy", "Energy used (kWh)", ACCENT)

    figures = [no_update] * 6
    extensions = [no_update] * 6

    if index < previous_index:
        # Scrubbing backwards is uncommon; redraw only on this path.
        rebuilt = build_prefix_figures(index)
        figures = rebuilt
    elif index > previous_index:
        start = max(previous_index + 1, 0)
        new_rows = df.iloc[start:index + 1]
        if len(new_rows) > MAX_PLOT_POINTS:
            new_rows = sample_frame(new_rows)
        x_values = new_rows["time_s"].astype(float).tolist()

        extensions[0] = [{"x": [x_values], "y": [new_rows["velocity_mps"].astype(float).tolist()]}, [0], MAX_PLOT_POINTS]
        extensions[1] = [{"x": [x_values], "y": [new_rows["acceleration_mps2"].astype(float).tolist()]}, [0], MAX_PLOT_POINTS]

        force_update = {"x": [], "y": []}
        force_indices = []
        for trace_index, (column, label) in enumerate(FORCES):
            force_update["x"].append(x_values)
            force_update["y"].append(new_rows[column].fillna(0.0).astype(float).tolist())
            force_indices.append(trace_index)
        if force_indices:
            extensions[2] = [force_update, force_indices, MAX_PLOT_POINTS]

        extensions[3] = [{"x": [x_values], "y": [new_rows["position_m"].astype(float).tolist()]}, [0], MAX_PLOT_POINTS]

        road_x_new = new_rows["position_m"].astype(float).tolist()
        road_y_new = new_rows["road_elevation_m"].astype(float).tolist()
        extensions[4] = [{"x": [road_x_new], "y": [road_y_new]}, [1], 1]
        extensions[5] = [{
            "x": [[float(row["track_x_m"])]],
            "y": [[float(row["road_elevation_m"]) * 2.5 + 2.0]],
            "z": [[float(row["track_z_m"])]],
        }, [3], 1]

    current_distance = float(row["position_m"])
    current_elevation = float(row["road_elevation_m"])
    current_speed = float(row["velocity_mps"])
    current_grade = float(row["road_angle_deg"])

    distance_km = max(current_distance - float(df["position_m"].iloc[0]), 0.0) / 1000.0
    energy_used = float(cumulative_kwh[index])
    consumption = (energy_used / distance_km * 100.0) if distance_km > 0.001 else 0.0
    average_power_kw = (energy_used * 3600.0 / max(float(row["time_s"]), 0.001)) if float(row["time_s"]) > 0.0 else 0.0
    peak_power_kw = float(np.max(battery_power_kw[:index + 1])) if index >= 0 else 0.0

    metric_cards = [
        make_metric("SIM TIME", "{:.2f}".format(row["time_s"]), "s"),
        make_metric("VELOCITY", "{:.2f}".format(current_speed), "m/s"),
        make_metric("ACCELERATION", "{:+.3f}".format(row["acceleration_mps2"]), "m/s²"),
        make_metric("DISTANCE", "{:.1f}".format(current_distance), "m"),
        make_metric("BATTERY POWER", "{:.2f}".format(battery_power_kw[index]), "kW"),
        make_metric("ENERGY USED", "{:.4f}".format(energy_used), "kWh"),
        make_metric("CONSUMPTION", "{:.2f}".format(consumption), "kWh/100km"),
        make_metric("AVG / PEAK POWER", "{:.2f} / {:.2f}".format(average_power_kw, peak_power_kw), "kW"),
    ]

    time_display = "{:.2f} / {:.2f} s".format(row["time_s"], df["time_s"].iloc[-1])
    return (
        figures[0], extensions[0], figures[1], extensions[1],
        figures[2], extensions[2], figures[3], extensions[3],
        figures[4], extensions[4], figures[5], extensions[5],
        battery_power_fig, energy_fig, metric_cards, time_display, index,
    )


if __name__ == "__main__":
    app.run(debug=True, dev_tools_disable_version_check=True)
