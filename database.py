import csv, os, math
from datetime import datetime, timezone

# ── Physical constants ──────────────────────────────────────────────────────
ISP          = 300.0       # specific impulse (s)
G0           = 9.80665     # standard gravity (m/s²)
M_DRY        = 500.0       # dry mass per satellite (kg)
M_FUEL_INIT  = 50.0        # initial propellant (kg)
MU           = 398600.4418 # Earth gravitational parameter (km³/s²)
R_E          = 6371.0      # mean Earth radius (km)
MAX_DV_MS    = 15.0        # max burn magnitude (m/s)
COOLDOWN_S   = 600.0       # thruster cooldown (s)
DBOX_KM      = 10.0        # station-keeping radius (km)
D_CRIT       = 0.100       # critical conjunction distance (km)
EOL_FUEL_PCT = 0.05        # end-of-life fuel threshold

# ── Simulation clock ────────────────────────────────────────────────────────
sim_state = {
    "time":             datetime(2026, 4, 2, 18, 44, 0, tzinfo=timezone.utc),
    "elapsed_s":        0.0,
    "collisions_total": 0,
    "avoided_count":    0,
    "maneuvers_total":  0,
    "total_dv_ms":      0.0,   # cumulative ΔV across fleet (m/s) for efficiency score
}

# ── Helper: circular orbital speed at radius r (km) ────────────────────────
def v_circ(r_km):
    return math.sqrt(MU / r_km)

# ── Active satellite registry ───────────────────────────────────────────────
# Each satellite: position (km ECI), velocity (km/s ECI), mass fields,
#                 nominal_slot (km ECI home position), status, timing.
_r1 = 7000.0
_r2 = 7200.0
active_satellites = {
    "SAT_01": {
        "position":     [_r1,   0.0,  0.0],
        "velocity":     [0.0,   v_circ(_r1), 0.0],
        "mass_dry":     M_DRY,
        "mass_fuel":    M_FUEL_INIT,
        "status":       "NOMINAL",
        "nominal_slot": [_r1,   0.0,  0.0],
        "uptime_s":     0.0,
        "outage_s":     0.0,
        "last_burn_elapsed": -COOLDOWN_S,  # allows first burn immediately
    },
    "SAT_02": {
        "position":     [0.0,  _r2,  0.0],
        "velocity":     [-v_circ(_r2), 0.0, 0.0],
        "mass_dry":     M_DRY,
        "mass_fuel":    M_FUEL_INIT,
        "status":       "NOMINAL",
        "nominal_slot": [0.0,  _r2,  0.0],
        "uptime_s":     0.0,
        "outage_s":     0.0,
        "last_burn_elapsed": -COOLDOWN_S,
    },
    "SAT_03": {
        "position":     [-_r1,  0.0,  0.0],
        "velocity":     [0.0, -v_circ(_r1), 0.0],
        "mass_dry":     M_DRY,
        "mass_fuel":    M_FUEL_INIT,
        "status":       "NOMINAL",
        "nominal_slot": [-_r1,  0.0,  0.0],
        "uptime_s":     0.0,
        "outage_s":     0.0,
        "last_burn_elapsed": -COOLDOWN_S,
    },
    "SAT_04": {
        "position":     [0.0, -_r1, 200.0],
        "velocity":     [v_circ(_r1) * math.cos(math.radians(5)),
                         0.0,
                         v_circ(_r1) * math.sin(math.radians(5))],
        "mass_dry":     M_DRY,
        "mass_fuel":    3.8,   # nearly depleted → demonstrates EOL path
        "status":       "NOMINAL",
        "nominal_slot": [0.0, -_r1, 0.0],
        "uptime_s":     0.0,
        "outage_s":     0.0,
        "last_burn_elapsed": -COOLDOWN_S,
    },
}

# ── Debris field ────────────────────────────────────────────────────────────
space_debris = [
    {"id": "DEB_A", "position": [7060.0,  20.0,   8.0],  "velocity": [0.05,  7.40, 0.10]},
    {"id": "DEB_B", "position": [-6900.0, 500.0, 200.0], "velocity": [0.40, -7.30, 0.20]},
    {"id": "DEB_C", "position": [3500.0, 6200.0,  50.0], "velocity": [-6.80, 2.10, 0.30]},
    {"id": "DEB_D", "position": [-4000.0,-5500.0, 100.0],"velocity": [5.90, -4.50, 0.10]},
    {"id": "DEB_E", "position": [6500.0, 2500.0, -300.0],"velocity": [-2.80, 6.50, 0.40]},
    {"id": "DEB_F", "position": [1000.0, 7100.0,  150.0],"velocity": [-7.30, 1.00, 0.20]},
    {"id": "DEB_G", "position": [-7100.0, -200.0, 310.0],"velocity": [0.30, -7.50, 0.10]},
    {"id": "DEB_H", "position": [4000.0, -5800.0,-200.0],"velocity": [5.50,  3.90,-0.30]},
]

# ── Burn queue ──────────────────────────────────────────────────────────────
# Each entry: {burn_id, sat_id, burn_time (datetime), delta_v [km/s x3], executed}
burn_queue = []

# ── Ground station loader ───────────────────────────────────────────────────
def load_ground_stations():
    csv_path = os.path.join(os.path.dirname(__file__), "ground_stations.csv")
    if not os.path.exists(csv_path):
        return [
            {"id":"GS-001","name":"ISTRAC_Bengaluru",    "lat":13.0333,"lon":77.5167,"alt":820,"min_el":5.0},
            {"id":"GS-002","name":"Svalbard_Sat_Station","lat":78.2297,"lon":15.4077,"alt":400,"min_el":5.0},
            {"id":"GS-003","name":"Goldstone_Tracking",  "lat":35.4266,"lon":-116.89,"alt":1000,"min_el":10.0},
            {"id":"GS-004","name":"Punta_Arenas",        "lat":-53.15, "lon":-70.9167,"alt":30,"min_el":5.0},
            {"id":"GS-005","name":"IIT_Delhi",           "lat":28.545, "lon":77.1926,"alt":225,"min_el":15.0},
            {"id":"GS-006","name":"McMurdo_Station",     "lat":-77.846,"lon":166.668,"alt":10,"min_el":5.0},
        ]
    stations = []
    try:
        with open(csv_path) as f:
            for row in csv.DictReader(f):
                stations.append({
                    "id":     row["Station_ID"],
                    "name":   row["Station_Name"],
                    "lat":    float(row["Latitude"]),
                    "lon":    float(row["Longitude"]),
                    "alt":    float(row["Elevation_m"]),
                    "min_el": float(row["Min_Elevation_Angle_deg"]),
                })
    except Exception as e:
        print(f"CSV error: {e}")
    return stations

ground_stations = load_ground_stations()
