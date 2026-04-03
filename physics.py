import numpy as np
import math

MU  = 398600.4418
R_E = 6378.137
J2  = 1.08263e-3
ISP = 300.0
G0  = 9.80665


# ── J2 + Keplerian acceleration ─────────────────────────────────────────────
def get_acceleration(r):
    r_vec = np.asarray(r, dtype=float)
    r_mag = np.linalg.norm(r_vec)
    z = r_vec[2]
    acc_k = -MU * r_vec / r_mag**3
    factor = 1.5 * J2 * MU * R_E**2 / r_mag**5
    zr2 = (z / r_mag)**2
    acc_j2 = factor * np.array([
        r_vec[0] * (5*zr2 - 1),
        r_vec[1] * (5*zr2 - 1),
        r_vec[2] * (5*zr2 - 3),
    ])
    return acc_k + acc_j2


# ── Runge-Kutta 4 propagator ─────────────────────────────────────────────────
def rk4_step(position, velocity, dt):
    state = np.concatenate([np.asarray(position, float), np.asarray(velocity, float)])
    def deriv(s):
        return np.concatenate([s[3:], get_acceleration(s[:3])])
    k1 = deriv(state)
    k2 = deriv(state + 0.5*dt*k1)
    k3 = deriv(state + 0.5*dt*k2)
    k4 = deriv(state +     dt*k3)
    ns = state + (dt/6.0)*(k1 + 2*k2 + 2*k3 + k4)
    return ns[:3].tolist(), ns[3:].tolist()


# ── ECI → geographic ─────────────────────────────────────────────────────────
def eci_to_latlon(r_km):
    """Return (lat_deg, lon_deg, alt_km). Uses J2000 ECI ≈ ECEF at T=0."""
    x, y, z = r_km
    r_mag = math.sqrt(x**2 + y**2 + z**2)
    lat = math.degrees(math.asin(z / r_mag))
    lon = math.degrees(math.atan2(y, x))
    alt = r_mag - 6371.0
    return lat, lon, alt


# ── Tsiolkovsky: propellant consumed for a burn ──────────────────────────────
def compute_fuel_consumed(mass_kg, dv_km_s):
    """Returns propellant mass (kg) consumed for a given ΔV (km/s)."""
    dv_ms = abs(dv_km_s) * 1000.0          # convert to m/s
    return mass_kg * (1.0 - math.exp(-dv_ms / (ISP * G0)))


# ── RTN frame utilities ──────────────────────────────────────────────────────
def rtn_basis(r, v):
    """Returns (R_hat, T_hat, N_hat) unit vectors from ECI position & velocity."""
    r_vec = np.asarray(r, float)
    v_vec = np.asarray(v, float)
    R = r_vec / np.linalg.norm(r_vec)
    h = np.cross(r_vec, v_vec)
    N = h / np.linalg.norm(h)
    T = np.cross(N, R)
    return R, T, N


def rtn_to_eci(dv_rtn, r, v):
    """Rotate a ΔV vector from RTN frame to ECI frame."""
    R, T, N = rtn_basis(r, v)
    M = np.column_stack([R, T, N])          # columns are RTN unit vectors
    return (M @ np.asarray(dv_rtn, float)).tolist()


def eci_to_rtn(dv_eci, r, v):
    """Rotate a ΔV vector from ECI frame to RTN frame."""
    R, T, N = rtn_basis(r, v)
    M = np.column_stack([R, T, N])
    return (M.T @ np.asarray(dv_eci, float)).tolist()


# ── Circular orbital speed at radius r (km) ──────────────────────────────────
def v_circular(r_km):
    return math.sqrt(MU / r_km)


# ── Build a circular-orbit state at given altitude and inclination ───────────
def circular_orbit_state(altitude_km, inclination_deg=0.0, true_anomaly_deg=0.0, raan_deg=0.0):
    """Returns (position_km, velocity_km_s) in ECI for a circular orbit."""
    a = 6371.0 + altitude_km
    v = v_circular(a)
    i   = math.radians(inclination_deg)
    ta  = math.radians(true_anomaly_deg)
    Om  = math.radians(raan_deg)

    # Position in perifocal frame
    r_peri = np.array([a * math.cos(ta), a * math.sin(ta), 0.0])
    v_peri = np.array([-v * math.sin(ta), v * math.cos(ta),  0.0])

    # Rotation: perifocal → ECI (RAAN, inclination, AOP=0)
    def Rz(ang):
        c, s = math.cos(ang), math.sin(ang)
        return np.array([[c,-s,0],[s,c,0],[0,0,1]])
    def Rx(ang):
        c, s = math.cos(ang), math.sin(ang)
        return np.array([[1,0,0],[0,c,-s],[0,s,c]])

    Q = Rz(Om) @ Rx(i)   # combined rotation matrix (AOP = 0)
    r_eci = (Q @ r_peri).tolist()
    v_eci = (Q @ v_peri).tolist()
    return r_eci, v_eci


# ── Vectorized J2 + Keplerian acceleration (for thousands of objects) ────────
def get_acceleration_vectorized(r_matrix):
    """
    Computes acceleration for N objects simultaneously.
    r_matrix: an (N, 3) numpy array of positions.
    Returns: an (N, 3) numpy array of accelerations.
    """
    # r_mag shape: (N, 1)
    r_mag = np.linalg.norm(r_matrix, axis=1, keepdims=True) 
    z = r_matrix[:, 2:3]
    
    # Keplerian
    acc_k = -MU * r_matrix / (r_mag**3)
    
    # J2 Perturbation
    factor = 1.5 * J2 * MU * R_E**2 / (r_mag**5)
    zr2 = (z / r_mag)**2
    
    acc_j2_x = factor * r_matrix[:, 0:1] * (5 * zr2 - 1)
    acc_j2_y = factor * r_matrix[:, 1:2] * (5 * zr2 - 1)
    acc_j2_z = factor * r_matrix[:, 2:3] * (5 * zr2 - 3)
    acc_j2 = np.hstack([acc_j2_x, acc_j2_y, acc_j2_z])
    
    return acc_k + acc_j2

# ── Vectorized Runge-Kutta 4 propagator ──────────────────────────────────────
def rk4_step_vectorized(pos_matrix, vel_matrix, dt):
    """
    Propagates N objects simultaneously using RK4.
    pos_matrix, vel_matrix: (N, 3) numpy arrays.
    Returns: new_pos_matrix, new_vel_matrix as (N, 3) arrays.
    """
    def deriv(p, v):
        return v, get_acceleration_vectorized(p)
        
    k1_v, k1_a = deriv(pos_matrix, vel_matrix)
    k2_v, k2_a = deriv(pos_matrix + 0.5*dt*k1_v, vel_matrix + 0.5*dt*k1_a)
    k3_v, k3_a = deriv(pos_matrix + 0.5*dt*k2_v, vel_matrix + 0.5*dt*k2_a)
    k4_v, k4_a = deriv(pos_matrix +     dt*k3_v, vel_matrix +     dt*k3_a)
    
    new_pos = pos_matrix + (dt/6.0)*(k1_v + 2*k2_v + 2*k3_v + k4_v)
    new_vel = vel_matrix + (dt/6.0)*(k1_a + 2*k2_a + 2*k3_a + k4_a)
    
    return new_pos, new_vel
