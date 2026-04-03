import numpy as np
import math
from scipy.spatial import KDTree
from physics import rtn_to_eci, rtn_basis, v_circular

D_CRIT   = 0.100   # km  — critical conjunction threshold
COOLDOWN = 600.0   # s   — thruster cooldown


class NavigationSystem:

    # ── Conjunction detection (KD-Tree O(N log N)) ───────────────────────────
    def detect_conjunctions(self, satellites, debris_cloud, radius_km=5.0):
        """
        Build a KD-Tree over debris positions and query for close approaches.
        Much faster than O(N²) brute force — critical for 10 000+ debris objects.
        Returns list of conjunction dicts.
        """
        warnings = []
        if not debris_cloud:
            return warnings

        coords = np.array([d["position"] for d in debris_cloud], dtype=float)
        tree   = KDTree(coords)

        for sat in satellites:
            r_sat = np.array(sat["position"], dtype=float)
            idxs  = tree.query_ball_point(r_sat, r=radius_km)
            for idx in idxs:
                deb  = debris_cloud[idx]
                dist = float(np.linalg.norm(r_sat - np.array(deb["position"])))
                warnings.append({
                    "sat_id":   sat["id"],
                    "deb_id":   deb["id"],
                    "distance_km": round(dist, 4),
                    "severity": "CRITICAL" if dist < D_CRIT else "WARNING",
                })
        return warnings

    # ── Ground-station line-of-sight ──────────────────────────────────────────
    def check_ground_station_los(self, sat_pos, ground_stations):
        """
        Returns list of stations with geometric line-of-sight to the satellite.
        Uses elevation-angle check with Earth's curvature.
        """
        visible = []
        sat = np.array(sat_pos, dtype=float)
        for gs in ground_stations:
            lat = math.radians(gs["lat"])
            lon = math.radians(gs["lon"])
            r_gs = 6371.0 + gs.get("alt", 0) / 1000.0   # altitude in m → km

            # ECEF position of ground station
            gs_pos = r_gs * np.array([
                math.cos(lat) * math.cos(lon),
                math.cos(lat) * math.sin(lon),
                math.sin(lat),
            ])
            rho     = sat - gs_pos
            rho_mag = float(np.linalg.norm(rho))
            if rho_mag < 1e-9:
                continue
            gs_hat  = gs_pos / np.linalg.norm(gs_pos)
            el_deg  = float(math.degrees(math.asin(
                max(-1.0, min(1.0, float(np.dot(rho / rho_mag, gs_hat))))
            )))
            if el_deg >= gs.get("min_el", 5.0):
                visible.append({
                    "station_id": gs["id"],
                    "station_name": gs.get("name", gs["id"]),
                    "elevation_deg": round(el_deg, 2),
                    "range_km":      round(rho_mag, 1),
                })
        return visible

    # ── Evasion ΔV calculation ────────────────────────────────────────────────
    def calculate_evasion_dv(self, sat_state, current_elapsed, max_dv_ms=5.0):
        """
        Calculate a prograde burn (along velocity = most fuel-efficient) to
        increase orbital period and shift TCA away from debris threat.
        Returns ΔV vector in ECI (km/s), or None if cooldown active.
        """
        sat_id = sat_state.get("id")
        last   = sat_state.get("last_burn_elapsed", -COOLDOWN)
        if (current_elapsed - last) < COOLDOWN:
            return None   # still in cooldown

        pos = sat_state["position"]
        vel = sat_state["velocity"]
        spd = float(np.linalg.norm(vel))
        if spd < 1e-9:
            return None

        dv_ms  = min(max_dv_ms, 5.0)           # capped at 5 m/s default
        dv_kms = dv_ms / 1000.0                 # convert to km/s

        # Prograde in RTN frame → convert to ECI
        dv_rtn = [0.0, dv_kms, 0.0]            # [R, T, N] — T is prograde
        return rtn_to_eci(dv_rtn, pos, vel)

    # ── Recovery burn: return to station-keeping box ──────────────────────────
    def calculate_recovery_dv(self, sat_state, current_elapsed):
        """
        A simple Hohmann-like correction: if satellite drifted from nominal slot,
        apply a small retrograde or prograde burn to phase it back.
        Returns ΔV vector in ECI (km/s), or None.
        """
        last = sat_state.get("last_burn_elapsed", -COOLDOWN)
        if (current_elapsed - last) < COOLDOWN:
            return None

        pos  = np.array(sat_state["position"])
        slot = np.array(sat_state["nominal_slot"])
        diff = float(np.linalg.norm(pos - slot))
        if diff < 1.0:                           # within 1 km — no action needed
            return None

        vel  = sat_state["velocity"]
        # Determine direction: if current radius > slot radius → retrograde
        r_cur  = float(np.linalg.norm(pos))
        r_slot = float(np.linalg.norm(slot))
        sign   = -1.0 if r_cur > r_slot else 1.0
        dv_kms = sign * 0.002                   # 2 m/s correction burn
        dv_rtn = [0.0, dv_kms, 0.0]
        return rtn_to_eci(dv_rtn, pos, vel)

    # ── Closest N debris to a satellite ───────────────────────────────────────
    def nearest_debris(self, sat, debris_cloud, n=6):
        """Returns the n closest debris objects with relative vectors."""
        r_sat = np.array(sat["position"], dtype=float)
        v_sat = np.array(sat.get("velocity", [0,0,0]), dtype=float)
        results = []
        for deb in debris_cloud:
            r_deb  = np.array(deb["position"], dtype=float)
            rel    = r_deb - r_sat
            dist   = float(np.linalg.norm(rel))
            # closing rate: negative means approaching
            v_deb  = np.array(deb.get("velocity", [0,0,0]), dtype=float)
            rel_v  = v_deb - v_sat
            closing = float(np.dot(rel_v, rel / (dist + 1e-9)))  # km/s, negative=closing
            results.append({
                "id":          deb["id"],
                "distance_km": round(dist, 3),
                "relative_km": [round(float(x), 2) for x in rel],
                "closing_kms": round(closing, 4),
                "severity":    "CRITICAL" if dist < D_CRIT else
                               "WARNING"  if dist < 5.0   else "SAFE",
            })
        results.sort(key=lambda x: x["distance_km"])
        return results[:n]
