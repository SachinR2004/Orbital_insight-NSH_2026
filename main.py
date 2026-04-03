from fastapi import FastAPI, HTTPException
from fastapi.middleware.cors import CORSMiddleware
from fastapi.staticfiles import StaticFiles
from fastapi.responses import FileResponse
from pydantic import BaseModel
from typing import List, Dict, Optional
from datetime import datetime, timezone, timedelta
import numpy as np
import math, os, random, uvicorn
from physics import rk4_step, rk4_step_vectorized # Add the vectorized import

from physics import (rk4_step, eci_to_latlon, compute_fuel_consumed,
                     circular_orbit_state, rtn_to_eci)
from database import (active_satellites, space_debris, ground_stations,
                      burn_queue, sim_state,
                      ISP, G0, M_DRY, M_FUEL_INIT, MU,
                      MAX_DV_MS, COOLDOWN_S, DBOX_KM, D_CRIT, EOL_FUEL_PCT)
from navigation import NavigationSystem

nav = NavigationSystem()
app = FastAPI(title="Orbital Insight — SSA API v2", version="2.0.0")
app.mount("/static", StaticFiles(directory="static"), name="static")

app.add_middleware(CORSMiddleware, allow_origins=["*"],
                   allow_credentials=True, allow_methods=["*"], allow_headers=["*"])


# ═══════════════════════════════════════════════════════════════════════════════
#  PYDANTIC MODELS
# ═══════════════════════════════════════════════════════════════════════════════

class Vec3(BaseModel):
    x: float; y: float; z: float

class TelemetryObject(BaseModel):
    id: str; type: str; r: Vec3; v: Vec3

class TelemetryRequest(BaseModel):
    timestamp: str
    objects: List[TelemetryObject]

class BurnCommand(BaseModel):
    burn_id: str
    burnTime: str
    deltaV_vector: Vec3

class ManeuverScheduleRequest(BaseModel):
    satelliteId: str
    maneuver_sequence: List[BurnCommand]

class StepRequest(BaseModel):
    step_seconds: float

class PreviewRequest(BaseModel):
    sat_id: str
    new_position: List[float]

class RepositionRequest(BaseModel):
    sat_id: str
    new_position: List[float]

class AddObjectRequest(BaseModel):
    type: str                         # "SATELLITE" or "DEBRIS"
    id: str
    altitude_km: float
    inclination_deg: Optional[float] = 0.0
    true_anomaly_deg: Optional[float] = None   # random if omitted
    raan_deg: Optional[float] = 0.0

class ManualManeuverRequest(BaseModel):
    sat_id: str
    delta_v: List[float]             # [dvx, dvy, dvz] km/s
    duration: float                  # seconds (for UI only — applies dv instantly)


# ═══════════════════════════════════════════════════════════════════════════════
#  HELPERS
# ═══════════════════════════════════════════════════════════════════════════════

def _collision_check_all():
    """Fast O(N) collision count across full fleet."""
    count = 0
    for sat in active_satellites.values():
        for deb in space_debris:
            d = float(np.linalg.norm(np.array(sat["position"]) - np.array(deb["position"])))
            if d < D_CRIT:
                count += 1
    return count

def _update_sat_status(sat_id):
    sat  = active_satellites[sat_id]
    fuel_pct = sat["mass_fuel"] / M_FUEL_INIT
    if fuel_pct < EOL_FUEL_PCT:
        sat["status"] = "EOL"
        return
    alerts = []
    for deb in space_debris:
        d = float(np.linalg.norm(np.array(sat["position"]) - np.array(deb["position"])))
        if d < D_CRIT:
            alerts.append("CRITICAL"); break
        if d < 5.0:
            alerts.append("WARNING")
    if "CRITICAL" in alerts:  sat["status"] = "DANGER"
    elif "WARNING" in alerts: sat["status"] = "WARNING"
    else:                     sat["status"] = "NOMINAL"

def _apply_burn(sat_id, dv_vec_kms):
    """Apply ΔV, consume fuel (Tsiolkovsky), enforce validation."""
    sat = active_satellites[sat_id]
    mass_cur = sat["mass_dry"] + sat["mass_fuel"]
    dv_mag   = float(np.linalg.norm(dv_vec_kms))        # km/s

    if dv_mag * 1000 > MAX_DV_MS + 1e-6:
        raise ValueError(f"ΔV {dv_mag*1000:.2f} m/s exceeds limit {MAX_DV_MS} m/s")

    delta_m = compute_fuel_consumed(mass_cur, dv_mag)
    if delta_m > sat["mass_fuel"] + 1e-6:
        raise ValueError("Insufficient fuel")

    sat["mass_fuel"] = max(0.0, sat["mass_fuel"] - delta_m)
    sat["velocity"]  = [sat["velocity"][i] + dv_vec_kms[i] for i in range(3)]
    sat["last_burn_elapsed"] = sim_state["elapsed_s"]
    sim_state["total_dv_ms"] += dv_mag * 1000

    return delta_m, sat["mass_dry"] + sat["mass_fuel"]


# ═══════════════════════════════════════════════════════════════════════════════
#  STATIC FILE SERVING
# ═══════════════════════════════════════════════════════════════════════════════

@app.get("/")
async def serve_dashboard():
    return FileResponse("static/index.html")

@app.get("/health")
async def health():
    return {
        "status":      "online",
        "satellites":  len(active_satellites),
        "debris":      len(space_debris),
        "sim_time":    sim_state["time"].isoformat(),
    }


# ═══════════════════════════════════════════════════════════════════════════════
#  GRADER-REQUIRED API ENDPOINTS  ()
# ═══════════════════════════════════════════════════════════════════════════════

@app.post("/api/telemetry")
async def ingest_telemetry(req: TelemetryRequest):
    """
    POST /api/telemetry
    Ingest high-frequency state-vector updates from the simulation controller.
    Updates in-memory positions/velocities for satellites and debris.
    """
    processed = 0
    for obj in req.objects:
        pos = [obj.r.x, obj.r.y, obj.r.z]
        vel = [obj.v.x, obj.v.y, obj.v.z]

        if obj.type == "SATELLITE":
            if obj.id in active_satellites:
                active_satellites[obj.id]["position"] = pos
                active_satellites[obj.id]["velocity"]  = vel
            else:
                active_satellites[obj.id] = {
                    "position": pos, "velocity": vel,
                    "mass_dry": M_DRY, "mass_fuel": M_FUEL_INIT,
                    "status": "NOMINAL", "nominal_slot": pos,
                    "uptime_s": 0.0, "outage_s": 0.0,
                    "last_burn_elapsed": -COOLDOWN_S,
                }
        elif obj.type == "DEBRIS":
            found = next((d for d in space_debris if d["id"] == obj.id), None)
            if found:
                found["position"] = pos; found["velocity"] = vel
            else:
                space_debris.append({"id": obj.id, "position": pos, "velocity": vel})
        processed += 1

    active_cdms = _collision_check_all()
    return {"status": "ACK", "processed_count": processed, "active_cdm_warnings": active_cdms}


@app.post("/api/maneuver/schedule")
async def schedule_maneuver(req: ManeuverScheduleRequest):
    """
    POST /api/maneuver/schedule
    Validate and queue a maneuver sequence. Checks LOS, fuel, ΔV limits, and signal latency.
    """
    if req.satelliteId not in active_satellites:
        raise HTTPException(404, "Satellite not found")

    sat       = active_satellites[req.satelliteId]
    mass_proj = sat["mass_dry"] + sat["mass_fuel"]
    has_los   = len(nav.check_ground_station_los(sat["position"], ground_stations)) > 0

    for burn in req.maneuver_sequence:
        dv = [burn.deltaV_vector.x, burn.deltaV_vector.y, burn.deltaV_vector.z]
        dv_mag_ms = float(np.linalg.norm(dv)) * 1000.0
        
        if dv_mag_ms > MAX_DV_MS:
            raise HTTPException(400, f"{burn.burn_id}: ΔV {dv_mag_ms:.2f} m/s > {MAX_DV_MS} m/s limit")
        
        delta_m = compute_fuel_consumed(mass_proj, float(np.linalg.norm(dv)))
        mass_proj -= delta_m
        
        if mass_proj < sat["mass_dry"]:
            raise HTTPException(400, f"{burn.burn_id}: Insufficient propellant")
            
        burn_time = datetime.fromisoformat(burn.burnTime.replace("Z", "+00:00"))
        
        # --- NEW: 10-Second Latency Validation ---
        if burn_time < sim_state["time"] + timedelta(seconds=10):
            raise HTTPException(400, f"{burn.burn_id}: Signal latency violation. Burn must be scheduled at least 10 seconds in the future.")
        # -----------------------------------------

        burn_queue.append({
            "burn_id":   burn.burn_id,
            "sat_id":    req.satelliteId,
            "burn_time": burn_time,
            "delta_v":   dv,
            "executed":  False,
        })

    return {
        "status": "SCHEDULED",
        "validation": {
            "ground_station_los":          has_los,
            "sufficient_fuel":             True,
            "projected_mass_remaining_kg": round(mass_proj, 4),
        },
    }

@app.post("/api/simulate/step")
async def simulate_step(req: StepRequest):
    """
    POST /api/simulate/step
    Advance physics for all objects by step_seconds. Execute scheduled burns.
    """
    dt           = req.step_seconds
    step_end     = sim_state["time"] + timedelta(seconds=dt)
    collisions   = 0
    burns_done   = 0

    # Execute queued burns within this time window
    for burn in burn_queue:
        if not burn["executed"] and sim_state["time"] <= burn["burn_time"] < step_end:
            sat_id = burn["sat_id"]
            if sat_id in active_satellites:
                try:
                    _apply_burn(sat_id, burn["delta_v"])
                    burn["executed"] = True
                    burns_done += 1
                    sim_state["maneuvers_total"] += 1
                except ValueError:
                    burn["executed"] = True   # mark done even on failure

    # Propagate satellites (RK4 + J2)
    for sat_id, sat in active_satellites.items():
        new_pos, new_vel = rk4_step(sat["position"], sat["velocity"], dt)
        sat["position"] = new_pos
        sat["velocity"] = new_vel

        # Station-keeping tracking
        slot  = sat.get("nominal_slot", new_pos)
        d_box = float(np.linalg.norm(np.array(new_pos) - np.array(slot)))
        if d_box <= DBOX_KM:
            sat["uptime_s"]  = sat.get("uptime_s", 0.0) + dt
        else:
            sat["outage_s"]  = sat.get("outage_s", 0.0) + dt

        # Collision check
        for deb in space_debris:
            d = float(np.linalg.norm(np.array(new_pos) - np.array(deb["position"])))
            if d < D_CRIT:
                collisions += 1
                sim_state["collisions_total"] += 1

        # Update status
        _update_sat_status(sat_id)

        # Build the full sat state dictionary for the navigation methods
        full_sat_state = {"id": sat_id, **sat}

        # ── 1. AUTONOMOUS COLLISION AVOIDANCE ────────────────────────────────
        if sat["status"] in ["WARNING", "DANGER"]:
            # Check if we have communication with a ground station
            visible_gs = nav.check_ground_station_los(sat["position"], ground_stations)
            if visible_gs:
                # Calculate the exact prograde/retrograde vector needed to dodge
                dv_evasion = nav.calculate_evasion_dv(full_sat_state, sim_state["elapsed_s"], max_dv_ms=5.0)
                
                if dv_evasion:
                    # Schedule exactly 10 seconds in the future to simulate signal delay
                    burn_time = sim_state["time"] + timedelta(seconds=10)
                    burn_queue.append({
                        "burn_id":   f"AUTO_EVADE_{sat_id}_{int(sim_state['elapsed_s'])}",
                        "sat_id":    sat_id,
                        "burn_time": burn_time,
                        "delta_v":   dv_evasion,
                        "executed":  False,
                    })
                    # Optimistically update the cooldown timer so it doesn't spam commands in the next tick
                    sat["last_burn_elapsed"] = sim_state["elapsed_s"]

        # ── 2. AUTONOMOUS ORBITAL RECOVERY ───────────────────────────────────
        elif sat["status"] == "NOMINAL" and sat.get("outage_s", 0) > 0:
            # If the satellite is safe but drifted outside its 10km station-keeping box
            visible_gs = nav.check_ground_station_los(sat["position"], ground_stations)
            if visible_gs:
                dv_recovery = nav.calculate_recovery_dv(full_sat_state, sim_state["elapsed_s"])
                
                if dv_recovery:
                    burn_time = sim_state["time"] + timedelta(seconds=10)
                    burn_queue.append({
                        "burn_id":   f"AUTO_RECOVER_{sat_id}_{int(sim_state['elapsed_s'])}",
                        "sat_id":    sat_id,
                        "burn_time": burn_time,
                        "delta_v":   dv_recovery,
                        "executed":  False,
                    })
                    sat["last_burn_elapsed"] = sim_state["elapsed_s"]

        # ── 3. END OF LIFE (GRAVEYARD) SEQUENCE ──────────────────────────────
        elif sat["status"] == "EOL":
            alt = float(np.linalg.norm(new_pos)) - 6371.0
            if alt > 370.0 and sat.get("last_burn_elapsed", -COOLDOWN_S) + COOLDOWN_S < sim_state["elapsed_s"]:
                dv_retro = nav.calculate_evasion_dv(full_sat_state, sim_state["elapsed_s"], max_dv_ms=10.0)
                if dv_retro:
                    try:
                        # Scale and invert to force a retrograde deorbit burn
                        dv_retro_scaled = [-x * 0.5 for x in dv_retro]  
                        _apply_burn(sat_id, dv_retro_scaled)
                        sat["last_burn_elapsed"] = sim_state["elapsed_s"]
                    except ValueError:
                        pass

    # Propagate debris (also uses RK4 so it's physically accurate)
    for deb in space_debris:
        if "velocity" in deb and any(v != 0 for v in deb["velocity"]):
            np_, nv_ = rk4_step(deb["position"], deb["velocity"], dt)
            deb["position"] = np_
            deb["velocity"] = nv_

    # Advance clock
    sim_state["time"]       = step_end
    sim_state["elapsed_s"] += dt
    if collisions == 0:
        sim_state["avoided_count"] = sim_state.get("avoided_count", 0)   # keep

    return {
        "status":             "STEP_COMPLETE",
        "new_timestamp":      step_end.isoformat().replace("+00:00", "Z"),
        "collisions_detected": collisions,
        "maneuvers_executed": burns_done,
    }

@app.get("/api/visualization/snapshot")
async def visualization_snapshot():
    """
    GET /api/visualization/snapshot
    Compressed snapshot for high-frequency frontend polling.
    Returns lat/lon for satellites and flattened debris tuples.
    """
    sats = []
    for sat_id, sat in active_satellites.items():
        lat, lon, alt = eci_to_latlon(sat["position"])
        fuel_pct = sat["mass_fuel"] / M_FUEL_INIT * 100.0
        up_total = sat.get("uptime_s", 0.0) + sat.get("outage_s", 0.0)
        uptime_pct = sat.get("uptime_s", 0.0) / up_total * 100 if up_total > 0 else 100.0
        nearby = nav.nearest_debris(
            {"id": sat_id, "position": sat["position"], "velocity": sat["velocity"]},
            space_debris, n=6
        )
        sats.append({
            "id":         sat_id,
            "lat":        round(lat, 4),
            "lon":        round(lon, 4),
            "alt":        round(alt, 2),
            "fuel_kg":    round(sat["mass_fuel"], 3),
            "fuel_pct":   round(fuel_pct, 1),
            "status":     sat.get("status", "NOMINAL"),
            "position":   [round(x, 3) for x in sat["position"]],
            "velocity":   [round(x, 5) for x in sat["velocity"]],
            "uptime_pct": round(uptime_pct, 1),
            "nearby_debris": nearby,
        })

    # Flattened debris array: [id, lat, lon, alt]
    debris_cloud = []
    for deb in space_debris:
        lat, lon, alt = eci_to_latlon(deb["position"])
        debris_cloud.append([deb["id"], round(lat, 3), round(lon, 3), round(alt, 1)])

    # Burn queue (serialisable)
    bq = []
    for b in burn_queue:
        bq.append({
            "burn_id":   b["burn_id"],
            "sat_id":    b["sat_id"],
            "burn_time": b["burn_time"].isoformat().replace("+00:00", "Z"),
            "executed":  b["executed"],
            "delta_v":   b["delta_v"],
        })

    return {
        "timestamp":       sim_state["time"].isoformat().replace("+00:00", "Z"),
        "sim_elapsed_s":   sim_state["elapsed_s"],
        "satellites":      sats,
        "debris_cloud":    debris_cloud,
        "burn_queue":      bq,
        "fleet_stats": {
            "collisions_total": sim_state["collisions_total"],
            "avoided_count":    sim_state["avoided_count"],
            "maneuvers_total":  sim_state["maneuvers_total"],
            "total_dv_ms":      round(sim_state["total_dv_ms"], 3),
        },
    }


# ═══════════════════════════════════════════════════════════════════════════════
#  FRONTEND UTILITY ENDPOINTS
# ═══════════════════════════════════════════════════════════════════════════════

@app.get("/satellites")
async def get_satellites():
    return {"satellites": active_satellites}

@app.get("/debris")
async def get_debris():
    return {"debris": space_debris}

@app.get("/ground-stations")
async def get_ground_stations():
    return {"stations": ground_stations}

@app.post("/simulate/maneuver")
async def manual_maneuver(req: ManualManeuverRequest):
    """UI thruster buttons — immediate impulsive burn."""
    if req.sat_id not in active_satellites:
        raise HTTPException(404, "Satellite not found")
    elapsed = sim_state["elapsed_s"]
    last    = active_satellites[req.sat_id].get("last_burn_elapsed", -COOLDOWN_S)
    if elapsed - last < COOLDOWN_S:
        raise HTTPException(429, f"Thruster cooldown: {int(COOLDOWN_S-(elapsed-last))} s remaining")
    try:
        dm, mass_rem = _apply_burn(req.sat_id, req.delta_v)
        _update_sat_status(req.sat_id)
        return {
            "id":             req.sat_id,
            "message":        "Burn executed",
            "new_velocity":   active_satellites[req.sat_id]["velocity"],
            "fuel_consumed_kg": round(dm, 4),
            "mass_remaining_kg": round(mass_rem, 3),
        }
    except ValueError as e:
        raise HTTPException(400, str(e))


@app.post("/simulate/preview")
async def preview_position(req: PreviewRequest):
    """What-if: check collision risk at a hypothetical position (no state change)."""
    alerts = []
    for deb in space_debris:
        d = float(np.linalg.norm(np.array(req.new_position) - np.array(deb["position"])))
        if d < D_CRIT:
            alerts.append({"severity": "CRITICAL", "target": deb["id"], "dist_km": d})
        elif d < 50.0:
            alerts.append({"severity": "WARNING", "target": deb["id"], "dist_km": d})
    crit = any(a["severity"] == "CRITICAL" for a in alerts)
    warn = any(a["severity"] == "WARNING"  for a in alerts)
    return {
        "sat_id":       req.sat_id,
        "new_position": req.new_position,
        "alerts":       alerts,
        "status":       "DANGER" if crit else "WARNING" if warn else "SAFE",
    }


@app.post("/simulate/reposition")
async def reposition_satellite(req: RepositionRequest):
    """Drag-and-drop: teleport satellite, recalculate circular-orbit velocity."""
    if req.sat_id not in active_satellites:
        raise HTTPException(404, "Satellite not found")
    r  = np.array(req.new_position, dtype=float)
    rm = float(np.linalg.norm(r))
    vc = math.sqrt(MU / rm)
    rh = r / rm
    up = np.array([0.0, 0.0, 1.0])
    vd = np.cross(rh, up)
    if np.linalg.norm(vd) < 1e-6:
        vd = np.array([0.0, 1.0, 0.0])
    vd  = vd / np.linalg.norm(vd)
    vel = (vd * vc).tolist()
    active_satellites[req.sat_id]["position"] = req.new_position
    active_satellites[req.sat_id]["velocity"]  = vel
    return {"id": req.sat_id, "message": "Repositioned", "new_velocity": vel}


@app.post("/api/objects/add")
async def add_object(req: AddObjectRequest):
    """
    Add a satellite or debris object to the live simulation.
    Used by the frontend 'Add Object' modal.
    """
    ta = req.true_anomaly_deg if req.true_anomaly_deg is not None else random.uniform(0, 360)
    pos, vel = circular_orbit_state(req.altitude_km, req.inclination_deg, ta, req.raan_deg)

    if req.type == "SATELLITE":
        if req.id in active_satellites:
            raise HTTPException(400, f"Satellite {req.id} already exists")
        active_satellites[req.id] = {
            "position":          pos,
            "velocity":          vel,
            "mass_dry":          M_DRY,
            "mass_fuel":         M_FUEL_INIT,
            "status":            "NOMINAL",
            "nominal_slot":      pos[:],
            "uptime_s":          0.0,
            "outage_s":          0.0,
            "last_burn_elapsed": -COOLDOWN_S,
        }
        return {"status": "ADDED", "type": "SATELLITE", "id": req.id,
                "position": pos, "velocity": vel}

    elif req.type == "DEBRIS":
        if any(d["id"] == req.id for d in space_debris):
            raise HTTPException(400, f"Debris {req.id} already exists")
        # Debris has slightly randomised velocity perturbation
        perturb = [random.gauss(0, 0.05) for _ in range(3)]
        vel_deb = [vel[i] + perturb[i] for i in range(3)]
        space_debris.append({"id": req.id, "position": pos, "velocity": vel_deb})
        return {"status": "ADDED", "type": "DEBRIS", "id": req.id,
                "position": pos, "velocity": vel_deb}

    raise HTTPException(400, "type must be SATELLITE or DEBRIS")


@app.delete("/api/objects/{obj_id}")
async def remove_object(obj_id: str):
    """Remove a satellite or debris object."""
    if obj_id in active_satellites:
        del active_satellites[obj_id]
        return {"status": "REMOVED", "id": obj_id}
    idx = next((i for i, d in enumerate(space_debris) if d["id"] == obj_id), None)
    if idx is not None:
        space_debris.pop(idx)
        return {"status": "REMOVED", "id": obj_id}
    raise HTTPException(404, "Object not found")


# ═══════════════════════════════════════════════════════════════════════════════
if __name__ == "__main__":
    print("\n  ◈ ORBITAL INSIGHT  —  Mission Control API")
    print("  Dashboard  →  http://localhost:8000")
    print("  API Docs   →  http://localhost:8000/docs\n")
    uvicorn.run("main:app", host="0.0.0.0", port=8000, reload=True)
