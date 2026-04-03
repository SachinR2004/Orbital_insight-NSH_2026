
**Orbital Insight** is a high-fidelity Space Situational Awareness (SSA) and Mission Control dashboard. It combines a rigorous Python-based physics engine with a real-time 3D Three.js visualization to monitor satellite constellations, predict debris conjunctions, and execute orbital maneuvers.

---

## 🚀 Core Features

### 1. High-Precision Physics Engine
* **RK4 Integrator:** Uses 4th Order Runge-Kutta numerical integration for stable orbital propagation.
* **J2 Perturbation:** Accounts for Earth's oblateness (non-spherical shape), providing realistic orbital drift and nodal regression.
* **Propellant Tracking:** Real-time fuel mass depletion modeling based on Delta-V maneuvers.

### 2. Conjunction & Collision Assessment
* **Proximity Monitoring:** Real-time distance calculation between active satellites and a dynamic debris field.
* **Automated Alerting:** Dynamic UI status changes (Nominal → Warning → Critical) based on Euclidean distance thresholds.
* **Interactive Debris Injection:** Ability to simulate new debris threats on the fly.

### 3. Global Ground Segment
* **CSV-Driven Registry:** Loads global ground stations (e.g., ISTRAC Bengaluru, McMurdo Station) from integrated data files.
* **Visibility Cones:** 3D visualization of station "Line of Sight" and communication windows.

### 4. Mission Control Dashboard
* **2D Ground Track:** Mercator projection mapping of satellite paths.
* **Live Telemetry:** Real-time display of Velocity ($km/s$), Altitude ($km$), and Geodetic coordinates.
* **Maneuver Suite:** Prograde and Retrograde thrust controls to physically alter orbits within the simulation.

---

## 🛠️ Tech Stack

* **Backend:** Python 3.10+, FastAPI (Asynchronous API), NumPy (Vectorized Physics).
* **Frontend:** React, Three.js (React Three Fiber), Tailwind CSS.
* **DevOps:** Docker (Containerized Deployment).

---

## 📦 Installation & Setup

### Prerequisites
* [Docker Desktop](https://www.docker.com/products/docker-desktop/) installed and running.

### Quick Start (The Docker Way)
The easiest way to run the entire stack is using the provided Dockerfile.

1.  **Clone the Repository:**
    ```bash
    git clone https://github.com/SachinR2004/Orbital_insight-NSH_2026.git
    cd Orbital_insight-NSH_2026
    ```

2.  **Build the Unified Image:**
    ```bash
    docker build -t orbital-insight .
    ```

3.  **Run the Container:**
    ```bash
    docker run -p 8000:8000 orbital-insight
    ```

4.  **Access the Dashboard:**
    Open your browser and navigate to `http://localhost:8000`.

---

## 📁 Project Structure

```text
.
├── main.py              # FastAPI Entry Point & API Routes
├── physics.py           # RK4 Propagator & J2 Math Logic
├── database.py          # Satellite Registry & CSV Loader
├── navigation.py        # Coordinate transformations (XYZ to Lat/Lon)
├── static/              # React/Three.js Production Build
├── ground_stations.csv  # Global Station Database
├── Dockerfile           # Unified Container Configuration
└── requirements.txt     # Python Dependencies
```

---

## 🎮 How to Use the Demo

1.  **Select a Satellite:** Click a satellite name in the **Fleet Status** sidebar to view its live telemetry.
2.  **Add a Threat:** Click **"+ Add Debris"** to populate the orbital plane with hazards.
3.  **Monitor Risk:** Watch the status indicator. If a satellite turns **RED (DANGER)**, a collision is imminent.
4.  **Execute Maneuver:** Click **PROGRADE** to raise the orbit or **RETROGRADE** to lower it. Observe the blue orbital path shift in the 3D viewport.

---
