# V2X 3D Communication Simulation — "Mesh Talk"

![Architecture](https://img.shields.io/badge/Architecture-Python%20%7C%20WebSockets%20%7C%20Three.js-blue)
![Track](https://img.shields.io/badge/Track-AI%20and%20Computer%20Vision-orange)

## 📌 What Is This?
A real-time **3D simulation** of a decentralized Vehicle-to-Everything (V2X) communication system. Vehicles are autonomous agents that broadcast structured messages, make priority-based decisions, and cooperate to avoid collisions — all without a central controller. 

This engine simulates a deterministic mesh network of vehicles that negotiate complex intersection dynamics, preemptively react to emergency vehicles, detect gridlock phenomena, and dynamically route around hazards.

## 🚀 How to Run
```bash
# 1. Install the only dependency
pip install websockets

# 2. Start the Python Edge Server
python server.py

# 3. Open index.html in your browser (Chrome/Edge/Firefox)
```
Leave the terminal running. Open `index.html` — the 3D world connects instantly.

## 🎮 GUI Controls & Scenarios
| Button | Action | Description |
|--------|--------|-------------|
| 🚑 Deploy Ambulance | **Ambulance Tunneling** | Spawns an Ambulance broadcasting `MT.PRIORITY`. Vehicles dynamically compute lateral offsets to pull over, forming a "tunnel". Yielding vehicles intelligently bypass gridlock rules. |
| 🚦 Inject Violator | **Red Light Violation** | Injects an erratic vehicle that ignores red lights. V2X vehicles detect the projected collision and initiate emergency braking. |
| 💥 Hazard Blockade | **Dynamic Rerouting** | Forces a vehicle to crash (`ST_COLLIDED`), blocking the road. V2X networks propagate the hazard, forcing approaching traffic to recalculate routing topologies and bypass the blocked lane. |
| 🚗 Add Traffic Unit | **Spawn Vehicle** | Spawns a standard V2X vehicle at a random spawn node. |
| 👁 Toggle Mesh Rings | **Visual Debugger** | Shows/hides the 50m DSRC communication radius around each V2X car. |
| ⏸ Halt Runtime | **Pause** | Freeze/unfreeze the simulation engine. |

## 🧠 Core V2X Safety Systems

### 1. V2X Intersection Turn-Manager (Geometric Right-of-Way)
Vehicles predict their curved turning arcs using `gen_path()` forecasting and exchange expected trajectories inside intersection boundaries. The Turn Manager deterministically calculates right-of-way by evaluating proximity. If a conflict is geometrically predicted, the subordinate vehicle smoothly brakes and yields before entering the box.

### 2. Omnidirectional Proximity Bumper Guard
A secondary failsafe sensor that evaluates mutual heading dots (`h_dot`) and dynamically shrinks or expands lateral bounding boxes. 
- Prevents T-bones by enforcing hard-braking on cross-traffic incursions.
- Specifically ignores ID-based lock-breaking for perpendicular traffic to prevent arbitrary phasing.

### 3. Spillback Prevention ("Don't Block the Box")
Intelligent gridlock forecasting. Vehicles evaluate the exit branch of their target intersection utilizing downstream V2X data. If traffic is backed up inside the intersection exit, the approaching vehicle smoothly halts at the stop line (`ST_WAITING`), refusing to enter and block cross-traffic. 
*Note: Ambulances and vehicles actively yielding to emergencies explicitly bypass this check to permit emergency tunneling.*

### 4. Decentralised Message Bus & Prioritization
Every vehicle broadcasts its state at 200Hz. Vehicles within a 50m radius receive the broadcasts and sort them by strict urgency in a **Decision Engine**:
1. `EMERGENCY_BRAKE` → Immediate hard stop.
2. `HAZARD_ALERT` → Re-route topology / Proportional braking.
3. `PRIORITY_OVERRIDE` → Pull over natively (lateral `loff` shift).
4. `INTENT` → Silent updating of neighborhood awareness map.

## 🎨 Simulation Telemetry & Aesthetics
The frontend utilizes a customized **Brutalist Industrial Telemetry** design system (`Space Grotesk` and `JetBrains Mono`) for highly readable real-time statistics (Collisions Avoided, Active Units, Yield Events) whilst maintaining the original highly-saturated visual map palette.

### Vehicle Legend
- 🟢 **Normal (Cruising)** — `#00ff88`
- 🔵 **Negotiating** — `#66ccff` (Communicating intent)
- 🔘 **Waiting** — `#aaaaaa` (Cooldown or Spillback hold)
- 🟠 **Yielding** — `#ff9900` (Pulled over for Ambulance)
- 🔴 **Emergency** — `#ff3300` (Hard braking)
- ⚫ **Collided** — `#000000` (Hazard blockade)
- 🚑 **Ambulance** — `#0099ff` (Emergency responder)
- 🟣 **Signal Stop** — `#aa55ff` (Waiting at a Red Light)

## 🌟 Future Architecture Enhancements 
1. **Spatial Hash Grid Initialization** — Optimizing the `O(N^2)` V2X network payload validation loop for massive concurrent vehicular scaling over 5,000 agents.
2. **AI Trajectory Prediction** — Feed BSM (Basic Safety Message) history into an LSTM to predict non-V2X erratic driving.
3. **PKI Cybersecurity** — Cryptographically sign BSMs to reject spoofed ghost vehicles mimicking emergency sirens.
