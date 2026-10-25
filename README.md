# Multi-Sensor Spatial Coordinate & Geofencing Hub

A scalable, room-level spatial sensor fusion platform that combines **DFRobot C4001 mmWave Radar**, **MLX90640 (32x24) IR Thermal Arrays**, and **HuskyLens AI Vision Sensors** across multiple wireless ESP32 clusters. 

The central Python server transforms raw 2D pixel and radial telemetry from each ESP32 cluster into a unified **Global Room Coordinate System (X, Y, Z)**, renders live 2D floor heatmaps, and executes three core behavioral algorithms:
1. **Implementation 1: Wake-on-Presence Power Management** (Edge & Server idle gating)
2. **Implementation 2: False-Alarm Immunity & 3-Modality Human Verification** (Rejects moving fans, hot electronics, and static visual posters/mannequins)
3. **Implementation 3: Restricted Zone Geofencing** (2D/3D boundary intrusion alerts)

---

## 1. Project Directory Structure

Ensure all files are placed in a single project folder (`sensor_fusion_hub/`):

```text
sensor_fusion_hub/
├── esp32_cluster_node/
│   └── esp32_cluster_node.ino   # Arduino C++ firmware flashed to each ESP32
├── models.py                    # OOP Data Models: Room, SensorCluster, RestrictedZone
├── algorithms.py                # Spatial math projections & Implementations 1, 2, and 3
├── app.py                       # Central UDP listener, FastAPI server, & Web Map GUI
├── isaac_esp32_emulator.py      # Standalone & NVIDIA Isaac Sim virtual cluster fleet
├── config.json                  # Auto-generated file storing room & cluster poses
└── README.md                    # System documentation and test workflows
```

---

## 2. Python Environment Setup

This system uses a browser-based HTML5 Canvas UI served by FastAPI to avoid native desktop GUI driver locks or DLL policy errors.

### Prerequisites
* **Python 3.9+** installed on the central computer.

### Installation Steps
Open a terminal in your `sensor_fusion_hub/` directory, create a virtual environment, and install the required packages:

```bash
# 1. Create a Python virtual environment
python -m venv venv

# 2. Activate the virtual environment
# On Windows (Command Prompt / PowerShell):
venv\Scripts\activate
# On macOS / Linux:
source venv/bin/activate

# 3. Install required dependencies
pip install fastapi uvicorn numpy pydantic
```

---

## 3. Starting the Central Server & Interactive Map App

Every test case below requires the central server (`app.py`) to be running first.

1. Activate your virtual environment and run:
   ```bash
   python app.py
   ```
2. Open your web browser and navigate to:
   ```text
   http://localhost:8000
   ```
3. **Using the Interactive Floor Plan (No Python Editing Required):**
   * **✋ Drag & Aim Clusters Mode:** Click and drag any cyan ESP32 node to update its $(X_{offset}, Y_{offset})$ coordinates in meters. Grab the **white ring handle** at the end of its heading line to rotate its Yaw angle ($\theta_{yaw}$) and aim its Area of Effect (AoE) cones.
   * **📍 Click to Place Cluster Mode:** Enter a `Cluster ID` (e.g., `ESP32_NODE_02`), set its mounting height $Z$ and Pitch angle, and click anywhere on the map to add a new sensor cluster.
   * **🟥 Drag Restricted Zone Mode:** Enter a Zone ID and Name, then click and drag a bounding box directly onto the floor plan to define a restricted area $[X_{min}, X_{max}, Y_{min}, Y_{max}]$.

> **Note:** All changes made on the interactive map are saved immediately to `config.json`.

---

## 4. Running the Test Cases

You can test and validate the system across four progressive levels: from single-packet UI checks to multi-sensor fleet simulations and physical ESP32 hardware.

---

### Test Case 1: Built-In Web UI Algorithm Verification (Single Cluster, No Hardware)
Use this mode to quickly verify that Implementations 1, 2, and 3 work as expected for a single cluster.

1. Start `python app.py` and open `http://localhost:8000`.
2. In the right-hand panel under **Simulate Sensor Telemetry**, ensure `ESP32_NODE_01` is entered.
3. Drag `ESP32_NODE_01` near `(3.0m, 0.5m)` and aim its Yaw handle (`~15°`) so its FOV cones overlap the red **Server Rack Area** restricted zone.
4. Click each test button and observe the map and status cards:
   * **1. Sleep Mode (Implementation 1):** Simulates zero radar motion (`motion = false`). The cluster enters `SLEEP (Low-Power Idle)`, and the FOV cones dim.
   * **2. False Alarm (Implementation 2):** Simulates a moving floor fan (`range = 3.0m`, `energy = 120`, ambient `23.0°C` thermal array, `0` HuskyLens targets). The system projects an amber **Unverified Target** dot onto the map and flags `⚠ UNVERIFIED / NOISE` because thermal and optical sensors do not corroborate a human.
   * **3. Intrusion (Implementation 3):** Simulates a person at `3.8m` (`35.4°C` thermal signature + matching HuskyLens bounding box). The target dot turns green (`✔ VERIFIED HUMAN`), heats up the 2D floor grid, and triggers a red **🚨 GEOFENCE BREACH** alert if projected inside the Restricted Zone.

---

### Test Case 2: Standalone Multi-Cluster Fleet Simulation (Dynamic Moving Targets)
Use `isaac_esp32_emulator.py` directly in standard Python to simulate a person walking in a continuous figure-8 path across the room while an oscillating fan and a hot server heater attempt to trigger false alarms.

1. Keep `python app.py` running in **Terminal 1** and open `http://localhost:8000`.
2. On the web map, use **📍 Click to Place Cluster** to add a second and third cluster (`ESP32_NODE_02`, `ESP32_NODE_03`) at different walls/corners of the room, aiming their FOV cones toward the center.
3. Open **Terminal 2**, activate your virtual environment, and run:
   ```bash
   python isaac_esp32_emulator.py
   ```
4. **What to Observe:**
   * The emulator automatically reads `config.json` on every loop iteration.
   * If you drag a cluster or rotate its Yaw handle on the web map while the emulator is running, the virtual sensors immediately update their physical position and viewing angles in real time.
   * As the simulated human enters and exits each cluster's $110^\circ$ thermal/radar cone and $60^\circ$ HuskyLens cone, individual ESP32 nodes wake up, project the human's $(X, Y)$ coordinates, update the room heatmap, and trigger geofence alerts when the path crosses into restricted zones.

---

### Test Case 3: Large-Scale NVIDIA Isaac Sim Integration
Use this workflow to connect a 3D USD stage in NVIDIA Isaac Sim to your central server over UDP port `5005`.

1. Keep `python app.py` running in **Terminal 1**.
2. Configure your virtual building rooms, restricted zones, and sensor cluster locations in the web map (`http://localhost:8000`) so `config.json` contains your desired layout.
3. Open **NVIDIA Isaac Sim** and load your 3D room environment and character assets.
4. Open the **Script Editor** (or attach a Python Script Node) inside Isaac Sim, add your `sensor_fusion_hub/` folder to `sys.path`, and instantiate `VirtualESP32Cluster` objects from `config.json`:

```python
import sys
import json
import omni.usd
from pxr import UsdGeom

# Point to your sensor_fusion_hub directory
sys.path.append("C:/path/to/sensor_fusion_hub")
from isaac_esp32_emulator import VirtualESP32Cluster, SimActor

# Load cluster positions & orientations configured in the Web UI
with open("C:/path/to/sensor_fusion_hub/config.json", "r") as f:
    cfg = json.load(f)

fleet = [
    VirtualESP32Cluster(
        cluster_id=c["cluster_id"],
        x_offset=c["x_offset"],
        y_offset=c["y_offset"],
        z_offset=c["z_offset"],
        yaw_deg=c["yaw_deg"],
        pitch_deg=c["pitch_deg"],
        server_ip="127.0.0.1",
        udp_port=5005
    )
    for r in cfg["rooms"] for c in r["clusters"]
]

# Call inside your physics/update callback:
def on_update_step(
    human_prim_path="/World/Characters/Person_01",
    velocity=(0.5, 0.2, 0.0)
):
    stage = omni.usd.get_context().get_stage()
    prim = stage.GetPrimAtPath(human_prim_path)
    if not prim.IsValid():
        return
    pos = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(0).ExtractTranslation()

    actors = [
        SimActor(
            actor_id=1,
            semantic_class="human",
            position_xyz=(float(pos[0]), float(pos[1]), float(pos[2])),
            velocity_xyz=velocity,
            surface_temp_c=35.5,
            rcs_base_energy=400
        )
    ]
    for node in fleet:
        node.step_from_scene_actors(actors)
```

---

### Test Case 4: Physical ESP32 Hardware Deployment
Use this workflow when deploying one or more physical ESP32 microcontrollers wired to the three sensors.

#### 4.1 Hardware Wiring Table (Per ESP32 Node)

| Sensor | Sensor Pin | ESP32 Pin | Protocol / Notes |
| :--- | :--- | :--- | :--- |
| **MLX90640 Thermal** | `VIN` / `GND` | `3.3V` / `GND` | Shared $I^2C$ Bus (`0x33`) |
| **MLX90640 Thermal** | `SDA` / `SCL` | `GPIO 18` / `GPIO 19` | Configured at 400kHz $I^2C$ clock |
| **DFRobot C4001 Radar** | `VCC` / `GND` | `3.3V` (or `5V`) / `GND` | Shared $I^2C$ Bus (`0x2A`) |
| **DFRobot C4001 Radar** | `SDA` / `SCL` | `GPIO 18` / `GPIO 19` | Shared with MLX90640 |
| **DFRobot C4001 Radar** | `OUT` | `GPIO 4` | Hardware Wake-on-Presence Pin |
| **HuskyLens AI Camera** | `VCC` / `GND` | `5V` / `GND` | Requires stable 5V supply |
| **HuskyLens AI Camera** | `TX` / `RX` | `GPIO 16 (RX2)` / `GPIO 17 (TX2)` | Hardware `Serial2` (9600 baud) |

#### 4.2 Flashing the ESP32 Firmware
1. Open `esp32_cluster_node/esp32_cluster_node.ino` in the **Arduino IDE**.
2. Install the required libraries via the Arduino Library Manager:
   * `Adafruit MLX90640`
   * `DFRobot_C4001`
   * `HUSKYLENS`
3. Find your central computer's local Wi-Fi IPv4 address:
   * **Windows:** Run `ipconfig` in Command Prompt (e.g., `192.168.1.100`).
   * **macOS/Linux:** Run `ifconfig` or `ip addr`.
4. Update the configuration lines at the top of `esp32_cluster_node.ino`:
   ```cpp
   const char* ssid = "YOUR_WIFI_SSID";
   const char* password = "YOUR_WIFI_PASSWORD";
   const char* server_ip = "192.168.1.100"; // Your Central PC IPv4
   const int udp_port = 5005;
   const char* CLUSTER_ID = "ESP32_NODE_01"; // Increment for each board
   ```
5. Flash the sketch to your ESP32.

#### 4.3 Live Physical Operation
1. Ensure your computer's firewall allows incoming **UDP traffic on port `5005`**.
2. Run `python app.py` on the central computer and open `http://localhost:8000`.
3. Power on the ESP32. As soon as it sends its first UDP packet:
   * If `ESP32_NODE_01` is already on your map, its card will immediately update with live telemetry.
   * If you power on a new board (e.g., `ESP32_NODE_04`), the server will **auto-register** it into your active room at `(1.0m, 1.0m)`. Simply drag its cyan node on the web map to match where you physically mounted it in the room and aim its Yaw handle!

---

## 5. UDP JSON Telemetry Packet Schema Reference

Whether generated by physical ESP32 firmware or `isaac_esp32_emulator.py`, all nodes transmit a single UTF-8 JSON datagram to `UDP_PORT = 5005`:

```json
{
  "cluster_id": "ESP32_NODE_01",
  "awake": true,
  "mmwave": {
    "motion": true,
    "targets": 1,
    "range": 3.45,
    "energy": 320
  },
  "husky": {
    "count": 1,
    "boxes": [
      {"x": 168, "y": 122, "w": 48, "h": 96, "id": 1}
    ]
  },
  "thermal": [22.1, 22.3, "... 768 total float values in °C ..."]
}
```