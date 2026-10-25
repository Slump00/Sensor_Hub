import socket
import json
import time
import numpy as np

# 1. Initialize Isaac Sim
from omni.isaac.kit import SimulationApp
simulation_app = SimulationApp({"headless": False}) 

import omni.replicator.core as rep
from omni.isaac.core import World

# ================= NETWORK CONFIG =================
UDP_IP = "127.0.0.1" # Sending locally to your FastAPI app
UDP_PORT = 5005
CLUSTER_ID = "ESP32_SIM_01"
sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

# ================= ISAAC SIM WORLD SETUP =================
world = World()
world.scene.add_default_ground_plane()

# Spawn a moving target (e.g., a cylinder representing a human)
# In a real test, you would load your 3D room CAD and a walking human USD
target_prim = world.scene.add(
    omni.isaac.core.prims.RigidPrim(
        prim_path="/World/Human",
        name="human_target",
        position=np.array([3.0, 0.0, 1.0]),
        semantic_label="human" # CRITICAL for HuskyLens & Thermal
    )
)

# ================= SENSOR SETUP (REPLICATOR) =================
# Camera 1: HuskyLens (320x240, 60 FOV)
husky_cam = rep.create.camera(position=(0, 0, 1.5), focal_length=24.0)
rep.modify.attribute("horizontalAperture", 27.7, husky_cam) # Approx 60 deg FOV
husky_render = rep.create.render_product(husky_cam, (320, 240))
bbox_annotator = rep.AnnotatorRegistry.get_annotator("bounding_box_2d_tight")
bbox_annotator.attach(husky_render)

# Camera 2: MLX90640 Thermal (32x24, 110 FOV)
thermal_cam = rep.create.camera(position=(0, 0, 1.5), focal_length=12.0)
rep.modify.attribute("horizontalAperture", 34.0, thermal_cam) # Approx 110 deg FOV
thermal_render = rep.create.render_product(thermal_cam, (32, 24))
semantic_annotator = rep.AnnotatorRegistry.get_annotator("semantic_segmentation")
semantic_annotator.attach(thermal_render)

world.reset()

# ================= MAIN SIMULATION LOOP =================
try:
    while simulation_app.is_running():
        world.step(render=True)
        
        # 1. MOCK HUSKYLENS DATA
        bbox_data = bbox_annotator.get_data()
        husky_boxes = []
        if bbox_data and len(bbox_data["data"]) > 0:
            for i, box in enumerate(bbox_data["data"]):
                # Replicator gives [x_min, y_min, x_max, y_max]
                x_min, y_min, x_max, y_max = box[0], box[1], box[2], box[3]
                w = int(x_max - x_min)
                h = int(y_max - y_min)
                x_c = int(x_min + w/2)
                y_c = int(y_min + h/2)
                husky_boxes.append({"x": x_c, "y": y_c, "w": w, "h": h, "id": i+1})

        # 2. MOCK THERMAL DATA (32x24)
        # Get semantic mask where "human" pixels are isolated
        semantic_data = semantic_annotator.get_data()
        thermal_array = np.random.normal(22.0, 0.3, 768) # Background ambient noise
        
        if semantic_data is not None and "data" in semantic_data:
            mask = semantic_data["data"].flatten()
            # Assuming 'human' semantic ID maps to a specific value, e.g., > 0
            human_indices = np.where(mask > 0)[0] 
            for idx in human_indices:
                if idx < 768:
                    # Give human pixels a hot temperature with slight variance
                    thermal_array[idx] = np.random.normal(34.5, 1.0) 

        # 3. MOCK RADAR DATA
        target_pos = target_prim.get_world_pose()[0]
        # Calculate radial distance from camera (0,0,1.5)
        dist = float(np.hypot(target_pos[0], target_pos[1]))
        radar_motion = dist < 8.0 # C4001 range limit
        
        # 4. BUILD ESP32 JSON PAYLOAD
        payload = {
            "cluster_id": CLUSTER_ID,
            "awake": True,
            "mmwave": {
                "motion": radar_motion,
                "targets": 1 if radar_motion else 0,
                "range": round(dist, 2) if radar_motion else 0.0,
                "energy": int(np.random.normal(300, 20)) if radar_motion else 0
            },
            "husky": {
                "count": len(husky_boxes),
                "boxes": husky_boxes
            },
            "thermal": np.round(thermal_array, 1).tolist()
        }

        # 5. TRANSMIT OVER UDP
        json_str = json.dumps(payload)
        sock.sendto(json_str.encode('utf-8'), (UDP_IP, UDP_PORT))
        
        time.sleep(0.2) # Match the 5Hz (200ms) delay of the physical ESP32 loop

except KeyboardInterrupt:
    print("Simulation stopped.")
finally:
    simulation_app.close()