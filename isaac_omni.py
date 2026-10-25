# Paste inside an Isaac Sim Script Node or Standalone SimulationApp loop
import omni.usd
from pxr import UsdGeom, Gf
from isaac_esp32_emulator import VirtualESP32Cluster, SimActor

# 1. Load your cluster poses directly from the server's config.json!
import json
with open("config.json", "r") as f:
    cfg = json.load(f)

virtual_clusters = []
for room in cfg["rooms"]:
    for c in room["clusters"]:
        virtual_clusters.append(VirtualESP32Cluster(
            cluster_id=c["cluster_id"],
            x_offset=c["x_offset"],
            y_offset=c["y_offset"],
            z_offset=c["z_offset"],
            yaw_deg=c["yaw_deg"],
            pitch_deg=c["pitch_deg"],
            server_ip="127.0.0.1",
            udp_port=5005
        ))

# 2. On every physics/render tick in Isaac Sim, read character transforms & stream UDP:
def on_simulation_step(dt):
    stage = omni.usd.get_context().get_stage()
    
    # Example: Track a human character prim and a moving fan prim in the USD stage
    human_prim = stage.GetPrimAtPath("/World/Characters/Person_01")
    human_pos = UsdGeom.Xformable(human_prim).ComputeLocalToWorldTransform(0).ExtractTranslation()
    
    actors = [
        SimActor(
            actor_id=1,
            semantic_class="human",
            position_xyz=(human_pos[0], human_pos[1], human_pos[2]),
            velocity_xyz=(0.4, 0.2, 0.0), # Or read from Physics RigidBody API
            surface_temp_c=35.4,
            rcs_base_energy=380
        )
    ]
    
    for cluster in virtual_clusters:
        cluster.step_from_scene_actors(actors)