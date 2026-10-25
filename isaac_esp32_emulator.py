import json
import socket
import time
import numpy as np
from dataclasses import dataclass
from typing import List, Dict, Tuple

@dataclass
class SimActor:
    """Represents a 3D object/person inside Isaac Sim (or standalone kinematic sim)."""
    actor_id: int
    semantic_class: str  # "human", "fan" (moving clutter), "heater" (hot static), "mannequin" (visual static)
    position_xyz: Tuple[float, float, float]  # Global Room (X, Y, Z) in meters
    velocity_xyz: Tuple[float, float, float]  # Velocity vector (vx, vy, vz) in m/s
    surface_temp_c: float                     # 35.5°C for human, 22.0°C for fan/mannequin, 45.0°C for heater
    rcs_base_energy: float                    # Radar Cross Section amplitude (e.g., 450 for human, 80 for fan)
    physical_radius_m: float = 0.35           # Approximate target width/radius for pixel projection


class VirtualESP32Cluster:
    """
    Emulates a physical ESP32 node with C4001 mmWave, MLX90640 (32x24), and HuskyLens (320x240).
    Formats Isaac Sim 3D scene state or Replicator buffers into the exact UDP JSON packet expected by app.py.
    """
    def __init__(
        self,
        cluster_id: str,
        x_offset: float,
        y_offset: float,
        z_offset: float = 1.5,
        yaw_deg: float = 0.0,
        pitch_deg: float = 0.0,
        server_ip: str = "127.0.0.1",
        udp_port: int = 5005
    ):
        self.cluster_id = cluster_id
        self.x_offset = x_offset
        self.y_offset = y_offset
        self.z_offset = z_offset
        self.yaw_deg = yaw_deg
        self.pitch_deg = pitch_deg

        # Sensor FOV specifications matching models.py
        self.mlx_fov_h = 110.0
        self.mlx_fov_v = 75.0
        self.husky_fov_h = 60.0
        self.husky_fov_v = 45.0
        self.max_range_m = 8.0

        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.server_addr = (server_ip, udp_port)

    def world_to_sensor_polar(self, target_xyz: Tuple[float, float, float]) -> Tuple[float, float, float]:
        """
        Inverse of Section 2.2 Polar-to-Cartesian Projection:
        Converts an Isaac Sim world coordinate (X, Y, Z) into (r, theta_rel_deg, phi_rel_deg)
        relative to this ESP32 cluster's mount position and orientation.
        """
        dx = target_xyz[0] - self.x_offset
        dy = target_xyz[1] - self.y_offset
        dz = target_xyz[2] - self.z_offset

        r = float(np.sqrt(dx**2 + dy**2 + dz**2))
        if r < 1e-4:
            return 0.0, 0.0, 0.0

        # Global azimuth (0° = +Y axis, 90° = +X axis) and elevation
        theta_global_deg = float(np.degrees(np.arctan2(dx, dy)))
        phi_global_deg = float(np.degrees(np.arcsin(np.clip(dz / r, -1.0, 1.0))))

        # Wrap relative azimuth angle to [-180, 180]
        theta_rel = (theta_global_deg - self.yaw_deg + 180.0) % 360.0 - 180.0
        phi_rel = phi_global_deg - self.pitch_deg

        return r, theta_rel, phi_rel

    def angles_to_pixel(self, theta_deg: float, phi_deg: float, w_grid: int, h_grid: int, fov_h: float, fov_v: float):
        """
        Inverse of Section 2.1 Angular Mapping:
        Projects relative (theta, phi) angles in Isaac Sim onto 2D sensor pixel coordinates.
        """
        x_center = (w_grid - 1.0) / 2.0
        y_center = (h_grid - 1.0) / 2.0
        x_pixel = (theta_deg / fov_h) * w_grid + x_center
        y_pixel = y_center - (phi_deg / fov_v) * h_grid
        return int(round(x_pixel)), int(round(y_pixel))

    def step_from_scene_actors(self, actors: List[SimActor], ambient_temp_c: float = 22.0, noise_std: float = 0.25):
        """
        Synthesizes C4001, MLX90640, and HuskyLens outputs from 3D actors in Isaac Sim
        and transmits the UDP packet to the central server.
        """
        # 1. Evaluate C4001 mmWave Radar (FOV ~ 110°, detects moving targets)
        moving_targets = []
        for actor in actors:
            r, theta, phi = self.world_to_sensor_polar(actor.position_xyz)
            speed = np.linalg.norm(actor.velocity_xyz)
            if r <= self.max_range_m and abs(theta) <= (self.mlx_fov_h / 2.0) and abs(phi) <= (self.mlx_fov_v / 2.0):
                if speed > 0.03:  # Radar Doppler motion threshold
                    # Add realistic radar range jitter (±2cm) and 1/r^2 energy attenuation
                    r_noisy = max(0.1, r + np.random.normal(0, 0.02))
                    energy = int(max(10, actor.rcs_base_energy * (2.5 / max(1.0, r)) ** 1.5))
                    moving_targets.append((r_noisy, energy))

        # --- Implementation 1: Wake-on-Presence Check ---
        if len(moving_targets) == 0:
            sleep_packet = {
                "cluster_id": self.cluster_id,
                "awake": False,
                "mmwave": {"motion": False, "targets": 0, "range": 0.0, "energy": 0}
            }
            self.sock.sendto(json.dumps(sleep_packet).encode("utf-8"), self.server_addr)
            return sleep_packet

        # Closest moving target dominates C4001 range readout
        moving_targets.sort(key=lambda x: x[0])
        closest_r, closest_energy = moving_targets[0]

        # 2. Synthesize MLX90640 32x24 Thermal Frame
        thermal_grid = np.random.normal(ambient_temp_c, noise_std, (24, 32))
        for actor in actors:
            r, theta, phi = self.world_to_sensor_polar(actor.position_xyz)
            if r <= self.max_range_m and abs(theta) <= (self.mlx_fov_h / 2.0) and abs(phi) <= (self.mlx_fov_v / 2.0):
                cx, cy = self.angles_to_pixel(theta, phi, 32, 24, self.mlx_fov_h, self.mlx_fov_v)
                # Apparent pixel radius scales inversely with distance r
                ang_width_deg = np.degrees(np.arctan2(actor.physical_radius_m, max(0.3, r)))
                px_radius_x = max(1, int(round((ang_width_deg / self.mlx_fov_h) * 32)))
                px_radius_y = max(1, int(round((ang_width_deg * 1.6 / self.mlx_fov_v) * 24)))

                for py in range(max(0, cy - px_radius_y), min(24, cy + px_radius_y + 1)):
                    for px in range(max(0, cx - px_radius_x), min(32, cx + px_radius_x + 1)):
                        thermal_grid[py, px] = np.random.normal(actor.surface_temp_c, 0.2)

        # 3. Synthesize HuskyLens 320x240 Optical Bounding Boxes
        husky_boxes = []
        for actor in actors:
            # HuskyLens human recognition triggers on humans and visual lookalikes (mannequins/posters)
            if actor.semantic_class not in ("human", "mannequin"):
                continue
            r, theta, phi = self.world_to_sensor_polar(actor.position_xyz)
            if r <= self.max_range_m and abs(theta) <= (self.husky_fov_h / 2.0) and abs(phi) <= (self.husky_fov_v / 2.0):
                cx, cy = self.angles_to_pixel(theta, phi, 320, 240, self.husky_fov_h, self.husky_fov_v)
                box_w = int(np.clip((0.5 / max(0.5, r)) * 180, 20, 160))
                box_h = int(np.clip((1.6 / max(0.5, r)) * 180, 40, 220))
                husky_boxes.append({
                    "x": int(np.clip(cx + np.random.randint(-2, 3), 0, 319)),
                    "y": int(np.clip(cy + np.random.randint(-2, 3), 0, 239)),
                    "w": box_w,
                    "h": box_h,
                    "id": actor.actor_id
                })

        # 4. Assemble & Send Exact ESP32 JSON Telemetry Packet
        awake_packet = {
            "cluster_id": self.cluster_id,
            "awake": True,
            "mmwave": {
                "motion": True,
                "targets": len(moving_targets),
                "range": round(closest_r, 2),
                "energy": closest_energy
            },
            "husky": {
                "count": len(husky_boxes),
                "boxes": husky_boxes
            },
            "thermal": np.round(thermal_grid.flatten(), 1).tolist()
        }
        self.sock.sendto(json.dumps(awake_packet).encode("utf-8"), self.server_addr)
        return awake_packet


if __name__ == "__main__":
    print("Starting Large-Scale Virtual ESP32 Fleet Emulator...")
    t = 0.0
    while True:
        # Dynamically reload config.json so dragging clusters in the Web UI updates the sim live!
        try:
            with open("config.json", "r") as f:
                cfg = json.load(f)
        except Exception:
            time.sleep(0.5)
            continue

        # Simulate a human walking in a figure-8 path across the 6m x 6m room (entering the Restricted Zone)
        human_x = 3.0 + 2.2 * np.sin(t * 0.6)
        human_y = 3.2 + 1.8 * np.sin(t * 1.2)
        human_vx = 2.2 * 0.6 * np.cos(t * 0.6)
        human_vy = 1.8 * 1.2 * np.cos(t * 1.2)

        actors = [
            # 1. Moving Human (Triggers Radar + 35.4°C Thermal + HuskyLens Box -> VERIFIED HUMAN)
            SimActor(
                actor_id=1, semantic_class="human",
                position_xyz=(human_x, human_y, 1.3),
                velocity_xyz=(human_vx, human_vy, 0.0),
                surface_temp_c=35.4, rcs_base_energy=400
            ),
            # 2. Oscillating Floor Fan at (1.2m, 4.5m) (Triggers Radar only -> Rejected by Implementation 2)
            SimActor(
                actor_id=2, semantic_class="fan",
                position_xyz=(1.2, 4.5, 0.8),
                velocity_xyz=(0.5, 0.0, 0.0),
                surface_temp_c=22.5, rcs_base_energy=110
            ),
            # 3. Hot Server Equipment at (5.0m, 1.5m) (42°C Thermal only -> Rejected by Implementation 2)
            SimActor(
                actor_id=3, semantic_class="heater",
                position_xyz=(5.0, 1.5, 1.0),
                velocity_xyz=(0.0, 0.0, 0.0),
                surface_temp_c=42.0, rcs_base_energy=0
            )
        ]

        # Stream UDP packets for every cluster configured on the map
        for r_data in cfg.get("rooms", []):
            for c_data in r_data.get("clusters", []):
                v_node = VirtualESP32Cluster(
                    cluster_id=c_data["cluster_id"],
                    x_offset=c_data["x_offset"],
                    y_offset=c_data["y_offset"],
                    z_offset=c_data["z_offset"],
                    yaw_deg=c_data["yaw_deg"],
                    pitch_deg=c_data["pitch_deg"]
                )
                v_node.step_from_scene_actors(actors)

        t += 0.2
        time.sleep(0.2)  # 5 Hz telemetry rate matching physical ESP32 loop