import time
import numpy as np
from dataclasses import dataclass, field
from typing import List, Dict, Optional

@dataclass
class RestrictedZone:
    zone_id: str
    name: str
    x_min: float
    x_max: float
    y_min: float
    y_max: float

    def contains(self, x: float, y: float) -> bool:
        """Evaluates whether (X, Y) intersects the 2D restricted bounding box."""
        return (self.x_min <= x <= self.x_max) and (self.y_min <= y <= self.y_max)

@dataclass
class SensorCluster:
    cluster_id: str
    room_id: str
    # Physical 3D position relative to Room Origin (0,0,0) in meters
    x_offset: float = 0.0
    y_offset: float = 0.0
    z_offset: float = 1.5
    # Mounting orientation in degrees (Yaw: 0° = +Y axis, 90° = +X axis; Pitch: 0° = horizontal)
    yaw_deg: float = 0.0
    pitch_deg: float = 0.0
    # Sensor Hardware Field-of-View Constants (Degrees)
    mlx_fov_h: float = 110.0
    mlx_fov_v: float = 75.0
    husky_fov_h: float = 60.0
    husky_fov_v: float = 45.0
    
    # Live Runtime Telemetry State
    awake: bool = False
    last_seen: float = 0.0
    raw_telemetry: Dict = field(default_factory=dict)
    processed_state: Dict = field(default_factory=dict)

    def update_telemetry(self, payload: Dict):
        self.awake = payload.get("awake", False)
        self.last_seen = time.time()
        self.raw_telemetry = payload

class Room:
    def __init__(self, room_id: str, name: str, width_x: float, length_y: float, height_z: float, resolution: float = 0.25):
        self.room_id = room_id
        self.name = name
        self.width_x = width_x    # X-axis dimension (meters)
        self.length_y = length_y  # Y-axis dimension (meters)
        self.height_z = height_z  # Z-axis dimension (meters)
        self.resolution = resolution
        
        self.clusters: Dict[str, SensorCluster] = {}
        self.restricted_zones: List[RestrictedZone] = []
        
        # Initialize 2D top-down thermal heatmap grid (ambient 22.0°C baseline)
        self.grid_w = max(1, int(np.ceil(width_x / resolution)))
        self.grid_h = max(1, int(np.ceil(length_y / resolution)))
        self.heatmap = np.full((self.grid_h, self.grid_w), 22.0, dtype=float)

    def add_cluster(self, cluster: SensorCluster):
        self.clusters[cluster.cluster_id] = cluster

    def add_zone(self, zone: RestrictedZone):
        self.restricted_zones.append(zone)

    def to_dict(self):
        return {
            "room_id": self.room_id,
            "name": self.name,
            "width_x": self.width_x,
            "length_y": self.length_y,
            "height_z": self.height_z,
            "clusters": [
                {
                    "cluster_id": c.cluster_id,
                    "room_id": c.room_id,
                    "x_offset": round(c.x_offset, 2),
                    "y_offset": round(c.y_offset, 2),
                    "z_offset": round(c.z_offset, 2),
                    "yaw_deg": round(c.yaw_deg, 1),
                    "pitch_deg": round(c.pitch_deg, 1),
                    "mlx_fov_h": c.mlx_fov_h,
                    "husky_fov_h": c.husky_fov_h,
                    "awake": c.awake,
                    "online": (time.time() - c.last_seen) < 5.0,
                    "last_seen_ago": round(time.time() - c.last_seen, 1) if c.last_seen > 0 else None,
                    "processed": c.processed_state,
                    "raw": c.raw_telemetry  # <-- Exposes raw sensor arrays to the Diagnostics UI
                }
                for c in self.clusters.values()
            ],
            "restricted_zones": [vars(z) for z in self.restricted_zones],
            "heatmap": np.round(self.heatmap, 1).tolist()
        }