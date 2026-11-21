import numpy as np
from models import Room, SensorCluster

# Configurable Algorithmic Thresholds
HUMAN_TEMP_MIN = 30.0        # °C (Lower bound for human thermal signature)
HUMAN_TEMP_MAX = 38.0        # °C (Upper bound for human thermal signature)
ANGULAR_TOLERANCE_DEG = 15.0 # ±Δθ tolerance between Thermal and HuskyLens centroids
MIN_RADAR_ENERGY = 50        # Minimum C4001 RCS amplitude to reject low-mass noise


def pixel_to_angles(x_pixel: float, y_pixel: float, w_grid: float, h_grid: float, fov_h: float, fov_v: float):
    """Section 2.1: Converts 2D pixel centroids into relative horizontal azimuth (θ) and elevation (φ) angles."""
    x_center = (w_grid - 1.0) / 2.0
    y_center = (h_grid - 1.0) / 2.0
    theta = ((x_pixel - x_center) / w_grid) * fov_h
    phi = ((y_center - y_pixel) / h_grid) * fov_v
    return theta, phi


def polar_to_cartesian(r: float, theta_rel_deg: float, phi_rel_deg: float, cluster: SensorCluster):
    """Section 2.2: Projects radial distance (r) and relative angles (θ, φ) into Global Room (X, Y, Z)."""
    theta_global_rad = np.radians(theta_rel_deg + cluster.yaw_deg)
    phi_global_rad = np.radians(phi_rel_deg + cluster.pitch_deg)

    x = r * np.cos(phi_global_rad) * np.sin(theta_global_rad) + cluster.x_offset
    y = r * np.cos(phi_global_rad) * np.cos(theta_global_rad) + cluster.y_offset
    z = r * np.sin(phi_global_rad) + cluster.z_offset
    return float(x), float(y), float(z)


def process_cluster_telemetry(cluster: SensorCluster, room: Room):
    """Executes Implementations 1, 2, and 3 on incoming ESP32 cluster telemetry and logs per-sensor diagnostics."""
    data = cluster.raw_telemetry
    readings = data.get("readings", data) if isinstance(data, dict) else {}

    # --- 3.1 Implementation 1: Wake-on-Presence Power Management ---
    if not data or not data.get("awake", False):
        cluster.processed_state = {
            "status": "SLEEP (Low-Power Idle)",
            "timestamp": cluster.sensor_timestamp,
            "human_verified": False,
            "target_xyz": None,
            "intrusions": [],
            "individual_sensors": {
                "mmwave": {"received": "mmwave" in readings, "active": False},
                "thermal": {"received": "thermal" in readings, "active": False},
                "husky": {"received": "husky" in readings, "active": False},
            },
        }
        return

    mmwave = readings.get("mmwave", {}) or {}
    husky = readings.get("husky", {}) or {}
    thermal_flat = readings.get("thermal", []) or []

    # --- mmWave Processing ---
    mmwave_received = "mmwave" in readings and isinstance(mmwave, dict) and len(mmwave) > 0
    motion = bool(mmwave.get("motion", False))
    r_range = float(mmwave.get("range", mmwave.get("range_m", 0.0)))
    energy = int(mmwave.get("energy", 0))
    target_num = int(mmwave.get("targets", 0))
    radar_valid = motion and (target_num > 0) and (energy >= MIN_RADAR_ENERGY) and (r_range > 0.05)

    # --- Thermal Array Processing (32x24 Grid) ---
    thermal_received = len(thermal_flat) == 768
    thermal_presence = False
    theta_thermal, phi_thermal = 0.0, 0.0
    peak_temp, min_temp, avg_temp = 0.0, 0.0, 0.0
    human_pixel_count = 0

    if thermal_received:
        grid = np.array(thermal_flat, dtype=float).reshape((24, 32))
        peak_temp = float(np.max(grid))
        min_temp = float(np.min(grid))
        avg_temp = float(np.mean(grid))

        human_mask = (grid >= HUMAN_TEMP_MIN) & (grid <= HUMAN_TEMP_MAX)
        human_pixel_count = int(np.sum(human_mask))
        if human_pixel_count > 0:
            thermal_presence = True
            y_indices, x_indices = np.where(human_mask)
            x_centroid = float(np.mean(x_indices))
            y_centroid = float(np.mean(y_indices))
            theta_thermal, phi_thermal = pixel_to_angles(
                x_centroid, y_centroid, 32.0, 24.0, cluster.mlx_fov_h, cluster.mlx_fov_v
            )

    # --- HuskyLens Visual Processing (320x240 Grid) ---
    husky_received = "husky" in readings and isinstance(husky, dict)
    husky_boxes = husky.get("boxes", [])
    husky_count = int(husky.get("count", len(husky_boxes)))
    visual_angles = []
    for box in husky_boxes:
        t_vis, p_vis = pixel_to_angles(
            float(box.get("x", 160)),
            float(box.get("y", 120)),
            320.0,
            240.0,
            cluster.husky_fov_h,
            cluster.husky_fov_v,
        )
        visual_angles.append((t_vis, p_vis))

    # --- 3.2 Implementation 2: False-Alarm Immunity & Human Verification ---
    angular_consensus = False
    matched_visual_angle = None

    if thermal_presence and husky_count > 0:
        for (t_vis, p_vis) in visual_angles:
            if abs(theta_thermal - t_vis) <= ANGULAR_TOLERANCE_DEG:
                angular_consensus = True
                matched_visual_angle = (t_vis, p_vis)
                break

    human_verified = bool(radar_valid and thermal_presence and angular_consensus)

    # --- 2.2 & 3.3 Polar-to-Cartesian Projection & Restricted Zone Geofencing ---
    target_xyz = None
    intrusions = []

    if (thermal_presence or radar_valid) and r_range > 0.05:
        x_proj, y_proj, z_proj = polar_to_cartesian(r_range, theta_thermal, phi_thermal, cluster)
        target_xyz = {"x": round(x_proj, 2), "y": round(y_proj, 2), "z": round(z_proj, 2)}

        for zone in room.restricted_zones:
            if zone.contains(x_proj, y_proj):
                intrusions.append({
                    "zone_id": zone.zone_id,
                    "zone_name": zone.name,
                    "confirmed_human": human_verified,
                    "visual_lock_theta": round(matched_visual_angle[0], 1) if matched_visual_angle else None,
                })

    cluster.processed_state = {
        "status": "ACTIVE FUSION",
        "human_verified": human_verified,
        "radar_valid": radar_valid,
        "thermal_presence": thermal_presence,
        "angular_consensus": angular_consensus,
        "peak_temp_c": round(peak_temp, 1),
        "radar_range_m": round(r_range, 2),
        "radar_energy": energy,
        "theta_thermal_deg": round(theta_thermal, 1),
        "phi_thermal_deg": round(phi_thermal, 1),
        "husky_targets": husky_count,
        "target_xyz": target_xyz,
        "intrusions": intrusions,
        "individual_sensors": {
            "mmwave": {
                "received": mmwave_received,
                "valid": radar_valid,
                "motion": motion,
                "targets": target_num,
                "range_m": round(r_range, 2),
                "energy": energy,
            },
            "thermal": {
                "received": thermal_received,
                "pixel_count": len(thermal_flat),
                "human_detected": thermal_presence,
                "human_pixels": human_pixel_count,
                "min_c": round(min_temp, 1),
                "avg_c": round(avg_temp, 1),
                "peak_c": round(peak_temp, 1),
                "theta_deg": round(theta_thermal, 1),
                "phi_deg": round(phi_thermal, 1),
            },
            "husky": {
                "received": husky_received,
                "count": husky_count,
                "boxes": husky_boxes,
                "visual_angles_deg": [
                    {"theta": round(t, 1), "phi": round(p, 1)} for t, p in visual_angles
                ],
            },
        },
    }


def update_room_heatmap(room: Room):
    """Fuses thermal arrays from all active clusters in the room onto a unified 2D floor heatmap."""
    room.heatmap = 22.0 + (room.heatmap - 22.0) * 0.65

    for cluster in room.clusters.values():
        if not cluster.awake:
            continue
        readings = cluster.raw_telemetry.get("readings", cluster.raw_telemetry)
        thermal_flat = readings.get("thermal", [])
        if len(thermal_flat) != 768:
            continue

        grid = np.array(thermal_flat, dtype=float).reshape((24, 32))
        mmwave = readings.get("mmwave", {})
        r_target = float(mmwave.get("range", mmwave.get("range_m", 2.0)))
        if r_target <= 0.1:
            r_target = 2.0

        col_max_temps = np.max(grid, axis=0)
        for col_idx, temp in enumerate(col_max_temps):
            if temp < 24.5:
                continue
            theta_col, _ = pixel_to_angles(col_idx, 12.0, 32.0, 24.0, cluster.mlx_fov_h, cluster.mlx_fov_v)
            x, y, _ = polar_to_cartesian(r_target, theta_col, 0.0, cluster)

            gx = int(x / room.resolution)
            gy = int(y / room.resolution)
            if 0 <= gx < room.grid_w and 0 <= gy < room.grid_h:
                room.heatmap[gy, gx] = max(room.heatmap[gy, gx], float(temp))