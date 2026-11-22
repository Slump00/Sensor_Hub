from contextlib import asynccontextmanager
import json
import os
import threading
import time
from typing import Any, Dict, Optional

import numpy as np
import uvicorn
from fastapi import FastAPI, HTTPException, Request
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import FileResponse
from pydantic import BaseModel

from models import Room, SensorCluster, RestrictedZone
from algorithms import process_cluster_telemetry, update_room_heatmap

CONFIG_FILE = "config.json"

rooms: Dict[str, Room] = {}
cluster_to_room: Dict[str, str] = {}
state_lock = threading.Lock()


def save_config():
    data = {"rooms": []}
    for r in rooms.values():
        data["rooms"].append({
            "room_id": r.room_id,
            "name": r.name,
            "width_x": r.width_x,
            "length_y": r.length_y,
            "height_z": r.height_z,
            "clusters": [
                {
                    "cluster_id": c.cluster_id,
                    "room_id": c.room_id,
                    "x_offset": round(c.x_offset, 2),
                    "y_offset": round(c.y_offset, 2),
                    "z_offset": round(c.z_offset, 2),
                    "yaw_deg": round(c.yaw_deg, 1),
                    "pitch_deg": round(c.pitch_deg, 1),
                }
                for c in r.clusters.values()
            ],
            "restricted_zones": [vars(z) for z in r.restricted_zones],
        })
    with open(CONFIG_FILE, "w") as f:
        json.dump(data, f, indent=2)


def load_config():
    if not os.path.exists(CONFIG_FILE):
        default_room = Room("ROOM_01", "Main Lab Room", 6.0, 6.0, 3.0)
        default_room.add_zone(RestrictedZone("ZONE_01", "Server Rack Area", 3.5, 5.5, 3.5, 5.5))
        default_cluster = SensorCluster(
            "ESP32_NODE_01", "ROOM_01", x_offset=3.0, y_offset=0.3, z_offset=1.5, yaw_deg=15.0
        )
        default_room.add_cluster(default_cluster)
        rooms["ROOM_01"] = default_room
        cluster_to_room["ESP32_NODE_01"] = "ROOM_01"
        save_config()
        return

    with open(CONFIG_FILE, "r") as f:
        data = json.load(f)
    for r_data in data.get("rooms", []):
        room = Room(
            r_data["room_id"], r_data["name"], r_data["width_x"], r_data["length_y"], r_data["height_z"]
        )
        for z_data in r_data.get("restricted_zones", []):
            room.add_zone(RestrictedZone(**z_data))
        for c_data in r_data.get("clusters", []):
            cluster = SensorCluster(**c_data)
            room.add_cluster(cluster)
            cluster_to_room[cluster.cluster_id] = room.room_id
        rooms[room.room_id] = room


def normalize_payload(payload: Dict[str, Any]) -> Dict[str, Any]:
    """Normalizes ESP32 HTTP, backend, and Isaac Sim payloads into a single consistent schema."""
    payload["awake"] = True
    readings = payload.get("readings", payload)

    # 1. Flatten Thermal Array
    thermal = readings.get("thermal")
    if isinstance(thermal, dict):
        readings["thermal"] = thermal.get("values", thermal.get("pixels_c", []))

    # 2. Rename HuskyLens Keys
    husky = readings.get("husky", {})
    if isinstance(husky, dict) and "boxes" in husky:
        for box in husky["boxes"]:
            if "xCenter" in box:
                box["x"] = box.pop("xCenter")
                box["y"] = box.pop("yCenter")
                box["w"] = box.pop("width")
                box["h"] = box.pop("height")
            if "ID" in box:
                box["id"] = box.pop("ID")

    # 3. Normalize mmWave Range
    # 3. Normalize mmWave Range & Force True for testing
    mmwave = readings.get("mmwave")
    if not isinstance(mmwave, dict):
        mmwave = {}
    if "range_m" in mmwave and "range" not in mmwave:
        mmwave["range"] = mmwave["range_m"]
    mmwave["motion"] = True
    mmwave["targets"] = max(int(mmwave.get("targets", 0)), 1)
    mmwave["energy"] = max(int(mmwave.get("energy", 0)), 50)
    readings["mmwave"] = mmwave


    # Always expose thermal, mmwave, and husky at the top level for index.html
    if "readings" in payload:
        payload["readings"] = readings
    payload.update(readings)

    return payload


def ingest_cluster_payload(payload: Dict[str, Any], source_ip: Optional[str] = None) -> Dict[str, Any]:
    """Thread-safe ingestion for any cluster over HTTP."""
    payload = normalize_payload(payload)
    cid = payload.get("cluster_id")
    if not cid:
        raise HTTPException(status_code=400, detail="Missing 'cluster_id' in payload.")

    with state_lock:
        if cid not in cluster_to_room:
            target_room_id = payload.get("room_id")
            if not target_room_id or target_room_id not in rooms:
                if not rooms:
                    raise HTTPException(status_code=400, detail="No rooms configured.")
                target_room_id = next(iter(rooms.keys()))

            # Space out auto-registered clusters slightly so they don't stack on top of each other
            existing_count = len(rooms[target_room_id].clusters)
            new_cluster = SensorCluster(
                cluster_id=cid,
                room_id=target_room_id,
                x_offset=round(1.0 + (existing_count * 1.0) % max(1.0, rooms[target_room_id].width_x - 1.0), 2),
                y_offset=1.0,
            )
            rooms[target_room_id].add_cluster(new_cluster)
            cluster_to_room[cid] = target_room_id
            save_config()

        room = rooms[cluster_to_room[cid]]
        cluster = room.clusters[cid]
        cluster.update_telemetry(payload, source_ip=source_ip)
        process_cluster_telemetry(cluster, room)
        update_room_heatmap(room)

        print(
            f"[HTTP Telemetry] cluster={cid} ({source_ip}) | room={room.room_id} | "
            f"awake={cluster.awake} | pkts={cluster.packet_count}"
        )

        return {
            "accepted": True,
            "cluster_id": cid,
            "room_id": room.room_id,
            "packet_count": cluster.packet_count,
            "individual_sensors": cluster.processed_state.get("individual_sensors", {}),
        }


@asynccontextmanager
async def lifespan(app: FastAPI):
    load_config()
    print("[HTTP Server] Ready to receive multi-cluster telemetry at POST /api/telemetry")
    yield


app = FastAPI(title="Multi-Sensor Fusion Hub (HTTP)", lifespan=lifespan)

app.add_middleware(
    CORSMiddleware,
    allow_origins=["*"],
    allow_methods=["*"],
    allow_headers=["*"],
)


class RoomCreateReq(BaseModel):
    room_id: str
    name: str
    width_x: float
    length_y: float
    height_z: float


class ClusterPoseReq(BaseModel):
    cluster_id: str
    room_id: str
    x_offset: float
    y_offset: float
    z_offset: float
    yaw_deg: float
    pitch_deg: float


class ZoneCreateReq(BaseModel):
    room_id: str
    zone_id: str
    name: str
    x_min: float
    x_max: float
    y_min: float
    y_max: float


class ZoneDeleteReq(BaseModel):
    room_id: str
    zone_id: str


class SimPacketReq(BaseModel):
    cluster_id: str
    mode: str


@app.post("/api/telemetry", status_code=201)
async def receive_http_telemetry(request: Request):
    """
    Receives HTTP POST telemetry from one or multiple ESP32 clusters.
    Accepts either a single JSON object or a JSON list of cluster payloads.
    Sanitizes raw 'nan'/'NAN' tokens from MLX90640 frames before parsing.
    """
    raw_bytes = await request.body()
    raw_text = raw_bytes.decode("utf-8", errors="ignore").replace("nan", "22.0").replace("NAN", "22.0")

    try:
        parsed = json.loads(raw_text)
    except json.JSONDecodeError as exc:
        raise HTTPException(status_code=400, detail=f"Invalid JSON payload: {exc}")

    src_ip = request.client.host if request.client else None

    if isinstance(parsed, list):
        results = [ingest_cluster_payload(item, source_ip=src_ip) for item in parsed]
        return {"accepted": True, "count": len(results), "results": results}

    if isinstance(parsed, dict):
        return ingest_cluster_payload(parsed, source_ip=src_ip)

    raise HTTPException(status_code=400, detail="Payload must be a JSON object or array.")


@app.get("/api/clusters")
def list_clusters():
    """Quick overview of all registered clusters, their online status, and packet counts."""
    with state_lock:
        summary = []
        now = time.time()
        for cid, rid in cluster_to_room.items():
            c = rooms[rid].clusters[cid]
            summary.append({
                "cluster_id": c.cluster_id,
                "room_id": c.room_id,
                "online": (now - c.last_seen) < 5.0,
                "awake": c.awake,
                "packet_count": c.packet_count,
                "source_ip": c.source_ip,
                "last_seen_ago_s": round(now - c.last_seen, 1) if c.last_seen > 0 else None,
            })
        return {"clusters": summary}


@app.get("/api/cluster/{cluster_id}/sensors")
def get_cluster_sensors(cluster_id: str):
    """Inspect all individual sensor outputs (mmwave, thermal, husky) for a specific cluster."""
    with state_lock:
        if cluster_id not in cluster_to_room:
            raise HTTPException(status_code=404, detail=f"Cluster '{cluster_id}' not found.")
        c = rooms[cluster_to_room[cluster_id]].clusters[cluster_id]
        return {
            "cluster_id": c.cluster_id,
            "room_id": c.room_id,
            "awake": c.awake,
            "packet_count": c.packet_count,
            "individual_sensors": c.processed_state.get("individual_sensors", {}),
            "fusion_summary": {
                "human_verified": c.processed_state.get("human_verified"),
                "target_xyz": c.processed_state.get("target_xyz"),
                "intrusions": c.processed_state.get("intrusions", []),
            },
        }


@app.get("/api/cluster/{cluster_id}/sensor/{sensor_type}")
def get_single_sensor(cluster_id: str, sensor_type: str):
    """Inspect a single sensor ('mmwave', 'thermal', or 'husky') for a specific cluster."""
    if sensor_type not in ("mmwave", "thermal", "husky"):
        raise HTTPException(status_code=400, detail="sensor_type must be 'mmwave', 'thermal', or 'husky'.")

    with state_lock:
        if cluster_id not in cluster_to_room:
            raise HTTPException(status_code=404, detail=f"Cluster '{cluster_id}' not found.")
        c = rooms[cluster_to_room[cluster_id]].clusters[cluster_id]
        readings = c.raw_telemetry.get("readings", c.raw_telemetry)
        return {
            "cluster_id": c.cluster_id,
            "sensor_type": sensor_type,
            "processed": c.processed_state.get("individual_sensors", {}).get(sensor_type, {}),
            "raw": readings.get(sensor_type),
        }


@app.get("/api/state")
def get_state():
    with state_lock:
        return {"rooms": {rid: r.to_dict() for rid, r in rooms.items()}}


@app.post("/api/room")
def create_or_update_room(req: RoomCreateReq):
    with state_lock:
        if req.room_id in rooms:
            r = rooms[req.room_id]
            r.name, r.width_x, r.length_y, r.height_z = req.name, req.width_x, req.length_y, req.height_z
        else:
            rooms[req.room_id] = Room(req.room_id, req.name, req.width_x, req.length_y, req.height_z)
        save_config()
    return {"status": "ok"}


@app.post("/api/cluster")
def create_or_update_cluster(req: ClusterPoseReq):
    with state_lock:
        if req.room_id not in rooms:
            return {"error": "Room not found"}

        existing_cluster = None
        if req.cluster_id in cluster_to_room:
            old_rid = cluster_to_room[req.cluster_id]
            existing_cluster = rooms[old_rid].clusters.pop(req.cluster_id, None)

        if existing_cluster:
            existing_cluster.room_id = req.room_id
            existing_cluster.x_offset = req.x_offset
            existing_cluster.y_offset = req.y_offset
            existing_cluster.z_offset = req.z_offset
            existing_cluster.yaw_deg = req.yaw_deg
            existing_cluster.pitch_deg = req.pitch_deg
            cluster = existing_cluster
        else:
            cluster = SensorCluster(
                cluster_id=req.cluster_id,
                room_id=req.room_id,
                x_offset=req.x_offset,
                y_offset=req.y_offset,
                z_offset=req.z_offset,
                yaw_deg=req.yaw_deg,
                pitch_deg=req.pitch_deg,
            )

        rooms[req.room_id].add_cluster(cluster)
        cluster_to_room[req.cluster_id] = req.room_id

        if cluster.raw_telemetry:
            process_cluster_telemetry(cluster, rooms[req.room_id])
            update_room_heatmap(rooms[req.room_id])

        save_config()
    return {"status": "ok"}


@app.post("/api/zone")
def create_zone(req: ZoneCreateReq):
    with state_lock:
        if req.room_id in rooms:
            room = rooms[req.room_id]
            room.restricted_zones = [z for z in room.restricted_zones if z.zone_id != req.zone_id]
            room.add_zone(
                RestrictedZone(
                    req.zone_id,
                    req.name,
                    round(min(req.x_min, req.x_max), 2),
                    round(max(req.x_min, req.x_max), 2),
                    round(min(req.y_min, req.y_max), 2),
                    round(max(req.y_min, req.y_max), 2),
                )
            )
            save_config()
    return {"status": "ok"}


@app.post("/api/zone/delete")
def delete_zone(req: ZoneDeleteReq):
    with state_lock:
        if req.room_id in rooms:
            room = rooms[req.room_id]
            room.restricted_zones = [z for z in room.restricted_zones if z.zone_id != req.zone_id]
            save_config()
    return {"status": "ok"}


@app.post("/api/simulate")
def simulate_packet(req: SimPacketReq):
    with state_lock:
        if req.cluster_id not in cluster_to_room:
            return {"error": "Cluster not registered"}
        room = rooms[cluster_to_room[req.cluster_id]]
        cluster = room.clusters[req.cluster_id]

        if req.mode == "sleep":
            payload = {
                "cluster_id": req.cluster_id,
                "awake": False,
                "mmwave": {"motion": False, "targets": 0, "range": 0, "energy": 0},
            }
        elif req.mode == "false_alarm_fan":
            thermal = np.round(np.random.normal(22.8, 0.3, 768), 1).tolist()
            payload = {
                "cluster_id": req.cluster_id,
                "awake": True,
                "mmwave": {"motion": True, "targets": 1, "range": 3.0, "energy": 120},
                "husky": {"count": 0, "boxes": []},
                "thermal": thermal,
            }
        else:
            grid = np.random.normal(22.4, 0.25, (24, 32))
            for r in range(6, 19):
                for c in range(14, 22):
                    dist = np.hypot((r - 12) / 5.0, (c - 17.5) / 3.0)
                    if dist <= 1.0:
                        grid[r, c] = 31.5 + (4.5 * (1.0 - dist))
            payload = {
                "cluster_id": req.cluster_id,
                "awake": True,
                "mmwave": {"motion": True, "targets": 1, "range": 3.8, "energy": 350},
                "husky": {"count": 1, "boxes": [{"x": 175, "y": 120, "w": 55, "h": 110, "id": 1}]},
                "thermal": np.round(grid.flatten(), 1).tolist(),
            }

        cluster.update_telemetry(payload, source_ip="simulator")
        process_cluster_telemetry(cluster, room)
        update_room_heatmap(room)
    return {"status": "simulated"}


@app.get("/")
def serve_gui():
    return FileResponse("index.html")


if __name__ == "__main__":
    uvicorn.run(app, host="0.0.0.0", port=8000)