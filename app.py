from contextlib import asynccontextmanager
import json
import os
import socket
import threading
import numpy as np
import uvicorn
from fastapi import FastAPI
from fastapi.responses import FileResponse
from pydantic import BaseModel

from models import Room, SensorCluster, RestrictedZone
from algorithms import process_cluster_telemetry, update_room_heatmap

CONFIG_FILE = "config.json"
UDP_IP = "0.0.0.0"
UDP_PORT = 5005

rooms: dict[str, Room] = {}
cluster_to_room: dict[str, str] = {}

def save_config():
    data = {"rooms": []}
    for r in rooms.values():
        data["rooms"].append({
            "room_id": r.room_id, "name": r.name,
            "width_x": r.width_x, "length_y": r.length_y, "height_z": r.height_z,
            "clusters": [
                {
                    "cluster_id": c.cluster_id, "room_id": c.room_id,
                    "x_offset": round(c.x_offset, 2), "y_offset": round(c.y_offset, 2), "z_offset": round(c.z_offset, 2),
                    "yaw_deg": round(c.yaw_deg, 1), "pitch_deg": round(c.pitch_deg, 1)
                } for c in r.clusters.values()
            ],
            "restricted_zones": [vars(z) for z in r.restricted_zones]
        })
    with open(CONFIG_FILE, "w") as f:
        json.dump(data, f, indent=2)

def load_config():
    if not os.path.exists(CONFIG_FILE):
        default_room = Room("ROOM_01", "Main Lab Room", 6.0, 6.0, 3.0)
        default_room.add_zone(RestrictedZone("ZONE_01", "Server Rack Area", 3.5, 5.5, 3.5, 5.5))
        default_cluster = SensorCluster("ESP32_NODE_01", "ROOM_01", x_offset=3.0, y_offset=0.3, z_offset=1.5, yaw_deg=15.0)
        default_room.add_cluster(default_cluster)
        rooms["ROOM_01"] = default_room
        cluster_to_room["ESP32_NODE_01"] = "ROOM_01"
        save_config()
        return

    with open(CONFIG_FILE, "r") as f:
        data = json.load(f)
    for r_data in data.get("rooms", []):
        room = Room(r_data["room_id"], r_data["name"], r_data["width_x"], r_data["length_y"], r_data["height_z"])
        for z_data in r_data.get("restricted_zones", []):
            room.add_zone(RestrictedZone(**z_data))
        for c_data in r_data.get("clusters", []):
            cluster = SensorCluster(**c_data)
            room.add_cluster(cluster)
            cluster_to_room[cluster.cluster_id] = room.room_id
        rooms[room.room_id] = room

def udp_listener_thread():
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind((UDP_IP, UDP_PORT))
    print(f"[UDP Server] Listening for ESP32 clusters on {UDP_IP}:{UDP_PORT}...")
    
    # Buffer to reassemble multi-chunk UDP strings per ESP32 IP address
    ip_buffers: dict[str, str] = {}

    while True:
        try:
            data, addr = sock.recvfrom(65535)
            chunk = data.decode("utf-8", errors="ignore").strip()
            src_ip = addr[0]

            # Case 1: Complete JSON packet in a single datagram
            if chunk.startswith("{") and chunk.endswith("}"):
                full_json_str = chunk
                ip_buffers[src_ip] = ""
            # Case 2: First chunk of a split ESP32 packet
            elif chunk.startswith("{"):
                ip_buffers[src_ip] = chunk
                continue
            # Case 3: Middle or final chunk of a split ESP32 packet
            else:
                ip_buffers[src_ip] = ip_buffers.get(src_ip, "") + chunk
                if not ip_buffers[src_ip].endswith("}"):
                    continue
                full_json_str = ip_buffers[src_ip]
                ip_buffers[src_ip] = ""

            # Sanitize any "nan" or "inf" float strings from MLX90640
            full_json_str = full_json_str.replace("nan", "22.0").replace("NAN", "22.0")

            payload = json.loads(full_json_str)
            cid = payload.get("cluster_id")
            if not cid:
                continue

            # ==============================================================
            # DATA NORMALIZATION: Convert Isaac Sim payload to ESP32 format
            # ==============================================================
            # 1. Flatten Thermal Array
            if isinstance(payload.get("thermal"), dict):
                payload["thermal"] = payload["thermal"].get("pixels_c", [])
                
            # 2. Rename HuskyLens Keys
            husky = payload.get("husky", {})
            if "boxes" in husky:
                for box in husky["boxes"]:
                    if "xCenter" in box:
                        box["x"] = box.pop("xCenter")
                        box["y"] = box.pop("yCenter")
                        box["w"] = box.pop("width")
                        box["h"] = box.pop("height")
                    if "ID" in box:
                        box["id"] = box.pop("ID")
                        
            # 3. Rename mmWave Range
            mmwave = payload.get("mmwave", {})
            if "range_m" in mmwave:
                mmwave["range"] = mmwave.pop("range_m")
            # ==============================================================

            print(f"[UDP Packet] {len(full_json_str)} bytes from {cid} ({src_ip}) | Awake: {payload.get('awake')} | Time: {payload.get('packet_unix_timestamp_ms')}")

            if cid not in cluster_to_room and len(rooms) > 0:
                first_room_id = next(iter(rooms.keys()))
                new_cluster = SensorCluster(cluster_id=cid, room_id=first_room_id, x_offset=1.0, y_offset=1.0)
                rooms[first_room_id].add_cluster(new_cluster)
                cluster_to_room[cid] = first_room_id
                save_config()

            if cid in cluster_to_room:
                room = rooms[cluster_to_room[cid]]
                cluster = room.clusters[cid]
                cluster.update_telemetry(payload)
                process_cluster_telemetry(cluster, room)
                update_room_heatmap(room)
        except Exception as e:
            print(f"[UDP Error] {e}")

@asynccontextmanager
async def lifespan(app: FastAPI):
    load_config()
    t = threading.Thread(target=udp_listener_thread, daemon=True)
    t.start()
    yield

app = FastAPI(title="Multi-Sensor Fusion Hub", lifespan=lifespan)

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

@app.get("/api/state")
def get_state():
    return {"rooms": {rid: r.to_dict() for rid, r in rooms.items()}}

@app.post("/api/room")
def create_or_update_room(req: RoomCreateReq):
    if req.room_id in rooms:
        r = rooms[req.room_id]
        r.name, r.width_x, r.length_y, r.height_z = req.name, req.width_x, req.length_y, req.height_z
    else:
        rooms[req.room_id] = Room(req.room_id, req.name, req.width_x, req.length_y, req.height_z)
    save_config()
    return {"status": "ok"}

@app.post("/api/cluster")
def create_or_update_cluster(req: ClusterPoseReq):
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
            cluster_id=req.cluster_id, room_id=req.room_id,
            x_offset=req.x_offset, y_offset=req.y_offset, z_offset=req.z_offset,
            yaw_deg=req.yaw_deg, pitch_deg=req.pitch_deg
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
    if req.room_id in rooms:
        room = rooms[req.room_id]
        room.restricted_zones = [z for z in room.restricted_zones if z.zone_id != req.zone_id]
        room.add_zone(RestrictedZone(
            req.zone_id, req.name,
            round(min(req.x_min, req.x_max), 2), round(max(req.x_min, req.x_max), 2),
            round(min(req.y_min, req.y_max), 2), round(max(req.y_min, req.y_max), 2)
        ))
        save_config()
    return {"status": "ok"}

@app.post("/api/zone/delete")
def delete_zone(req: ZoneDeleteReq):
    if req.room_id in rooms:
        room = rooms[req.room_id]
        room.restricted_zones = [z for z in room.restricted_zones if z.zone_id != req.zone_id]
        save_config()
    return {"status": "ok"}

@app.post("/api/simulate")
def simulate_packet(req: SimPacketReq):
    if req.cluster_id not in cluster_to_room:
        return {"error": "Cluster not registered"}
    room = rooms[cluster_to_room[req.cluster_id]]
    cluster = room.clusters[req.cluster_id]

    if req.mode == "sleep":
        payload = {"cluster_id": req.cluster_id, "awake": False, "mmwave": {"motion": False, "targets": 0, "range": 0, "energy": 0}}
    elif req.mode == "false_alarm_fan":
        thermal = np.round(np.random.normal(22.8, 0.3, 768), 1).tolist()
        payload = {
            "cluster_id": req.cluster_id, "awake": True,
            "mmwave": {"motion": True, "targets": 1, "range": 3.0, "energy": 120},
            "husky": {"count": 0, "boxes": []},
            "thermal": thermal
        }
    else:
        grid = np.random.normal(22.4, 0.25, (24, 32))
        for r in range(6, 19):
            for c in range(14, 22):
                dist = np.hypot((r - 12) / 5.0, (c - 17.5) / 3.0)
                if dist <= 1.0:
                    grid[r, c] = 31.5 + (4.5 * (1.0 - dist))
        payload = {
            "cluster_id": req.cluster_id, "awake": True,
            "mmwave": {"motion": True, "targets": 1, "range": 3.8, "energy": 350},
            "husky": {"count": 1, "boxes": [{"x": 175, "y": 120, "w": 55, "h": 110, "id": 1}]},
            "thermal": np.round(grid.flatten(), 1).tolist()
        }

    cluster.update_telemetry(payload)
    process_cluster_telemetry(cluster, room)
    update_room_heatmap(room)
    return {"status": "simulated"}

@app.get("/")
def serve_gui():
    return FileResponse("index.html")

if __name__ == "__main__":
    uvicorn.run(app, host="0.0.0.0", port=8000)