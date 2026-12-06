"""
mission_io.py — Parser, Terrarium DEM elevation decoder, & persistence layer for Mission Planner (.waypoints) and PX4 (.ulg).
Strictly isolated inside studio/ — zero writes to core firmware directories.
"""

from __future__ import annotations

import bisect
import io
import json
import math
import urllib.request
from pathlib import Path
from typing import Any

from PIL import Image

STUDIO_DIR = Path(__file__).resolve().parent
CACHE_DIR = STUDIO_DIR / "cache"
DEM_CACHE_DIR = CACHE_DIR / "dem_tiles"
ACTIVE_MISSION_FILE = CACHE_DIR / "active_mission.json"

# Standard MAVLink / ArduPilot Mission Planner MAV_CMD IDs
CMD_ID_TO_NAME: dict[int, str] = {
    16: "WAYPOINT",
    22: "TAKEOFF",
    18: "LOITER_TURNS",
    19: "LOITER_TIME",
    93: "DELAY",
    20: "RETURN_TO_LAUNCH",
    21: "LAND",
    115: "CONDITION_YAW",
}

CMD_NAME_TO_ID: dict[str, int] = {v: k for k, v in CMD_ID_TO_NAME.items()}
NON_POSITIONAL_CMDS = {"DELAY", "RETURN_TO_LAUNCH", "CONDITION_YAW"}

# In-memory cache of recently decoded Terrarium DEM tiles (256x256 RGB)
_DEM_TILE_MEM: dict[tuple[int, int, int], Image.Image] = {}


def _safe_float(val: Any, default: float = 0.0) -> float:
    try:
        f = float(val)
        return f if math.isfinite(f) else default
    except (TypeError, ValueError):
        return default


def _quat_to_euler_deg(w: float, x: float, y: float, z: float) -> tuple[float, float, float]:
    """Convert PX4 NED quaternion (w, x, y, z) to (roll_deg, pitch_deg, yaw_deg)."""
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.degrees(math.atan2(sinr_cosp, cosr_cosp))

    sinp = 2.0 * (w * y - z * x)
    if abs(sinp) >= 1.0:
        pitch = math.degrees(math.copysign(math.pi / 2.0, sinp))
    else:
        pitch = math.degrees(math.asin(sinp))

    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = (math.degrees(math.atan2(siny_cosp, cosy_cosp)) + 360.0) % 360.0
    return (round(roll, 2), round(pitch, 2), round(yaw, 2))


def _load_terrarium_tile(z: int, tx: int, ty: int) -> Image.Image | None:
    key = (z, tx, ty)
    if key in _DEM_TILE_MEM:
        return _DEM_TILE_MEM[key]

    DEM_CACHE_DIR.mkdir(parents=True, exist_ok=True)
    cache_path = DEM_CACHE_DIR / f"{z}_{tx}_{ty}.png"
    raw_bytes: bytes | None = None

    if cache_path.exists() and cache_path.stat().st_size > 100:
        raw_bytes = cache_path.read_bytes()
    else:
        url = f"https://s3.amazonaws.com/elevation-tiles-prod/terrarium/{z}/{tx}/{ty}.png"
        try:
            req = urllib.request.Request(url, headers={"User-Agent": "AntiJamSpoofStudio/1.0"})
            with urllib.request.urlopen(req, timeout=8) as resp:
                raw_bytes = resp.read()
            if len(raw_bytes) > 100:
                cache_path.write_bytes(raw_bytes)
        except Exception:
            return None

    if not raw_bytes:
        return None
    try:
        im = Image.open(io.BytesIO(raw_bytes)).convert("RGB")
        if len(_DEM_TILE_MEM) > 32:
            _DEM_TILE_MEM.clear()
        _DEM_TILE_MEM[key] = im
        return im
    except Exception:
        return None


def get_elevation_asl(lat: float, lon: float, zoom: int = 12) -> float | None:
    """
    Decode real-world terrain elevation (meters ASL / MSL) from free AWS Terrarium DEM tiles.
    Formula: elevation_m = (R * 256 + G + B / 256) - 32768
    """
    if not (math.isfinite(lat) and math.isfinite(lon)):
        return None
    lat_c = max(-85.0, min(85.0, float(lat)))
    lon_c = ((float(lon) + 180.0) % 360.0) - 180.0

    n = 1 << zoom
    fx = (lon_c + 180.0) / 360.0 * n
    lat_rad = math.radians(lat_c)
    fy = (1.0 - math.asinh(math.tan(lat_rad)) / math.pi) / 2.0 * n

    tx = int(math.floor(fx)) % n
    ty = max(0, min(n - 1, int(math.floor(fy))))
    im = _load_terrarium_tile(zoom, tx, ty)
    if im is None:
        return None

    w, h = im.size
    px = (fx - math.floor(fx)) * (w - 1)
    py = (fy - math.floor(fy)) * (h - 1)
    x0 = max(0, min(w - 1, int(math.floor(px))))
    y0 = max(0, min(h - 1, int(math.floor(py))))
    x1 = min(w - 1, x0 + 1)
    y1 = min(h - 1, y0 + 1)
    dx = px - x0
    dy = py - y0

    def _dec(rgb: tuple[int, int, int]) -> float:
        return (rgb[0] * 256.0 + rgb[1] + rgb[2] / 256.0) - 32768.0

    e00 = _dec(im.getpixel((x0, y0)))
    e10 = _dec(im.getpixel((x1, y0)))
    e01 = _dec(im.getpixel((x0, y1)))
    e11 = _dec(im.getpixel((x1, y1)))
    top = e00 * (1.0 - dx) + e10 * dx
    bot = e01 * (1.0 - dx) + e11 * dx
    return round(top * (1.0 - dy) + bot * dy, 2)


def get_elevations_batch(points: list[list[float]], zoom: int = 12) -> list[float | None]:
    out: list[float | None] = []
    for pt in points:
        if isinstance(pt, (list, tuple)) and len(pt) >= 2:
            out.append(get_elevation_asl(_safe_float(pt[0], math.nan), _safe_float(pt[1], math.nan), zoom=zoom))
        else:
            out.append(None)
    return out


def _rdp_simplify_enu(pts: list[tuple[float, float, float, float, float]], eps_m: float) -> list[int]:
    n = len(pts)
    if n <= 2:
        return list(range(n))

    keep = [False] * n
    keep[0] = True
    keep[-1] = True
    stack = [(0, n - 1)]

    while stack:
        a, b = stack.pop()
        if b - a <= 1:
            continue
        ax, ay = pts[a][0], pts[a][1]
        bx, by = pts[b][0], pts[b][1]
        dx = bx - ax
        dy = by - ay
        seg_len_sq = dx * dx + dy * dy

        max_d = -1.0
        idx = -1
        for i in range(a + 1, b):
            px, py = pts[i][0], pts[i][1]
            if seg_len_sq < 1e-9:
                d = math.hypot(px - ax, py - ay)
            else:
                t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / seg_len_sq))
                proj_x = ax + t * dx
                proj_y = ay + t * dy
                d = math.hypot(px - proj_x, py - proj_y)
            if d > max_d:
                max_d = d
                idx = i

        if max_d > eps_m and idx != -1:
            keep[idx] = True
            stack.append((a, idx))
            stack.append((idx, b))

    return [i for i, flag in enumerate(keep) if flag]


def parse_waypoints_text(text: str) -> dict[str, Any]:
    """Parse ArduPilot / Mission Planner QGC WPL 110 (.waypoints / .txt) content."""
    lines = [ln.strip() for ln in text.splitlines() if ln.strip()]
    if not lines:
        raise ValueError("The .waypoints file is empty.")

    start_idx = 0
    if lines[0].upper().startswith("QGC WPL"):
        start_idx = 1

    home: dict[str, float] | None = None
    waypoints: list[dict[str, Any]] = []
    detected_frame = "Relative"
    detected_loiter_r = 45.0
    detected_wp_r = 30.0
    detected_alt = 100.0

    for row_idx, ln in enumerate(lines[start_idx:]):
        parts = ln.replace(",", "\t").split()
        if len(parts) < 11:
            continue
        seq = int(_safe_float(parts[0], row_idx))
        frame_id = int(_safe_float(parts[2], 3))
        cmd_id = int(_safe_float(parts[3], 16))
        p1 = _safe_float(parts[4], 0.0)
        p2 = _safe_float(parts[5], 0.0)
        p3 = _safe_float(parts[6], 0.0)
        lat = _safe_float(parts[8], 0.0)
        lon = _safe_float(parts[9], 0.0)
        alt = _safe_float(parts[10], 0.0)

        if seq == 0 and home is None and (abs(lat) > 1e-6 or abs(lon) > 1e-6):
            home = {"lat": round(lat, 7), "lon": round(lon, 7), "alt": round(alt, 2)}
            continue

        cmd_name = CMD_ID_TO_NAME.get(cmd_id, "WAYPOINT")
        if frame_id == 0:
            detected_frame = "Absolute"
        elif frame_id == 3:
            detected_frame = "Relative"

        if cmd_name == "WAYPOINT":
            param = round(p2 if p2 > 0 else p1, 1)
            if p2 > 0:
                detected_wp_r = p2
        elif cmd_name == "TAKEOFF":
            param = round(p1 if p1 > 0 else 15.0, 1)
        elif cmd_name == "LOITER_TURNS":
            param = round(p1 if p1 > 0 else 2.0, 1)
            if abs(p3) > 1.0:
                detected_loiter_r = abs(p3)
        elif cmd_name == "LOITER_TIME":
            param = round(p1 if p1 > 0 else 30.0, 1)
            if abs(p3) > 1.0:
                detected_loiter_r = abs(p3)
        elif cmd_name == "DELAY":
            param = round(p1 if p1 > 0 else 10.0, 1)
        elif cmd_name == "CONDITION_YAW":
            param = round(p1 % 360.0, 1)
        else:
            param = 0.0

        if alt > 0 and detected_alt == 100.0:
            detected_alt = round(alt, 1)

        waypoints.append(
            {
                "command": cmd_name,
                "lat": None if cmd_name in NON_POSITIONAL_CMDS else round(lat, 7),
                "lon": None if cmd_name in NON_POSITIONAL_CMDS else round(lon, 7),
                "alt": None if cmd_name in ("DELAY", "CONDITION_YAW") else round(alt, 1),
                "param": param,
            }
        )

    if home is None:
        for wp in waypoints:
            if wp["lat"] is not None and wp["lon"] is not None:
                home = {"lat": wp["lat"], "lon": wp["lon"], "alt": 0.0}
                break

    if home is not None:
        dem = get_elevation_asl(home["lat"], home["lon"])
        if dem is not None:
            home["terrainAsl"] = dem

    return {
        "source": "waypoints",
        "home": home,
        "params": {
            "defaultAlt": round(detected_alt, 1),
            "cruiseSpeed": 15.0,
            "wpRadius": round(detected_wp_r, 1),
            "loiterRadius": round(detected_loiter_r, 1),
            "frame": detected_frame,
        },
        "waypoints": waypoints,
        "rawTrack": [],
    }


def parse_ulg_bytes(raw_bytes: bytes) -> dict[str, Any]:
    """Parse PX4 .ulg file into editable Mission waypoints PLUS real time-series kinematics (speed, altitude, attitude)."""
    from pyulog import ULog

    topics = [
        "home_position",
        "vehicle_global_position",
        "vehicle_gps_position",
        "sensor_gps",
        "vehicle_attitude",
    ]
    ulog = ULog(io.BytesIO(raw_bytes), topics)
    by_name = {d.name: d.data for d in ulog.data_list}

    home: dict[str, float] | None = None
    if "home_position" in by_name:
        hp = by_name["home_position"]
        if len(hp.get("lat", [])) > 0:
            h_lat = float(hp["lat"][0])
            h_lon = float(hp["lon"][0])
            h_alt = float(hp["alt"][0]) if "alt" in hp else 0.0
            if math.isfinite(h_lat) and math.isfinite(h_lon) and (abs(h_lat) > 1e-5 or abs(h_lon) > 1e-5):
                home = {"lat": round(h_lat, 7), "lon": round(h_lon, 7), "alt": round(h_alt, 2)}

    ts_list: list[float] = []
    lats: list[float] = []
    lons: list[float] = []
    alts: list[float] = []
    speeds: list[float] = []

    if "vehicle_global_position" in by_name:
        g = by_name["vehicle_global_position"]
        raw_ts = g.get("timestamp", [])
        raw_lat = g.get("lat", [])
        raw_lon = g.get("lon", [])
        raw_alt = g.get("alt", [])
        for i in range(min(len(raw_lat), len(raw_lon))):
            la = float(raw_lat[i])
            lo = float(raw_lon[i])
            al = float(raw_alt[i]) if i < len(raw_alt) else 0.0
            t_us = float(raw_ts[i]) if i < len(raw_ts) else float(i * 100_000)
            if math.isfinite(la) and math.isfinite(lo) and (abs(la) > 1e-5 or abs(lo) > 1e-5):
                ts_list.append(t_us)
                lats.append(la)
                lons.append(lo)
                alts.append(al if math.isfinite(al) else 0.0)

    if not lats:
        for topic in ("vehicle_gps_position", "sensor_gps"):
            if topic not in by_name:
                continue
            g = by_name[topic]
            raw_ts = g.get("timestamp", [])
            if "latitude_deg" in g and "longitude_deg" in g:
                raw_lat = g["latitude_deg"]
                raw_lon = g["longitude_deg"]
                scale = 1.0
                raw_alt = g.get("altitude_msl_m", [])
                alt_scale = 1.0
            elif "lat" in g and "lon" in g:
                raw_lat = g["lat"]
                raw_lon = g["lon"]
                scale = 1e-7 if max((abs(float(v)) for v in raw_lat[:10]), default=0) > 180 else 1.0
                raw_alt = g.get("alt", [])
                alt_scale = 1e-3 if scale < 1.0 else 1.0
            else:
                continue

            for i in range(min(len(raw_lat), len(raw_lon))):
                la = float(raw_lat[i]) * scale
                lo = float(raw_lon[i]) * scale
                al = (float(raw_alt[i]) * alt_scale) if i < len(raw_alt) else 0.0
                t_us = float(raw_ts[i]) if i < len(raw_ts) else float(i * 100_000)
                if math.isfinite(la) and math.isfinite(lo) and (abs(la) > 1e-5 or abs(lo) > 1e-5):
                    ts_list.append(t_us)
                    lats.append(la)
                    lons.append(lo)
                    alts.append(al if math.isfinite(al) else 0.0)
            if lats:
                break

    if "vehicle_gps_position" in by_name:
        v_arr = by_name["vehicle_gps_position"].get("vel_m_s", [])
        speeds = [float(v) for v in v_arr if math.isfinite(float(v)) and float(v) > 1.5]

    if not lats:
        raise ValueError("No valid GPS / global position data found in the .ulg file.")

    if home is None:
        home = {"lat": round(lats[0], 7), "lon": round(lons[0], 7), "alt": round(alts[0], 2)}

    dem_home = get_elevation_asl(home["lat"], home["lon"])
    if dem_home is not None:
        home["terrainAsl"] = dem_home

    base_lat = home["lat"]
    base_lon = home["lon"]
    base_alt = home["alt"]
    m_per_deg_lat = 111132.92
    m_per_deg_lon = 111319.49 * math.cos(math.radians(base_lat))

    enu_pts: list[tuple[float, float, float, float, float]] = []
    for la, lo, al in zip(lats, lons, alts):
        x = (lo - base_lon) * m_per_deg_lon
        y = (la - base_lat) * m_per_deg_lat
        rel_alt = max(0.0, al - base_alt)
        enu_pts.append((x, y, la, lo, rel_alt))

    # Build real time-series kinematics track (downsampled cleanly to <= 320 samples)
    att_ts: list[float] = []
    att_q: tuple[Any, Any, Any, Any] | None = None
    if "vehicle_attitude" in by_name:
        va = by_name["vehicle_attitude"]
        if all(k in va for k in ("timestamp", "q[0]", "q[1]", "q[2]", "q[3]")):
            att_ts = [float(t) for t in va["timestamp"]]
            att_q = (va["q[0]"], va["q[1]"], va["q[2]"], va["q[3]"])

    gps_ts: list[float] = []
    gps_spd: Any = None
    if "vehicle_gps_position" in by_name and "vel_m_s" in by_name["vehicle_gps_position"]:
        vg = by_name["vehicle_gps_position"]
        gps_ts = [float(t) for t in vg["timestamp"]]
        gps_spd = vg["vel_m_s"]

    n_raw = len(lats)
    stride = max(1, n_raw // 300)
    t0_us = ts_list[0]
    raw_track: list[dict[str, float]] = []
    for i in range(0, n_raw, stride):
        t_sec = round((ts_list[i] - t0_us) * 1e-6, 3)
        rel_alt = max(0.0, alts[i] - base_alt)

        roll_d, pitch_d, yaw_d = 0.0, 0.0, 0.0
        if att_ts and att_q is not None:
            ai = bisect.bisect_left(att_ts, ts_list[i])
            ai = min(len(att_ts) - 1, max(0, ai))
            roll_d, pitch_d, yaw_d = _quat_to_euler_deg(
                float(att_q[0][ai]),
                float(att_q[1][ai]),
                float(att_q[2][ai]),
                float(att_q[3][ai]),
            )

        spd = 0.0
        if gps_ts and gps_spd is not None:
            gi = bisect.bisect_left(gps_ts, ts_list[i])
            gi = min(len(gps_ts) - 1, max(0, gi))
            spd = round(max(0.0, _safe_float(gps_spd[gi], 0.0)), 2)

        raw_track.append(
            {
                "t": t_sec,
                "lat": round(lats[i], 7),
                "lon": round(lons[i], 7),
                "alt": round(rel_alt, 2),
                "altMsl": round(alts[i], 2),
                "speed": spd,
                "roll": roll_d,
                "pitch": pitch_d,
                "yaw": yaw_d,
            }
        )

    # Adaptive RDP tolerance to produce ~12-32 crisp editable mission waypoints
    kept_indices = _rdp_simplify_enu(enu_pts, eps_m=6.0)
    for tol in (10.0, 16.0, 25.0, 40.0):
        if len(kept_indices) <= 32:
            break
        kept_indices = _rdp_simplify_enu(enu_pts, eps_m=tol)

    cleaned: list[tuple[float, float, float, float, float]] = []
    for idx in kept_indices:
        pt = enu_pts[idx]
        if cleaned:
            prev = cleaned[-1]
            if math.hypot(pt[0] - prev[0], pt[1] - prev[1]) < 3.0 and abs(pt[4] - prev[4]) < 2.0:
                continue
        cleaned.append(pt)

    if not cleaned:
        cleaned = [enu_pts[0]]

    waypoints: list[dict[str, Any]] = []
    max_alt = max((p[4] for p in cleaned), default=30.0)
    default_alt = round(max(10.0, max_alt), 1)
    cruise_speed = round(sum(speeds) / len(speeds), 1) if speeds else 12.0

    for i, (_x, _y, la, lo, rel_alt) in enumerate(cleaned):
        if i == 0:
            cmd = "TAKEOFF"
            alt_val = round(max(rel_alt, min(default_alt, 20.0)), 1)
            param = 15.0
        elif i == len(cleaned) - 1 and len(cleaned) > 2:
            cmd = "LAND"
            alt_val = 0.0
            param = 0.0
        else:
            cmd = "WAYPOINT"
            alt_val = round(max(5.0, rel_alt), 1)
            param = 0.0
        waypoints.append(
            {
                "command": cmd,
                "lat": round(la, 7),
                "lon": round(lo, 7),
                "alt": alt_val,
                "param": param,
            }
        )

    return {
        "source": "ulg",
        "rawSampleCount": len(lats),
        "home": home,
        "params": {
            "defaultAlt": default_alt,
            "cruiseSpeed": max(2.0, cruise_speed),
            "wpRadius": 15.0,
            "loiterRadius": 35.0,
            "frame": "Relative",
        },
        "waypoints": waypoints,
        "rawTrack": raw_track,
    }


def save_active_mission(payload: dict[str, Any]) -> Path:
    CACHE_DIR.mkdir(parents=True, exist_ok=True)
    ACTIVE_MISSION_FILE.write_text(
        json.dumps(payload, ensure_ascii=False, indent=2),
        encoding="utf-8",
    )
    return ACTIVE_MISSION_FILE


def load_active_mission() -> dict[str, Any] | None:
    if not ACTIVE_MISSION_FILE.exists():
        return None
    try:
        return json.loads(ACTIVE_MISSION_FILE.read_text(encoding="utf-8"))
    except Exception:
        return None
