"""
Mission-scoped 3D Environment & Uncapped Tree Synchronizer for Attack Mode.

- Computes Radio Horizon bounds (4/3 Effective Earth Radius) matching JammingPropagation
  so Attack Mode locks the map around the mission + full Radio Horizon (tens of km).
- Synchronizes ALL individual 3D trees (no 500/800/1200 cap) across the mission corridor
  using Meta/WRI 1m Global Canopy Height COGs (with Overpass fallback), reporting 0..100%
  progress to the Studio UI.
- Stores compact [lon, lat, height] offline cache under studio/cache/attack_env/<missionId>/
  and automatically deletes previous missions' offline caches whenever the mission changes.
"""

from __future__ import annotations

import hashlib
import json
import math
import re
import shutil
import sys
import threading
import time
import urllib.parse
import urllib.request
from pathlib import Path
from typing import Any

import numpy as np
from pyproj import Transformer

_STUDIO_DIR = Path(__file__).resolve().parent
_SCRIPTS_DIR = _STUDIO_DIR / "scripts"
if str(_SCRIPTS_DIR) not in sys.path:
    sys.path.insert(0, str(_SCRIPTS_DIR))

import extract_trees  # noqa: E402
import trees_feed  # noqa: E402

R_EARTH_EFF_43 = (4.0 / 3.0) * 6378137.0
METERS_PER_DEG_LAT = 111320.0
CORRIDOR_PAD_M = 750.0    # +-750 m around mission route for full uncapped 3D canopy sync
CHUNK_SPAN_DEG = 0.012    # ~1.3 km S3 COG chunk size

_JOBS_LOCK = threading.Lock()
_JOBS: dict[str, dict[str, Any]] = {}


def compute_radio_horizon_m(h_base_m: float = 10.0, h_mobile_m: float = 50.0) -> float:
    hb = max(1.0, float(h_base_m))
    hm = max(1.0, float(h_mobile_m))
    return math.sqrt(2.0 * R_EARTH_EFF_43 * hb) + math.sqrt(2.0 * R_EARTH_EFF_43 * hm)


def compute_mission_id(
    waypoints: list[dict[str, Any]],
    home: dict[str, Any] | None = None,
) -> str:
    if not waypoints:
        return "empty"
    parts: list[str] = []
    if isinstance(home, dict) and "lat" in home and "lon" in home:
        parts.append(f"H:{float(home['lat']):.6f},{float(home['lon']):.6f}")
    for wp in waypoints:
        if "lat" in wp and "lon" in wp:
            alt = float(wp.get("alt", 0.0) or 0.0)
            parts.append(f"{float(wp['lat']):.6f},{float(wp['lon']):.6f},{alt:.1f}")
    if not parts:
        return "empty"
    digest = hashlib.sha1("|".join(parts).encode("utf-8")).hexdigest()
    return digest[:12]


def cleanup_other_missions(env_root: Path, keep_mission_id: str) -> None:
    if not env_root.exists():
        return
    for child in env_root.iterdir():
        if child.is_dir() and child.name != keep_mission_id:
            shutil.rmtree(child, ignore_errors=True)
    with _JOBS_LOCK:
        stale = [k for k in _JOBS if k != keep_mission_id]
        for k in stale:
            _JOBS.pop(k, None)


def _expand_bbox_by_meters(
    west: float, south: float, east: float, north: float, pad_m: float
) -> list[float]:
    mid_lat = 0.5 * (south + north)
    cos_lat = max(1e-6, math.cos(math.radians(mid_lat)))
    dlat = pad_m / METERS_PER_DEG_LAT
    dlon = pad_m / (METERS_PER_DEG_LAT * cos_lat)
    return [
        round(max(-180.0, west - dlon), 6),
        round(max(-85.0, south - dlat), 6),
        round(min(180.0, east + dlon), 6),
        round(min(85.0, north + dlat), 6),
    ]


def _set_job(mission_id: str, **updates: Any) -> dict[str, Any]:
    with _JOBS_LOCK:
        cur = _JOBS.get(mission_id) or {}
        cur.update(updates)
        cur["updatedAt"] = time.time()
        _JOBS[mission_id] = cur
        return dict(cur)


def _extract_chunk_uncapped(
    cache_dir: Path,
    cw: float,
    cs: float,
    ce: float,
    cn: float,
) -> list[tuple[float, float, float]]:
    """Extract ALL trees (no 500/800/1200 cap) in [cw, cs, ce, cn] from S3 COG or Overpass."""
    import rasterio
    from rasterio.windows import from_bounds

    trees: list[tuple[float, float, float]] = []
    try:
        tiles = trees_feed._find_intersecting_tiles(cache_dir, cw, cs, ce, cn)
        if tiles:
            gdal_opts = {
                "AWS_NO_SIGN_REQUEST": "YES",
                "GDAL_DISABLE_READDIR_ON_OPEN": "EMPTY_DIR",
                "CPL_VSIL_CURL_ALLOWED_EXTENSIONS": ".tif",
                "CPL_VSIL_CURL_CHUNK_SIZE": "524288",
                "VSI_CACHE": "FALSE",
                "GDAL_HTTP_TIMEOUT": "15",
                "GDAL_HTTP_MAX_RETRY": "3",
                "GDAL_HTTP_RETRY_DELAY": "0.2",
            }
            with trees_feed._S3_LOCK, rasterio.Env(**gdal_opts):
                for tile_id in tiles:
                    vsi_path = f"{trees_feed.COG_VSIS3_PREFIX}{tile_id}.tif"
                    with rasterio.open(vsi_path) as src:
                        crs = src.crs
                        if crs is None:
                            continue
                        to_src = Transformer.from_crs("EPSG:4326", crs, always_xy=True)
                        to_wgs = Transformer.from_crs(crs, "EPSG:4326", always_xy=True)
                        xs, ys = to_src.transform([cw, ce, cw, ce], [cs, cs, cn, cn])
                        win = from_bounds(min(xs), min(ys), max(xs), max(ys), transform=src.transform)
                        win = win.intersection(rasterio.windows.Window(0, 0, src.width, src.height))
                        win = win.round_offsets().round_lengths()
                        if win.width < 2 or win.height < 2:
                            continue
                        tr = src.window_transform(win)
                        data = src.read(1, window=win).astype(np.float32)
                        if src.nodata is not None and math.isfinite(float(src.nodata)):
                            data = np.where(data == float(src.nodata), 0.0, data)
                        if crs.is_projected:
                            px_x = abs(float(tr.a))
                            px_y = abs(float(tr.e))
                        else:
                            cx_g, cy_g = tr * (win.width * 0.5, win.height * 0.5)
                            _, c_lat = to_wgs.transform(cx_g, cy_g)
                            cos_lat = max(1e-6, math.cos(math.radians(c_lat)))
                            px_x = abs(float(tr.a)) * METERS_PER_DEG_LAT * cos_lat
                            px_y = abs(float(tr.e)) * METERS_PER_DEG_LAT
                        peaks = extract_trees.detect_tree_peaks(
                            data,
                            pixel_size_x_m=px_x,
                            pixel_size_y_m=px_y,
                            min_height_m=3.0,
                            min_distance_m=4.0,
                            max_trees=None,  # Uncapped!
                        )
                        if peaks:
                            cols = np.array([c + 0.5 for _, c, _ in peaks], dtype=np.float64)
                            rows = np.array([r + 0.5 for r, _, _ in peaks], dtype=np.float64)
                            lons, lats = to_wgs.transform(
                                tr.c + cols * tr.a + rows * tr.b,
                                tr.f + cols * tr.d + rows * tr.e,
                            )
                            for lon, lat, (_, _, h) in zip(lons, lats, peaks):
                                trees.append((float(lon), float(lat), float(h)))
            if trees:
                return trees
    except Exception as exc:
        print(f"[attack_env] S3 COG chunk error ({cw:.4f},{cs:.4f}): {exc}", flush=True)

    # Fallback 1: already-cached offline cells in studio/cache/trees/cells/
    try:
        cell_dir = cache_dir / "trees" / "cells"
        if cell_dir.exists():
            for cf in cell_dir.glob("*.json"):
                parts = cf.stem.split("_")
                if len(parts) != 4:
                    continue
                fw, fs, fe, fn = map(float, parts)
                if fe < cw or fw > ce or fn < cs or fs > cn:
                    continue
                d = json.loads(cf.read_text(encoding="utf-8"))
                for item in d.get("trees") or []:
                    if len(item) >= 3 and cw <= item[0] <= ce and cs <= item[1] <= cn:
                        trees.append((float(item[0]), float(item[1]), float(item[2])))
            if trees:
                return trees
    except Exception:
        pass

    # Fallback 2: OSM Overpass for this chunk
    try:
        fb = trees_feed._fetch_from_overpass(cw, cs, ce, cn, max_trees=5000)
        for item in fb.get("trees") or []:
            if len(item) >= 3:
                trees.append((float(item[0]), float(item[1]), float(item[2])))
    except Exception as exc:
        print(f"[attack_env] Overpass chunk fallback error: {exc}", flush=True)
    return trees


def _run_sync_worker(
    cache_dir: Path,
    mission_id: str,
    meta_base: dict[str, Any],
    sync_bounds: list[float],
) -> None:
    env_dir = cache_dir / "attack_env" / mission_id
    env_dir.mkdir(parents=True, exist_ok=True)
    try:
        _set_job(
            mission_id,
            state="syncing",
            progress=5,
            stage="Calculating mission corridor & Radio Horizon...",
        )
        sw, ss, se, sn = sync_bounds

        _set_job(
            mission_id,
            progress=15,
            stage="Indexing Meta/WRI 1m canopy tiles & cleaning old cache...",
        )
        try:
            trees_feed._get_tile_index(cache_dir)
        except Exception:
            pass

        # Slice syncBounds into CHUNK_SPAN_DEG x CHUNK_SPAN_DEG chunks
        chunks: list[tuple[float, float, float, float]] = []
        lon = sw
        while lon < se - 1e-6:
            nxt_lon = min(se, lon + CHUNK_SPAN_DEG)
            lat = ss
            while lat < sn - 1e-6:
                nxt_lat = min(sn, lat + CHUNK_SPAN_DEG)
                chunks.append((lon, lat, nxt_lon, nxt_lat))
                lat = nxt_lat
            lon = nxt_lon
        if not chunks:
            chunks = [(sw, ss, se, sn)]

        raw_trees: list[tuple[float, float, float]] = []
        total_chunks = len(chunks)
        for idx, (cw, cs, ce, cn) in enumerate(chunks):
            pct = 20 + int(round((idx / max(1, total_chunks)) * 64))
            _set_job(
                mission_id,
                progress=pct,
                stage=f"Downloading 3D canopy & environment ({idx + 1}/{total_chunks})...",
                treeCount=len(raw_trees),
            )
            chunk_trees = _extract_chunk_uncapped(cache_dir, cw, cs, ce, cn)
            raw_trees.extend(chunk_trees)

        _set_job(
            mission_id,
            progress=90,
            stage="Deduplicating canopy points & indexing terrain bounds...",
            treeCount=len(raw_trees),
        )
        # Spatial deduplication (~3m grid) at chunk seams
        seen: set[tuple[int, int]] = set()
        compact: list[list[float]] = []
        for lon_v, lat_v, h_v in raw_trees:
            key = (int(round(lon_v * 33333)), int(round(lat_v * 33333)))
            if key in seen:
                continue
            seen.add(key)
            compact.append([round(lon_v, 6), round(lat_v, 6), round(h_v, 1)])

        _set_job(
            mission_id,
            progress=96,
            stage="Finalizing offline 3D environment cache...",
            treeCount=len(compact),
        )

        trees_payload = {
            "v": 2,
            "missionId": mission_id,
            "treeCount": len(compact),
            "trees": compact,
        }
        (env_dir / "trees.json").write_text(
            json.dumps(trees_payload, separators=(",", ":")), encoding="utf-8"
        )

        final_meta = dict(meta_base)
        final_meta.update(
            {
                "ok": True,
                "hasMission": True,
                "state": "ready",
                "progress": 100,
                "stage": "Environment ready (100%)",
                "treeCount": len(compact),
            }
        )
        (env_dir / "meta.json").write_text(
            json.dumps(final_meta, separators=(",", ":")), encoding="utf-8"
        )
        _set_job(mission_id, **final_meta)
    except Exception as exc:
        _set_job(
            mission_id,
            state="error",
            progress=100,
            stage=f"Environment sync warning: {exc}",
            error=str(exc),
        )


def start_sync(cache_dir: Path, req: dict[str, Any]) -> dict[str, Any]:
    waypoints = req.get("waypoints") or []
    home = req.get("home")
    force = bool(req.get("force", False))
    base_h = float(req.get("baseHeightM", 10.0) or 10.0)

    if not isinstance(waypoints, list) or len(waypoints) == 0:
        cleanup_other_missions(cache_dir / "attack_env", "__none__")
        return {
            "ok": True,
            "hasMission": False,
            "missionId": "empty",
            "state": "idle",
            "progress": 0,
            "stage": "No saved mission route",
            "treeCount": 0,
            "radioHorizon_m": 0.0,
        }

    lats = [float(w["lat"]) for w in waypoints if "lat" in w and "lon" in w]
    lons = [float(w["lon"]) for w in waypoints if "lat" in w and "lon" in w]
    alts = [float(w.get("alt", 50.0) or 50.0) for w in waypoints]
    if isinstance(home, dict) and "lat" in home and "lon" in home:
        lats.append(float(home["lat"]))
        lons.append(float(home["lon"]))

    if not lats or not lons:
        return {
            "ok": True,
            "hasMission": False,
            "missionId": "empty",
            "state": "idle",
            "progress": 0,
            "stage": "No saved mission route",
            "treeCount": 0,
            "radioHorizon_m": 0.0,
        }

    mission_id = compute_mission_id(waypoints, home)
    env_root = cache_dir / "attack_env"
    env_root.mkdir(parents=True, exist_ok=True)
    cleanup_other_missions(env_root, mission_id)

    mobile_h = max(50.0, max(alts) if alts else 50.0)
    radio_horizon_m = round(compute_radio_horizon_m(base_h, mobile_h), 2)

    mw, ms, me, mn = min(lons), min(lats), max(lons), max(lats)
    lock_bounds = _expand_bbox_by_meters(mw, ms, me, mn, radio_horizon_m)
    sync_bounds = _expand_bbox_by_meters(mw, ms, me, mn, CORRIDOR_PAD_M)

    meta_base: dict[str, Any] = {
        "ok": True,
        "hasMission": True,
        "missionId": mission_id,
        "missionBounds": [round(mw, 6), round(ms, 6), round(me, 6), round(mn, 6)],
        "lockBounds": lock_bounds,
        "syncBounds": sync_bounds,
        "radioHorizon_m": radio_horizon_m,
        "waypointCount": len(waypoints),
    }

    env_dir = env_root / mission_id
    meta_path = env_dir / "meta.json"
    trees_path = env_dir / "trees.json"

    if not force and meta_path.exists() and trees_path.exists():
        try:
            saved = json.loads(meta_path.read_text(encoding="utf-8"))
            saved.update({"ok": True, "hasMission": True, "state": "ready", "progress": 100})
            _set_job(mission_id, **saved)
            return saved
        except Exception:
            pass

    with _JOBS_LOCK:
        existing = _JOBS.get(mission_id)
        if existing and existing.get("state") == "syncing" and not force:
            return dict(existing)

    initial = dict(meta_base)
    initial.update(
        {
            "state": "syncing",
            "progress": 2,
            "stage": "Initializing Attack environment sync...",
            "treeCount": 0,
        }
    )
    _set_job(mission_id, **initial)

    threading.Thread(
        target=_run_sync_worker,
        args=(cache_dir, mission_id, meta_base, sync_bounds),
        daemon=True,
    ).start()
    return initial


def get_status(cache_dir: Path, mission_id: str) -> dict[str, Any]:
    if not mission_id or mission_id == "empty":
        return {
            "ok": True,
            "hasMission": False,
            "missionId": "empty",
            "state": "idle",
            "progress": 0,
            "stage": "No saved mission route",
            "treeCount": 0,
        }
    with _JOBS_LOCK:
        job = _JOBS.get(mission_id)
        if job is not None:
            return dict(job)

    meta_path = cache_dir / "attack_env" / mission_id / "meta.json"
    if meta_path.exists():
        try:
            saved = json.loads(meta_path.read_text(encoding="utf-8"))
            saved.update({"ok": True, "hasMission": True, "state": "ready", "progress": 100})
            return saved
        except Exception:
            pass

    return {
        "ok": True,
        "hasMission": False,
        "missionId": mission_id,
        "state": "missing",
        "progress": 0,
        "stage": "Environment not synced yet",
        "treeCount": 0,
    }


def get_trees_raw_json(cache_dir: Path, mission_id: str) -> bytes:
    if not mission_id or mission_id == "empty":
        return b'{"v":2,"missionId":"empty","treeCount":0,"trees":[]}'
    trees_path = cache_dir / "attack_env" / mission_id / "trees.json"
    if trees_path.exists():
        return trees_path.read_bytes()
    return b'{"v":2,"missionId":"","treeCount":0,"trees":[]}'


def sync_jammer_vicinity_trees(cache_dir: Path, req: dict[str, Any]) -> dict[str, Any]:
    """Opsi 1 Tier-1: Extract & cache 3D visual trees around a placed Jammer."""
    mission_id = str(req.get("missionId") or "ad_hoc").strip() or "ad_hoc"
    lat = float(req.get("lat", 0.0))
    lon = float(req.get("lon", 0.0))
    radius_m = max(150.0, min(1000.0, float(req.get("radiusM", 450.0) or 450.0)))

    env_dir = cache_dir / "attack_env" / mission_id
    env_dir.mkdir(parents=True, exist_ok=True)
    key_raw = f"{lat:.5f},{lon:.5f},{radius_m:.0f}"
    key_hash = hashlib.sha1(key_raw.encode("utf-8")).hexdigest()[:10]
    cache_path = env_dir / f"jammer_trees_{key_hash}.json"

    if cache_path.exists():
        try:
            saved = json.loads(cache_path.read_text(encoding="utf-8"))
            saved["ok"] = True
            saved["cached"] = True
            return saved
        except Exception:
            pass

    cw, cs, ce, cn = _expand_bbox_by_meters(lon, lat, lon, lat, radius_m)
    raw_trees = _extract_chunk_uncapped(cache_dir, cw, cs, ce, cn)

    seen: set[tuple[int, int]] = set()
    compact: list[list[float]] = []
    for lon_v, lat_v, h_v in raw_trees:
        k = (int(round(lon_v * 33333)), int(round(lat_v * 33333)))
        if k in seen:
            continue
        seen.add(k)
        compact.append([round(lon_v, 6), round(lat_v, 6), round(h_v, 1)])

    payload = {
        "ok": True,
        "cached": False,
        "missionId": mission_id,
        "center": [round(lon, 6), round(lat, 6)],
        "radiusM": radius_m,
        "treeCount": len(compact),
        "trees": compact,
    }
    cache_path.write_text(json.dumps(payload, separators=(",", ":")), encoding="utf-8")
    return payload


def _sample_canopy_heights_s3(
    cache_dir: Path,
    pts: list[tuple[float, float]],
) -> tuple[list[float] | None, str]:
    """Sample 1m Meta/WRI canopy heights at (lon, lat) points via tiny S3 COG windows."""
    if not pts:
        return [], "none"
    import rasterio
    from rasterio.windows import from_bounds

    w = min(p[0] for p in pts) - 0.0005
    e = max(p[0] for p in pts) + 0.0005
    s = min(p[1] for p in pts) - 0.0005
    n = max(p[1] for p in pts) + 0.0005

    tiles = trees_feed._find_intersecting_tiles(cache_dir, w, s, e, n)
    if not tiles:
        return None, "no_tiles"

    heights = [0.0] * len(pts)
    gdal_opts = {
        "AWS_NO_SIGN_REQUEST": "YES",
        "GDAL_DISABLE_READDIR_ON_OPEN": "EMPTY_DIR",
        "CPL_VSIL_CURL_ALLOWED_EXTENSIONS": ".tif",
        "CPL_VSIL_CURL_CHUNK_SIZE": "524288",
        "VSI_CACHE": "FALSE",
        "GDAL_HTTP_TIMEOUT": "15",
        "GDAL_HTTP_MAX_RETRY": "3",
        "GDAL_HTTP_RETRY_DELAY": "0.2",
    }

    # Group ray points into at most 4 contiguous segments so S3 does <= 4 range reads
    n_pts = len(pts)
    max_segs = min(4, n_pts)
    seg_size = max(1, math.ceil(n_pts / max_segs))
    segments = [list(range(i, min(n_pts, i + seg_size))) for i in range(0, n_pts, seg_size)]

    deadline = time.monotonic() + 10.0
    sampled_any = False
    with trees_feed._S3_LOCK, rasterio.Env(**gdal_opts):
        for tile_id in tiles:
            if time.monotonic() > deadline:
                break
            vsi_path = f"{trees_feed.COG_VSIS3_PREFIX}{tile_id}.tif"
            with rasterio.open(vsi_path) as src:
                crs = src.crs
                if crs is None:
                    continue
                to_src = Transformer.from_crs("EPSG:4326", crs, always_xy=True)
                nodata_val = float(src.nodata) if src.nodata is not None and math.isfinite(float(src.nodata)) else None
                full_win = rasterio.windows.Window(0, 0, src.width, src.height)

                for idxs in segments:
                    if time.monotonic() > deadline:
                        break
                    c_lons = [pts[i][0] for i in idxs]
                    c_lats = [pts[i][1] for i in idxs]
                    cw = min(c_lons) - 0.0002
                    ce = max(c_lons) + 0.0002
                    cs = min(c_lats) - 0.0002
                    cn = max(c_lats) + 0.0002
                    xs, ys = to_src.transform([cw, ce, cw, ce], [cs, cs, cn, cn])
                    win = from_bounds(min(xs), min(ys), max(xs), max(ys), transform=src.transform)
                    win = win.intersection(full_win)
                    win = win.round_offsets().round_lengths()
                    if win.width < 1 or win.height < 1:
                        continue

                    data = src.read(1, window=win).astype(np.float32)
                    if nodata_val is not None:
                        data = np.where(data == nodata_val, 0.0, data)
                    inv_tr = ~src.window_transform(win)

                    p_xs, p_ys = to_src.transform(c_lons, c_lats)
                    for i_pt, px, py in zip(idxs, p_xs, p_ys):
                        col_f, row_f = inv_tr * (px, py)
                        col = int(round(col_f))
                        row = int(round(row_f))
                        if 0 <= row < data.shape[0] and 0 <= col < data.shape[1]:
                            r0, r1 = max(0, row - 1), min(data.shape[0], row + 2)
                            c0, c1 = max(0, col - 1), min(data.shape[1], col + 2)
                            val = float(np.max(data[r0:r1, c0:c1]))
                            if math.isfinite(val) and val > heights[i_pt]:
                                heights[i_pt] = val
                            sampled_any = True

    if not sampled_any:
        return None, "s3_empty"
    return heights, "s3_1m_cog"


def _sample_canopy_heights_local(
    cache_dir: Path,
    mission_id: str,
    pts: list[tuple[float, float]],
) -> tuple[list[float], str]:
    """Fallback canopy height lookup from local mission/jammer tree caches & offline cells."""
    local_trees: list[tuple[float, float, float]] = []
    env_dir = cache_dir / "attack_env" / mission_id
    if env_dir.exists():
        for tf in [env_dir / "trees.json", *sorted(env_dir.glob("jammer_trees_*.json"))]:
            if not tf.exists():
                continue
            try:
                d = json.loads(tf.read_text(encoding="utf-8"))
                for item in d.get("trees") or []:
                    if len(item) >= 3:
                        local_trees.append((float(item[0]), float(item[1]), float(item[2])))
            except Exception:
                pass

    if pts:
        pw = min(p[0] for p in pts) - 0.001
        pe = max(p[0] for p in pts) + 0.001
        ps = min(p[1] for p in pts) - 0.001
        pn = max(p[1] for p in pts) + 0.001
        cell_dir = cache_dir / "trees" / "cells"
        if cell_dir.exists():
            for cf in cell_dir.glob("*.json"):
                parts = cf.stem.split("_")
                if len(parts) != 4:
                    continue
                try:
                    fw, fs, fe, fn = map(float, parts)
                except ValueError:
                    continue
                if fe < pw or fw > pe or fn < ps or fs > pn:
                    continue
                try:
                    d = json.loads(cf.read_text(encoding="utf-8"))
                    for item in d.get("trees") or []:
                        if len(item) >= 3:
                            local_trees.append((float(item[0]), float(item[1]), float(item[2])))
                except Exception:
                    pass

    if not local_trees or not pts:
        return [0.0] * len(pts), "local_empty"

    mid_lat = sum(p[1] for p in pts) / len(pts)
    cos_lat = max(1e-6, math.cos(math.radians(mid_lat)))
    heights = [0.0] * len(pts)
    for idx, (lon_v, lat_v) in enumerate(pts):
        best_h = 0.0
        for tl_lon, tl_lat, tl_h in local_trees:
            dx = (tl_lon - lon_v) * METERS_PER_DEG_LAT * cos_lat
            dy = (tl_lat - lat_v) * METERS_PER_DEG_LAT
            r_hit = max(4.0, 0.28 * tl_h)
            if dx * dx + dy * dy <= r_hit * r_hit and tl_h > best_h:
                best_h = tl_h
        heights[idx] = best_h
    return heights, "local_cache"


def _parse_building_height_m(tags: dict[str, Any]) -> float:
    h_raw = tags.get("height")
    if h_raw is not None:
        m = re.search(r"([0-9]+(?:\.[0-9]+)?)", str(h_raw))
        if m:
            try:
                return max(3.0, min(250.0, float(m.group(1))))
            except ValueError:
                pass
    lvl_raw = tags.get("building:levels")
    if lvl_raw is not None:
        m = re.search(r"([0-9]+(?:\.[0-9]+)?)", str(lvl_raw))
        if m:
            try:
                return max(3.0, min(250.0, float(m.group(1)) * 3.5))
            except ValueError:
                pass
    return 8.0


def _fetch_ray_buildings_overpass(
    pts: list[tuple[float, float]],
    radius_m: float = 35.0,
    timeout_s: float = 8.0,
) -> tuple[list[dict[str, Any]], str]:
    """Fetch OSM building footprints & heights along the low-altitude LOS ray polyline."""
    if not pts:
        return [], "above_buildings"

    if len(pts) > 28:
        step = (len(pts) - 1) / 27.0
        sub_pts = [pts[int(round(i * step))] for i in range(28)]
    else:
        sub_pts = pts

    poly_str = ",".join(f"{lat:.6f},{lon:.6f}" for lon, lat in sub_pts)
    query = (
        f"[out:json][timeout:{int(max(3, timeout_s))}];"
        f'way["building"](around:{radius_m:.1f},{poly_str});'
        f"out body;>;out skel qt;"
    )
    body = urllib.parse.urlencode({"data": query}).encode("utf-8")
    endpoints = [
        "https://overpass-api.de/api/interpreter",
        "https://overpass.kumi.systems/api/interpreter",
    ]
    data: dict[str, Any] | None = None
    for ep in endpoints:
        try:
            req = urllib.request.Request(
                ep,
                data=body,
                headers={"User-Agent": "AntiJamSpoofStudio/1.0"},
                method="POST",
            )
            with urllib.request.urlopen(req, timeout=timeout_s) as resp:
                raw = resp.read().decode("utf-8", errors="replace")
                parsed = json.loads(raw)
                if isinstance(parsed, dict) and "elements" in parsed:
                    data = parsed
                    break
        except Exception:
            continue

    if not data:
        return [], "overpass_unavailable"

    nodes: dict[int, tuple[float, float]] = {}
    buildings: list[dict[str, Any]] = []
    for el in data.get("elements") or []:
        if el.get("type") == "node" and "id" in el and "lat" in el and "lon" in el:
            nodes[int(el["id"])] = (float(el["lon"]), float(el["lat"]))

    for el in data.get("elements") or []:
        if el.get("type") != "way":
            continue
        nds = el.get("nodes") or []
        ring = [nodes[int(nid)] for nid in nds if int(nid) in nodes]
        if len(ring) < 3:
            continue
        if ring[0] != ring[-1]:
            ring.append(ring[0])
        tags = el.get("tags") or {}
        buildings.append(
            {
                "id": int(el.get("id", 0)),
                "ring": ring,
                "height_m": _parse_building_height_m(tags),
            }
        )
    return buildings, "osm_overpass"


def _point_in_poly_2d(px: float, py: float, poly: list[tuple[float, float]]) -> bool:
    inside = False
    n = len(poly)
    for i in range(n - 1):
        x1, y1 = poly[i]
        x2, y2 = poly[i + 1]
        if (y1 > py) != (y2 > py):
            x_int = x1 + (py - y1) * (x2 - x1) / (y2 - y1 + 1e-18)
            if px < x_int:
                inside = not inside
    return inside


def _compute_building_los_blockage(
    j_lon: float,
    j_lat: float,
    j_h: float,
    t_lon: float,
    t_lat: float,
    t_h: float,
    horiz_m: float,
    buildings: list[dict[str, Any]],
) -> dict[str, Any]:
    """Intersect 3D curved LOS ray against building polygons -> Kaplan Eq. (9.57)-(9.58) fields."""
    if not buildings or horiz_m < 1.0:
        return {
            "buildingsHit": 0,
            "buildingDepth_m": 0.0,
            "maxBuildingOnRay_m": 0.0,
            "roofLoss_dB": 0.0,
            "numFloorsPenetrated": 0,
            "floorLoss_dB": 0.0,
            "exteriorWallLoss_dB": 0.0,
            "numInteriorWalls": 0,
            "interiorWallLoss_dB": 0.0,
        }

    mid_lat = 0.5 * (j_lat + t_lat)
    cos_lat = max(1e-6, math.cos(math.radians(mid_lat)))
    dx_m = (t_lon - j_lon) * METERS_PER_DEG_LAT * cos_lat
    dy_m = (t_lat - j_lat) * METERS_PER_DEG_LAT

    def ray_h_at(u: float) -> float:
        d1 = u * horiz_m
        d2 = (1.0 - u) * horiz_m
        return j_h + u * (t_h - j_h) - (d1 * d2) / (2.0 * R_EARTH_EFF_43)

    buildings_hit = 0
    building_depth_m = 0.0
    max_bldg_h = 0.0
    roof_hits = 0
    floors_pen = 0
    ext_wall_hits = 0
    int_wall_hits = 0

    for bldg in buildings:
        ring = bldg.get("ring") or []
        bldg_h = float(bldg.get("height_m", 8.0) or 8.0)
        if len(ring) < 4:
            continue
        poly = [
            ((lon - j_lon) * METERS_PER_DEG_LAT * cos_lat, (lat - j_lat) * METERS_PER_DEG_LAT)
            for lon, lat in ring
        ]

        us: list[float] = []
        for i in range(len(poly) - 1):
            ax, ay = poly[i]
            bx, by = poly[i + 1]
            ex = bx - ax
            ey = by - ay
            denom = -dx_m * ey + dy_m * ex
            if abs(denom) < 1e-9:
                continue
            u = (-ax * ey + ay * ex) / denom
            v = (dx_m * ay - dy_m * ax) / denom
            if 0.0 <= u <= 1.0 and 0.0 <= v <= 1.0:
                us.append(u)

        if _point_in_poly_2d(0.0, 0.0, poly):
            us.append(0.0)
        if _point_in_poly_2d(dx_m, dy_m, poly):
            us.append(1.0)

        if len(us) < 2:
            continue
        us.sort()
        # Deduplicate near-identical vertex hits
        dedup_u: list[float] = []
        for val in us:
            if not dedup_u or abs(val - dedup_u[-1]) > 1e-5:
                dedup_u.append(val)
        if len(dedup_u) < 2:
            continue

        bldg_was_hit = False
        for idx in range(0, len(dedup_u) - 1, 2):
            u_in = dedup_u[idx]
            u_out = dedup_u[idx + 1]
            seg_depth = (u_out - u_in) * horiz_m
            if seg_depth < 0.5:
                continue
            h_in = ray_h_at(u_in)
            h_out = ray_h_at(u_out)
            if min(h_in, h_out) <= bldg_h:
                bldg_was_hit = True
                building_depth_m += seg_depth
                if bldg_h > max_bldg_h:
                    max_bldg_h = bldg_h
                in_above = h_in > bldg_h
                out_above = h_out > bldg_h
                if in_above != out_above:
                    roof_hits += 1
                    floors_pen += max(0, int((bldg_h - min(h_in, h_out)) / 3.5))
                    ext_wall_hits += 1
                else:
                    ext_wall_hits += 2
                int_wall_hits += int(seg_depth / 6.0)

        if bldg_was_hit:
            buildings_hit += 1

    capped_floors = min(6, floors_pen)
    capped_int = min(8, int_wall_hits)
    return {
        "buildingsHit": buildings_hit,
        "buildingDepth_m": round(building_depth_m, 2),
        "maxBuildingOnRay_m": round(max_bldg_h, 1),
        "roofLoss_dB": round(min(24.0, roof_hits * 8.0), 1),
        "numFloorsPenetrated": capped_floors,
        "floorLoss_dB": 10.0 if capped_floors > 0 else 0.0,
        "exteriorWallLoss_dB": round(min(48.0, ext_wall_hits * 12.0), 1),
        "numInteriorWalls": capped_int,
        "interiorWallLoss_dB": 5.0 if capped_int > 0 else 0.0,
    }


def profile_los_ray(cache_dir: Path, req: dict[str, Any]) -> dict[str, Any]:
    """Opsi 1 Tier-2: 3D LOS Ray-Marching along Jammer -> Target for vegetation & building loss."""
    mission_id = str(req.get("missionId") or "ad_hoc").strip() or "ad_hoc"
    jammer = req.get("jammer") or {}
    target = req.get("target") or {}

    j_lat = float(jammer.get("lat", 0.0))
    j_lon = float(jammer.get("lon", 0.0))
    j_h = max(0.1, float(jammer.get("baseHeightAGL_m", jammer.get("altAGL_m", 2.0)) or 2.0))

    t_lat = float(target.get("lat", 0.0))
    t_lon = float(target.get("lon", 0.0))
    t_h = max(0.1, float(target.get("altAGL_m", target.get("alt", 50.0)) or 50.0))

    env_dir = cache_dir / "attack_env" / mission_id
    env_dir.mkdir(parents=True, exist_ok=True)
    key_raw = f"{j_lat:.6f},{j_lon:.6f},{j_h:.2f}|{t_lat:.6f},{t_lon:.6f},{t_h:.2f}"
    key_hash = hashlib.sha1(key_raw.encode("utf-8")).hexdigest()[:12]
    cache_path = env_dir / f"los_v2_{key_hash}.json"

    if cache_path.exists():
        try:
            saved = json.loads(cache_path.read_text(encoding="utf-8"))
            saved["ok"] = True
            saved["cached"] = True
            return saved
        except Exception:
            pass

    mid_lat = 0.5 * (j_lat + t_lat)
    cos_lat = max(1e-6, math.cos(math.radians(mid_lat)))
    dx_m = (t_lon - j_lon) * METERS_PER_DEG_LAT * cos_lat
    dy_m = (t_lat - j_lat) * METERS_PER_DEG_LAT
    horiz_m = math.hypot(dx_m, dy_m)
    slant_m = max(1.0, math.hypot(horiz_m, t_h - j_h))
    horizon_m = compute_radio_horizon_m(j_h, t_h)
    beyond_horizon = slant_m > horizon_m

    n_samples = max(40, min(240, int(round(horiz_m / 15.0)) if horiz_m > 0 else 40))
    ds = horiz_m / n_samples if n_samples > 0 else 0.0

    active_pts: list[tuple[float, float]] = []
    active_ray_h: list[float] = []
    bldg_pts: list[tuple[float, float]] = []
    for k in range(n_samples + 1):
        u = k / n_samples
        d1 = u * horiz_m
        d2 = (1.0 - u) * horiz_m
        ray_h = j_h + u * (t_h - j_h) - (d1 * d2) / (2.0 * R_EARTH_EFF_43)
        s_lon = j_lon + u * (t_lon - j_lon)
        s_lat = j_lat + u * (t_lat - j_lat)
        if ray_h <= 45.0:
            active_pts.append((s_lon, s_lat))
            active_ray_h.append(ray_h)
        if ray_h <= 120.0:
            bldg_pts.append((s_lon, s_lat))

    canopy_heights: list[float] = []
    source = "above_canopy"
    if active_pts:
        s3_h = None
        try:
            s3_h, source = _sample_canopy_heights_s3(cache_dir, active_pts)
        except Exception as exc:
            print(f"[attack_env] LOS S3 sample error: {exc}", flush=True)
        if s3_h is not None:
            canopy_heights = s3_h
        else:
            canopy_heights, source = _sample_canopy_heights_local(cache_dir, mission_id, active_pts)

    veg_depth_m = 0.0
    canopy_hits = 0
    max_canopy_m = 0.0
    for ray_h, ch in zip(active_ray_h, canopy_heights):
        if ch > max_canopy_m:
            max_canopy_m = ch
        if ch >= 3.0 and ray_h <= ch:
            veg_depth_m += ds
            canopy_hits += 1

    bldg_source = "above_buildings"
    bldg_blockage = _compute_building_los_blockage(j_lon, j_lat, j_h, t_lon, t_lat, t_h, horiz_m, [])
    if bldg_pts:
        try:
            bldg_list, bldg_source = _fetch_ray_buildings_overpass(bldg_pts)
            if bldg_list:
                bldg_blockage = _compute_building_los_blockage(
                    j_lon, j_lat, j_h, t_lon, t_lat, t_h, horiz_m, bldg_list
                )
        except Exception as exc:
            print(f"[attack_env] LOS Building sample error: {exc}", flush=True)
            bldg_source = "overpass_error"

    result = {
        "ok": True,
        "cached": False,
        "missionId": mission_id,
        "horizontalRange_m": round(horiz_m, 2),
        "slantRange_m": round(slant_m, 2),
        "radioHorizon_m": round(horizon_m, 2),
        "isBeyondHorizon": bool(beyond_horizon),
        "vegetationDepth_m": round(veg_depth_m, 2),
        "maxCanopyOnRay_m": round(max_canopy_m, 1),
        "canopyHits": canopy_hits,
        "sampleCount": n_samples + 1,
        "activeLowSamples": len(active_pts),
        "source": source,
        "buildingSource": bldg_source,
        **bldg_blockage,
    }
    cache_path.write_text(json.dumps(result, separators=(",", ":")), encoding="utf-8")
    return result
