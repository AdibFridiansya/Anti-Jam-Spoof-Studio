"""
On-demand global 3D tree fetching for Anti Jam-Spoof Studio.

Primary source: Meta / WRI 1m Global Canopy Height COGs on AWS S3 (unsigned):
    - Tile index: https://dataforgood-fb-data.s3.amazonaws.com/forests/v1/alsgedi_global_v6_float/tiles.geojson
    - COG URL:    https://dataforgood-fb-data.s3.amazonaws.com/forests/v1/alsgedi_global_v6_float/chm/{tile}.tif

Fallback source: OpenStreetMap Overpass API (natural=tree, natural=wood, leisure=park).

Both sources emit identical GeoJSON Polygon FeatureCollections with octagonal
`part: "trunk"` and `part: "canopy"` features plus `base` and `height` properties.
"""

from __future__ import annotations

import json
import math
import sys
import threading
import time
import urllib.parse
import urllib.request
from collections import OrderedDict
from pathlib import Path
from typing import Any

import numpy as np
from pyproj import Transformer

_SCRIPTS_DIR = Path(__file__).resolve().parent / "scripts"
if str(_SCRIPTS_DIR) not in sys.path:
    sys.path.insert(0, str(_SCRIPTS_DIR))

import extract_trees  # noqa: E402

TILES_INDEX_URL = (
    "https://dataforgood-fb-data.s3.amazonaws.com/"
    "forests/v1/alsgedi_global_v6_float/tiles.geojson"
)
COG_VSIS3_PREFIX = (
    "/vsis3/dataforgood-fb-data/forests/v1/alsgedi_global_v6_float/chm/"
)
OVERPASS_URLS = (
    "https://overpass-api.de/api/interpreter",
    "https://overpass.kumi.systems/api/interpreter",
)

TILES_INDEX_TTL_S = 365 * 24 * 3600  # Offline-first: keep cached index permanently
MAX_BBOX_SPAN_DEG = 0.032            # ~3.56 km max viewport query span
MAX_TREES_PER_RESPONSE = 500
MAX_MEM_CELLS = 128
GRID_QUANT_DEG = 0.004               # ~440 m bbox quantization for compact offline cells
METERS_PER_DEG_LAT = 111320.0

_INDEX_LOCK = threading.Lock()
_S3_LOCK = threading.Lock()
_TILE_INDEX: list[tuple[str, float, float, float, float]] | None = None

_CACHE_LOCK = threading.Lock()
_MEM_CACHE: OrderedDict[str, tuple[float, dict[str, Any]]] = OrderedDict()


def _parse_tile_index(geojson_path: Path) -> list[tuple[str, float, float, float, float]]:
    raw = json.loads(geojson_path.read_text(encoding="utf-8"))
    index: list[tuple[str, float, float, float, float]] = []
    for feat in raw.get("features") or []:
        props = feat.get("properties") or {}
        tile_id = str(props.get("tile") or "").strip()
        geom = feat.get("geometry") or {}
        coords = geom.get("coordinates")
        if not tile_id or not coords or not coords[0]:
            continue
        ring = coords[0]
        lons = [float(p[0]) for p in ring]
        lats = [float(p[1]) for p in ring]
        index.append((tile_id, min(lons), min(lats), max(lons), max(lats)))
    return index


def _get_tile_index(cache_dir: Path) -> list[tuple[str, float, float, float, float]]:
    global _TILE_INDEX
    with _INDEX_LOCK:
        if _TILE_INDEX is not None:
            return _TILE_INDEX

        trees_dir = cache_dir / "trees"
        trees_dir.mkdir(parents=True, exist_ok=True)
        index_path = trees_dir / "tiles.geojson"

        need_download = True
        if index_path.exists():
            age = time.time() - index_path.stat().st_mtime
            if age < TILES_INDEX_TTL_S and index_path.stat().st_size > 1000:
                need_download = False

        if need_download:
            req = urllib.request.Request(
                TILES_INDEX_URL,
                headers={"User-Agent": "AntiJamSpoofStudio/1.0"},
            )
            tmp_path = index_path.with_suffix(".geojson.tmp")
            with urllib.request.urlopen(req, timeout=25.0) as resp:
                tmp_path.write_bytes(resp.read())
            tmp_path.replace(index_path)

        _TILE_INDEX = _parse_tile_index(index_path)
        return _TILE_INDEX


def _find_intersecting_tiles(
    cache_dir: Path,
    west: float,
    south: float,
    east: float,
    north: float,
) -> list[str]:
    idx = _get_tile_index(cache_dir)
    hits: list[str] = []
    for tile_id, tw, ts, te, tn in idx:
        if te >= west and tw <= east and tn >= south and ts <= north:
            hits.append(tile_id)
            if len(hits) >= 4:
                break
    return hits


def _clamp_bbox(
    west: float, south: float, east: float, north: float
) -> tuple[float, float, float, float]:
    w = max(-180.0, min(180.0, float(west)))
    e = max(-180.0, min(180.0, float(east)))
    s = max(-85.0, min(85.0, float(south)))
    n = max(-85.0, min(85.0, float(north)))
    if w > e:
        w, e = e, w
    if s > n:
        s, n = n, s

    if (e - w) > MAX_BBOX_SPAN_DEG:
        cx = 0.5 * (w + e)
        w = cx - MAX_BBOX_SPAN_DEG * 0.5
        e = cx + MAX_BBOX_SPAN_DEG * 0.5
    if (n - s) > MAX_BBOX_SPAN_DEG:
        cy = 0.5 * (s + n)
        s = cy - MAX_BBOX_SPAN_DEG * 0.5
        n = cy + MAX_BBOX_SPAN_DEG * 0.5
    return w, s, e, n


def _quantize_key(west: float, south: float, east: float, north: float) -> str:
    q = GRID_QUANT_DEG
    qw = math.floor(west / q) * q
    qs = math.floor(south / q) * q
    qe = math.ceil(east / q) * q
    qn = math.ceil(north / q) * q
    return f"{qw:.4f}_{qs:.4f}_{qe:.4f}_{qn:.4f}"


def _fetch_from_s3_cog(
    cache_dir: Path,
    west: float,
    south: float,
    east: float,
    north: float,
    min_height_m: float = 3.0,
    min_distance_m: float = 4.0,
    max_trees: int = MAX_TREES_PER_RESPONSE,
) -> dict[str, Any]:
    import rasterio
    from rasterio.enums import Resampling
    from rasterio.windows import from_bounds

    tiles = _find_intersecting_tiles(cache_dir, west, south, east, north)
    if not tiles:
        return {"v": 2, "source": "s3_empty", "trees": []}

    all_trees: list[tuple[float, float, float]] = []
    gdal_opts = {
        "AWS_NO_SIGN_REQUEST": "YES",
        "GDAL_DISABLE_READDIR_ON_OPEN": "EMPTY_DIR",
        "CPL_VSIL_CURL_ALLOWED_EXTENSIONS": ".tif",
        "CPL_VSIL_CURL_CHUNK_SIZE": "262144",
        "VSI_CACHE": "FALSE",
        "GDAL_HTTP_TIMEOUT": "15",
        "GDAL_HTTP_MAX_RETRY": "3",
        "GDAL_HTTP_RETRY_DELAY": "0.2",
    }

    per_tile_cap = max(120, max_trees // max(1, len(tiles)))

    with _S3_LOCK, rasterio.Env(**gdal_opts):
        for tile_id in tiles:
            vsi_path = f"{COG_VSIS3_PREFIX}{tile_id}.tif"
            with rasterio.open(vsi_path) as src:
                crs = src.crs
                if crs is None:
                    continue
                to_src = Transformer.from_crs("EPSG:4326", crs, always_xy=True)
                to_wgs84 = Transformer.from_crs(crs, "EPSG:4326", always_xy=True)

                xs, ys = to_src.transform(
                    [west, east, west, east],
                    [south, south, north, north],
                )
                win = from_bounds(
                    min(xs), min(ys), max(xs), max(ys), transform=src.transform
                )
                win = win.intersection(
                    rasterio.windows.Window(0, 0, src.width, src.height)
                )
                win = win.round_offsets().round_lengths()
                if win.width < 2 or win.height < 2:
                    continue

                transform = src.window_transform(win)
                data = src.read(1, window=win).astype(np.float32)
                if src.nodata is not None and math.isfinite(float(src.nodata)):
                    data = np.where(data == float(src.nodata), 0.0, data)

                if crs.is_projected:
                    px_x_m = abs(float(transform.a))
                    px_y_m = abs(float(transform.e))
                else:
                    cx_geo, cy_geo = transform * (win.width * 0.5, win.height * 0.5)
                    _, c_lat = to_wgs84.transform(cx_geo, cy_geo)
                    cos_lat = max(1e-6, math.cos(math.radians(c_lat)))
                    px_x_m = abs(float(transform.a)) * METERS_PER_DEG_LAT * cos_lat
                    px_y_m = abs(float(transform.e)) * METERS_PER_DEG_LAT

                peaks = extract_trees.detect_tree_peaks(
                    data,
                    pixel_size_x_m=px_x_m,
                    pixel_size_y_m=px_y_m,
                    min_height_m=min_height_m,
                    min_distance_m=min_distance_m,
                    max_trees=per_tile_cap,
                )
                if not peaks:
                    continue

                cols = np.array([c + 0.5 for _, c, _ in peaks], dtype=np.float64)
                rows = np.array([r + 0.5 for r, _, _ in peaks], dtype=np.float64)
                xs_src = transform.c + cols * transform.a + rows * transform.b
                ys_src = transform.f + cols * transform.d + rows * transform.e
                lons, lats = to_wgs84.transform(xs_src, ys_src)
                for lon, lat, (_, _, h) in zip(lons, lats, peaks):
                    all_trees.append((float(lon), float(lat), float(h)))

    # Prioritaskan pohon terdekat ke pusat kamera agar tidak habis oleh rumpun hutan jauh di tepi viewport
    cx = 0.5 * (west + east)
    cy = 0.5 * (south + north)
    cos_cy = max(1e-6, math.cos(math.radians(cy)))
    all_trees.sort(key=lambda t: ((t[0] - cx) * cos_cy) ** 2 + (t[1] - cy) ** 2)
    if len(all_trees) > max_trees:
        all_trees = all_trees[:max_trees]

    compact = [[round(lon, 6), round(lat, 6), round(h, 1)] for lon, lat, h in all_trees]
    return {"v": 2, "source": "meta_wri_s3", "treeCount": len(compact), "trees": compact}


def _point_in_ring(lon: float, lat: float, ring: list[tuple[float, float]]) -> bool:
    inside = False
    n = len(ring)
    j = n - 1
    for i in range(n):
        xi, yi = ring[i]
        xj, yj = ring[j]
        if ((yi > lat) != (yj > lat)) and (
            lon < (xj - xi) * (lat - yi) / ((yj - yi) or 1e-12) + xi
        ):
            inside = not inside
        j = i
    return inside


def _fetch_from_overpass(
    west: float,
    south: float,
    east: float,
    north: float,
    max_trees: int = MAX_TREES_PER_RESPONSE,
) -> dict[str, Any]:
    query = (
        f"[out:json][timeout:5];("
        f'node["natural"="tree"]({south:.6f},{west:.6f},{north:.6f},{east:.6f});'
        f'way["natural"="wood"]({south:.6f},{west:.6f},{north:.6f},{east:.6f});'
        f'way["leisure"="park"]({south:.6f},{west:.6f},{north:.6f},{east:.6f});'
        f");out geom 160;"
    )
    payload = urllib.parse.urlencode({"data": query}).encode("utf-8")

    data: dict[str, Any] | None = None
    last_err: Exception | None = None
    for url in OVERPASS_URLS:
        try:
            req = urllib.request.Request(
                url,
                data=payload,
                headers={"User-Agent": "AntiJamSpoofStudio/1.0"},
            )
            with urllib.request.urlopen(req, timeout=6.0) as resp:
                data = json.loads(resp.read().decode("utf-8"))
                break
        except Exception as exc:
            last_err = exc

    if data is None:
        raise RuntimeError(f"Overpass fallback failed: {last_err}")

    trees: list[tuple[float, float, float]] = []
    elements = data.get("elements") or []

    # 1) Explicit OSM tree nodes
    for el in elements:
        if el.get("type") != "node":
            continue
        lon = el.get("lon")
        lat = el.get("lat")
        if lon is None or lat is None:
            continue
        tags = el.get("tags") or {}
        h_raw = tags.get("height")
        try:
            h = float(str(h_raw).lower().replace("m", "").strip()) if h_raw else 0.0
        except ValueError:
            h = 0.0
        if h < 3.0:
            # Deterministic realistic height 6..12m from OSM node id
            nid = int(el.get("id") or 1)
            h = 6.0 + (nid % 7)
        trees.append((float(lon), float(lat), h))
        if len(trees) >= max_trees:
            break

    # 2) Populate natural=wood / leisure=park polygons deterministically if room remains
    if len(trees) < max_trees:
        for el in elements:
            if el.get("type") != "way":
                continue
            geom = el.get("geometry") or []
            if len(geom) < 4:
                continue
            ring = [(float(pt["lon"]), float(pt["lat"])) for pt in geom]
            if ring[0] != ring[-1]:
                continue
            tags = el.get("tags") or {}
            is_wood = tags.get("natural") == "wood"
            step_m = 18.0 if is_wood else 28.0
            rlons = [p[0] for p in ring]
            rlats = [p[1] for p in ring]
            pw = max(west, min(rlons))
            pe = min(east, max(rlons))
            ps = max(south, min(rlats))
            pn = min(north, max(rlats))
            if pw >= pe or ps >= pn:
                continue

            mid_lat = 0.5 * (ps + pn)
            cos_lat = max(1e-6, math.cos(math.radians(mid_lat)))
            dlat = step_m / METERS_PER_DEG_LAT
            dlon = step_m / (METERS_PER_DEG_LAT * cos_lat)
            wid = int(el.get("id") or 1)
            lat_cur = ps + dlat * 0.5
            row_i = 0
            while lat_cur < pn and len(trees) < max_trees:
                lon_cur = pw + dlon * (0.25 if row_i % 2 == 0 else 0.75)
                col_i = 0
                while lon_cur < pe and len(trees) < max_trees:
                    if _point_in_ring(lon_cur, lat_cur, ring):
                        seed = (wid * 31 + row_i * 17 + col_i * 13) & 0xFFFF
                        jlon = ((seed % 11) - 5) * 0.06 * dlon
                        jlat = (((seed >> 4) % 11) - 5) * 0.06 * dlat
                        h = (7.5 if is_wood else 5.5) + (seed % 7) * 0.9
                        trees.append((lon_cur + jlon, lat_cur + jlat, h))
                    lon_cur += dlon
                    col_i += 1
                lat_cur += dlat
                row_i += 1

    compact = [[round(lon, 6), round(lat, 6), round(h, 1)] for lon, lat, h in trees]
    return {"v": 2, "source": "osm_overpass", "treeCount": len(compact), "trees": compact}


def warmup_index(cache_dir: Path) -> None:
    """Pre-load Meta/WRI tiles.geojson index in background so first viewport fetch is instant."""
    try:
        _get_tile_index(cache_dir)
    except Exception as exc:
        print(f"[trees_feed] Index warmup skipped: {exc}", flush=True)


def get_trees_for_bbox(
    cache_dir: Path,
    west: float,
    south: float,
    east: float,
    north: float,
) -> dict[str, Any]:
    """Return permanently cached (offline-first) or freshly fetched compact [lon, lat, h] trees."""
    cw, cs, ce, cn = _clamp_bbox(west, south, east, north)
    key = _quantize_key(cw, cs, ce, cn)

    with _CACHE_LOCK:
        hit = _MEM_CACHE.get(key)
        if hit is not None:
            _MEM_CACHE.move_to_end(key)
            return hit[1]

    cell_dir = cache_dir / "trees" / "cells"
    cell_dir.mkdir(parents=True, exist_ok=True)
    cell_path = cell_dir / f"{key}.json"
    if cell_path.exists():
        try:
            cached = json.loads(cell_path.read_text(encoding="utf-8"))
            if isinstance(cached, dict) and cached.get("v") == 2 and isinstance(cached.get("trees"), list):
                with _CACHE_LOCK:
                    _MEM_CACHE[key] = (time.time(), cached)
                    while len(_MEM_CACHE) > MAX_MEM_CELLS:
                        _MEM_CACHE.popitem(last=False)
                return cached
        except Exception:
            pass

    result: dict[str, Any] | None = None
    try:
        result = _fetch_from_s3_cog(cache_dir, cw, cs, ce, cn)
    except Exception as exc:
        print(f"[trees_feed] S3 COG error ({key}): {exc}", flush=True)
        result = None

    if result is None or not result.get("trees"):
        try:
            fb = _fetch_from_overpass(cw, cs, ce, cn)
            if fb.get("trees") or result is None:
                result = fb
        except Exception as exc:
            print(f"[trees_feed] Overpass fallback error ({key}): {exc}", flush=True)
            if result is None:
                result = {"v": 2, "source": "unavailable", "treeCount": 0, "trees": []}

    if result.get("source") != "unavailable":
        try:
            cell_path.write_text(json.dumps(result, separators=(",", ":")), encoding="utf-8")
        except Exception:
            pass
        with _CACHE_LOCK:
            _MEM_CACHE[key] = (time.time(), result)
            while len(_MEM_CACHE) > MAX_MEM_CELLS:
                _MEM_CACHE.popitem(last=False)

    return result
