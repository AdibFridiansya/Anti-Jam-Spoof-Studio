"""
Live data feeds with local disk caching for studio:
1. GNSS-ONLY TLE feed from CelesTrak (GPS, GLONASS, Galileo, BeiDou)
2. Live global wind vector grid & point forecast from Open-Meteo (GFS/ECMWF, free no API key)
"""

from __future__ import annotations

import json
import math
import os
import threading
import time
import urllib.error
import urllib.request
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from typing import Any

# Thread-safe in-memory caches to eliminate repeated disk JSON parses & redundant API calls
_MEM_LOCK = threading.Lock()
_GNSS_MEM_CACHE: dict[str, Any] | None = None
_WIND_GRID_MEM_CACHE: dict[str, Any] | None = None
_POINT_WIND_MEM_CACHE: dict[tuple[float, float], tuple[float, dict[str, Any]]] = {}
POINT_WIND_CACHE_TTL_S = 5 * 60  # 5 menit per sel 0.05 deg (~5 km)

# STRICTLY GNSS OPERATIONAL CONSTELLATIONS ONLY
GNSS_GROUPS: list[tuple[str, str]] = [
    ("GPS", "gps-ops"),
    ("GLONASS", "glo-ops"),
    ("Galileo", "galileo"),
    ("BeiDou", "beidou"),
]

GNSS_CACHE_TTL_S = 6 * 3600      # 6 jam
WIND_GRID_CACHE_TTL_S = 20 * 60  # 20 menit

GRID_LATS = list(range(-60, 61, 20))    # 7 baris: -60, -40, -20, 0, 20, 40, 60
GRID_LONS = list(range(-180, 161, 20))  # 18 kolom: -180..+160 step 20 deg


def _http_get_text(url: str, timeout: float = 12.0) -> str:
    req = urllib.request.Request(url, headers={"User-Agent": "ins-gnss-sim-map/1.0"})
    with urllib.request.urlopen(req, timeout=timeout) as resp:
        return resp.read().decode("utf-8", errors="ignore")


def _parse_tle_text(text: str, constellation: str) -> list[dict[str, Any]]:
    lines = [ln.strip() for ln in text.splitlines() if ln.strip()]
    sats: list[dict[str, Any]] = []
    i = 0
    while i + 2 < len(lines):
        name = lines[i]
        l1 = lines[i + 1]
        l2 = lines[i + 2]
        if l1.startswith("1 ") and l2.startswith("2 "):
            norad_id = l1[2:7].strip()
            sats.append(
                {
                    "name": name,
                    "noradId": norad_id,
                    "constellation": constellation,
                    "line1": l1,
                    "line2": l2,
                }
            )
            i += 3
        else:
            i += 1
    return sats


def get_gnss_tle_payload(cache_dir: Path, force_refresh: bool = False) -> dict[str, Any]:
    """Ambil TLE satelit GNSS murni (GPS, GLONASS, Galileo, BeiDou) dengan memory + disk cache."""
    global _GNSS_MEM_CACHE
    now = time.time()
    if not force_refresh:
        with _MEM_LOCK:
            if (
                _GNSS_MEM_CACHE
                and isinstance(_GNSS_MEM_CACHE.get("satellites"), list)
                and len(_GNSS_MEM_CACHE["satellites"]) > 20
                and (now - float(_GNSS_MEM_CACHE.get("fetchedAt", 0))) < GNSS_CACHE_TTL_S
            ):
                return _GNSS_MEM_CACHE

    cache_dir.mkdir(parents=True, exist_ok=True)
    cache_file = cache_dir / "gnss_tle_cache.json"

    cached: dict[str, Any] | None = None
    if cache_file.exists():
        try:
            cached = json.loads(cache_file.read_text(encoding="utf-8"))
        except Exception:
            cached = None

    if (
        not force_refresh
        and cached
        and isinstance(cached.get("satellites"), list)
        and len(cached["satellites"]) > 20
        and (now - float(cached.get("fetchedAt", 0))) < GNSS_CACHE_TTL_S
    ):
        cached["source"] = "cache"
        with _MEM_LOCK:
            _GNSS_MEM_CACHE = cached
        return cached

    def fetch_group(item: tuple[str, str]) -> list[dict[str, Any]]:
        const_name, group_slug = item
        url = f"https://celestrak.org/NORAD/elements/gp.php?GROUP={group_slug}&FORMAT=tle"
        txt = _http_get_text(url, timeout=12.0)
        return _parse_tle_text(txt, const_name)

    all_sats: list[dict[str, Any]] = []
    seen_norad: set[str] = set()
    counts: dict[str, int] = {name: 0 for name, _ in GNSS_GROUPS}

    try:
        with ThreadPoolExecutor(max_workers=4) as pool:
            results = list(pool.map(fetch_group, GNSS_GROUPS))
        for group_sats in results:
            for sat in group_sats:
                nid = sat["noradId"]
                if nid in seen_norad:
                    continue
                seen_norad.add(nid)
                all_sats.append(sat)
                counts[sat["constellation"]] = counts.get(sat["constellation"], 0) + 1
    except Exception as exc:
        if cached and cached.get("satellites"):
            cached["source"] = f"offline-cache ({exc})"
            return cached
        raise

    if not all_sats and cached and cached.get("satellites"):
        cached["source"] = "offline-cache"
        return cached

    payload = {
        "fetchedAt": now,
        "fetchedAtIso": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime(now)),
        "source": "live-celestrak",
        "total": len(all_sats),
        "counts": counts,
        "satellites": all_sats,
    }
    try:
        cache_file.write_text(json.dumps(payload), encoding="utf-8")
    except Exception:
        pass
    with _MEM_LOCK:
        _GNSS_MEM_CACHE = payload
    return payload


def _deg_to_cardinal(deg: float) -> str:
    dirs = ["N", "NE", "E", "SE", "S", "SW", "W", "NW"]
    idx = int(((deg % 360.0) + 22.5) // 45.0) % 8
    return dirs[idx]


def get_global_wind_grid(cache_dir: Path, force_refresh: bool = False) -> dict[str, Any]:
    """Ambil grid vektor angin global live dari Open-Meteo (batch) dengan memory + disk cache."""
    global _WIND_GRID_MEM_CACHE
    now = time.time()
    if not force_refresh:
        with _MEM_LOCK:
            if (
                _WIND_GRID_MEM_CACHE
                and _WIND_GRID_MEM_CACHE.get("u")
                and (now - float(_WIND_GRID_MEM_CACHE.get("fetchedAt", 0))) < WIND_GRID_CACHE_TTL_S
            ):
                return _WIND_GRID_MEM_CACHE

    cache_dir.mkdir(parents=True, exist_ok=True)
    cache_file = cache_dir / "wind_grid_cache.json"

    cached: dict[str, Any] | None = None
    if cache_file.exists():
        try:
            cached = json.loads(cache_file.read_text(encoding="utf-8"))
        except Exception:
            cached = None

    if (
        not force_refresh
        and cached
        and cached.get("u")
        and (now - float(cached.get("fetchedAt", 0))) < WIND_GRID_CACHE_TTL_S
    ):
        cached["source"] = "cache"
        with _MEM_LOCK:
            _WIND_GRID_MEM_CACHE = cached
        return cached

    coords: list[tuple[int, int]] = [
        (lat, lon) for lat in GRID_LATS for lon in GRID_LONS
    ]

    # Bagi menjadi 2 batch kecil (~63 titik per batch) agar URL pendek & sangat cepat
    mid = len(coords) // 2
    batches = [coords[:mid], coords[mid:]]

    def fetch_batch(pts: list[tuple[int, int]]) -> list[dict[str, Any]]:
        lat_str = ",".join(str(p[0]) for p in pts)
        lon_str = ",".join(str(p[1]) for p in pts)
        url = (
            "https://api.open-meteo.com/v1/forecast"
            f"?latitude={lat_str}&longitude={lon_str}"
            "&current=wind_speed_10m,wind_direction_10m"
            "&wind_speed_unit=ms"
        )
        raw = json.loads(_http_get_text(url, timeout=14.0))
        return raw if isinstance(raw, list) else [raw]

    try:
        with ThreadPoolExecutor(max_workers=2) as pool:
            res_batches = list(pool.map(fetch_batch, batches))
        items = res_batches[0] + res_batches[1]
    except Exception as exc:
        if cached and cached.get("u"):
            cached["source"] = f"offline-cache ({exc})"
            return cached
        raise

    u_flat: list[float] = []
    v_flat: list[float] = []
    spd_flat: list[float] = []
    obs_time = ""

    for item in items:
        cur = item.get("current", {})
        spd = float(cur.get("wind_speed_10m") or 0.0)
        wdir = float(cur.get("wind_direction_10m") or 0.0)
        if not obs_time and cur.get("time"):
            obs_time = str(cur["time"])
        # Konversi arah meteorologi (angin BERASAL DARI) ke vektor aliran (u=East, v=North)
        rad = math.radians(wdir)
        u = -spd * math.sin(rad)
        v = -spd * math.cos(rad)
        u_flat.append(round(u, 3))
        v_flat.append(round(v, 3))
        spd_flat.append(round(spd, 2))

    payload = {
        "fetchedAt": now,
        "obsTime": obs_time,
        "source": "live-open-meteo",
        "lats": GRID_LATS,
        "lons": GRID_LONS,
        "u": u_flat,
        "v": v_flat,
        "speed": spd_flat,
    }
    try:
        cache_file.write_text(json.dumps(payload), encoding="utf-8")
    except Exception:
        pass
    with _MEM_LOCK:
        _WIND_GRID_MEM_CACHE = payload
    return payload


def get_point_wind(lat: float, lon: float) -> dict[str, Any]:
    """Ambil data angin live presisi pada 1 titik koordinat WGS-84 dengan spatial memory cache."""
    lat_c = max(-85.0, min(85.0, round(lat, 4)))
    lon_c = ((lon + 180.0) % 360.0) - 180.0
    lon_c = round(lon_c, 4)

    cell_key = (round(lat_c / 0.05) * 0.05, round(lon_c / 0.05) * 0.05)
    now = time.time()
    with _MEM_LOCK:
        hit = _POINT_WIND_MEM_CACHE.get(cell_key)
        if hit and (now - hit[0]) < POINT_WIND_CACHE_TTL_S:
            return hit[1]

    url = (
        "https://api.open-meteo.com/v1/forecast"
        f"?latitude={lat_c}&longitude={lon_c}"
        "&current=wind_speed_10m,wind_direction_10m,wind_gusts_10m"
        "&wind_speed_unit=ms"
    )
    data = json.loads(_http_get_text(url, timeout=10.0))
    cur = data.get("current", {})
    spd_ms = float(cur.get("wind_speed_10m") or 0.0)
    gust_ms = float(cur.get("wind_gusts_10m") or 0.0)
    wdir = float(cur.get("wind_direction_10m") or 0.0)
    res = {
        "lat": lat_c,
        "lon": lon_c,
        "speedMs": round(spd_ms, 2),
        "speedKmh": round(spd_ms * 3.6, 1),
        "gustMs": round(gust_ms, 2),
        "dirDeg": round(wdir, 1),
        "cardinal": _deg_to_cardinal(wdir),
        "obsTime": cur.get("time", ""),
        "source": "live-open-meteo",
    }
    with _MEM_LOCK:
        if len(_POINT_WIND_MEM_CACHE) > 128:
            oldest_k = min(_POINT_WIND_MEM_CACHE, key=lambda k: _POINT_WIND_MEM_CACHE[k][0])
            _POINT_WIND_MEM_CACHE.pop(oldest_k, None)
        _POINT_WIND_MEM_CACHE[cell_key] = (now, res)
    return res


# =============================================================================
# 4) OFFICIAL GOOGLE PLACES API (NEW) NEARBY POI FEED (WITH DISK CACHE)
# =============================================================================
GOOGLE_POI_CACHE_TTL_SEC = 30 * 24 * 3600  # 30 days local grid cache


def get_google_places_key(cache_dir: Path) -> str:
    env_key = (os.environ.get("GOOGLE_MAPS_API_KEY") or "").strip()
    if env_key:
        return env_key
    key_file = cache_dir / "google_api_key.txt"
    if key_file.exists():
        try:
            return key_file.read_text(encoding="utf-8").strip()
        except Exception:
            return ""
    return ""


def save_google_places_key(cache_dir: Path, api_key: str) -> bool:
    cache_dir.mkdir(parents=True, exist_ok=True)
    key_file = cache_dir / "google_api_key.txt"
    cleaned = (api_key or "").strip()
    if not cleaned:
        if key_file.exists():
            key_file.unlink()
        return False
    key_file.write_text(cleaned, encoding="utf-8")
    return True


def _classify_google_place_type(primary_type: str, types: list[str]) -> str:
    tset = {str(t).lower() for t in (types or [])}
    pt = str(primary_type or "").lower()
    if pt:
        tset.add(pt)

    if any(k in tset for k in ("cafe", "coffee_shop", "tea_house", "bakery")):
        return "cafe"
    if any(k in tset for k in ("restaurant", "fast_food_restaurant", "meal_takeaway", "meal_delivery", "food", "bar", "ice_cream_shop", "breakfast_restaurant", "indonesian_restaurant")):
        return "food"
    if any(k in tset for k in ("lodging", "hotel", "motel", "guest_house", "hostel", "bed_and_breakfast", "resort_hotel", "extended_stay_hotel")):
        return "lodging"
    if any(k in tset for k in ("hospital", "doctor", "dentist", "pharmacy", "drugstore", "medical_lab", "health", "clinic")):
        return "health"
    if any(k in tset for k in ("supermarket", "grocery_store", "convenience_store", "shopping_mall", "clothing_store", "department_store", "electronics_store", "home_goods_store", "store", "market")):
        return "shop"
    if any(k in tset for k in ("mosque", "church", "hindu_temple", "synagogue", "place_of_worship")):
        return "worship"
    if any(k in tset for k in ("school", "primary_school", "secondary_school", "university", "preschool", "library")):
        return "edu"
    if any(k in tset for k in ("park", "playground", "garden", "botanical_garden", "stadium", "sports_complex", "gym")):
        return "park"
    if any(k in tset for k in ("transit_station", "train_station", "subway_station", "bus_station", "bus_stop", "airport", "ferry_terminal")):
        return "transit"
    if any(k in tset for k in ("car_repair", "car_wash", "car_dealer", "gas_station", "parking")):
        return "auto"
    return "place"


def get_nearby_google_pois(cache_dir: Path, lat: float, lon: float, radius_m: float = 220.0) -> dict[str, Any]:
    api_key = get_google_places_key(cache_dir)
    if not api_key:
        return {
            "ok": True,
            "source": "local_tiles",
            "hasGoogleKey": False,
            "places": [],
        }

    # Quantize to ~200 m grid cell for aggressive local disk caching
    cell_lat = round(lat / 0.0018) * 0.0018
    cell_lon = round(lon / 0.0018) * 0.0018
    poi_dir = cache_dir / "google_pois"
    poi_dir.mkdir(parents=True, exist_ok=True)
    cache_path = poi_dir / f"g_{cell_lat:.4f}_{cell_lon:.4f}.json"

    if cache_path.exists():
        try:
            age = time.time() - cache_path.stat().st_mtime
            if age < GOOGLE_POI_CACHE_TTL_SEC:
                cached = json.loads(cache_path.read_text(encoding="utf-8"))
                return {
                    "ok": True,
                    "source": "google_places",
                    "cached": True,
                    "hasGoogleKey": True,
                    "places": cached.get("places", []),
                }
        except Exception:
            pass

    payload = {
        "maxResultCount": 20,
        "rankPreference": "DISTANCE",
        "locationRestriction": {
            "circle": {
                "center": {"latitude": float(cell_lat), "longitude": float(cell_lon)},
                "radius": float(max(80.0, min(500.0, radius_m))),
            }
        },
    }
    req = urllib.request.Request(
        "https://places.googleapis.com/v1/places:searchNearby",
        data=json.dumps(payload).encode("utf-8"),
        method="POST",
        headers={
            "Content-Type": "application/json",
            "X-Goog-Api-Key": api_key,
            "X-Goog-FieldMask": "places.displayName,places.location,places.primaryType,places.types",
            "User-Agent": USER_AGENT,
        },
    )
    try:
        with urllib.request.urlopen(req, timeout=8.0) as resp:
            raw = json.loads(resp.read().decode("utf-8", errors="replace"))
    except urllib.error.HTTPError as exc:
        err_msg = ""
        try:
            err_msg = exc.read().decode("utf-8", errors="replace")[:240]
        except Exception:
            err_msg = str(exc)
        return {
            "ok": False,
            "source": "google_places_error",
            "hasGoogleKey": True,
            "error": f"Google Places HTTP {exc.code}: {err_msg}",
            "places": [],
        }
    except Exception as exc:
        return {
            "ok": False,
            "source": "google_places_error",
            "hasGoogleKey": True,
            "error": str(exc),
            "places": [],
        }

    places_out = []
    for pl in raw.get("places", []) or []:
        loc = pl.get("location") or {}
        plat = loc.get("latitude")
        plon = loc.get("longitude")
        dn = pl.get("displayName") or {}
        name = str(dn.get("text") or "").strip()
        if not name or plat is None or plon is None:
            continue
        cat = _classify_google_place_type(pl.get("primaryType", ""), pl.get("types", []))
        places_out.append({
            "name": name,
            "lat": round(float(plat), 7),
            "lon": round(float(plon), 7),
            "category": cat,
            "primaryType": str(pl.get("primaryType") or ""),
        })

    try:
        cache_path.write_text(json.dumps({"places": places_out}, ensure_ascii=False), encoding="utf-8")
    except Exception:
        pass

    return {
        "ok": True,
        "source": "google_places",
        "cached": False,
        "hasGoogleKey": True,
        "places": places_out,
    }
