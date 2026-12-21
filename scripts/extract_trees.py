"""
Extract individual 3D tree geometries from Meta / WRI 1m Global Canopy Height GeoTIFFs.

Detects local canopy maxima (height >= min_height, minimum spacing >= min_distance)
using scipy.ndimage.maximum_filter + greedy non-maximum suppression, converts pixel
centers to WGS-84 via pyproj, and exports closed octagonal GeoJSON polygons for
`part: "trunk"` and `part: "canopy"` with `base` and `height` properties.

Usage:
    python scripts/extract_trees.py path/to/canopy_height.tif --bbox 112.74 -7.29 112.80 -7.25
    python scripts/extract_trees.py path/to/canopy_height.tif --output public/assets/trees.geojson
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
from typing import Iterable

import numpy as np
from pyproj import Transformer
from scipy.ndimage import maximum_filter

METERS_PER_DEG_LAT = 111320.0
DEFAULT_OUTPUT = Path(__file__).resolve().parent.parent / "assets" / "trees.geojson"


def make_octagon_ring(lon: float, lat: float, radius_m: float, sides: int = 8) -> list[list[float]]:
    """Build a closed N-sided (default 8) polygon ring centered at (lon, lat) in WGS-84."""
    cos_lat = max(1e-6, math.cos(math.radians(lat)))
    dlat = radius_m / METERS_PER_DEG_LAT
    dlon = radius_m / (METERS_PER_DEG_LAT * cos_lat)
    ring: list[list[float]] = []
    for i in range(sides):
        angle = (2.0 * math.pi * i) / sides
        x = round(lon + dlon * math.cos(angle), 6)
        y = round(lat + dlat * math.sin(angle), 6)
        ring.append([x, y])
    ring.append(ring[0][:])
    return ring


def detect_tree_peaks(
    chm: np.ndarray,
    pixel_size_x_m: float,
    pixel_size_y_m: float,
    min_height_m: float = 3.0,
    min_distance_m: float = 4.0,
    max_trees: int | None = None,
) -> list[tuple[int, int, float]]:
    """
    Detect individual tree canopy peaks (row, col, height_m) from a 2D canopy height array.

    Applies scipy.ndimage.maximum_filter followed by height-sorted greedy NMS so flat-top
    canopy plateaus never produce duplicate trees closer than min_distance_m.
    """
    if chm.ndim != 2 or chm.size == 0:
        return []

    clean = np.where(np.isfinite(chm) & (chm > 0.0), chm, 0.0).astype(np.float32, copy=False)
    px_m = max(1e-3, min(abs(pixel_size_x_m), abs(pixel_size_y_m)))
    radius_px = max(1, int(round(min_distance_m / px_m)))
    win_px = max(3, radius_px * 2 + 1)

    local_max = maximum_filter(clean, size=win_px, mode="constant", cval=0.0)
    cand_mask = (clean >= float(min_height_m)) & (clean == local_max)
    rows, cols = np.nonzero(cand_mask)
    if rows.size == 0:
        return []

    heights = clean[rows, cols]
    order = np.argsort(-heights, kind="mergesort")

    min_dist_sq = float(min_distance_m) * float(min_distance_m)
    px_x = abs(float(pixel_size_x_m))
    px_y = abs(float(pixel_size_y_m))

    # Grid-bucketed greedy NMS for fast O(N) suppression on large tiles
    cell_m = max(min_distance_m, 1e-3)
    buckets: dict[tuple[int, int], list[tuple[float, float]]] = {}
    selected: list[tuple[int, int, float]] = []

    for idx in order:
        r = int(rows[idx])
        c = int(cols[idx])
        h = float(heights[idx])
        xm = c * px_x
        ym = r * px_y
        bx = int(math.floor(xm / cell_m))
        by = int(math.floor(ym / cell_m))

        too_close = False
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                pts = buckets.get((bx + dx, by + dy))
                if not pts:
                    continue
                for px_old, py_old in pts:
                    ddx = xm - px_old
                    ddy = ym - py_old
                    if (ddx * ddx + ddy * ddy) < min_dist_sq:
                        too_close = True
                        break
                if too_close:
                    break
            if too_close:
                break

        if too_close:
            continue

        buckets.setdefault((bx, by), []).append((xm, ym))
        selected.append((r, c, h))
        if max_trees is not None and max_trees > 0 and len(selected) >= max_trees:
            break

    return selected


def build_trees_geojson(trees: Iterable[tuple[float, float, float]]) -> dict:
    """
    Build a GeoJSON FeatureCollection with octagonal trunk & canopy polygons.

    Args:
        trees: Iterable of (lon_deg, lat_deg, height_m) tuples.
    """
    features: list[dict] = []
    for lon, lat, h in trees:
        height = float(h)
        trunk_h = round(max(1.2, height * 0.35), 2)
        canopy_h = round(height, 2)
        if canopy_h <= trunk_h:
            canopy_h = round(trunk_h + 0.5, 2)

        r_trunk = min(0.75, max(0.25, 0.18 + 0.025 * height))
        r_canopy = min(5.5, max(1.4, 0.90 + 0.22 * height))

        trunk_ring = make_octagon_ring(lon, lat, r_trunk, sides=8)
        canopy_ring = make_octagon_ring(lon, lat, r_canopy, sides=8)

        features.append(
            {
                "type": "Feature",
                "properties": {
                    "part": "trunk",
                    "base": 0.0,
                    "height": trunk_h,
                },
                "geometry": {
                    "type": "Polygon",
                    "coordinates": [trunk_ring],
                },
            }
        )
        features.append(
            {
                "type": "Feature",
                "properties": {
                    "part": "canopy",
                    "base": trunk_h,
                    "height": canopy_h,
                },
                "geometry": {
                    "type": "Polygon",
                    "coordinates": [canopy_ring],
                },
            }
        )

    return {"type": "FeatureCollection", "features": features}


def extract_trees_from_geotiff(
    input_tif: Path,
    min_height_m: float = 3.0,
    min_distance_m: float = 4.0,
    bbox_wgs84: tuple[float, float, float, float] | None = None,
    max_trees: int | None = None,
    height_scale: float = 1.0,
) -> dict:
    """Read a Canopy Height GeoTIFF with rasterio and return the extracted GeoJSON."""
    try:
        import rasterio
        from rasterio.windows import from_bounds
    except ImportError as exc:
        raise RuntimeError(
            "Missing dependency 'rasterio'. Install it with: pip install rasterio"
        ) from exc

    with rasterio.open(input_tif) as src:
        crs = src.crs
        if crs is None:
            raise ValueError(f"GeoTIFF has no CRS defined: {input_tif}")

        to_wgs84 = Transformer.from_crs(crs, "EPSG:4326", always_xy=True)

        if bbox_wgs84 is not None:
            to_src = Transformer.from_crs("EPSG:4326", crs, always_xy=True)
            lon_min, lat_min, lon_max, lat_max = bbox_wgs84
            xs, ys = to_src.transform(
                [lon_min, lon_max, lon_min, lon_max],
                [lat_min, lat_min, lat_max, lat_max],
            )
            win = from_bounds(min(xs), min(ys), max(xs), max(ys), transform=src.transform)
            win = win.intersection(rasterio.windows.Window(0, 0, src.width, src.height))
            win = win.round_offsets().round_lengths()
            if win.width <= 0 or win.height <= 0:
                return {"type": "FeatureCollection", "features": []}
            data = src.read(1, window=win).astype(np.float32)
            transform = src.window_transform(win)
        else:
            data = src.read(1).astype(np.float32)
            transform = src.transform

        if src.nodata is not None and math.isfinite(float(src.nodata)):
            data = np.where(data == float(src.nodata), 0.0, data)
        if height_scale != 1.0:
            data = data * float(height_scale)

        if crs.is_projected:
            px_x_m = abs(float(transform.a))
            px_y_m = abs(float(transform.e))
        else:
            cx_geo, cy_geo = transform * (data.shape[1] * 0.5, data.shape[0] * 0.5)
            _, center_lat = to_wgs84.transform(cx_geo, cy_geo)
            cos_lat = max(1e-6, math.cos(math.radians(center_lat)))
            px_x_m = abs(float(transform.a)) * METERS_PER_DEG_LAT * cos_lat
            px_y_m = abs(float(transform.e)) * METERS_PER_DEG_LAT

        peaks = detect_tree_peaks(
            data,
            pixel_size_x_m=px_x_m,
            pixel_size_y_m=px_y_m,
            min_height_m=min_height_m,
            min_distance_m=min_distance_m,
            max_trees=max_trees,
        )

        trees_wgs84: list[tuple[float, float, float]] = []
        if peaks:
            cols = np.array([c + 0.5 for _, c, _ in peaks], dtype=np.float64)
            rows = np.array([r + 0.5 for r, _, _ in peaks], dtype=np.float64)
            xs_src = transform.c + cols * transform.a + rows * transform.b
            ys_src = transform.f + cols * transform.d + rows * transform.e
            lons, lats = to_wgs84.transform(xs_src, ys_src)
            for lon, lat, (_, _, h) in zip(lons, lats, peaks):
                trees_wgs84.append((float(lon), float(lat), float(h)))

        return build_trees_geojson(trees_wgs84)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Extract 3D trunk/canopy polygons from Meta/WRI 1m Global Canopy Height GeoTIFF."
    )
    parser.add_argument("input_tif", type=Path, help="Path to Canopy Height GeoTIFF (.tif)")
    parser.add_argument(
        "--output",
        type=Path,
        default=DEFAULT_OUTPUT,
        help="Output GeoJSON path (default: studio/assets/trees.geojson; supports public/assets/trees.geojson)",
    )
    parser.add_argument(
        "--min-height",
        type=float,
        default=3.0,
        help="Minimum tree canopy height in meters (default: 3.0)",
    )
    parser.add_argument(
        "--min-distance",
        type=float,
        default=4.0,
        help="Minimum spacing between detected trees in meters (default: 4.0)",
    )
    parser.add_argument(
        "--bbox",
        type=float,
        nargs=4,
        metavar=("LON_MIN", "LAT_MIN", "LON_MAX", "LAT_MAX"),
        default=None,
        help="Optional WGS-84 crop bounding box",
    )
    parser.add_argument(
        "--max-trees",
        type=int,
        default=None,
        help="Optional cap on total exported trees (keeps tallest first)",
    )
    parser.add_argument(
        "--height-scale",
        type=float,
        default=1.0,
        help="Scale factor applied to raster values (default: 1.0)",
    )
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    bbox = tuple(args.bbox) if args.bbox is not None else None
    geojson = extract_trees_from_geotiff(
        input_tif=args.input_tif,
        min_height_m=args.min_height,
        min_distance_m=args.min_distance,
        bbox_wgs84=bbox,
        max_trees=args.max_trees,
        height_scale=args.height_scale,
    )
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(geojson, separators=(",", ":")), encoding="utf-8")
    tree_count = len(geojson["features"]) // 2
    print(f"Exported {tree_count} trees ({len(geojson['features'])} features) -> {args.output}")


if __name__ == "__main__":
    main()
