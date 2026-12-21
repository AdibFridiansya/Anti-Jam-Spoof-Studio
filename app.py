r"""
INS/GNSS Simulator — Tahap 1: Peta Globe 3D Navigation (Dark & Light Mode)
Stack: Python + leafmap.maplibregl (MapLibre GL JS v5.3.1) + pywebview

Arsitektur Ringan & Smooth (iGPU VRAM 500 MB):
- Terisolasi penuh di E:\Tugas Akhir\New Firmware\studio\
- Proyeksi 3D Globe (Bola Bumi) native MapLibre GL v5
- Hanya 2 mode mutually exclusive (teardown total via setStyle(..., { diff: false })):
    1. Navigation 3D (Dark)  : Gaya Mapbox Navigation Night / FireMap.live (jalan biru & ungu, batas darat ungu, blok gedung 3D berwarna)
    2. Navigation 3D (Light) : Gaya Navigation 3D terang (OpenFreeMap Liberty murni vektor + blok gedung 3D berwarna)
- Smooth Zoom Architecture:
    * Cache style JSON lokal (studio/cache/) -> instant boot & mode switch
    * WebView2 persistent disk cache (private_mode=False, storage_path=studio/cache/webview_cache)
    * MapLibre cancelPendingTileRequestsWhileZooming=True, maxTileCacheSize=64 (vector only ~15 MB VRAM), maxTileCacheZoomLevels=4
    * Smooth scrollZoom wheel rate (1/300) + rAF-throttled WGS-84 HUD (0 DOM jank)
    * DPR <= 1.25, antialias=False
"""

from __future__ import annotations

import functools
import gzip
import http.server
import json
import os
import re
import shutil
import subprocess
import threading
import urllib.error
import urllib.parse
import urllib.request
import webbrowser
from pathlib import Path

import attack_env
import data_feeds
import ekf_bridge_client
import gnss_bridge_client
import jamming_bridge_client
import mission_io
import trees_feed
import leafmap.maplibregl as leafmap_ml
import maplibre._utils as _ml_utils
import maplibre.map as _ml_map


def _read_internal_file_utf8(*args: str) -> str:
    """Fix bug Windows cp1252 pada maplibre._utils.read_internal_file saat membaca pywidget.js."""
    with open(_ml_utils.get_internal_file_path(*args), encoding="utf-8") as f:
        return f.read()


_ml_utils.read_internal_file = _read_internal_file_utf8
_ml_map.read_internal_file = _read_internal_file_utf8

# Koordinat WGS-84 (EPSG:4326): Surabaya, Indonesia
SURABAYA_LON = 112.7521
SURABAYA_LAT = -7.2575
INITIAL_ZOOM = 2.6
INITIAL_PITCH = 32.0
INITIAL_BEARING = -12.0

# Optimasi VRAM 500 MB + Smooth & Sharp Vector/Raster Zoom
MAX_DPR = 1.5
MAX_TILE_CACHE_SIZE = 160  # Vector tiles sangat kecil (~40 KB/tile -> masih aman di VRAM 500 MB)
MAX_TILE_CACHE_ZOOM_LEVELS = 6

OPENFREEMAP_DARK_BASE_URL = "https://tiles.openfreemap.org/styles/fiord"
OPENFREEMAP_LIGHT_BASE_URL = "https://tiles.openfreemap.org/styles/liberty"
OPENFREEMAP_SPRITE_URL = "https://tiles.openfreemap.org/sprites/ofm_f384/ofm"

EMPTY_BOOT_STYLE = {
    "version": 8,
    "projection": {"type": "globe"},
    "sources": {},
    "layers": [],
}


def ensure_cached_styles(cache_dir: Path) -> None:
    """Cache style JSON OpenFreeMap secara lokal agar startup & pindah mode instan (0 ms network)."""
    cache_dir.mkdir(parents=True, exist_ok=True)
    targets = [
        ("style_dark_base.json", OPENFREEMAP_DARK_BASE_URL),
        ("style_light_base.json", OPENFREEMAP_LIGHT_BASE_URL),
    ]
    for filename, url in targets:
        dest = cache_dir / filename
        if dest.exists() and dest.stat().st_size > 1000:
            continue
        try:
            req = urllib.request.Request(url, headers={"User-Agent": "sim-map-v1/1.0"})
            with urllib.request.urlopen(req, timeout=10) as resp:
                data = resp.read()
            if len(data) > 1000:
                dest.write_bytes(data)
        except Exception:
            # Fallback otomatis ke URL online di browser bila pre-cache gagal
            pass


def build_map_html() -> str:
    """Bangun halaman peta Globe 3D Navigation fullscreen menggunakan leafmap.maplibregl."""
    m = leafmap_ml.Map(
        center=[SURABAYA_LON, SURABAYA_LAT],
        zoom=INITIAL_ZOOM,
        pitch=INITIAL_PITCH,
        bearing=INITIAL_BEARING,
        style=EMPTY_BOOT_STYLE,
        max_pitch=72,
        max_zoom=20,
        controls={},
    )

    raw_html = m.to_html(
        title="Navigation 3D Globe — WGS-84",
        width="100%",
        height="100vh",
    )

    old_bootstrap = (
        'window.pymaplibregl=function({mapOptions:y,calls:h})'
        '{let m="pymaplibregl",x=document.getElementById(m),'
        'g=new sl(Object.assign({container:x?.id},y));'
        'g.getMap().on("load",()=>{g.render(h)})}'
    )
    new_bootstrap = (
        'window.pymaplibregl=function({mapOptions:y,calls:h})'
        '{let m="pymaplibregl",x=document.getElementById(m);'
        f'const safeOpts=Object.assign({{container:x?.id,pixelRatio:Math.min(window.devicePixelRatio||1,{MAX_DPR}),'
        f'maxTileCacheSize:{MAX_TILE_CACHE_SIZE},maxTileCacheZoomLevels:{MAX_TILE_CACHE_ZOOM_LEVELS},'
        'cancelPendingTileRequestsWhileZooming:false,refreshExpiredTiles:false,fadeDuration:80,'
        'canvasContextAttributes:{alpha:true,antialias:false,powerPreference:"default"}},y);'
        'let g=new sl(safeOpts);'
        'window.__simMap=g.getMap();'
        'if(window.__onSimMapReady){window.__onSimMapReady(window.__simMap);}'
        'window.__simMap.on("load",()=>{g.render(h)})}'
    )

    if old_bootstrap not in raw_html:
        raise RuntimeError(
            "Format template leafmap.maplibregl berubah; bootstrap pymaplibregl tidak ditemukan."
        )

    patched_html = raw_html.replace(old_bootstrap, new_bootstrap, 1)

    # 1b) True 3D Depth Horizon Fog langsung di vertex shader fillExtrusion:
    #     Setiap gedung tinggi memudar seragam dari alas sampai atap berdasarkan jarak 3D alasnya ke horizon
    #     (TIDAK PERNAH terpotong garis kabut 2D di tengah gedung!).
    old_fe_proj = (
        "#ifdef GLOBE\n"
        "vec3 spherePos=projectToSphere(posInTile,a_pos);gl_Position=interpolateProjectionFor3D(posInTile,spherePos,elevation);\n"
        "#else\n"
        "gl_Position=u_projection_matrix*vec4(posInTile,elevation,1.0);\n"
        "#endif"
    )
    new_fe_proj = (
        "vec4 _fogBasePos;\n"
        "#ifdef GLOBE\n"
        "vec3 spherePos=projectToSphere(posInTile,a_pos);gl_Position=interpolateProjectionFor3D(posInTile,spherePos,elevation);_fogBasePos=interpolateProjectionFor3D(posInTile,spherePos,0.0);\n"
        "#else\n"
        "gl_Position=u_projection_matrix*vec4(posInTile,elevation,1.0);_fogBasePos=u_projection_matrix*vec4(posInTile,0.0,1.0);\n"
        "#endif"
    )
    old_fe_end = (
        "v_color.b+=clamp(color.b*directional*u_lightcolor.b,mix(0.0,0.3,1.0-u_lightcolor.b),1.0);v_color*=u_opacity;}"
    )
    new_fe_end = (
        "v_color.b+=clamp(color.b*directional*u_lightcolor.b,mix(0.0,0.3,1.0-u_lightcolor.b),1.0);"
        "float _pitchTan=abs(u_projection_matrix[2].y)/(3.0*max(abs(u_projection_matrix[2].w),0.0001));"
        "float _pitchW=smoothstep(1.35,3.2,_pitchTan);"
        "float _horNdcY=3.0/max(_pitchTan,0.001);"
        "float _baseNdcY=_fogBasePos.y/max(_fogBasePos.w,0.0001);"
        "float _bFog=_pitchW*(1.0-smoothstep(0.04,0.52,_horNdcY-_baseNdcY));"
        "vec3 _fogCol=(u_lightintensity>0.40)?vec3(0.192,0.212,0.267):vec3(0.804,0.898,0.976);"
        "v_color.rgb=mix(v_color.rgb,_fogCol,_bFog*0.97);"
        "v_color*=u_opacity;}"
    )
    if old_fe_proj in patched_html and old_fe_end in patched_html:
        patched_html = patched_html.replace(old_fe_proj, new_fe_proj, 1)
        patched_html = patched_html.replace(old_fe_end, new_fe_end, 1)

    ui_css = """
<link rel="stylesheet" href="./assets/fonts.css">
<style>
  :root {
    --ios-spring: cubic-bezier(0.32, 0.72, 0, 1);
    --ios-spring-bounce: cubic-bezier(0.28, 1.18, 0.38, 1);
    --ios-dur-fast: 0.34s;
    --ios-dur-med: 0.44s;
    --ios-dur-slow: 0.56s;
  }
  html, body {
    margin: 0 !important;
    padding: 0 !important;
    width: 100vw !important;
    height: 100vh !important;
    overflow: hidden !important;
    background-color: #303542;
    font-family: "Plus Jakarta Sans", -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, sans-serif;
    -webkit-font-smoothing: antialiased;
  }
  body.theme-dark {
    color-scheme: dark;
  }
  body.theme-light {
    color-scheme: light;
    background-color: #EEF2F5 !important;
  }
  #starfield {
    position: fixed;
    inset: 0;
    width: 100vw;
    height: 100vh;
    z-index: 0;
    pointer-events: none;
    display: block;
  }
  #pymaplibregl {
    width: 100vw !important;
    height: 100vh !important;
    position: fixed !important;
    inset: 0 !important;
    z-index: 1;
    background: transparent !important;
  }
  #wind-canvas {
    position: fixed;
    inset: 0;
    width: 100vw;
    height: 100vh;
    z-index: 2;
    pointer-events: none;
    display: block;
  }
  /* Top-center frameless Saltmere-inspired navbar: Home | Mission (Jingga & Krim gradient) */
  #center-mode-pill {
    position: fixed;
    top: 22px;
    left: 50%;
    transform: translateX(-50%);
    z-index: 9999;
    display: inline-flex;
    align-items: center;
    gap: 40px;
    padding: 4px 10px;
    background: transparent;
    border: none;
    box-shadow: none;
    user-select: none;
  }
  #center-pill-track,
  #center-pill-thumb {
    display: none;
  }
  .pill-tab {
    position: relative;
    z-index: 2;
    appearance: none;
    border: none;
    outline: none;
    background: transparent;
    min-width: auto;
    height: auto;
    padding: 6px 2px 11px 2px;
    border-radius: 0;
    display: inline-flex;
    align-items: center;
    justify-content: center;
    font-family: "Plus Jakarta Sans", -apple-system, BlinkMacSystemFont, "Segoe UI", sans-serif;
    font-size: 18px;
    font-weight: 500;
    letter-spacing: -0.015em;
    color: #ffffff;
    text-shadow: 0 1px 10px rgba(12, 14, 22, 0.55);
    cursor: pointer;
    transition: color 0.38s var(--ios-spring), opacity 0.38s var(--ios-spring), transform 0.38s var(--ios-spring);
  }
  .pill-tab span {
    display: inline-block;
    transition: opacity 0.38s var(--ios-spring), filter 0.38s var(--ios-spring);
  }
  /* Signature Saltmere left-to-right fading gradient underline (Krim -> Jingga -> transparan) */
  .pill-tab::after {
    content: "";
    position: absolute;
    left: 0;
    right: -4px;
    bottom: 2px;
    height: 2px;
    border-radius: 9999px;
    background: linear-gradient(90deg, #FFF2DA 0%, #FFB06E 36%, #EC6028 68%, rgba(236, 96, 40, 0) 100%);
    box-shadow: 0 0 10px rgba(241, 106, 54, 0.42);
    transform: scaleX(0);
    transform-origin: left center;
    opacity: 0;
    pointer-events: none;
    transition: transform 0.46s var(--ios-spring), opacity 0.38s var(--ios-spring);
  }
  .pill-tab.active::after,
  .pill-tab:hover::after {
    transform: scaleX(1);
    opacity: 1;
  }
  .pill-tab.active span,
  .pill-tab:hover span {
    background: linear-gradient(95deg, #FFF3DF 0%, #FFB878 48%, #F26A34 100%);
    -webkit-background-clip: text;
    background-clip: text;
    color: transparent;
    text-shadow: none;
    filter: drop-shadow(0 1px 8px rgba(241, 106, 54, 0.34));
  }
  .pill-tab:not(.active):not(:hover) {
    opacity: 0.88;
  }
  /* Adaptive high-contrast mode on light maps (Home Light 3D & Mission Light Mode) */
  body.theme-light .pill-tab {
    color: rgba(31, 41, 55, 0.84);
    text-shadow: 0 1px 10px rgba(255, 255, 255, 0.88);
  }
  body.theme-light .pill-tab::after {
    background: linear-gradient(90deg, #EA580C 0%, #FF6B2B 42%, #FFB06E 76%, rgba(255, 176, 110, 0) 100%);
    box-shadow: 0 1px 6px rgba(255, 107, 43, 0.28);
  }
  body.theme-light .pill-tab.active span,
  body.theme-light .pill-tab:hover span {
    background: linear-gradient(95deg, #EA580C 0%, #FF6B2B 52%, #FF8A4C 100%);
    -webkit-background-clip: text;
    background-clip: text;
    color: transparent;
    text-shadow: none;
    filter: drop-shadow(0 1px 6px rgba(252, 248, 240, 0.85));
  }
  /* Left-edge Light Liquid Glass Dock (Map, Satellite, Wind, Camera) with S-curve concave flares */
  #side-glass-dock {
    box-sizing: border-box;
    position: fixed;
    left: 0;
    top: 50%;
    transform: translateY(-50%);
    z-index: 9998;
    width: 76px;
    height: 336px;
    display: flex;
    flex-direction: column;
    align-items: center;
    justify-content: center;
    gap: 12px;
    padding: 46px 12px;
    user-select: none;
    pointer-events: none;
  }
  #side-dock-glass {
    position: absolute;
    inset: 0;
    background: linear-gradient(
      160deg,
      rgba(255, 255, 255, 0.34) 0%,
      rgba(255, 255, 255, 0.11) 52%,
      rgba(255, 255, 255, 0.22) 100%
    );
    backdrop-filter: blur(11px) saturate(210%) brightness(1.06);
    -webkit-backdrop-filter: blur(11px) saturate(210%) brightness(1.06);
    clip-path: path("M 0 0 C 0 20 16 34 38 34 A 38 38 0 0 1 76 72 L 76 264 A 38 38 0 0 1 38 302 C 16 302 0 316 0 336 Z");
    pointer-events: auto;
  }
  #side-dock-rim {
    position: absolute;
    inset: 0;
    width: 76px;
    height: 336px;
    pointer-events: none;
    filter: drop-shadow(3px 6px 14px rgba(28, 22, 18, 0.18));
  }
  .dock-btn {
    position: relative;
    z-index: 2;
    pointer-events: auto;
    appearance: none;
    border: 1px solid rgba(255, 255, 255, 0.85);
    outline: none;
    width: 52px;
    height: 52px;
    border-radius: 50%;
    background: #FCF9F4;
    color: #292524;
    display: inline-flex;
    align-items: center;
    justify-content: center;
    cursor: pointer;
    box-shadow: 0 3px 10px rgba(28, 22, 18, 0.12), 0 1px 2px rgba(28, 22, 18, 0.06);
    transition: transform 0.34s var(--ios-spring), background 0.34s var(--ios-spring), color 0.34s var(--ios-spring), box-shadow 0.34s var(--ios-spring), border-color 0.34s var(--ios-spring);
  }
  .dock-btn:hover {
    transform: scale(1.05);
    background: #FFF3EC;
    color: #E85D2A;
    border-color: rgba(232, 93, 42, 0.35);
    box-shadow: 0 6px 16px rgba(232, 93, 42, 0.20);
  }
  .dock-btn.locked {
    background: rgba(245, 241, 234, 0.72);
    color: #8C857B;
    border-color: rgba(255, 255, 255, 0.52);
    cursor: not-allowed;
    box-shadow: 0 2px 6px rgba(28, 22, 18, 0.08);
  }
  .dock-btn.locked:hover {
    transform: none;
    background: rgba(245, 241, 234, 0.78);
    color: #8C857B;
    border-color: rgba(255, 255, 255, 0.55);
    box-shadow: 0 2px 6px rgba(28, 22, 18, 0.08);
  }
  #dock-btn-camera .icon-cam-on {
    display: block;
  }
  #dock-btn-camera .icon-cam-off {
    display: none;
  }
  #dock-btn-camera.locked .icon-cam-on {
    display: none;
  }
  #dock-btn-camera.locked .icon-cam-off {
    display: block;
  }
  .dock-btn.open {
    background: linear-gradient(180deg, #F16A36 0%, #DF521E 100%);
    border-color: rgba(255, 255, 255, 0.32);
    color: #ffffff;
    box-shadow: 0 6px 16px rgba(232, 93, 42, 0.40);
  }
  .dock-btn svg {
    width: 17px;
    height: 17px;
    stroke: currentColor;
    fill: none;
    stroke-width: 1.65;
    stroke-linecap: round;
    stroke-linejoin: round;
  }
  .dock-btn::after {
    content: attr(data-label);
    position: absolute;
    left: 62px;
    padding: 5px 10px;
    border-radius: 8px;
    background: rgba(255, 255, 255, 0.94);
    border: 1px solid rgba(15, 23, 42, 0.10);
    box-shadow: 0 6px 16px rgba(15, 23, 42, 0.12);
    color: #1F2937;
    font-size: 12px;
    font-weight: 500;
    white-space: nowrap;
    opacity: 0;
    pointer-events: none;
    transform: translateX(-4px);
    transition: opacity 0.15s ease, transform 0.15s ease;
  }
  .dock-btn:not(.open):hover::after {
    opacity: 1;
    transform: translateX(0);
  }
  /* Crystal iPhone Liquid Glass Popover Panel */
  #dock-popover {
    display: none;
    position: fixed;
    left: 90px;
    top: 50%;
    transform: translateY(-50%);
    z-index: 9998;
    width: 288px;
    border-radius: 22px;
    background: linear-gradient(
      145deg,
      rgba(255, 255, 255, 0.56) 0%,
      rgba(255, 252, 248, 0.34) 55%,
      rgba(255, 255, 255, 0.46) 100%
    );
    border: 1px solid rgba(255, 255, 255, 0.72);
    backdrop-filter: blur(18px) saturate(210%) brightness(1.08);
    -webkit-backdrop-filter: blur(18px) saturate(210%) brightness(1.08);
    box-shadow:
      0 18px 44px rgba(15, 12, 10, 0.22),
      0 4px 12px rgba(15, 12, 10, 0.08),
      inset 0 1.5px 1px rgba(255, 255, 255, 0.92),
      inset 1px 0 1px rgba(255, 255, 255, 0.52),
      inset 0 -1.5px 2px rgba(255, 255, 255, 0.24);
    color: #181412;
    overflow: hidden;
    user-select: none;
  }
  #dock-popover.visible {
    display: block;
    animation: popSlideIn 0.40s var(--ios-spring);
  }
  @keyframes popSlideIn {
    from { opacity: 0; transform: translate(-12px, -50%) scale(0.96); }
    to   { opacity: 1; transform: translate(0, -50%) scale(1); }
  }
  .pop-section {
    display: none;
  }
  .pop-section.active {
    display: block;
  }
  .pop-row {
    padding: 15px 18px;
    border-bottom: 1px solid rgba(28, 25, 23, 0.08);
  }
  .pop-row:last-child {
    border-bottom: none;
  }
  .pop-row-flex {
    display: flex;
    align-items: center;
    justify-content: space-between;
    gap: 12px;
  }
  .pop-title {
    font-size: 14px;
    font-weight: 600;
    color: #1C1917;
    letter-spacing: -0.015em;
    line-height: 1.3;
  }
  .pop-sub {
    margin-top: 2px;
    font-size: 12px;
    font-weight: 400;
    color: #64748B;
    line-height: 1.35;
  }
  /* Sleek iOS-style switch with Safety Orange active state */
  .ios-switch {
    position: relative;
    width: 44px;
    height: 26px;
    border-radius: 9999px;
    border: none;
    background: rgba(15, 23, 42, 0.14);
    cursor: pointer;
    flex-shrink: 0;
    transition: background 0.36s var(--ios-spring);
    padding: 0;
  }
  .ios-switch::after {
    content: "";
    position: absolute;
    top: 3px;
    left: 3px;
    width: 20px;
    height: 20px;
    border-radius: 50%;
    background: #ffffff;
    box-shadow: 0 2px 5px rgba(0, 0, 0, 0.2);
    transition: transform 0.38s var(--ios-spring-bounce);
  }
  .ios-switch.on {
    background: #FF6B2B;
  }
  .ios-switch.on::after {
    transform: translateX(18px);
  }
  .trees-title-row {
    display: inline-flex;
    align-items: center;
    gap: 8px;
  }
  .trees-spinner {
    display: inline-flex;
    align-items: center;
    justify-content: center;
    width: 15px;
    height: 15px;
    opacity: 0;
    transform: scale(0.65);
    pointer-events: none;
    flex-shrink: 0;
    transition: opacity 0.28s var(--ios-spring), transform 0.34s var(--ios-spring);
  }
  .trees-spinner.active {
    opacity: 1;
    transform: scale(1);
  }
  .trees-spinner svg {
    width: 15px;
    height: 15px;
    animation: treesSpinRot 2.4s linear infinite;
    filter: drop-shadow(0 0 4px rgba(255, 107, 43, 0.42));
  }
  .trees-spinner circle.ts-track {
    stroke: rgba(255, 107, 43, 0.16);
  }
  .trees-spinner circle.ts-arc {
    stroke: #FF6B2B;
    stroke-linecap: round;
    stroke-dasharray: 1, 56;
    stroke-dashoffset: 0;
    animation: treesSpinDash 2.6s cubic-bezier(0.42, 0.12, 0.22, 0.94) infinite;
  }
  @keyframes treesSpinRot {
    100% { transform: rotate(360deg); }
  }
  @keyframes treesSpinDash {
    0% { stroke-dasharray: 2, 56; stroke-dashoffset: 0; }
    50% { stroke-dasharray: 32, 56; stroke-dashoffset: -12; }
    100% { stroke-dasharray: 2, 56; stroke-dashoffset: -44; }
  }
  /* Segmented choice chips inside popover */
  .chip-group {
    margin-top: 10px;
    display: flex;
    gap: 6px;
    flex-wrap: wrap;
  }
  .chip-btn {
    appearance: none;
    border: 1px solid rgba(15, 23, 42, 0.10);
    background: rgba(15, 23, 42, 0.055);
    color: #1F2937;
    padding: 6px 11px;
    border-radius: 9999px;
    font-family: inherit;
    font-size: 12px;
    font-weight: 500;
    cursor: pointer;
    display: inline-flex;
    align-items: center;
    gap: 5px;
    transition: background 0.32s var(--ios-spring), color 0.32s var(--ios-spring), border-color 0.32s var(--ios-spring), transform 0.32s var(--ios-spring);
  }
  .chip-btn:hover {
    background: rgba(15, 23, 42, 0.10);
  }
  .chip-btn.active {
    background: #FF6B2B;
    border-color: #FF6B2B;
    color: #ffffff;
  }
  .chip-dot {
    width: 7px;
    height: 7px;
    border-radius: 50%;
    display: inline-block;
  }
  .wind-metric-grid {
    margin-top: 10px;
    display: grid;
    grid-template-columns: 1fr 1fr;
    gap: 8px;
  }
  .wind-metric-box {
    padding: 9px 11px;
    border-radius: 12px;
    background: #EFECE4;
    border: 1px solid rgba(28, 25, 23, 0.06);
  }
  .wind-metric-val {
    font-size: 15px;
    font-weight: 600;
    color: #1C1917;
    letter-spacing: -0.02em;
  }
  .wind-metric-lbl {
    font-size: 11px;
    color: #78716C;
    margin-top: 1px;
  }
  #sat-detail-card {
    display: none;
    position: fixed;
    bottom: 14px;
    right: 14px;
    z-index: 9999;
    min-width: 280px;
    padding: 12px 14px;
    border-radius: 18px;
    font-family: 'Plus Jakarta Sans', -apple-system, BlinkMacSystemFont, 'Segoe UI', system-ui, sans-serif;
    backdrop-filter: blur(28px) saturate(180%);
    -webkit-backdrop-filter: blur(28px) saturate(180%);
    transition: background 0.36s var(--ios-spring), border-color 0.36s var(--ios-spring), box-shadow 0.36s var(--ios-spring), color 0.36s var(--ios-spring);
  }
  body.theme-light #sat-detail-card {
    background: rgba(255, 255, 255, 0.74);
    border: 1px solid rgba(255, 255, 255, 0.90);
    box-shadow: 0 16px 38px rgba(15, 23, 42, 0.12), inset 0 1.5px 1px rgba(255, 255, 255, 0.96);
    color: #1F2937;
  }
  body.theme-dark #sat-detail-card {
    background: rgba(16, 18, 22, 0.72);
    border: 1px solid rgba(255, 255, 255, 0.16);
    box-shadow: 0 20px 46px rgba(0, 0, 0, 0.48), inset 0 1px 0 rgba(255, 255, 255, 0.18);
    color: rgba(255, 255, 255, 0.92);
  }
  .sdc-close {
    appearance: none;
    background: transparent;
    border: none;
    color: #64748B;
    cursor: pointer;
    font-size: 16px;
    line-height: 1;
    padding: 2px 4px;
    border-radius: 6px;
    transition: color 0.2s ease, background 0.2s ease;
  }
  .sdc-close:hover {
    color: #FF6B2B;
    background: rgba(255, 107, 43, 0.12);
  }
  .maplibregl-ctrl-attrib {
    font-size: 10px !important;
    background: rgba(15, 23, 42, 0.65) !important;
    color: #cbd5e1 !important;
  }
  .maplibregl-ctrl-attrib a {
    color: #93c5fd !important;
  }

  /* =========================================================================
     MISSION PLANNER SPLIT WORKSPACE (FireTrace Light Warm Ivory + Signal Orange)
     ========================================================================= */
  :root {
    --mp-sidebar-w: 312px;
    --mp-table-h: 248px;
    --mp-active-right: 0px;
    --mp-active-bottom: 0px;
    --ft-bg: #EEF2F5;
    --ft-card: rgba(255, 255, 255, 0.72);
    --ft-surface: rgba(15, 23, 42, 0.05);
    --ft-border: rgba(15, 23, 42, 0.09);
    --ft-ink: #1F2937;
    --ft-muted: #64748B;
    --ft-orange: #FF6B2B;
    --ft-orange-hi: #FF793F;
    --ft-orange-lo: #EA580C;
    --ft-orange-soft: rgba(255, 107, 43, 0.12);
  }

  /* Smooth viewport shrink in Mission mode — default 100% full-screen until user checks Panel */
  body.mission-active {
    background-color: var(--ft-bg);
  }
  body.mission-active.mp-show-right {
    --mp-active-right: var(--mp-sidebar-w);
  }
  body.mission-active.mp-show-bottom {
    --mp-active-bottom: var(--mp-table-h);
  }
  body.mission-active #pymaplibregl,
  body.mission-active #wind-canvas {
    width: 100vw !important;
    height: 100vh !important;
    top: 0 !important;
    left: 0 !important;
    border-radius: 0 !important;
  }
  #center-mode-pill {
    transition: left 0.56s cubic-bezier(0.22, 1, 0.36, 1);
  }
  body.mission-active #center-mode-pill {
    left: calc((100vw - var(--mp-active-right)) / 2);
  }
  #side-glass-dock,
  #dock-popover {
    transition:
      top 0.56s cubic-bezier(0.22, 1, 0.36, 1),
      opacity 0.62s cubic-bezier(0.22, 1, 0.36, 1),
      transform 0.68s cubic-bezier(0.22, 1, 0.36, 1);
  }
  body.mission-active #side-glass-dock,
  body.mission-active #dock-popover {
    top: calc((100vh - var(--mp-active-bottom)) / 2);
  }
  body.mission-active #sat-detail-card {
    right: calc(var(--mp-active-right) + 14px);
    bottom: calc(var(--mp-active-bottom) + 64px);
  }
  body.mp-resizing,
  body.mp-resizing * {
    user-select: none !important;
  }
  body.mp-col-resizing,
  body.mp-col-resizing * {
    cursor: col-resize !important;
  }
  body.mp-resizing #center-mode-pill,
  body.mp-resizing #side-glass-dock,
  body.mp-resizing #dock-popover,
  body.mp-resizing #mp-panel-wrap {
    transition: none !important;
  }

  /* Drag-to-resize handles (Sidebar Kanan & Tabel Bawah) */
  #mp-resize-sidebar,
  #mp-resize-table {
    display: none;
    position: fixed;
    z-index: 9997;
    touch-action: none;
  }
  body.mission-active.mp-show-right #mp-resize-sidebar {
    display: block;
    top: 0;
    bottom: 0;
    right: calc(var(--mp-sidebar-w) - 4px);
    width: 8px;
    cursor: ew-resize;
  }
  body.mission-active.mp-show-bottom #mp-resize-table {
    display: block;
    left: 0;
    right: var(--mp-active-right);
    bottom: calc(var(--mp-table-h) - 4px);
    height: 8px;
    cursor: ns-resize;
  }
  #mp-resize-sidebar::before,
  #mp-resize-table::before {
    content: "";
    position: absolute;
    background: transparent;
    transition: background 0.14s ease;
  }
  #mp-resize-sidebar::before {
    top: 0;
    bottom: 0;
    left: 3px;
    width: 2px;
  }
  #mp-resize-table::before {
    left: 0;
    right: 0;
    top: 3px;
    height: 2px;
  }
  #mp-resize-sidebar:hover::before,
  #mp-resize-sidebar.active::before,
  #mp-resize-table:hover::before,
  #mp-resize-table.active::before {
    background: transparent;
  }
  #mp-resize-sidebar::after,
  #mp-resize-table::after {
    display: none;
  }

  /* Right Inspector Sidebar (Apple iOS Liquid Glass — Light Mode) */
  #mission-sidebar {
    display: none;
    box-sizing: border-box;
    position: fixed;
    top: 8px;
    right: 8px;
    bottom: 8px;
    width: calc(var(--mp-sidebar-w) - 16px);
    z-index: 9995;
    border-radius: 22px;
    background: rgba(255, 255, 255, 0.56);
    border: 1px solid rgba(255, 255, 255, 0.88);
    backdrop-filter: blur(28px) saturate(180%);
    -webkit-backdrop-filter: blur(28px) saturate(180%);
    box-shadow: 0 18px 42px rgba(15, 23, 42, 0.10), inset 0 1.5px 1px rgba(255, 255, 255, 0.96);
    color: var(--ft-ink);
    flex-direction: column;
    overflow: hidden;
    user-select: none;
  }
  body.mission-active.mp-show-right #mission-sidebar {
    display: flex;
    animation: mpGlassPop 0.44s var(--ios-spring);
  }
  #mission-sidebar,
  #mission-table-dock,
  .mp-side-header,
  .mp-side-footer,
  .mp-table-bar,
  .mp-card {
    transition: background 0.36s var(--ios-spring), border-color 0.36s var(--ios-spring), box-shadow 0.36s var(--ios-spring), color 0.36s var(--ios-spring);
  }
  body.mission-active.mp-show-bottom #mission-table-dock {
    display: flex;
    animation: mpGlassPop 0.44s var(--ios-spring);
  }
  .mp-side-header {
    padding: 14px 16px 12px;
    background: rgba(255, 255, 255, 0.26);
    border-bottom: 1px solid rgba(15, 23, 42, 0.08);
    display: flex;
    align-items: center;
    justify-content: space-between;
    gap: 8px;
    flex-shrink: 0;
  }
  .mp-side-brand {
    display: flex;
    align-items: center;
    gap: 8px;
  }
  .mp-brand-dot {
    width: 8px;
    height: 8px;
    border-radius: 50%;
    background: var(--ft-orange);
    box-shadow: 0 0 0 3px rgba(255, 107, 43, 0.16);
  }
  .mp-side-title {
    font-size: 13.5px;
    font-weight: 700;
    letter-spacing: -0.015em;
    color: var(--ft-ink);
  }
  .mp-count-pill {
    padding: 2px 9px;
    border-radius: 9999px;
    background: rgba(255, 107, 43, 0.10);
    border: 1px solid rgba(255, 107, 43, 0.28);
    backdrop-filter: blur(10px);
    color: var(--ft-orange);
    font-size: 11px;
    font-weight: 700;
    font-variant-numeric: tabular-nums;
  }
  .mp-side-scroll {
    flex: 1;
    overflow-y: auto;
    padding: 12px 14px;
    display: flex;
    flex-direction: column;
    gap: 11px;
  }
  .mp-side-scroll::-webkit-scrollbar,
  .mp-table-wrap::-webkit-scrollbar {
    width: 6px;
    height: 6px;
  }
  .mp-side-scroll::-webkit-scrollbar-thumb,
  .mp-table-wrap::-webkit-scrollbar-thumb {
    background: rgba(15, 23, 42, 0.18);
    border-radius: 9999px;
  }
  .mp-card {
    background: rgba(255, 255, 255, 0.56);
    border: 1px solid rgba(255, 255, 255, 0.88);
    border-radius: 16px;
    padding: 12px 13px;
    box-shadow:
      0 8px 22px rgba(15, 23, 42, 0.06),
      inset 0 1.5px 1px rgba(255, 255, 255, 0.94);
    contain: layout style;
    transition: border-color 0.16s ease, box-shadow 0.16s ease;
  }
  .mp-card.mp-floating {
    position: fixed !important;
    z-index: 10050 !important;
    margin: 0 !important;
    pointer-events: none !important;
    border-color: rgba(232, 93, 42, 0.55) !important;
    box-shadow: 0 20px 42px rgba(24, 18, 12, 0.24), 0 6px 14px rgba(232, 93, 42, 0.14) !important;
    transform: scale(1.025) rotate(0.4deg);
    transition: box-shadow 0.34s var(--ios-spring), border-color 0.34s var(--ios-spring), transform 0.36s var(--ios-spring);
  }
  .mp-card.mp-settling {
    transition: left 0.44s var(--ios-spring), top 0.44s var(--ios-spring), transform 0.44s var(--ios-spring), box-shadow 0.40s var(--ios-spring) !important;
    transform: scale(1) rotate(0deg) !important;
    box-shadow: 0 4px 12px rgba(24, 18, 12, 0.10) !important;
  }
  .mp-card-placeholder {
    border-radius: 12px;
    border: 1.5px dashed rgba(232, 93, 42, 0.42);
    background: rgba(232, 93, 42, 0.06);
    box-sizing: border-box;
    flex-shrink: 0;
    transition: height 0.38s var(--ios-spring);
  }
  .mp-card-head {
    display: flex;
    align-items: center;
    justify-content: space-between;
    margin-bottom: 8px;
    cursor: grab;
  }
  .mp-card-head:active {
    cursor: grabbing;
  }
  .mp-card-title-wrap {
    display: inline-flex;
    align-items: center;
    gap: 5px;
  }
  .mp-drag-grip {
    width: 12px;
    height: 12px;
    color: #B6ADA0;
    flex-shrink: 0;
    transition: color 0.14s ease;
  }
  .mp-card-head:hover .mp-drag-grip {
    color: var(--ft-orange);
  }
  .mp-card-title {
    font-size: 11px;
    font-weight: 700;
    text-transform: uppercase;
    letter-spacing: 0.05em;
    color: var(--ft-ink);
  }
  .mp-field-grid {
    display: grid;
    grid-template-columns: repeat(2, minmax(0, 1fr));
    gap: 8px;
    align-items: end;
  }
  .mp-field {
    display: flex;
    flex-direction: column;
    justify-content: flex-end;
    gap: 3px;
    min-width: 0;
  }
  .mp-field.full {
    grid-column: 1 / -1;
  }
  .mp-field label {
    font-size: 10.5px;
    font-weight: 500;
    color: var(--ft-muted);
    white-space: nowrap;
    overflow: hidden;
    text-overflow: ellipsis;
  }
  .mp-input {
    box-sizing: border-box;
    width: 100%;
    height: 30px;
    padding: 0 9px;
    border-radius: 9px;
    border: 1px solid rgba(28, 22, 18, 0.10);
    background: rgba(255, 255, 255, 0.58);
    box-shadow: inset 0 1px 0 rgba(255, 255, 255, 0.85);
    color: var(--ft-ink);
    font-family: inherit;
    font-size: 12.5px;
    font-weight: 600;
    font-variant-numeric: tabular-nums;
    outline: none;
    transition: border-color 0.15s ease, background 0.15s ease, box-shadow 0.15s ease;
  }
  .mp-input:focus {
    border-color: var(--ft-orange);
    background: rgba(255, 255, 255, 0.90);
    box-shadow: 0 0 0 3px rgba(232, 93, 42, 0.12);
  }
  .mp-seg-toggle {
    display: grid;
    grid-template-columns: 1fr 1fr;
    gap: 4px;
    padding: 3px;
    border-radius: 10px;
    background: rgba(255, 255, 255, 0.46);
    border: 1px solid rgba(255, 255, 255, 0.80);
    box-shadow: inset 0 1px 2px rgba(28, 22, 18, 0.05);
  }
  .mp-seg-btn {
    appearance: none;
    border: none;
    background: transparent;
    color: var(--ft-muted);
    height: 25px;
    border-radius: 6px;
    font-family: inherit;
    font-size: 11.5px;
    font-weight: 600;
    cursor: pointer;
    transition: background 0.15s ease, color 0.15s ease;
  }
  .mp-seg-btn.active {
    background: linear-gradient(180deg, #FF793F 0%, #FF6B2B 100%);
    color: #FFFFFF;
    box-shadow: 0 4px 14px rgba(255, 107, 43, 0.40), inset 0 1px 0 rgba(255, 255, 255, 0.32);
  }
  .mp-home-coords {
    display: grid;
    grid-template-columns: repeat(2, minmax(0, 1fr));
    gap: 6px;
    font-size: 11.5px;
    font-variant-numeric: tabular-nums;
  }
  .mp-home-stat {
    min-width: 0;
    padding: 6px 9px;
    border-radius: 9px;
    background: rgba(255, 255, 255, 0.56);
    border: 1px solid rgba(255, 255, 255, 0.84);
    box-shadow: inset 0 1px 0 rgba(255, 255, 255, 0.9);
  }
  .mp-home-stat span {
    display: block;
    font-size: 10px;
    color: var(--ft-muted);
  }
  .mp-home-stat strong {
    display: block;
    font-size: 11.5px;
    color: var(--ft-ink);
    white-space: nowrap;
    overflow: hidden;
    text-overflow: ellipsis;
  }
  .mp-home-input {
    width: 100%;
    box-sizing: border-box;
    border: none;
    background: transparent;
    padding: 0;
    margin: 1px 0 0;
    font-family: inherit;
    font-size: 11.5px;
    font-weight: 700;
    font-variant-numeric: tabular-nums;
    color: var(--ft-ink);
    outline: none;
    -moz-appearance: textfield;
    appearance: textfield;
  }
  .mp-home-input:focus {
    color: var(--ft-orange);
  }
  body.theme-dark .mp-home-input {
    color: rgba(255, 255, 255, 0.94);
  }
  input[type="number"].mp-input,
  input[type="number"].mp-cell-input,
  input[type="number"].atk-input,
  input[type="number"].mp-home-input {
    -moz-appearance: textfield;
    appearance: textfield;
  }
  input[type="number"].mp-input::-webkit-inner-spin-button,
  input[type="number"].mp-input::-webkit-outer-spin-button,
  input[type="number"].mp-cell-input::-webkit-inner-spin-button,
  input[type="number"].mp-cell-input::-webkit-outer-spin-button,
  input[type="number"].atk-input::-webkit-inner-spin-button,
  input[type="number"].atk-input::-webkit-outer-spin-button,
  input[type="number"].mp-home-input::-webkit-inner-spin-button,
  input[type="number"].mp-home-input::-webkit-outer-spin-button {
    -webkit-appearance: none;
    margin: 0;
  }
  .mp-mini-btn {
    appearance: none;
    border: 1px solid rgba(15, 23, 42, 0.10);
    background: rgba(255, 255, 255, 0.56);
    color: var(--ft-ink);
    padding: 3px 10px;
    border-radius: 9999px;
    font-family: inherit;
    font-size: 11px;
    font-weight: 600;
    cursor: pointer;
    transition: background 0.28s var(--ios-spring), border-color 0.28s var(--ios-spring), color 0.28s var(--ios-spring), transform 0.28s var(--ios-spring), box-shadow 0.28s var(--ios-spring);
  }
  .mp-mini-btn:hover {
    background: rgba(255, 255, 255, 0.88);
    border-color: rgba(15, 23, 42, 0.16);
    transform: translateY(-1px);
  }
  .mp-mini-btn.active {
    background: linear-gradient(180deg, #FF793F 0%, #FF6B2B 100%) !important;
    border-color: rgba(255, 255, 255, 0.34) !important;
    box-shadow: 0 6px 18px rgba(255, 107, 43, 0.42), inset 0 1px 0 rgba(255, 255, 255, 0.32) !important;
    color: #FFFFFF !important;
  }
  .mp-cmd-grid {
    display: grid;
    grid-template-columns: 1fr 1fr;
    gap: 5px;
  }
  .mp-cmd-chip {
    appearance: none;
    border: 1px solid rgba(28, 22, 18, 0.09);
    background: rgba(255, 255, 255, 0.56);
    box-shadow: inset 0 1px 0 rgba(255, 255, 255, 0.88);
    color: var(--ft-ink);
    padding: 6px 8px;
    border-radius: 9px;
    font-family: inherit;
    font-size: 11px;
    font-weight: 600;
    text-align: left;
    cursor: pointer;
    white-space: nowrap;
    overflow: hidden;
    text-overflow: ellipsis;
    transition: background 0.28s var(--ios-spring), border-color 0.28s var(--ios-spring), color 0.28s var(--ios-spring), transform 0.28s var(--ios-spring), box-shadow 0.28s var(--ios-spring);
  }
  .mp-cmd-chip:hover {
    background: rgba(255, 255, 255, 0.88);
    border-color: rgba(15, 23, 42, 0.14);
    transform: translateY(-1px);
  }
  .mp-cmd-chip.active {
    background: linear-gradient(180deg, #FF793F 0%, #FF6B2B 100%) !important;
    border-color: rgba(255, 255, 255, 0.34) !important;
    box-shadow: 0 6px 18px rgba(255, 107, 43, 0.42), inset 0 1px 0 rgba(255, 255, 255, 0.32) !important;
    color: #FFFFFF !important;
  }
  .mp-hint {
    margin-top: 7px;
    font-size: 11px;
    color: var(--ft-muted);
    line-height: 1.38;
  }

  /* Pinned Liquid Glass Action Footer inside Right Sidebar */
  .mp-side-footer {
    padding: 11px 14px 13px;
    background: rgba(255, 255, 255, 0.26);
    border-top: 1px solid rgba(15, 23, 42, 0.08);
    display: flex;
    flex-direction: column;
    gap: 8px;
    flex-shrink: 0;
  }
  .mp-action-row {
    display: grid;
    grid-template-columns: 1fr auto;
    gap: 7px;
  }
  .mp-btn {
    appearance: none;
    border-radius: 10px;
    height: 36px;
    padding: 0 12px;
    font-family: inherit;
    font-size: 12.5px;
    font-weight: 600;
    cursor: pointer;
    display: inline-flex;
    align-items: center;
    justify-content: center;
    gap: 6px;
    transition: transform 0.12s ease, background 0.16s ease, box-shadow 0.16s ease, border-color 0.16s ease;
  }
  .mp-btn:active {
    transform: scale(0.98);
  }
  .mp-btn svg {
    width: 15px;
    height: 15px;
    stroke: currentColor;
    fill: none;
    stroke-width: 1.85;
    stroke-linecap: round;
    stroke-linejoin: round;
    flex-shrink: 0;
  }
  .mp-btn-secondary {
    background: rgba(255, 255, 255, 0.68);
    border: 1px solid rgba(15, 23, 42, 0.10);
    box-shadow: 0 2px 8px rgba(15, 23, 42, 0.05), inset 0 1px 0 rgba(255, 255, 255, 0.94);
    color: var(--ft-ink);
  }
  .mp-btn-secondary:hover {
    background: rgba(255, 255, 255, 0.92);
    border-color: rgba(255, 107, 43, 0.34);
  }
  .mp-btn-danger {
    background: rgba(254, 242, 242, 0.78);
    border: 1px solid rgba(220, 38, 38, 0.22);
    color: #DC2626;
    padding: 0 11px;
  }
  .mp-btn-danger:hover {
    background: rgba(254, 226, 226, 0.92);
    border-color: rgba(220, 38, 38, 0.42);
  }
  .mp-btn-primary {
    width: 100%;
    height: 40px;
    background: linear-gradient(180deg, #FF793F 0%, #FF6B2B 100%);
    border: 1px solid rgba(255, 255, 255, 0.32);
    color: #FFFFFF;
    box-shadow: 0 6px 16px rgba(255, 107, 43, 0.34), inset 0 1px 0 rgba(255, 255, 255, 0.30);
  }
  .mp-btn-primary:hover {
    box-shadow: 0 8px 20px rgba(255, 107, 43, 0.46), inset 0 1px 0 rgba(255, 255, 255, 0.34);
    filter: brightness(1.03);
  }
  #mp-status-toast {
    display: none;
    padding: 7px 10px;
    border-radius: 10px;
    background: rgba(255, 107, 43, 0.10);
    border: 1px solid rgba(255, 107, 43, 0.28);
    backdrop-filter: blur(12px);
    color: var(--ft-orange-lo);
    font-size: 11px;
    font-weight: 600;
  }
  #mp-status-toast.show {
    display: block;
  }

  /* Bottom Route Table Dock (BRANJA Organic Orange-Cream-White Mesh + Liquid Glass) */
  #mission-table-dock {
    display: none;
    box-sizing: border-box;
    position: fixed;
    left: 8px;
    right: calc(var(--mp-active-right) + 8px);
    bottom: 8px;
    height: calc(var(--mp-table-h) - 16px);
    z-index: 9994;
    border-radius: 22px;
    background: rgba(255, 255, 255, 0.56);
    border: 1px solid rgba(255, 255, 255, 0.88);
    backdrop-filter: blur(28px) saturate(180%);
    -webkit-backdrop-filter: blur(28px) saturate(180%);
    box-shadow: 0 16px 38px rgba(15, 23, 42, 0.10), inset 0 1.5px 1px rgba(255, 255, 255, 0.96);
    color: var(--ft-ink);
    flex-direction: column;
    overflow: hidden;
  }
  body.theme-dark #mp-route-table .mp-cell-select option {
    background: #16181E;
    color: #F3F4F6;
  }
  /* =========================================================================
     MISSION MODE DARK THEME MIRROR TWIN (Apple iOS Smoked Liquid Glass)
     ========================================================================= */
  body.mission-active.theme-dark {
    background-color: #0E1117;
  }
  body.theme-dark #mission-sidebar,
  body.theme-dark #mission-table-dock,
  body.theme-dark #mp-panel-menu,
  body.theme-dark #mp-panel-btn {
    background: rgba(16, 18, 22, 0.72);
    border: 1px solid rgba(255, 255, 255, 0.16);
    backdrop-filter: blur(28px) saturate(125%);
    -webkit-backdrop-filter: blur(28px) saturate(125%);
    box-shadow: 0 26px 56px rgba(0, 0, 0, 0.52), inset 0 1px 0 rgba(255, 255, 255, 0.22);
    color: rgba(255, 255, 255, 0.92);
  }
  body.theme-dark #mp-panel-btn:hover {
    background: rgba(255, 255, 255, 0.14);
    box-shadow: 0 22px 54px rgba(0, 0, 0, 0.56), inset 0 1px 0 rgba(255, 255, 255, 0.24);
  }
  body.theme-dark #mp-panel-btn.open {
    background: rgba(26, 30, 38, 0.84);
    border-color: rgba(255, 107, 43, 0.52);
    color: #FF8A54;
  }
  body.theme-dark .mp-side-header,
  body.theme-dark .mp-side-footer,
  body.theme-dark .mp-table-bar {
    background: rgba(255, 255, 255, 0.035);
    border-color: rgba(255, 255, 255, 0.10);
  }
  body.theme-dark .mp-side-title,
  body.theme-dark .mp-table-heading,
  body.theme-dark .mp-home-stat strong,
  body.theme-dark .mp-pm-label,
  body.theme-dark .mp-summary-chips b {
    color: rgba(255, 255, 255, 0.94);
  }
  body.theme-dark .mp-card-title {
    color: #F8F7F4;
  }
  body.theme-dark .mp-field label,
  body.theme-dark .mp-hint,
  body.theme-dark .mp-home-stat span,
  body.theme-dark .mp-pm-head,
  body.theme-dark .mp-pm-sub,
  body.theme-dark .mp-summary-chips,
  body.theme-dark .mp-cell-muted {
    color: rgba(235, 230, 220, 0.58);
  }
  body.theme-dark .mp-card {
    background: rgba(255, 255, 255, 0.048);
    border: 1px solid rgba(255, 255, 255, 0.11);
    box-shadow: 0 10px 26px rgba(0, 0, 0, 0.34), inset 0 1px 0 rgba(255, 255, 255, 0.10);
  }
  body.theme-dark .mp-input,
  body.theme-dark .mp-home-stat,
  body.theme-dark .mp-seg-toggle,
  body.theme-dark .mp-cmd-chip,
  body.theme-dark .mp-btn-secondary,
  body.theme-dark .mp-cell-select {
    background: rgba(255, 255, 255, 0.06);
    border-color: rgba(255, 255, 255, 0.12);
    box-shadow: inset 0 1px 0 rgba(255, 255, 255, 0.08);
    color: rgba(255, 255, 255, 0.92);
  }
  body.theme-dark .mp-input:focus,
  body.theme-dark .mp-cell-input:focus,
  body.theme-dark .mp-cell-select:focus {
    background: rgba(15, 23, 42, 0.78);
    border-color: #FF6B2B;
    color: #FFFFFF;
  }
  body.theme-dark .mp-cell-input:hover,
  body.theme-dark .mp-cell-select:hover,
  body.theme-dark .mp-btn-secondary:hover,
  body.theme-dark .mp-cmd-chip:hover,
  body.theme-dark .mp-mini-btn:hover,
  body.theme-dark .mp-seg-btn:not(.active):hover {
    background: rgba(255, 255, 255, 0.14);
    border-color: rgba(255, 255, 255, 0.24);
    color: #FFFFFF;
  }
  body.theme-dark .mp-cmd-chip.active,
  body.theme-dark .mp-mini-btn.active {
    background: linear-gradient(180deg, #FF793F 0%, #FF6B2B 100%) !important;
    border-color: rgba(255, 255, 255, 0.34) !important;
    box-shadow: 0 6px 18px rgba(255, 107, 43, 0.42), inset 0 1px 0 rgba(255, 255, 255, 0.32) !important;
    color: #FFFFFF !important;
  }
  body.theme-dark .mp-seg-btn {
    color: rgba(235, 230, 220, 0.64);
  }
  body.theme-dark .mp-seg-btn.active {
    color: #FFFFFF;
  }
  body.theme-dark .mp-mini-btn {
    background: rgba(255, 255, 255, 0.06);
    border-color: rgba(255, 255, 255, 0.14);
    color: rgba(255, 255, 255, 0.88);
  }
  body.theme-dark .mp-btn-danger {
    background: rgba(239, 68, 68, 0.14);
    border-color: rgba(239, 68, 68, 0.34);
    color: #FCA5A5;
  }
  body.theme-dark .mp-pm-item:hover {
    background: rgba(255, 255, 255, 0.08);
  }
  body.theme-dark .mp-pm-check {
    background: rgba(255, 255, 255, 0.08);
    border-color: rgba(255, 255, 255, 0.24);
  }
  body.theme-dark #mp-route-table thead th {
    background: rgba(255, 255, 255, 0.035);
    color: rgba(235, 230, 220, 0.62);
    border-bottom-color: rgba(255, 255, 255, 0.10);
  }
  body.theme-dark #mp-route-table tbody tr {
    border-bottom-color: rgba(255, 255, 255, 0.06);
  }
  body.theme-dark #mp-route-table tbody tr:hover {
    background: rgba(255, 255, 255, 0.05);
  }
  body.theme-dark #mp-route-table tbody tr.selected {
    background: rgba(255, 255, 255, 0.10);
  }
  body.theme-dark .mp-cell-input {
    color: rgba(255, 255, 255, 0.92);
  }
  body.theme-dark .mp-seq-badge {
    background: rgba(255, 255, 255, 0.10);
    color: rgba(255, 255, 255, 0.92);
  }
  body.theme-dark .mp-col-resizer::after {
    background: rgba(255, 255, 255, 0.16);
  }
  body.theme-dark .mp-side-scroll::-webkit-scrollbar-thumb,
  body.theme-dark .mp-table-wrap::-webkit-scrollbar-thumb {
    background: rgba(255, 255, 255, 0.20);
  }
  body.theme-dark .mp-act-btn {
    background: rgba(255, 255, 255, 0.08);
    border-color: rgba(255, 255, 255, 0.14);
    color: rgba(255, 255, 255, 0.88);
  }
  body.theme-dark .mp-act-btn:hover,
  body.theme-dark .mp-act-btn.del:hover {
    background: rgba(255, 255, 255, 0.20);
    border-color: rgba(255, 255, 255, 0.36);
    color: #FFFFFF;
  }

  /* iPhone Liquid Glass "Panel" Switcher anchored to bottom-right of active 2D map viewport */
  #mp-panel-wrap {
    display: none;
    position: fixed;
    right: calc(var(--mp-active-right) + 18px);
    bottom: calc(var(--mp-active-bottom) + 18px);
    z-index: 9998;
    user-select: none;
    transition: right 0.22s cubic-bezier(0.22, 1, 0.36, 1), bottom 0.22s cubic-bezier(0.22, 1, 0.36, 1);
  }
  body.mission-active #mp-panel-wrap {
    display: block;
  }
  #mp-panel-btn {
    appearance: none;
    height: 40px;
    padding: 0 15px 0 13px;
    border-radius: 9999px;
    background: rgba(255, 255, 255, 0.68);
    border: 1px solid rgba(255, 255, 255, 0.88);
    backdrop-filter: blur(28px) saturate(180%);
    -webkit-backdrop-filter: blur(28px) saturate(180%);
    box-shadow:
      0 14px 34px rgba(15, 23, 42, 0.10),
      inset 0 1.5px 1px rgba(255, 255, 255, 0.96);
    color: #1F2937;
    font-family: "Plus Jakarta Sans", -apple-system, BlinkMacSystemFont, "Segoe UI", sans-serif;
    font-size: 13px;
    font-weight: 600;
    letter-spacing: -0.01em;
    display: inline-flex;
    align-items: center;
    gap: 7px;
    cursor: pointer;
    transition: transform 0.34s var(--ios-spring), background 0.28s var(--ios-spring), box-shadow 0.28s var(--ios-spring), border-color 0.28s var(--ios-spring);
  }
  #mp-panel-btn:hover {
    transform: translateY(-1px) scale(1.03);
    background: rgba(255, 255, 255, 0.84);
    box-shadow:
      0 16px 36px rgba(15, 23, 42, 0.14),
      inset 0 1.5px 1px rgba(255, 255, 255, 0.98);
  }
  #mp-panel-btn.open {
    background: rgba(255, 255, 255, 0.86);
    border-color: rgba(255, 107, 43, 0.48);
    color: var(--ft-orange);
    box-shadow:
      0 14px 32px rgba(255, 107, 43, 0.20),
      inset 0 1.5px 1px rgba(255, 255, 255, 0.96);
  }
  #mp-panel-btn svg {
    width: 15px;
    height: 15px;
    stroke: currentColor;
    fill: none;
    stroke-width: 1.85;
    stroke-linecap: round;
    stroke-linejoin: round;
    flex-shrink: 0;
  }
  #mp-panel-badge {
    display: none;
    min-width: 18px;
    height: 18px;
    padding: 0 5px;
    border-radius: 9999px;
    background: linear-gradient(180deg, var(--ft-orange-hi) 0%, var(--ft-orange-lo) 100%);
    color: #FFFFFF;
    font-size: 10.5px;
    font-weight: 700;
    align-items: center;
    justify-content: center;
    box-shadow: 0 2px 6px rgba(232, 93, 42, 0.36);
  }
  #mp-panel-badge.has-count {
    display: inline-flex;
  }
  #mp-panel-menu {
    display: none;
    position: absolute;
    right: 0;
    bottom: calc(100% + 10px);
    width: 240px;
    padding: 8px;
    border-radius: 22px;
    background: rgba(255, 255, 255, 0.72);
    border: 1px solid rgba(255, 255, 255, 0.88);
    backdrop-filter: blur(28px) saturate(180%);
    -webkit-backdrop-filter: blur(28px) saturate(180%);
    box-shadow:
      0 20px 44px rgba(15, 23, 42, 0.14),
      inset 0 1.5px 1px rgba(255, 255, 255, 0.96);
    color: #1F2937;
  }
  #mp-panel-menu.visible {
    display: block;
    animation: mpGlassPop 0.40s var(--ios-spring);
  }
  @keyframes mpGlassPop {
    from { opacity: 0; transform: translateY(10px) scale(0.96); }
    to   { opacity: 1; transform: translateY(0) scale(1); }
  }
  .mp-pm-head {
    padding: 6px 10px 8px;
    font-size: 11px;
    font-weight: 700;
    text-transform: uppercase;
    letter-spacing: 0.06em;
    color: #78716C;
  }
  .mp-pm-item {
    width: 100%;
    appearance: none;
    border: none;
    background: transparent;
    padding: 9px 10px;
    border-radius: 13px;
    display: flex;
    align-items: center;
    justify-content: space-between;
    gap: 10px;
    text-align: left;
    cursor: pointer;
    font-family: inherit;
    transition: background 0.30s var(--ios-spring);
  }
  .mp-pm-item:hover {
    background: rgba(255, 255, 255, 0.62);
  }
  .mp-pm-label {
    font-size: 13px;
    font-weight: 600;
    color: #1C1917;
    line-height: 1.25;
  }
  .mp-pm-sub {
    font-size: 11px;
    color: #78716C;
    margin-top: 1px;
  }
  .mp-pm-check {
    width: 21px;
    height: 21px;
    border-radius: 7px;
    border: 1.5px solid rgba(15, 23, 42, 0.22);
    background: rgba(255, 255, 255, 0.72);
    display: inline-flex;
    align-items: center;
    justify-content: center;
    flex-shrink: 0;
    transition: all 0.34s var(--ios-spring);
  }
  .mp-pm-check svg {
    width: 13px;
    height: 13px;
    stroke: #FFFFFF;
    fill: none;
    stroke-width: 2.6;
    stroke-linecap: round;
    stroke-linejoin: round;
    opacity: 0;
    transform: scale(0.6);
    transition: opacity 0.28s var(--ios-spring), transform 0.34s var(--ios-spring-bounce);
  }
  .mp-pm-item.checked .mp-pm-check {
    background: linear-gradient(180deg, var(--ft-orange-hi) 0%, var(--ft-orange-lo) 100%);
    border-color: var(--ft-orange);
    box-shadow: 0 2px 8px rgba(255, 107, 43, 0.35);
  }
  .mp-pm-item.checked .mp-pm-check svg {
    opacity: 1;
    transform: scale(1);
  }
  .mp-table-bar {
    padding: 8px 14px;
    background: rgba(255, 255, 255, 0.26);
    border-bottom: 1px solid rgba(15, 23, 42, 0.08);
    display: flex;
    align-items: center;
    justify-content: space-between;
    gap: 10px;
    flex-shrink: 0;
  }
  .mp-table-bar-left {
    display: flex;
    align-items: center;
    gap: 12px;
  }
  .mp-table-heading {
    font-size: 12.5px;
    font-weight: 700;
    color: var(--ft-ink);
    letter-spacing: -0.01em;
  }
  .mp-summary-chips {
    display: flex;
    align-items: center;
    gap: 8px;
    font-size: 11.5px;
    font-variant-numeric: tabular-nums;
    color: var(--ft-muted);
  }
  .mp-summary-chips b {
    color: var(--ft-ink);
    font-weight: 700;
  }
  .mp-summary-chips .orange {
    color: var(--ft-orange);
  }
  .mp-table-bar-right {
    display: flex;
    align-items: center;
    gap: 6px;
  }
  .mp-table-wrap {
    flex: 1;
    overflow: auto;
    background: transparent;
  }
  #mp-route-table {
    table-layout: fixed;
    width: auto;
    border-collapse: collapse;
    font-size: 11.5px;
    font-variant-numeric: tabular-nums;
  }
  #mp-route-table thead th {
    position: sticky;
    top: 0;
    z-index: 2;
    background: rgba(255, 255, 255, 0.26);
    color: var(--ft-muted);
    font-size: 10.5px;
    font-weight: 700;
    text-transform: uppercase;
    letter-spacing: 0.04em;
    text-align: left;
    padding: 7px 10px 7px 8px;
    border-bottom: 1px solid rgba(15, 23, 42, 0.08);
    white-space: nowrap;
    overflow: hidden;
    text-overflow: ellipsis;
    user-select: none;
  }
  .mp-col-resizer {
    position: absolute;
    top: 0;
    right: 0;
    bottom: 0;
    width: 7px;
    cursor: col-resize;
    z-index: 3;
    touch-action: none;
  }
  .mp-col-resizer::after {
    content: "";
    position: absolute;
    top: 22%;
    bottom: 22%;
    right: 2px;
    width: 2px;
    border-radius: 9999px;
    background: rgba(28, 22, 18, 0.14);
    transition: background 0.14s ease, top 0.14s ease, bottom 0.14s ease;
  }
  .mp-col-resizer:hover::after,
  .mp-col-resizer.active::after {
    top: 8%;
    bottom: 8%;
    background: var(--ft-orange);
  }
  #mp-route-table tbody tr {
    border-bottom: 1px solid rgba(28, 22, 18, 0.06);
    transition: background 0.14s ease;
  }
  #mp-route-table tbody tr:hover {
    background: rgba(255, 255, 255, 0.56);
  }
  #mp-route-table tbody tr.selected {
    background: rgba(255, 255, 255, 0.72);
  }
  #mp-route-table td {
    padding: 4px 6px;
    vertical-align: middle;
    white-space: nowrap;
    overflow: hidden;
    text-overflow: ellipsis;
  }
  .mp-seq-badge {
    display: inline-flex;
    align-items: center;
    justify-content: center;
    min-width: 22px;
    height: 22px;
    padding: 0 5px;
    border-radius: 6px;
    background: var(--ft-surface);
    color: var(--ft-ink);
    font-weight: 700;
    font-size: 11px;
    cursor: pointer;
  }
  #mp-route-table tbody tr.selected .mp-seq-badge {
    background: var(--ft-orange);
    color: #FFFFFF;
  }
  .mp-cell-select,
  .mp-cell-input {
    box-sizing: border-box;
    height: 26px;
    padding: 0 6px;
    border-radius: 6px;
    border: 1px solid transparent;
    background: transparent;
    color: var(--ft-ink);
    font-family: inherit;
    font-size: 11.5px;
    font-weight: 500;
    font-variant-numeric: tabular-nums;
    outline: none;
  }
  .mp-cell-select {
    width: 100%;
    min-width: 0;
    background: rgba(255, 255, 255, 0.62);
    border-color: rgba(28, 22, 18, 0.10);
    font-weight: 600;
    cursor: pointer;
  }
  .mp-cell-input {
    width: 100%;
    min-width: 0;
  }
  .mp-cell-input.sm {
    width: 100%;
    min-width: 0;
  }
  .mp-cell-input:hover,
  .mp-cell-select:hover {
    border-color: #D2C8B8;
    background: #FFFFFF;
  }
  .mp-cell-input:focus,
  .mp-cell-select:focus {
    border-color: var(--ft-orange);
    background: #FFFFFF;
  }
  .mp-cell-muted {
    color: #A8A29E;
    padding-left: 6px;
    font-size: 11px;
  }
  .mp-param-wrap {
    display: flex;
    align-items: center;
    gap: 4px;
    width: 100%;
    min-width: 0;
  }
  .mp-param-wrap .mp-cell-input {
    flex: 1;
    min-width: 34px;
  }
  .mp-param-unit {
    font-size: 10.5px;
    color: var(--ft-muted);
    font-weight: 600;
    flex-shrink: 0;
  }
  .mp-row-actions {
    display: inline-flex;
    align-items: center;
    gap: 3px;
  }
  .mp-act-btn {
    appearance: none;
    width: 24px;
    height: 24px;
    border-radius: 6px;
    border: 1px solid var(--ft-border);
    background: var(--ft-bg);
    color: var(--ft-ink);
    font-size: 11px;
    font-weight: 700;
    cursor: pointer;
    display: inline-flex;
    align-items: center;
    justify-content: center;
    transition: all 0.12s ease;
  }
  .mp-act-btn:hover,
  .mp-act-btn.del:hover {
    background: rgba(255, 255, 255, 0.92);
    border-color: rgba(15, 23, 42, 0.20);
    color: #1F2937;
  }
  .mp-empty-state {
    padding: 36px 20px;
    text-align: center;
    color: var(--ft-muted);
    font-size: 12.5px;
  }
  .mp-empty-state strong {
    color: var(--ft-orange);
  }

  /* Custom MapLibre Waypoint & Home Markers (FireTrace Tactical Pins) */
  .mp-marker {
    position: relative;
    display: flex;
    flex-direction: column;
    align-items: center;
    cursor: grab;
    user-select: none;
  }
  .mp-marker:active {
    cursor: grabbing;
  }
  .mp-pin {
    min-width: 26px;
    height: 26px;
    padding: 0 6px;
    border-radius: 9999px;
    background: linear-gradient(180deg, #F16A36 0%, #DF521E 100%);
    border: 2px solid #FCF9F4;
    color: #FFFFFF;
    font-family: "Plus Jakarta Sans", sans-serif;
    font-size: 11px;
    font-weight: 700;
    display: flex;
    align-items: center;
    justify-content: center;
    box-shadow: 0 3px 10px rgba(28, 22, 18, 0.36);
    white-space: nowrap;
  }
  .mp-pin.home {
    background: #1C1917;
    border: 2px solid #F16A36;
    color: #FCF9F4;
  }
  .mp-pin.takeoff {
    background: #15803D;
  }
  .mp-pin.land {
    background: #B91C1C;
  }
  .mp-pin.loiter {
    background: #D97706;
  }
  .mp-pin-tag {
    margin-top: 2px;
    padding: 1px 5px;
    border-radius: 4px;
    background: rgba(252, 249, 244, 0.92);
    border: 1px solid rgba(28, 25, 23, 0.14);
    color: #1C1917;
    font-family: "Plus Jakarta Sans", sans-serif;
    font-size: 9.5px;
    font-weight: 700;
    white-space: nowrap;
    box-shadow: 0 1px 4px rgba(0, 0, 0, 0.16);
  }

  /* =========================================================================
     CINEMATIC START SCREEN ("Cloud Pass" Editorial Hero over Live 3D Globe)
     ========================================================================= */
  body.intro-active #center-mode-pill {
    opacity: 0;
    transform: translate3d(-50%, -18px, 0);
    pointer-events: none;
    will-change: transform, opacity;
  }
  body.intro-active #side-glass-dock {
    opacity: 0;
    transform: translate3d(-84px, -50%, 0);
    pointer-events: none;
    will-change: transform, opacity;
  }
  body.intro-active #side-glass-dock .dock-btn {
    opacity: 0;
    transform: scale(0.84);
  }
  body.app-entered #center-mode-pill {
    opacity: 1;
    transform: translate3d(-50%, 0, 0);
    transition:
      opacity 0.68s cubic-bezier(0.22, 1, 0.36, 1) 0.10s,
      transform 0.74s cubic-bezier(0.22, 1, 0.36, 1) 0.10s,
      left 0.56s cubic-bezier(0.22, 1, 0.36, 1);
  }
  body.app-entered #side-glass-dock {
    opacity: 1;
    transform: translate3d(0, -50%, 0);
    transition:
      opacity 0.66s cubic-bezier(0.22, 1, 0.36, 1) 0.14s,
      transform 0.74s cubic-bezier(0.22, 1, 0.36, 1) 0.14s,
      top 0.56s cubic-bezier(0.22, 1, 0.36, 1);
  }
  /* Smoothly slide left Liquid Glass dock off-screen in Mission mode; slides right back in Home */
  body.app-entered.mission-active #side-glass-dock {
    opacity: 0;
    transform: translate3d(-92px, -50%, 0);
    pointer-events: none;
    transition:
      opacity 0.58s cubic-bezier(0.22, 1, 0.36, 1),
      transform 0.68s cubic-bezier(0.22, 1, 0.36, 1);
  }
  body.mission-active #dock-popover,
  body.mission-active #wind-canvas,
  body.mission-active #sat-detail-card,
  body.mission-active #sat-hover-card,
  body.mission-active #gnss-rx-hud {
    display: none !important;
  }

  /* Smooth floating satellite hover card (Apple iOS Liquid Glass, Light & Dark Mode) */
  #sat-hover-card {
    position: fixed;
    top: 0;
    left: 0;
    z-index: 68;
    min-width: 244px;
    max-width: 300px;
    padding: 12px 14px;
    border-radius: 18px;
    font-family: 'Plus Jakarta Sans', -apple-system, BlinkMacSystemFont, 'Segoe UI', system-ui, sans-serif;
    backdrop-filter: blur(28px) saturate(180%);
    -webkit-backdrop-filter: blur(28px) saturate(180%);
    pointer-events: none;
    opacity: 0;
    transform: translate3d(0, 6px, 0) scale(0.95);
    transition: opacity 0.24s var(--ios-spring), transform 0.28s var(--ios-spring);
  }
  body.theme-light #sat-hover-card {
    background: rgba(255, 255, 255, 0.74);
    border: 1px solid rgba(255, 255, 255, 0.90);
    box-shadow: 0 16px 38px rgba(15, 23, 42, 0.12), inset 0 1.5px 1px rgba(255, 255, 255, 0.96);
    color: #1F2937;
  }
  body.theme-dark #sat-hover-card {
    background: rgba(16, 18, 22, 0.72);
    border: 1px solid rgba(255, 255, 255, 0.16);
    box-shadow: 0 20px 46px rgba(0, 0, 0, 0.48), inset 0 1px 0 rgba(255, 255, 255, 0.18);
    color: rgba(255, 255, 255, 0.92);
  }
  #sat-hover-card.visible {
    opacity: 1;
    transform: translate3d(0, 0, 0) scale(1);
  }
  .shc-head {
    display: flex;
    align-items: center;
    justify-content: space-between;
    gap: 10px;
    padding-bottom: 7px;
    margin-bottom: 8px;
    border-bottom: 1px solid rgba(15, 23, 42, 0.08);
  }
  body.theme-dark .shc-head {
    border-bottom-color: rgba(255, 255, 255, 0.10);
  }
  .shc-name {
    font-size: 13px;
    font-weight: 700;
    letter-spacing: -0.01em;
    color: #0F172A;
  }
  body.theme-dark .shc-name {
    color: #FFFFFF;
  }
  .shc-grid {
    display: grid;
    grid-template-columns: auto 1fr;
    gap: 5px 16px;
    font-size: 11px;
    line-height: 1.35;
    font-variant-numeric: tabular-nums;
    color: #1F2937;
    align-items: baseline;
  }
  .shc-grid > span:nth-child(even) {
    text-align: right;
    font-weight: 600;
  }
  body.theme-dark .shc-grid {
    color: rgba(255, 255, 255, 0.92);
  }
  .shc-k {
    color: #64748B;
    font-weight: 500;
    white-space: nowrap;
  }
  body.theme-dark .shc-k {
    color: rgba(235, 230, 220, 0.58);
  }
  .shc-st-ok,
  .shc-st-warn,
  .shc-st-bad,
  .shc-st-nlos {
    color: inherit;
    font-weight: 600;
  }
  .shc-peers {
    margin-top: 8px;
    padding-top: 7px;
    border-top: 1px solid rgba(15, 23, 42, 0.08);
    font-size: 10.5px;
    color: #64748B;
    line-height: 1.45;
  }
  .shc-peers strong {
    color: #1F2937;
    font-weight: 600;
  }
  body.theme-dark .shc-peers {
    border-top-color: rgba(255, 255, 255, 0.10);
    color: rgba(235, 230, 220, 0.62);
  }
  body.theme-dark .shc-peers strong {
    color: #FFFFFF;
  }

  /* =========================================================================
     HOME 3D FLEXIBLE LIQUID GLASS PANEL SYSTEM
     (1:1 BRANJA Organic Orange-Cream-White Mesh + Liquid Glass Cards + Rounded 20px Map Edge)
     ========================================================================= */
  :root {
    --home-side-w: 312px;
    --home-active-right: 0px;
  }
  body.app-entered.home-panel-docked:not(.mission-active) {
    background-color: var(--ft-bg);
    --home-active-right: var(--home-side-w);
  }
  body.app-entered.home-panel-docked:not(.mission-active) #pymaplibregl,
  body.app-entered.home-panel-docked:not(.mission-active) #wind-canvas {
    width: calc(100vw - var(--home-active-right)) !important;
    right: var(--home-active-right) !important;
    border-top-right-radius: 20px;
    border-bottom-right-radius: 20px;
    overflow: hidden;
    transition: border-radius 0.22s ease;
  }
  body.app-entered.home-panel-docked:not(.mission-active) #center-mode-pill,
  body.app-entered.home-panel-docked:not(.mission-active) #sim-control-bar {
    left: calc((100vw - var(--home-active-right)) / 2);
  }
  body.home-resizing,
  body.home-resizing * {
    cursor: ew-resize !important;
    user-select: none !important;
  }
  body.home-resizing #home-sidebar,
  body.home-resizing #home-panel-wrap,
  body.home-resizing #center-mode-pill,
  body.home-resizing #sim-control-bar {
    transition: none !important;
  }
  body.home-card-interacting,
  body.home-card-interacting *,
  body.atk-card-interacting,
  body.atk-card-interacting * {
    user-select: none !important;
  }
  body.home-card-interacting #pymaplibregl,
  body.home-card-interacting #wind-canvas,
  body.atk-card-interacting #pymaplibregl,
  body.atk-card-interacting #wind-canvas {
    pointer-events: none !important;
  }
  body.mission-active #home-panel-wrap,
  body.mission-active #home-sidebar,
  body.mission-active #home-resize-sidebar {
    display: none !important;
  }

  /* Bottom-right Liquid Glass "Panel" Switcher (1:1 match with Mission Panel button!) */
  #home-panel-wrap {
    display: none;
    position: fixed;
    right: calc(var(--home-active-right) + 18px);
    bottom: 18px;
    z-index: 9998;
    user-select: none;
    transition: right 0.50s var(--ios-spring), bottom 0.44s var(--ios-spring);
  }
  body.app-entered:not(.mission-active) #home-panel-wrap {
    display: block;
  }
  #home-panel-btn {
    appearance: none;
    height: 40px;
    padding: 0 15px 0 13px;
    border-radius: 9999px;
    background: linear-gradient(
      145deg,
      rgba(255, 255, 255, 0.56) 0%,
      rgba(255, 252, 248, 0.34) 55%,
      rgba(255, 255, 255, 0.46) 100%
    );
    border: 1px solid rgba(255, 255, 255, 0.72);
    backdrop-filter: blur(18px) saturate(210%) brightness(1.08);
    -webkit-backdrop-filter: blur(18px) saturate(210%) brightness(1.08);
    box-shadow:
      0 18px 44px rgba(15, 12, 10, 0.22),
      0 4px 12px rgba(15, 12, 10, 0.08),
      inset 0 1.5px 1px rgba(255, 255, 255, 0.92),
      inset 1px 0 1px rgba(255, 255, 255, 0.52),
      inset 0 -1.5px 2px rgba(255, 255, 255, 0.24);
    color: #181412;
    font-family: "Plus Jakarta Sans", -apple-system, BlinkMacSystemFont, "Segoe UI", sans-serif;
    font-size: 13px;
    font-weight: 600;
    letter-spacing: -0.01em;
    display: inline-flex;
    align-items: center;
    gap: 7px;
    cursor: pointer;
    transition: transform 0.36s var(--ios-spring), background 0.34s var(--ios-spring), box-shadow 0.34s var(--ios-spring), border-color 0.34s var(--ios-spring);
  }
  #home-panel-btn:hover {
    transform: translateY(-1px) scale(1.03);
    background: linear-gradient(
      145deg,
      rgba(255, 255, 255, 0.64) 0%,
      rgba(255, 252, 248, 0.42) 55%,
      rgba(255, 255, 255, 0.54) 100%
    );
  }
  #home-panel-btn.open {
    border-color: rgba(232, 93, 42, 0.46);
    color: var(--ft-orange);
    box-shadow:
      0 14px 36px rgba(232, 93, 42, 0.20),
      inset 0 1.5px 1px rgba(255, 255, 255, 0.95);
  }
  #home-panel-btn svg {
    width: 15px;
    height: 15px;
    stroke: currentColor;
    fill: none;
    stroke-width: 1.85;
    stroke-linecap: round;
    stroke-linejoin: round;
    flex-shrink: 0;
  }
  #home-panel-badge {
    display: none;
    min-width: 18px;
    height: 18px;
    padding: 0 5px;
    border-radius: 9999px;
    background: linear-gradient(180deg, var(--ft-orange-hi) 0%, var(--ft-orange-lo) 100%);
    color: #FFFFFF;
    font-size: 10.5px;
    font-weight: 700;
    align-items: center;
    justify-content: center;
    box-shadow: 0 2px 6px rgba(232, 93, 42, 0.36);
  }
  #home-panel-badge.has-count {
    display: inline-flex;
  }
  #home-panel-menu {
    display: none;
    position: absolute;
    right: 0;
    bottom: calc(100% + 10px);
    width: 248px;
    padding: 8px;
    border-radius: 22px;
    background: linear-gradient(
      145deg,
      rgba(255, 255, 255, 0.56) 0%,
      rgba(255, 252, 248, 0.34) 55%,
      rgba(255, 255, 255, 0.46) 100%
    );
    border: 1px solid rgba(255, 255, 255, 0.72);
    backdrop-filter: blur(18px) saturate(210%) brightness(1.08);
    -webkit-backdrop-filter: blur(18px) saturate(210%) brightness(1.08);
    box-shadow:
      0 18px 44px rgba(15, 12, 10, 0.22),
      0 4px 12px rgba(15, 12, 10, 0.08),
      inset 0 1.5px 1px rgba(255, 255, 255, 0.92),
      inset 1px 0 1px rgba(255, 255, 255, 0.52),
      inset 0 -1.5px 2px rgba(255, 255, 255, 0.24);
    color: #181412;
  }
  #home-panel-menu.visible {
    display: block;
    animation: mpGlassPop 0.40s var(--ios-spring);
  }
  #home-panel-menu .mp-pm-item[aria-checked="true"] .mp-pm-check {
    background: linear-gradient(180deg, var(--ft-orange-hi) 0%, var(--ft-orange-lo) 100%);
    border-color: transparent;
    box-shadow: 0 2px 8px rgba(232, 93, 42, 0.34);
  }
  #home-panel-menu .mp-pm-item[aria-checked="true"] .mp-pm-check svg {
    opacity: 1;
    transform: scale(1);
  }

  /* =====================================================================
     PANEL & SUB-PANEL EKF / GNSS GRAPHS (Light-Mode Reference Style)
     Lives directly inside #home-sidebar with nested sub-panel menu!
     ===================================================================== */
  .mp-pm-group-row {
    display: flex;
    align-items: stretch;
    gap: 2px;
  }
  .mp-pm-group-row .mp-pm-item {
    flex: 1;
    min-width: 0;
  }
  .mp-pm-expand {
    appearance: none;
    border: none;
    background: transparent;
    color: rgba(28, 25, 23, 0.56);
    width: 26px;
    border-radius: 10px;
    display: inline-flex;
    align-items: center;
    justify-content: center;
    cursor: pointer;
    flex-shrink: 0;
    transition: background 0.30s var(--ios-spring), color 0.30s var(--ios-spring), transform 0.34s var(--ios-spring);
  }
  .mp-pm-expand:hover {
    background: rgba(255, 255, 255, 0.52);
    color: #1C1917;
  }
  .mp-pm-expand svg {
    width: 13px;
    height: 13px;
    stroke: currentColor;
    fill: none;
    stroke-width: 2.2;
    stroke-linecap: round;
    stroke-linejoin: round;
    transition: transform 0.38s var(--ios-spring);
  }
  .mp-pm-expand.open svg {
    transform: rotate(180deg);
  }
  .mp-pm-sublist {
    display: none;
    flex-direction: column;
    gap: 2px;
    margin: 2px 4px 6px 14px;
    padding-left: 10px;
    border-left: 1.5px solid rgba(241, 106, 54, 0.28);
  }
  .mp-pm-sublist.open {
    display: flex;
    animation: mpGlassPop 0.38s var(--ios-spring);
  }
  .mp-pm-subitem {
    appearance: none;
    border: none;
    background: transparent;
    width: 100%;
    padding: 5px 8px;
    border-radius: 8px;
    display: flex;
    align-items: center;
    justify-content: space-between;
    font-family: inherit;
    font-size: 11px;
    font-weight: 600;
    color: rgba(28, 25, 23, 0.80);
    cursor: pointer;
    text-align: left;
    transition: background 0.28s var(--ios-spring);
  }
  .mp-pm-subitem:hover {
    background: rgba(255, 255, 255, 0.50);
  }
  .mp-pm-subcheck {
    width: 14px;
    height: 14px;
    border-radius: 4px;
    border: 1.4px solid rgba(28, 25, 23, 0.28);
    background: rgba(255, 255, 255, 0.55);
    display: inline-flex;
    align-items: center;
    justify-content: center;
    transition: all 0.30s var(--ios-spring);
  }
  .mp-pm-subcheck svg {
    width: 9px;
    height: 9px;
    stroke: #FFFFFF;
    fill: none;
    stroke-width: 3;
    stroke-linecap: round;
    stroke-linejoin: round;
    opacity: 0;
  }
  .mp-pm-subitem[aria-checked="true"] .mp-pm-subcheck {
    background: linear-gradient(180deg, var(--ft-orange-hi) 0%, var(--ft-orange-lo) 100%);
    border-color: transparent;
  }
  .mp-pm-subitem[aria-checked="true"] .mp-pm-subcheck svg {
    opacity: 1;
  }

  /* Reference Light-Mode Chart Card Inside #home-sidebar */
  .ekf-panel-top {
    display: flex;
    align-items: center;
    justify-content: space-between;
    gap: 6px;
    margin-bottom: 6px;
  }
  .ekf-panel-legend {
    display: inline-flex;
    align-items: center;
    gap: 9px;
    font-size: 9.8px;
    font-weight: 600;
    color: #78716C;
  }
  .ekf-leg-dot {
    display: inline-flex;
    align-items: center;
    gap: 4px;
    color: #57534E;
  }
  .ekf-leg-dot::before {
    content: "";
    width: 14px;
    height: 3px;
    border-radius: 99px;
    background: #FF6B2B;
    box-shadow: 0 0 8px rgba(255, 107, 43, 0.55);
  }
  .ekf-leg-line {
    display: inline-flex;
    align-items: center;
    gap: 5px;
    color: #57534E;
  }
  .ekf-leg-line::before {
    content: "";
    width: 14px;
    height: 3px;
    border-radius: 99px;
    background: #64748B;
    box-shadow: 0 0 0 1px rgba(100, 116, 139, 0.24);
  }
  .ekf-card-meta-line {
    font-size: 9.5px;
    font-weight: 600;
    color: #78716C;
    margin-bottom: 8px;
    letter-spacing: 0.01em;
  }
  .ekf-sub-stack {
    display: flex;
    flex-direction: column;
    gap: 8px;
  }
  .ekf-sub-slot {
    display: flex;
    flex-direction: column;
    gap: 3px;
  }
  .ekf-sub-head {
    display: flex;
    align-items: center;
    justify-content: space-between;
    font-size: 10px;
    font-weight: 700;
    color: #1C1917;
    padding: 0 2px;
  }
  .ekf-sub-head span {
    font-size: 9.2px;
    font-weight: 600;
    color: #78716C;
  }
  .ekf-sub-canvas {
    width: 100%;
    height: 122px;
    display: block;
    border-radius: 14px;
    cursor: crosshair;
  }
  .ekf-sub-canvas.map-canvas {
    height: 152px;
  }
  .ekf-status-chip {
    font-size: 9px;
    font-weight: 700;
    color: #9A3412;
    background: rgba(251, 224, 200, 0.65);
    border: 1px solid rgba(241, 106, 54, 0.24);
    border-radius: 999px;
    padding: 2px 7px;
    white-space: nowrap;
  }

  /* =========================================================================
     FALCO-INSPIRED HOME TOP BAR (Brand + Search, Notification Bell + Ops Pill)
     ========================================================================= */
  #home-top-left,
  #home-top-right {
    display: none;
    position: fixed;
    top: 16px;
    z-index: 9998;
    align-items: center;
    gap: 10px;
    user-select: none;
    transition: right 0.22s cubic-bezier(0.22, 1, 0.36, 1), opacity 0.32s ease, transform 0.38s cubic-bezier(0.22, 1, 0.36, 1);
  }
  #home-top-left {
    left: 18px;
  }
  #home-top-right {
    right: 18px;
  }
  body.app-entered:not(.mission-active) #home-top-left,
  body.app-entered:not(.mission-active) #home-top-right {
    display: flex;
  }
  body.app-entered.theme-light.home-panel-docked:not(.mission-active) #home-top-right {
    right: calc(var(--home-active-right) + 18px);
  }
  .home-brand-lockup {
    display: inline-flex;
    align-items: center;
    gap: 7px;
    padding: 4px 6px 4px 2px;
    color: #F8F7F4;
    font-family: "Plus Jakarta Sans", -apple-system, BlinkMacSystemFont, "Segoe UI", sans-serif;
    font-size: 15px;
    font-weight: 700;
    letter-spacing: -0.02em;
    text-shadow: 0 2px 10px rgba(0, 0, 0, 0.48);
  }
  .home-brand-icon {
    width: 24px;
    height: 24px;
    border-radius: 7px;
    background: linear-gradient(145deg, #F8F7F4 0%, #E7E5E4 100%);
    color: #141513;
    display: inline-flex;
    align-items: center;
    justify-content: center;
    box-shadow: 0 4px 12px rgba(0, 0, 0, 0.32);
    flex-shrink: 0;
  }
  .home-brand-icon svg {
    width: 14px;
    height: 14px;
    fill: currentColor;
  }
  #home-search-wrap {
    position: relative;
    width: clamp(200px, 22vw, 290px);
  }
  #home-search-pill {
    display: flex;
    align-items: center;
    gap: 8px;
    height: 36px;
    padding: 0 13px;
    border-radius: 9999px;
    background: rgba(18, 20, 18, 0.56);
    border: 1px solid rgba(255, 255, 255, 0.14);
    backdrop-filter: blur(20px) saturate(145%);
    -webkit-backdrop-filter: blur(20px) saturate(145%);
    box-shadow: 0 10px 26px rgba(0, 0, 0, 0.30), inset 0 1px 0 rgba(255, 255, 255, 0.14);
    transition: border-color 0.16s ease, background 0.16s ease;
  }
  #home-search-pill:focus-within {
    border-color: rgba(241, 106, 54, 0.62);
    background: rgba(18, 20, 18, 0.72);
  }
  #home-search-pill svg {
    width: 14px;
    height: 14px;
    stroke: rgba(235, 230, 220, 0.62);
    fill: none;
    stroke-width: 2;
    stroke-linecap: round;
    flex-shrink: 0;
  }
  #home-search-input {
    flex: 1;
    min-width: 0;
    border: none;
    outline: none;
    background: transparent;
    color: #F8F7F4;
    font-family: "Plus Jakarta Sans", -apple-system, BlinkMacSystemFont, "Segoe UI", sans-serif;
    font-size: 12px;
    font-weight: 500;
  }
  #home-search-input::placeholder {
    color: rgba(235, 230, 220, 0.48);
  }
  #home-search-results {
    display: none;
    position: absolute;
    left: 0;
    right: 0;
    top: calc(100% + 8px);
    max-height: 268px;
    overflow-y: auto;
    padding: 6px;
    border-radius: 18px;
    background: rgba(18, 20, 18, 0.84);
    border: 1px solid rgba(255, 255, 255, 0.14);
    backdrop-filter: blur(22px) saturate(150%);
    -webkit-backdrop-filter: blur(22px) saturate(150%);
    box-shadow: 0 20px 44px rgba(0, 0, 0, 0.50), inset 0 1px 0 rgba(255, 255, 255, 0.12);
    z-index: 10010;
  }
  #home-search-results.visible {
    display: block;
    animation: mpGlassPop 0.36s var(--ios-spring);
  }
  .hsr-item {
    appearance: none;
    border: none;
    background: transparent;
    width: 100%;
    padding: 8px 10px;
    border-radius: 11px;
    display: flex;
    align-items: center;
    justify-content: space-between;
    gap: 8px;
    color: #F8F7F4;
    font-family: inherit;
    font-size: 11.5px;
    text-align: left;
    cursor: pointer;
    transition: background 0.14s ease;
  }
  .hsr-item:hover {
    background: rgba(255, 255, 255, 0.10);
  }
  .hsr-title {
    font-weight: 600;
    color: #F8F7F4;
  }
  .hsr-sub {
    font-size: 10px;
    color: rgba(235, 230, 220, 0.56);
    margin-top: 1px;
  }
  .hsr-tag {
    font-size: 9.5px;
    font-weight: 700;
    padding: 2px 7px;
    border-radius: 999px;
    background: rgba(241, 106, 54, 0.18);
    color: #FF8B54;
    flex-shrink: 0;
  }
  .hsr-empty {
    padding: 12px 10px;
    font-size: 11px;
    color: rgba(235, 230, 220, 0.54);
    text-align: center;
  }

  #home-notif-wrap {
    position: relative;
  }
  #home-notif-btn {
    position: relative;
    appearance: none;
    width: 36px;
    height: 36px;
    border-radius: 50%;
    border: 1px solid rgba(255, 255, 255, 0.14);
    background: rgba(18, 20, 18, 0.58);
    backdrop-filter: blur(20px) saturate(145%);
    -webkit-backdrop-filter: blur(20px) saturate(145%);
    color: #F8F7F4;
    display: inline-flex;
    align-items: center;
    justify-content: center;
    cursor: pointer;
    box-shadow: 0 10px 26px rgba(0, 0, 0, 0.30), inset 0 1px 0 rgba(255, 255, 255, 0.14);
    transition: transform 0.34s var(--ios-spring), background 0.34s var(--ios-spring), border-color 0.34s var(--ios-spring);
  }
  #home-notif-btn:hover,
  #home-notif-btn.open {
    background: rgba(28, 30, 27, 0.78);
    border-color: rgba(241, 106, 54, 0.52);
    transform: scale(1.04);
  }
  #home-notif-btn svg {
    width: 15px;
    height: 15px;
    stroke: currentColor;
    fill: none;
    stroke-width: 1.9;
    stroke-linecap: round;
    stroke-linejoin: round;
  }
  #home-notif-dot {
    display: none;
    position: absolute;
    top: 7px;
    right: 7px;
    width: 7px;
    height: 7px;
    border-radius: 50%;
    background: #F16A36;
    box-shadow: 0 0 8px #F16A36, 0 0 0 1.5px rgba(18, 20, 18, 0.85);
  }
  #home-notif-dot.unread {
    display: block;
  }
  #home-notif-popover {
    display: none;
    position: absolute;
    right: 0;
    top: calc(100% + 10px);
    width: 288px;
    border-radius: 20px;
    background: rgba(18, 20, 18, 0.82);
    border: 1px solid rgba(255, 255, 255, 0.14);
    backdrop-filter: blur(22px) saturate(150%);
    -webkit-backdrop-filter: blur(22px) saturate(150%);
    box-shadow: 0 24px 52px rgba(0, 0, 0, 0.52), inset 0 1px 0 rgba(255, 255, 255, 0.12);
    color: #F8F7F4;
    padding: 12px;
    z-index: 10010;
  }
  #home-notif-popover.visible {
    display: block;
    animation: mpGlassPop 0.38s var(--ios-spring);
  }
  .hn-head {
    display: flex;
    align-items: center;
    justify-content: space-between;
    margin-bottom: 8px;
    padding: 0 2px;
  }
  .hn-title {
    font-size: 12px;
    font-weight: 700;
    letter-spacing: -0.01em;
    color: #F8F7F4;
  }
  #home-notif-markread {
    appearance: none;
    border: none;
    background: transparent;
    color: #FF8B54;
    font-family: inherit;
    font-size: 10.5px;
    font-weight: 600;
    cursor: pointer;
    padding: 2px 4px;
    border-radius: 6px;
  }
  #home-notif-markread:hover {
    background: rgba(241, 106, 54, 0.14);
  }
  .feed-list {
    display: flex;
    flex-direction: column;
    gap: 6px;
    max-height: 240px;
    overflow-y: auto;
  }
  .feed-item {
    display: flex;
    align-items: flex-start;
    gap: 9px;
    padding: 7px 8px;
    border-radius: 12px;
    background: rgba(255, 255, 255, 0.045);
    border: 1px solid rgba(255, 255, 255, 0.06);
  }
  .feed-avatar {
    width: 28px;
    height: 28px;
    border-radius: 50%;
    flex-shrink: 0;
    display: inline-flex;
    align-items: center;
    justify-content: center;
    font-size: 10px;
    font-weight: 700;
    color: #F8F7F4;
    background: rgba(241, 106, 54, 0.22);
    border: 1px solid rgba(241, 106, 54, 0.34);
  }
  .feed-avatar.gnss { background: rgba(255, 255, 255, 0.12); border-color: rgba(255, 255, 255, 0.24); }
  .feed-avatar.wind { background: rgba(56, 189, 248, 0.18); border-color: rgba(56, 189, 248, 0.30); color: #BAE6FD; }
  .feed-avatar.ok { background: rgba(34, 197, 94, 0.18); border-color: rgba(34, 197, 94, 0.32); color: #BBF7D0; }
  .feed-body {
    flex: 1;
    min-width: 0;
  }
  .feed-row {
    display: flex;
    align-items: baseline;
    justify-content: space-between;
    gap: 6px;
  }
  .feed-name {
    font-size: 11.2px;
    font-weight: 700;
    color: #F8F7F4;
  }
  .feed-time {
    font-size: 9.5px;
    color: rgba(235, 230, 220, 0.46);
    flex-shrink: 0;
    font-variant-numeric: tabular-nums;
  }
  .feed-msg {
    font-size: 10.5px;
    color: rgba(235, 230, 220, 0.68);
    line-height: 1.32;
    margin-top: 1px;
  }

  #home-ops-pill {
    appearance: none;
    height: 36px;
    padding: 0 11px 0 5px;
    border-radius: 9999px;
    border: 1px solid rgba(255, 255, 255, 0.14);
    background: rgba(18, 20, 18, 0.58);
    backdrop-filter: blur(20px) saturate(145%);
    -webkit-backdrop-filter: blur(20px) saturate(145%);
    color: #F8F7F4;
    display: inline-flex;
    align-items: center;
    gap: 8px;
    cursor: pointer;
    box-shadow: 0 10px 26px rgba(0, 0, 0, 0.30), inset 0 1px 0 rgba(255, 255, 255, 0.14);
    transition: background 0.16s ease, border-color 0.16s ease;
    font-family: "Plus Jakarta Sans", -apple-system, BlinkMacSystemFont, "Segoe UI", sans-serif;
  }
  #home-ops-pill:hover {
    background: rgba(28, 30, 27, 0.78);
    border-color: rgba(241, 106, 54, 0.48);
  }
  .home-ops-avatar {
    width: 26px;
    height: 26px;
    border-radius: 50%;
    background: linear-gradient(145deg, #F16A36 0%, #DF521E 100%);
    color: #FFFFFF;
    font-size: 10px;
    font-weight: 800;
    display: inline-flex;
    align-items: center;
    justify-content: center;
    box-shadow: 0 0 10px rgba(241, 106, 54, 0.38);
    flex-shrink: 0;
  }
  .home-ops-text {
    display: flex;
    flex-direction: column;
    align-items: flex-start;
    line-height: 1.15;
  }
  .home-ops-name {
    font-size: 11px;
    font-weight: 700;
    color: #F8F7F4;
  }
  #home-ops-sub {
    font-size: 9.2px;
    font-weight: 500;
    color: rgba(235, 230, 220, 0.56);
  }
  #home-ops-pill svg {
    width: 12px;
    height: 12px;
    stroke: rgba(235, 230, 220, 0.62);
    fill: none;
    stroke-width: 2.2;
    stroke-linecap: round;
    stroke-linejoin: round;
  }

  /* Dark-Mode-only 4-segment SV channel slot meter inside #home-card-gnss */
  .gnss-slot-meter {
    display: none;
    margin-top: 10px;
    padding-top: 9px;
    border-top: 1px solid rgba(255, 255, 255, 0.08);
  }
  .gnss-slot-head {
    display: flex;
    align-items: center;
    justify-content: space-between;
    font-size: 10px;
    font-weight: 600;
    color: rgba(235, 230, 220, 0.68);
    margin-bottom: 6px;
  }
  .gnss-slot-head strong {
    color: #F8F7F4;
    font-weight: 700;
    font-variant-numeric: tabular-nums;
  }
  .gnss-slot-bars {
    display: grid;
    grid-template-columns: repeat(4, minmax(0, 1fr));
    gap: 5px;
  }
  .gnss-slot-seg {
    height: 9px;
    border-radius: 5px;
    background: rgba(255, 255, 255, 0.09);
    border: 1px solid rgba(255, 255, 255, 0.07);
    overflow: hidden;
  }
  .gnss-slot-seg > span {
    display: block;
    height: 100%;
    width: 0%;
    border-radius: 4px;
    background: linear-gradient(90deg, #F16A36 0%, #FF9458 100%);
    box-shadow: 0 0 8px rgba(241, 106, 54, 0.45);
    transition: width 0.25s cubic-bezier(0.22, 1, 0.36, 1);
  }

  /* Light Mode adaptation for the new top bar ONLY (keeps all existing Light Mode UI untouched!) */
  body.theme-light:not(.mission-active) .home-brand-lockup {
    color: #1C1917;
    text-shadow: 0 1px 10px rgba(252, 248, 240, 0.85);
  }
  body.theme-light:not(.mission-active) .home-brand-icon {
    background: #1C1917;
    color: #FCF9F4;
  }
  body.theme-light:not(.mission-active) #home-search-pill,
  body.theme-light:not(.mission-active) #home-notif-btn,
  body.theme-light:not(.mission-active) #home-ops-pill {
    background: rgba(255, 252, 248, 0.72);
    border-color: rgba(255, 255, 255, 0.86);
    color: #1C1917;
    box-shadow: 0 8px 22px rgba(28, 22, 18, 0.12), inset 0 1px 0 rgba(255, 255, 255, 0.92);
  }
  body.theme-light:not(.mission-active) #home-search-pill svg,
  body.theme-light:not(.mission-active) #home-ops-pill svg {
    stroke: #78716C;
  }
  body.theme-light:not(.mission-active) #home-search-input {
    color: #1C1917;
  }
  body.theme-light:not(.mission-active) #home-search-input::placeholder {
    color: #78716C;
  }
  body.theme-light:not(.mission-active) .home-ops-name {
    color: #1C1917;
  }
  body.theme-light:not(.mission-active) #home-ops-sub {
    color: #78716C;
  }
  body.theme-light:not(.mission-active) #home-search-results,
  body.theme-light:not(.mission-active) #home-notif-popover {
    background: rgba(255, 252, 248, 0.94);
    border-color: rgba(255, 255, 255, 0.90);
    color: #1C1917;
    box-shadow: 0 18px 42px rgba(28, 22, 18, 0.16);
  }
  body.theme-light:not(.mission-active) .hn-title,
  body.theme-light:not(.mission-active) .hsr-title,
  body.theme-light:not(.mission-active) .feed-name {
    color: #1C1917;
  }
  body.theme-light:not(.mission-active) .hsr-sub,
  body.theme-light:not(.mission-active) .hsr-empty,
  body.theme-light:not(.mission-active) .feed-msg,
  body.theme-light:not(.mission-active) .feed-time {
    color: #78716C;
  }
  body.theme-light:not(.mission-active) .hsr-item:hover {
    background: rgba(241, 106, 54, 0.10);
  }
  body.theme-light:not(.mission-active) .feed-item {
    background: rgba(255, 255, 255, 0.72);
    border-color: rgba(28, 22, 18, 0.08);
  }
  body.theme-light:not(.mission-active) .feed-avatar {
    color: #9A3412;
  }
  body.theme-light:not(.mission-active) .feed-avatar.gnss {
    color: #1C1917;
    background: rgba(28, 22, 18, 0.08);
    border-color: rgba(28, 22, 18, 0.14);
  }
  body.theme-light:not(.mission-active) .feed-avatar.wind {
    color: #0369A1;
  }
  body.theme-light:not(.mission-active) .feed-avatar.ok {
    color: #15803D;
  }

  /* =========================================================================
     FALCO SMOKED DARK LIQUID GLASS THEME (HOME 3D DARK MODE ONLY!)
     Strictly scoped to body.theme-dark:not(.mission-active) — zero impact on
     Light Mode or Mission Planner!
     ========================================================================= */
  /* Keep live 3D globe & wind FULL-BLEED behind smoked glass docked panel */
  body.app-entered.theme-dark.home-panel-docked:not(.mission-active) #pymaplibregl,
  body.app-entered.theme-dark.home-panel-docked:not(.mission-active) #wind-canvas {
    width: 100vw !important;
    right: 0 !important;
    border-radius: 0 !important;
  }
  body.theme-dark:not(.mission-active) .gnss-slot-meter {
    display: block;
  }

  /* Floating Smoked Capsule Left Dock */
  body.theme-dark:not(.mission-active) #side-glass-dock {
    left: 18px;
    width: 56px;
    height: auto;
    padding: 8px;
    gap: 8px;
    border-radius: 999px;
    background: rgba(18, 20, 18, 0.58);
    border: 1px solid rgba(255, 255, 255, 0.14);
    backdrop-filter: blur(22px) saturate(145%);
    -webkit-backdrop-filter: blur(22px) saturate(145%);
    box-shadow: 0 20px 44px rgba(0, 0, 0, 0.46), inset 0 1px 0 rgba(255, 255, 255, 0.18);
    pointer-events: auto;
  }
  body.theme-dark:not(.mission-active) #side-dock-glass,
  body.theme-dark:not(.mission-active) #side-dock-rim {
    display: none;
  }
  body.theme-dark:not(.mission-active) .dock-btn {
    width: 40px;
    height: 40px;
    background: rgba(255, 255, 255, 0.05);
    border: 1px solid rgba(255, 255, 255, 0.08);
    color: rgba(248, 247, 244, 0.84);
    box-shadow: none;
  }
  body.theme-dark:not(.mission-active) .dock-btn:hover {
    background: rgba(255, 255, 255, 0.12);
    border-color: rgba(255, 255, 255, 0.22);
    color: #FFFFFF;
    box-shadow: 0 4px 12px rgba(0, 0, 0, 0.28);
  }
  body.theme-dark:not(.mission-active) .dock-btn.open {
    background: #F8F7F4;
    border-color: #FFFFFF;
    color: #141513;
    box-shadow: 0 6px 18px rgba(0, 0, 0, 0.40);
  }
  body.theme-dark:not(.mission-active) .dock-btn.locked {
    background: rgba(255, 255, 255, 0.03);
    border-color: rgba(255, 255, 255, 0.05);
    color: rgba(235, 230, 220, 0.34);
  }
  body.theme-dark:not(.mission-active) .dock-btn::after {
    left: 52px;
    background: rgba(16, 18, 16, 0.90);
    border-color: rgba(255, 255, 255, 0.14);
    color: #F8F7F4;
    box-shadow: 0 8px 20px rgba(0, 0, 0, 0.45);
  }

  /* Smoked Dark Liquid Glass Popover, Panel Button, Menu & Playback Bar */
  body.theme-dark:not(.mission-active) #dock-popover {
    left: 86px;
    background: rgba(18, 20, 18, 0.68);
    border: 1px solid rgba(255, 255, 255, 0.14);
    backdrop-filter: blur(22px) saturate(145%);
    -webkit-backdrop-filter: blur(22px) saturate(145%);
    box-shadow: 0 24px 52px rgba(0, 0, 0, 0.52), inset 0 1px 0 rgba(255, 255, 255, 0.14);
    color: #F8F7F4;
  }
  body.theme-dark:not(.mission-active) .pop-row {
    border-bottom-color: rgba(255, 255, 255, 0.08);
  }
  body.theme-dark:not(.mission-active) .pop-title,
  body.theme-dark:not(.mission-active) .wind-metric-val {
    color: #F8F7F4;
  }
  body.theme-dark:not(.mission-active) .pop-sub,
  body.theme-dark:not(.mission-active) .wind-metric-lbl {
    color: rgba(235, 230, 220, 0.56);
  }
  body.theme-dark:not(.mission-active) .ios-switch {
    background: rgba(255, 255, 255, 0.16);
  }
  body.theme-dark:not(.mission-active) .ios-switch.on {
    background: #F16A36;
  }
  body.theme-dark:not(.mission-active) .chip-btn {
    background: rgba(255, 255, 255, 0.07);
    border-color: rgba(255, 255, 255, 0.12);
    color: rgba(248, 247, 244, 0.86);
  }
  body.theme-dark:not(.mission-active) .chip-btn:hover {
    background: rgba(255, 255, 255, 0.14);
    color: #FFFFFF;
  }
  body.theme-dark:not(.mission-active) .chip-btn.active {
    background: #F16A36;
    border-color: rgba(255, 174, 130, 0.45);
    color: #FFFFFF;
    box-shadow: 0 0 12px rgba(241, 106, 54, 0.35);
  }
  body.theme-dark:not(.mission-active) .wind-metric-box {
    background: rgba(255, 255, 255, 0.055);
    border-color: rgba(255, 255, 255, 0.09);
  }
  body.theme-dark:not(.mission-active) #inp-google-key {
    background: rgba(255, 255, 255, 0.07) !important;
    border-color: rgba(255, 255, 255, 0.14) !important;
    color: #F8F7F4 !important;
  }

  body.theme-dark:not(.mission-active) #home-panel-btn,
  body.theme-dark:not(.mission-active) #home-panel-menu {
    background: rgba(18, 20, 18, 0.66);
    border: 1px solid rgba(255, 255, 255, 0.14);
    backdrop-filter: blur(22px) saturate(145%);
    -webkit-backdrop-filter: blur(22px) saturate(145%);
    box-shadow: 0 22px 48px rgba(0, 0, 0, 0.48), inset 0 1px 0 rgba(255, 255, 255, 0.15);
    color: #F8F7F4;
  }
  body.theme-dark:not(.mission-active) #home-panel-btn:hover {
    background: rgba(28, 30, 27, 0.78);
    border-color: rgba(255, 255, 255, 0.24);
  }
  body.theme-dark:not(.mission-active) #home-panel-btn.open {
    border-color: rgba(241, 106, 54, 0.56);
    color: #FF9562;
  }
  body.theme-dark:not(.mission-active) #home-panel-menu .mp-pm-head,
  body.theme-dark:not(.mission-active) #home-panel-menu .mp-pm-sub {
    color: rgba(235, 230, 220, 0.54);
  }
  body.theme-dark:not(.mission-active) #home-panel-menu .mp-pm-label,
  body.theme-dark:not(.mission-active) #home-panel-menu .mp-pm-subitem {
    color: #F8F7F4;
  }
  body.theme-dark:not(.mission-active) #home-panel-menu .mp-pm-item:hover,
  body.theme-dark:not(.mission-active) #home-panel-menu .mp-pm-subitem:hover,
  body.theme-dark:not(.mission-active) #home-panel-menu .mp-pm-expand:hover {
    background: rgba(255, 255, 255, 0.08);
  }
  body.theme-dark:not(.mission-active) #home-panel-menu .mp-pm-expand {
    color: rgba(235, 230, 220, 0.62);
  }
  body.theme-dark:not(.mission-active) #home-panel-menu .mp-pm-check,
  body.theme-dark:not(.mission-active) #home-panel-menu .mp-pm-subcheck {
    background: rgba(255, 255, 255, 0.08);
    border-color: rgba(255, 255, 255, 0.20);
  }

  /* Smoked Dark Liquid Glass Studio Panel (#home-sidebar) */
  body.theme-dark:not(.mission-active) #home-sidebar {
    background:
      radial-gradient(ellipse 95% 42% at 92% 4%, rgba(241, 106, 54, 0.14) 0%, rgba(241, 106, 54, 0) 68%),
      linear-gradient(170deg, rgba(20, 22, 19, 0.72) 0%, rgba(14, 16, 14, 0.78) 100%);
    border: 1px solid rgba(255, 255, 255, 0.13);
    backdrop-filter: blur(22px) saturate(145%);
    -webkit-backdrop-filter: blur(22px) saturate(145%);
    box-shadow: 0 26px 56px rgba(0, 0, 0, 0.52), inset 0 1px 0 rgba(255, 255, 255, 0.14);
    color: #F8F7F4;
    border-radius: 24px;
  }
  body.theme-dark:not(.mission-active) #home-sidebar:not(.floating) {
    top: 66px;
    right: 14px;
    bottom: 14px;
    width: calc(var(--home-side-w) - 22px);
  }
  body.theme-dark:not(.mission-active) #home-resize-sidebar {
    top: 66px;
    bottom: 14px;
    right: calc(var(--home-side-w) - 2px);
  }
  body.theme-dark:not(.mission-active) #home-resize-sidebar::after {
    display: none;
  }
  body.theme-dark:not(.mission-active) .home-side-header {
    background: rgba(255, 255, 255, 0.03);
    border-bottom-color: rgba(255, 255, 255, 0.09);
  }
  body.theme-dark:not(.mission-active) .home-side-title,
  body.theme-dark:not(.mission-active) .home-card-title,
  body.theme-dark:not(.mission-active) .home-ctrl-lbl,
  body.theme-dark:not(.mission-active) .gnss-dop-val,
  body.theme-dark:not(.mission-active) .gnss-stat-row strong,
  body.theme-dark:not(.mission-active) .gnss-const-cnt,
  body.theme-dark:not(.mission-active) .ekf-sub-head {
    color: #F8F7F4;
  }
  body.theme-dark:not(.mission-active) .home-side-scroll::-webkit-scrollbar-thumb {
    background: rgba(255, 255, 255, 0.18);
  }
  body.theme-dark:not(.mission-active) .home-hdr-btn {
    background: rgba(255, 255, 255, 0.07);
    border-color: rgba(255, 255, 255, 0.12);
    color: rgba(248, 247, 244, 0.78);
  }
  body.theme-dark:not(.mission-active) .home-hdr-btn:hover {
    background: rgba(255, 255, 255, 0.14);
    color: #FFFFFF;
  }
  body.theme-dark:not(.mission-active) .home-card {
    background: rgba(255, 255, 255, 0.045);
    border: 1px solid rgba(255, 255, 255, 0.10);
    border-radius: 18px;
    box-shadow: 0 10px 26px rgba(0, 0, 0, 0.24), inset 0 1px 0 rgba(255, 255, 255, 0.09);
  }
  body.theme-dark:not(.mission-active) .home-ctrl-sub,
  body.theme-dark:not(.mission-active) .gnss-dop-lbl,
  body.theme-dark:not(.mission-active) .gnss-hud-stats,
  body.theme-dark:not(.mission-active) .gnss-const-name,
  body.theme-dark:not(.mission-active) .ekf-card-meta-line,
  body.theme-dark:not(.mission-active) .ekf-panel-legend,
  body.theme-dark:not(.mission-active) .ekf-leg-dot,
  body.theme-dark:not(.mission-active) .ekf-leg-line,
  body.theme-dark:not(.mission-active) .ekf-sub-head span {
    color: rgba(235, 230, 220, 0.58);
  }
  body.theme-dark:not(.mission-active) .ekf-leg-line::before {
    background: #FFFFFF;
    box-shadow: 0 0 0 1px rgba(255, 255, 255, 0.24);
  }
  body.theme-dark:not(.mission-active) .home-card-close {
    color: rgba(235, 230, 220, 0.50);
  }
  body.theme-dark:not(.mission-active) .home-card.is-detached {
    background: rgba(16, 18, 22, 0.72);
    border: 1px solid rgba(255, 255, 255, 0.14);
    box-shadow: 0 22px 54px rgba(0, 0, 0, 0.50), inset 0 1px 0 rgba(255, 255, 255, 0.14);
  }
  body.theme-dark:not(.mission-active) .home-ctrl-row {
    border-top-color: rgba(255, 255, 255, 0.08);
  }
  body.theme-dark:not(.mission-active) .gnss-dop-box,
  body.theme-dark:not(.mission-active) .gnss-const-pill {
    background: rgba(255, 255, 255, 0.055);
    border-color: rgba(255, 255, 255, 0.10);
    color: #F8F7F4;
  }
  body.theme-dark:not(.mission-active) .gnss-fix-badge:not(.nofix) {
    background: linear-gradient(180deg, #FF793F 0%, #FF6B2B 100%);
    border-color: rgba(255, 255, 255, 0.34);
    color: #FFFFFF;
    box-shadow: 0 4px 12px rgba(255, 107, 43, 0.38), inset 0 1px 0 rgba(255, 255, 255, 0.30);
  }
  body.theme-dark:not(.mission-active) .ekf-status-chip {
    background: rgba(241, 106, 54, 0.18);
    border-color: rgba(241, 106, 54, 0.40);
    color: #FF8B54;
  }
  body.theme-dark:not(.mission-active) .gnss-fix-badge.nofix {
    background: rgba(239, 68, 68, 0.20);
    border-color: rgba(239, 68, 68, 0.42);
    color: #FCA5A5;
  }
  body.theme-dark:not(.mission-active) #gnss-skyplot {
    background: rgba(10, 12, 11, 0.80);
    border-color: rgba(255, 255, 255, 0.16);
  }
  body.theme-dark:not(.mission-active) #sim-control-bar {
    background: rgba(18, 20, 18, 0.66);
    border: 1px solid rgba(255, 255, 255, 0.14);
    backdrop-filter: blur(22px) saturate(145%);
    -webkit-backdrop-filter: blur(22px) saturate(145%);
    box-shadow: 0 22px 48px rgba(0, 0, 0, 0.50), inset 0 1px 0 rgba(255, 255, 255, 0.14);
    color: #F8F7F4;
  }
  body.theme-dark:not(.mission-active) .sim-telem-strip {
    color: rgba(235, 230, 220, 0.78);
  }
  body.theme-dark:not(.mission-active) .sim-src-badge {
    background: rgba(255, 255, 255, 0.08);
    border-color: rgba(255, 255, 255, 0.12);
    color: rgba(235, 230, 220, 0.76);
  }
  body.theme-dark:not(.mission-active) .sim-prog-rail {
    background: rgba(255, 255, 255, 0.14);
  }
  body.theme-dark:not(.mission-active) .sim-btn {
    background: rgba(255, 255, 255, 0.08);
    border-color: rgba(255, 255, 255, 0.14);
    color: #F8F7F4;
    box-shadow: none;
  }
  body.theme-dark:not(.mission-active) .sim-btn:hover:not(:disabled) {
    background: rgba(255, 255, 255, 0.16);
  }
  body.theme-dark:not(.mission-active) .sim-btn-start {
    background: linear-gradient(180deg, #F16A36 0%, #DF521E 100%);
    border-color: rgba(255, 196, 158, 0.36);
    color: #FFFFFF;
    box-shadow: 0 4px 16px rgba(241, 106, 54, 0.42);
  }
  body.theme-dark:not(.mission-active) .sim-btn-end {
    background: rgba(239, 68, 68, 0.18);
    border-color: rgba(239, 68, 68, 0.36);
    color: #FCA5A5;
  }
  body.theme-dark:not(.mission-active) .sim-btn-speed {
    color: #FF9562;
  }
  body.theme-dark:not(.mission-active) #sim-stat-time:hover {
    background: rgba(255, 255, 255, 0.12);
    color: #FF9562;
  }

  /* =========================================================================
     ATTACK MODE (3D/2D Map + Radio Horizon Lock + 0-100% Environment Sync)
     ========================================================================= */
  body.attack-active #home-panel-wrap,
  body.attack-active #home-sidebar,
  body.attack-active #home-resize-sidebar,
  body.attack-active #mission-sidebar,
  body.attack-active #mission-table-dock,
  body.attack-active #mp-panel-wrap,
  body.attack-active #mp-resize-sidebar,
  body.attack-active #mp-resize-table,
  body.attack-active #side-glass-dock,
  body.attack-active #dock-popover {
    display: none !important;
  }
  body.attack-active #pymaplibregl,
  body.attack-active #wind-canvas {
    width: 100vw !important;
    height: 100vh !important;
    right: 0 !important;
    border-radius: 0 !important;
  }
  #attack-sidebar {
    display: none;
    box-sizing: border-box;
    position: fixed;
    top: 78px;
    right: 16px;
    width: 340px;
    min-width: 280px;
    max-width: 640px;
    height: calc(100vh - 102px);
    min-height: 260px;
    max-height: calc(100vh - 94px);
    overflow: hidden;
    z-index: 9995;
    border-radius: 24px;
    padding: 0;
    flex-direction: column;
    gap: 0;
    user-select: none;
    font-family: 'Plus Jakarta Sans', -apple-system, BlinkMacSystemFont, 'Segoe UI', sans-serif;
    backdrop-filter: blur(28px) saturate(180%);
    -webkit-backdrop-filter: blur(28px) saturate(180%);
    transition: background 0.36s var(--ios-spring), border-color 0.36s var(--ios-spring), box-shadow 0.36s var(--ios-spring);
  }
  body.app-entered.attack-active #attack-sidebar {
    display: flex;
    animation: mpGlassPop 0.44s var(--ios-spring);
  }
  #mode-transition-veil {
    position: fixed;
    inset: 0;
    z-index: 9990;
    pointer-events: none;
    opacity: 0;
    transform: translateZ(0);
    backface-visibility: hidden;
    transition: opacity 0.58s var(--ios-spring);
    will-change: opacity;
  }
  #mode-transition-veil.active {
    opacity: 1;
    transition: opacity 0.28s cubic-bezier(0.37, 0, 0.63, 1);
  }
  body.theme-dark #mode-transition-veil {
    background: radial-gradient(circle at 50% 45%, rgba(16, 20, 28, 0.82) 0%, rgba(10, 13, 18, 0.92) 100%);
  }
  body.theme-light #mode-transition-veil {
    background: radial-gradient(circle at 50% 45%, rgba(238, 242, 245, 0.82) 0%, rgba(226, 232, 240, 0.92) 100%);
  }
  body.theme-dark #attack-sidebar {
    background: rgba(16, 18, 22, 0.72);
    border: 1px solid rgba(255, 255, 255, 0.16);
    backdrop-filter: blur(28px) saturate(135%);
    -webkit-backdrop-filter: blur(28px) saturate(135%);
    box-shadow: 0 26px 56px rgba(0, 0, 0, 0.52), inset 0 1px 0 rgba(255, 255, 255, 0.22);
    color: rgba(255, 255, 255, 0.92);
  }
  body.theme-light #attack-sidebar {
    background: rgba(255, 255, 255, 0.62);
    border: 1px solid rgba(255, 255, 255, 0.88);
    backdrop-filter: blur(28px) saturate(160%);
    -webkit-backdrop-filter: blur(28px) saturate(160%);
    box-shadow: 0 22px 48px rgba(15, 23, 42, 0.11), inset 0 1.5px 1px rgba(255, 255, 255, 0.96);
    color: #1F2937;
  }
  .atk-head {
    display: flex;
    align-items: center;
    justify-content: space-between;
    gap: 8px;
    padding: 14px 16px 12px;
    flex-shrink: 0;
    border-bottom: 1px solid rgba(15, 23, 42, 0.08);
  }
  body.theme-dark .atk-head {
    border-bottom-color: rgba(255, 255, 255, 0.10);
  }
  .atk-title-wrap {
    display: inline-flex;
    align-items: center;
    gap: 8px;
    font-size: 13.5px;
    font-weight: 700;
    letter-spacing: -0.01em;
  }
  .atk-dot {
    width: 8px;
    height: 8px;
    border-radius: 50%;
    background: #FF6B2B;
    box-shadow: 0 0 10px rgba(255, 107, 43, 0.72);
  }
  .atk-badge {
    font-size: 10.5px;
    font-weight: 700;
    padding: 3px 9px;
    border-radius: 9999px;
    background: rgba(255, 107, 43, 0.14);
    border: 1px solid rgba(255, 107, 43, 0.34);
    color: #FF6B2B;
    font-variant-numeric: tabular-nums;
  }
  .atk-card {
    border-radius: 18px;
    padding: 12px 13px;
    display: flex;
    flex-direction: column;
    gap: 8px;
    transition: background 0.32s var(--ios-spring), border-color 0.32s var(--ios-spring), box-shadow 0.32s var(--ios-spring);
  }
  body.theme-dark .atk-card {
    background: rgba(255, 255, 255, 0.048);
    border: 1px solid rgba(255, 255, 255, 0.11);
    box-shadow: 0 10px 26px rgba(0, 0, 0, 0.32), inset 0 1px 0 rgba(255, 255, 255, 0.10);
  }
  body.theme-light .atk-card {
    background: rgba(255, 255, 255, 0.54);
    border: 1px solid rgba(255, 255, 255, 0.88);
    box-shadow: 0 8px 22px rgba(15, 23, 42, 0.06), inset 0 1.5px 1px rgba(255, 255, 255, 0.94);
  }
  .atk-card-head {
    display: flex;
    align-items: center;
    justify-content: space-between;
    gap: 6px;
    margin-bottom: 2px;
    cursor: grab;
    touch-action: none;
    user-select: none;
  }
  .atk-card-head:active {
    cursor: grabbing;
  }
  .atk-card-head:hover .mp-drag-grip {
    color: var(--ft-orange);
  }
  .atk-card-title-wrap {
    display: inline-flex;
    align-items: center;
    gap: 5px;
  }
  .atk-card.atk-floating {
    position: fixed !important;
    z-index: 10050 !important;
    margin: 0 !important;
    pointer-events: none !important;
    border-color: rgba(255, 107, 43, 0.58) !important;
    box-shadow: 0 22px 48px rgba(0, 0, 0, 0.34), 0 6px 16px rgba(255, 107, 43, 0.16) !important;
    backdrop-filter: blur(16px) saturate(155%) !important;
    -webkit-backdrop-filter: blur(16px) saturate(155%) !important;
    transform: scale(1.025) rotate(0.4deg);
    transition: box-shadow 0.36s var(--ios-spring), border-color 0.34s var(--ios-spring), transform 0.38s var(--ios-spring), width 0.44s var(--ios-spring);
  }
  .atk-card.atk-settling {
    transition: left 0.46s var(--ios-spring), top 0.46s var(--ios-spring), width 0.46s var(--ios-spring), height 0.46s var(--ios-spring), transform 0.46s var(--ios-spring), box-shadow 0.42s var(--ios-spring) !important;
    transform: scale(1) rotate(0deg) !important;
  }
  .atk-card-placeholder {
    border-radius: 18px;
    border: 1.5px dashed rgba(255, 107, 43, 0.52);
    background: rgba(255, 107, 43, 0.08);
    box-sizing: border-box;
    flex-shrink: 0;
    transition: height 0.40s var(--ios-spring);
  }
  .atk-card.is-detached {
    position: fixed;
    z-index: 9996;
    margin: 0;
    max-height: calc(100vh - 88px);
    overflow-y: auto;
    overflow-x: hidden;
    font-family: 'Plus Jakarta Sans', -apple-system, BlinkMacSystemFont, 'Segoe UI', sans-serif;
    backdrop-filter: blur(28px) saturate(165%);
    -webkit-backdrop-filter: blur(28px) saturate(165%);
    transition: border-color 0.34s var(--ios-spring), box-shadow 0.34s var(--ios-spring);
    will-change: transform, left, top;
  }
  body.theme-dark .atk-card.is-detached {
    background: rgba(16, 18, 22, 0.72);
    border: 1px solid rgba(255, 255, 255, 0.14);
    box-shadow: 0 22px 54px rgba(0, 0, 0, 0.50), inset 0 1px 0 rgba(255, 255, 255, 0.14);
    color: rgba(255, 255, 255, 0.92);
  }
  body.theme-light .atk-card.is-detached {
    background: rgba(255, 255, 255, 0.78);
    border: 1px solid rgba(255, 255, 255, 0.94);
    box-shadow: 0 20px 48px rgba(15, 23, 42, 0.14), inset 0 1px 0 rgba(255, 255, 255, 0.98);
    color: #1F2937;
  }
  body:not(.attack-active) .atk-card.is-detached {
    display: none !important;
  }
  .atk-card.is-detached::-webkit-scrollbar {
    width: 5px;
    height: 5px;
  }
  .atk-card.is-detached::-webkit-scrollbar-track {
    background: transparent;
    margin: 10px 0;
  }
  .atk-card.is-detached::-webkit-scrollbar-thumb {
    background: rgba(148, 163, 184, 0.36);
    border-radius: 9999px;
  }
  .atk-card.is-detached::-webkit-scrollbar-thumb:hover {
    background: rgba(255, 107, 43, 0.72);
  }
  .atk-card.is-detached::-webkit-scrollbar-button {
    display: none;
    width: 0;
    height: 0;
  }
  body.theme-dark .atk-card.is-detached::-webkit-scrollbar-thumb {
    background: rgba(255, 255, 255, 0.22);
  }
  body.theme-light .atk-card.is-detached::-webkit-scrollbar-thumb {
    background: rgba(15, 23, 42, 0.18);
  }
  .atk-card.is-detached.atk-chart-card {
    display: flex;
    flex-direction: column;
  }
  .atk-card.is-detached.atk-chart-card .atk-chart-wrap {
    flex: 1;
    min-height: 160px;
    height: auto;
  }
  #atk-dock-dropzone {
    position: fixed;
    top: 78px;
    right: 16px;
    width: 340px;
    height: calc(100vh - 102px);
    border-radius: 24px;
    border: 1.5px dashed rgba(255, 107, 43, 0.62);
    background: rgba(255, 107, 43, 0.08);
    backdrop-filter: blur(12px);
    -webkit-backdrop-filter: blur(12px);
    box-shadow: 0 18px 46px rgba(255, 107, 43, 0.12), inset 0 0 28px rgba(255, 107, 43, 0.08);
    z-index: 9997;
    pointer-events: none;
    display: flex;
    align-items: center;
    justify-content: center;
    opacity: 0;
    transform: translateX(14px) scale(0.975);
    transition: opacity 0.38s var(--ios-spring), transform 0.44s var(--ios-spring);
  }
  #atk-dock-dropzone.visible {
    opacity: 1;
    transform: translateX(0) scale(1);
  }
  #atk-dock-dropzone span {
    font-size: 11px;
    font-weight: 700;
    letter-spacing: 0.04em;
    color: #FF6B2B;
    background: rgba(16, 18, 22, 0.72);
    border: 1px solid rgba(255, 107, 43, 0.35);
    padding: 6px 12px;
    border-radius: 999px;
  }
  body.theme-light #atk-dock-dropzone span {
    background: rgba(255, 255, 255, 0.88);
  }
  .atk-lbl {
    font-size: 11px;
    font-weight: 700;
    text-transform: uppercase;
    letter-spacing: 0.05em;
    color: var(--ft-ink);
  }
  body.theme-dark .atk-lbl {
    color: #F8F7F4;
  }
  .atk-kv {
    display: flex;
    align-items: center;
    justify-content: space-between;
    font-size: 11.5px;
    font-variant-numeric: tabular-nums;
    padding: 4px 0;
    border-bottom: 1px solid rgba(15, 23, 42, 0.06);
  }
  body.theme-dark .atk-kv {
    border-bottom-color: rgba(255, 255, 255, 0.06);
  }
  .atk-kv:last-child {
    border-bottom: none;
    padding-bottom: 0;
  }
  .atk-kv span:first-child {
    color: #64748B;
  }
  body.theme-dark .atk-kv span:first-child {
    color: rgba(235, 230, 220, 0.60);
  }
  .atk-kv strong {
    font-weight: 700;
  }
  .atk-resync-btn {
    appearance: none;
    height: 34px;
    border-radius: 12px;
    border: 1px solid rgba(255, 255, 255, 0.34);
    background: linear-gradient(180deg, #FF793F 0%, #FF6B2B 100%);
    box-shadow: 0 6px 18px rgba(255, 107, 43, 0.42), inset 0 1px 0 rgba(255, 255, 255, 0.32);
    color: #FFFFFF;
    font-family: inherit;
    font-size: 12px;
    font-weight: 600;
    cursor: pointer;
    transition: transform 0.24s var(--ios-spring), filter 0.24s ease, box-shadow 0.24s var(--ios-spring);
  }
  .atk-resync-btn:hover {
    filter: brightness(1.08);
    transform: translateY(-1px);
    box-shadow: 0 8px 22px rgba(255, 107, 43, 0.52), inset 0 1px 0 rgba(255, 255, 255, 0.42);
  }
  .atk-resync-btn:active {
    transform: scale(0.98);
  }
  .atk-btn-row {
    display: grid;
    grid-template-columns: 1fr auto;
    gap: 8px;
  }
  .atk-btn-place {
    appearance: none;
    height: 32px;
    border-radius: 11px;
    border: 1px solid rgba(15, 23, 42, 0.12);
    background: rgba(255, 255, 255, 0.56);
    color: inherit;
    font-family: inherit;
    font-size: 11.5px;
    font-weight: 600;
    cursor: pointer;
    transition: background 0.28s var(--ios-spring), border-color 0.28s var(--ios-spring), color 0.28s var(--ios-spring), transform 0.28s var(--ios-spring), box-shadow 0.28s var(--ios-spring);
  }
  body.theme-dark .atk-btn-place {
    border-color: rgba(255, 255, 255, 0.14);
    background: rgba(255, 255, 255, 0.06);
    color: rgba(255, 255, 255, 0.88);
  }
  .atk-btn-place:not(.active):hover {
    background: rgba(255, 255, 255, 0.88);
    border-color: rgba(15, 23, 42, 0.16);
    transform: translateY(-1px);
  }
  body.theme-dark .atk-btn-place:not(.active):hover {
    background: rgba(255, 255, 255, 0.14);
    border-color: rgba(255, 255, 255, 0.24);
    color: #FFFFFF;
  }
  .atk-btn-place.active,
  body.theme-dark .atk-btn-place.active,
  body.theme-light .atk-btn-place.active {
    border-color: rgba(255, 255, 255, 0.34) !important;
    background: linear-gradient(180deg, #FF793F 0%, #FF6B2B 100%) !important;
    box-shadow: 0 6px 18px rgba(255, 107, 43, 0.42), inset 0 1px 0 rgba(255, 255, 255, 0.32) !important;
    color: #FFFFFF !important;
  }
  .atk-btn-sec {
    appearance: none;
    height: 32px;
    padding: 0 12px;
    border-radius: 11px;
    border: 1px solid rgba(15, 23, 42, 0.10);
    background: rgba(255, 255, 255, 0.56);
    color: inherit;
    font-family: inherit;
    font-size: 11.5px;
    font-weight: 600;
    cursor: pointer;
    transition: background 0.28s var(--ios-spring), border-color 0.28s var(--ios-spring), color 0.28s var(--ios-spring), transform 0.28s var(--ios-spring);
  }
  body.theme-dark .atk-btn-sec {
    border-color: rgba(255, 255, 255, 0.12);
    background: rgba(255, 255, 255, 0.06);
    color: rgba(255, 255, 255, 0.88);
  }
  .atk-btn-sec:hover {
    background: rgba(255, 255, 255, 0.88);
    border-color: rgba(15, 23, 42, 0.16);
    transform: translateY(-1px);
  }
  body.theme-dark .atk-btn-sec:hover {
    background: rgba(255, 255, 255, 0.14);
    border-color: rgba(255, 255, 255, 0.24);
    color: #FFFFFF;
  }
  .atk-field {
    display: flex;
    flex-direction: column;
    gap: 4px;
  }
  .atk-field-grid {
    display: grid;
    grid-template-columns: 1fr 1fr;
    gap: 8px;
  }
  .atk-field label {
    font-size: 10.5px;
    font-weight: 600;
    color: #64748B;
  }
  body.theme-dark .atk-field label {
    color: rgba(235, 230, 220, 0.62);
  }
  .atk-select, .atk-input {
    width: 100%;
    box-sizing: border-box;
    height: 30px;
    border-radius: 9px;
    padding: 0 8px;
    font-family: inherit;
    font-size: 11.5px;
    font-weight: 600;
    outline: none;
    border: 1px solid rgba(15, 23, 42, 0.12);
    background: rgba(255, 255, 255, 0.72);
    color: #1F2937;
  }
  body.theme-dark .atk-select, body.theme-dark .atk-input {
    border-color: rgba(255, 255, 255, 0.14);
    background: rgba(255, 255, 255, 0.06);
    color: rgba(255, 255, 255, 0.94);
  }
  body.theme-dark .atk-select option {
    background: #16181E;
    color: #F3F4F6;
  }
  .atk-select:focus, .atk-input:focus {
    border-color: #FF6B2B;
    box-shadow: 0 0 0 2.5px rgba(255, 107, 43, 0.18);
  }
  select.atk-select.atk-select-native-hidden {
    position: absolute !important;
    opacity: 0 !important;
    pointer-events: none !important;
    width: 0 !important;
    height: 0 !important;
    margin: 0 !important;
    padding: 0 !important;
    border: 0 !important;
  }
  .atk-select-trigger {
    width: 100%;
    box-sizing: border-box;
    height: 30px;
    border-radius: 9px;
    padding: 0 10px;
    display: flex;
    align-items: center;
    justify-content: space-between;
    gap: 8px;
    font-family: inherit;
    font-size: 11.5px;
    font-weight: 600;
    cursor: pointer;
    outline: none;
    text-align: left;
    border: 1px solid rgba(15, 23, 42, 0.12);
    background: rgba(255, 255, 255, 0.72);
    color: #1F2937;
    transition: border-color 0.28s var(--ios-spring), background 0.28s var(--ios-spring), box-shadow 0.28s var(--ios-spring);
  }
  body.theme-dark .atk-select-trigger {
    border-color: rgba(255, 255, 255, 0.14);
    background: rgba(255, 255, 255, 0.06);
    color: rgba(255, 255, 255, 0.94);
  }
  .atk-select-trigger:hover {
    border-color: rgba(15, 23, 42, 0.22);
    background: rgba(255, 255, 255, 0.86);
  }
  body.theme-dark .atk-select-trigger:hover {
    border-color: rgba(255, 255, 255, 0.24);
    background: rgba(255, 255, 255, 0.10);
  }
  .atk-select-trigger.open,
  .atk-select-trigger:focus-visible {
    border-color: #FF6B2B;
    box-shadow: 0 0 0 2.5px rgba(255, 107, 43, 0.18);
  }
  .atk-select-label {
    overflow: hidden;
    text-overflow: ellipsis;
    white-space: nowrap;
    flex: 1;
    min-width: 0;
  }
  .atk-select-chev {
    width: 13px;
    height: 13px;
    flex-shrink: 0;
    opacity: 0.72;
    transition: transform 0.34s var(--ios-spring), opacity 0.24s ease;
  }
  .atk-select-trigger.open .atk-select-chev {
    transform: rotate(180deg);
    opacity: 1;
    color: #FF6B2B;
  }
  .atk-select-menu {
    position: fixed;
    z-index: 10080;
    box-sizing: border-box;
    padding: 5px;
    border-radius: 14px;
    max-height: 152px;
    overflow-y: auto;
    overflow-x: hidden;
    font-family: 'Plus Jakarta Sans', -apple-system, BlinkMacSystemFont, 'Segoe UI', sans-serif;
    backdrop-filter: blur(28px) saturate(180%);
    -webkit-backdrop-filter: blur(28px) saturate(180%);
    opacity: 0;
    pointer-events: none;
    transform: translateY(-6px) scale(0.97);
    transform-origin: top center;
    transition: opacity 0.22s var(--ios-spring), transform 0.32s var(--ios-spring);
  }
  .atk-select-menu.open-up {
    transform: translateY(6px) scale(0.97);
    transform-origin: bottom center;
  }
  .atk-select-menu.open {
    opacity: 1;
    pointer-events: auto;
    transform: translateY(0) scale(1);
  }
  body.theme-dark .atk-select-menu {
    background: rgba(16, 18, 22, 0.86);
    border: 1px solid rgba(255, 255, 255, 0.16);
    box-shadow: 0 24px 52px rgba(0, 0, 0, 0.58), inset 0 1px 0 rgba(255, 255, 255, 0.18);
    color: rgba(255, 255, 255, 0.92);
  }
  body.theme-light .atk-select-menu {
    background: rgba(255, 255, 255, 0.84);
    border: 1px solid rgba(255, 255, 255, 0.94);
    box-shadow: 0 20px 44px rgba(15, 23, 42, 0.16), inset 0 1.5px 1px rgba(255, 255, 255, 0.98);
    color: #1F2937;
  }
  .atk-select-menu::-webkit-scrollbar {
    width: 5px;
  }
  .atk-select-menu::-webkit-scrollbar-track {
    background: transparent;
    margin: 6px 0;
  }
  .atk-select-menu::-webkit-scrollbar-thumb {
    background: rgba(148, 163, 184, 0.36);
    border-radius: 9999px;
  }
  body.theme-dark .atk-select-menu::-webkit-scrollbar-thumb {
    background: rgba(255, 255, 255, 0.22);
  }
  .atk-select-option {
    width: 100%;
    box-sizing: border-box;
    border: none;
    background: transparent;
    color: inherit;
    font-family: inherit;
    font-size: 11.5px;
    font-weight: 600;
    padding: 7px 9px;
    border-radius: 10px;
    display: flex;
    align-items: center;
    justify-content: space-between;
    gap: 8px;
    cursor: pointer;
    text-align: left;
    transition: background 0.18s ease, color 0.18s ease, transform 0.18s var(--ios-spring);
  }
  body.theme-dark .atk-select-option:hover {
    background: rgba(255, 255, 255, 0.09);
  }
  body.theme-light .atk-select-option:hover {
    background: rgba(15, 23, 42, 0.06);
  }
  .atk-select-option.is-selected {
    background: linear-gradient(180deg, #FF793F 0%, #FF6B2B 100%) !important;
    border: 1px solid rgba(255, 255, 255, 0.34) !important;
    color: #FFFFFF !important;
    box-shadow: 0 6px 16px rgba(255, 107, 43, 0.36), inset 0 1px 0 rgba(255, 255, 255, 0.30);
  }
  body.theme-dark .atk-select-option.is-selected {
    color: #FFFFFF !important;
  }
  .atk-select-check {
    width: 13px;
    height: 13px;
    flex-shrink: 0;
    opacity: 0;
    transform: scale(0.7);
    transition: opacity 0.18s ease, transform 0.24s var(--ios-spring);
  }
  .atk-select-option.is-selected .atk-select-check {
    opacity: 1;
    transform: scale(1);
  }
  /* Collapsible Left-Side Jammer Catalog Panel */
  #attack-catalog-panel {
    display: none;
    position: fixed;
    top: 78px;
    left: 74px;
    width: 248px;
    max-height: calc(100vh - 102px);
    z-index: 9994;
    border-radius: 22px;
    padding: 0;
    flex-direction: column;
    overflow: hidden;
    user-select: none;
    font-family: 'Plus Jakarta Sans', -apple-system, BlinkMacSystemFont, 'Segoe UI', sans-serif;
    backdrop-filter: blur(28px) saturate(150%);
    -webkit-backdrop-filter: blur(28px) saturate(150%);
    transition: transform 0.42s var(--ios-spring), opacity 0.32s var(--ios-spring);
  }
  body.app-entered.attack-active #attack-catalog-panel {
    display: flex;
    animation: mpGlassPop 0.42s var(--ios-spring);
  }
  #attack-catalog-panel.collapsed {
    transform: translateX(calc(-100% - 90px));
    opacity: 0;
    pointer-events: none;
  }
  body.theme-dark #attack-catalog-panel {
    background: rgba(16, 18, 22, 0.72);
    border: 1px solid rgba(255, 255, 255, 0.15);
    box-shadow: 0 24px 52px rgba(0, 0, 0, 0.52), inset 0 1px 0 rgba(255, 255, 255, 0.20);
    color: rgba(255, 255, 255, 0.92);
  }
  body.theme-light #attack-catalog-panel {
    background: rgba(255, 255, 255, 0.64);
    border: 1px solid rgba(255, 255, 255, 0.88);
    box-shadow: 0 22px 48px rgba(15, 23, 42, 0.12), inset 0 1.5px 1px rgba(255, 255, 255, 0.96);
    color: #1F2937;
  }
  .atk-cat-head {
    display: flex;
    align-items: center;
    justify-content: space-between;
    padding: 13px 14px 10px;
    border-bottom: 1px solid rgba(15, 23, 42, 0.08);
    flex-shrink: 0;
  }
  body.theme-dark .atk-cat-head {
    border-bottom-color: rgba(255, 255, 255, 0.09);
  }
  .atk-cat-title {
    font-size: 11.5px;
    font-weight: 800;
    letter-spacing: 0.05em;
    text-transform: uppercase;
    color: var(--ft-ink);
  }
  body.theme-dark .atk-cat-title {
    color: #F8F7F4;
  }
  .atk-cat-sub {
    font-size: 9.5px;
    font-weight: 700;
    letter-spacing: 0.05em;
    text-transform: uppercase;
    color: #64748B;
    margin-top: 2px;
  }
  body.theme-dark .atk-cat-sub {
    color: rgba(235, 230, 220, 0.52);
  }
  .atk-cat-collapse-btn {
    width: 26px;
    height: 26px;
    border-radius: 50%;
    border: 1px solid rgba(15, 23, 42, 0.12);
    background: rgba(255, 255, 255, 0.6);
    color: #1F2937;
    display: inline-flex;
    align-items: center;
    justify-content: center;
    cursor: pointer;
    transition: transform 0.24s var(--ios-spring), background 0.24s ease;
  }
  body.theme-dark .atk-cat-collapse-btn {
    border-color: rgba(255, 255, 255, 0.14);
    background: rgba(255, 255, 255, 0.08);
    color: #F8F7F4;
  }
  .atk-cat-collapse-btn:hover {
    transform: scale(1.06);
  }
  .atk-cat-list {
    padding: 10px 11px 12px;
    display: flex;
    flex-direction: column;
    gap: 8px;
    overflow-y: auto;
    overflow-x: hidden;
  }
  .atk-cat-list::-webkit-scrollbar {
    width: 5px;
  }
  .atk-cat-list::-webkit-scrollbar-thumb {
    background: rgba(148, 163, 184, 0.34);
    border-radius: 9999px;
  }
  body.theme-dark .atk-cat-list::-webkit-scrollbar-thumb {
    background: rgba(255, 255, 255, 0.18);
  }
  .atk-cat-card {
    appearance: none;
    width: 100%;
    box-sizing: border-box;
    text-align: left;
    border-radius: 15px;
    padding: 10px 11px;
    cursor: pointer;
    font-family: inherit;
    display: flex;
    flex-direction: column;
    gap: 5px;
    position: relative;
    overflow: hidden;
    transition: background 0.28s var(--ios-spring), border-color 0.28s var(--ios-spring), box-shadow 0.28s var(--ios-spring), transform 0.28s var(--ios-spring);
  }
  body.theme-dark .atk-cat-card {
    background: rgba(255, 255, 255, 0.048);
    border: 1px solid rgba(255, 255, 255, 0.11);
    color: rgba(255, 255, 255, 0.92);
  }
  body.theme-light .atk-cat-card {
    background: rgba(255, 255, 255, 0.56);
    border: 1px solid rgba(15, 23, 42, 0.10);
    color: #1F2937;
  }
  .atk-cat-card:hover {
    transform: translateY(-1px);
    border-color: rgba(255, 107, 43, 0.48);
  }
  .atk-cat-card.active {
    border-color: #FF6B2B;
    background: rgba(255, 107, 43, 0.14);
    box-shadow: 0 8px 22px rgba(255, 107, 43, 0.22), inset 0 1px 0 rgba(255, 255, 255, 0.18);
  }
  .atk-cat-card-top {
    display: flex;
    align-items: center;
    justify-content: space-between;
    gap: 6px;
  }
  .atk-cat-name {
    font-size: 12px;
    font-weight: 700;
    line-height: 1.2;
  }
  .atk-cat-active-pill {
    font-size: 9px;
    font-weight: 800;
    letter-spacing: 0.05em;
    padding: 2px 7px;
    border-radius: 999px;
    text-transform: uppercase;
    opacity: 0;
    transform: scale(0.85);
    background: linear-gradient(180deg, #FF793F 0%, #FF6B2B 100%);
    border: 1px solid rgba(255, 255, 255, 0.34);
    color: #FFFFFF;
    box-shadow: 0 4px 12px rgba(255, 107, 43, 0.40), inset 0 1px 0 rgba(255, 255, 255, 0.30);
    transition: opacity 0.24s ease, transform 0.28s var(--ios-spring);
  }
  .atk-cat-card.active .atk-cat-active-pill {
    opacity: 1;
    transform: scale(1);
  }
  .atk-cat-spec {
    font-size: 10px;
    font-weight: 600;
    color: #64748B;
    font-variant-numeric: tabular-nums;
  }
  body.theme-dark .atk-cat-spec {
    color: rgba(235, 230, 220, 0.62);
  }
  .atk-cat-art {
    display: flex;
    justify-content: flex-end;
    align-items: center;
    height: 36px;
    opacity: 0.85;
  }
  .atk-cat-art svg {
    height: 34px;
    width: auto;
  }
  .atk-cat-custom-btn {
    appearance: none;
    width: 100%;
    box-sizing: border-box;
    border-radius: 12px;
    padding: 8px 10px;
    font-family: inherit;
    font-size: 11px;
    font-weight: 700;
    cursor: pointer;
    border: 1px dashed rgba(148, 163, 184, 0.42);
    background: transparent;
    color: inherit;
    text-align: center;
    transition: border-color 0.24s ease, background 0.24s ease, color 0.24s ease;
  }
  .atk-cat-custom-btn:hover {
    border-color: #FF6B2B;
    background: rgba(255, 107, 43, 0.08);
  }
  .atk-cat-custom-btn.active {
    border-style: solid;
    border-color: rgba(255, 255, 255, 0.34);
    background: linear-gradient(180deg, #FF793F 0%, #FF6B2B 100%);
    color: #FFFFFF;
    box-shadow: 0 6px 16px rgba(255, 107, 43, 0.38), inset 0 1px 0 rgba(255, 255, 255, 0.30);
  }
  #attack-catalog-reopen {
    display: none;
    position: fixed;
    top: 84px;
    left: 74px;
    z-index: 9993;
    height: 34px;
    padding: 0 12px;
    border-radius: 999px;
    font-family: 'Plus Jakarta Sans', -apple-system, BlinkMacSystemFont, 'Segoe UI', sans-serif;
    font-size: 11px;
    font-weight: 700;
    cursor: pointer;
    align-items: center;
    gap: 6px;
    backdrop-filter: blur(22px) saturate(160%);
    -webkit-backdrop-filter: blur(22px) saturate(160%);
    transition: transform 0.28s var(--ios-spring), opacity 0.24s ease;
  }
  body.app-entered.attack-active #attack-catalog-reopen.visible {
    display: inline-flex;
  }
  body.theme-dark #attack-catalog-reopen {
    background: rgba(16, 18, 22, 0.76);
    border: 1px solid rgba(255, 255, 255, 0.16);
    color: #F8F7F4;
    box-shadow: 0 12px 28px rgba(0, 0, 0, 0.45);
  }
  body.theme-light #attack-catalog-reopen {
    background: rgba(255, 255, 255, 0.74);
    border: 1px solid rgba(255, 255, 255, 0.92);
    color: #1F2937;
    box-shadow: 0 10px 26px rgba(15, 23, 42, 0.12);
  }
  /* Floating Glass Aiming HUD next to Playback Bar */
  #attack-aim-hud {
    display: none;
    position: fixed;
    bottom: 24px;
    left: calc(50% + 210px);
    z-index: 9996;
    border-radius: 18px;
    padding: 8px 12px;
    align-items: center;
    gap: 10px;
    font-family: 'Plus Jakarta Sans', -apple-system, BlinkMacSystemFont, 'Segoe UI', sans-serif;
    font-variant-numeric: tabular-nums;
    user-select: none;
    backdrop-filter: blur(24px) saturate(175%);
    -webkit-backdrop-filter: blur(24px) saturate(175%);
    transition: opacity 0.28s var(--ios-spring), transform 0.34s var(--ios-spring);
  }
  body.app-entered.attack-active.attack-jammer-placed #attack-aim-hud {
    display: flex;
    animation: simBarRise 0.48s var(--ios-spring);
  }
  body.theme-dark #attack-aim-hud {
    background: rgba(16, 18, 22, 0.76);
    border: 1px solid rgba(255, 255, 255, 0.16);
    box-shadow: 0 18px 40px rgba(0, 0, 0, 0.48), inset 0 1px 0 rgba(255, 255, 255, 0.18);
    color: #F8F7F4;
  }
  body.theme-light #attack-aim-hud {
    background: rgba(255, 255, 255, 0.74);
    border: 1px solid rgba(255, 255, 255, 0.92);
    box-shadow: 0 16px 36px rgba(15, 23, 42, 0.14), inset 0 1px 0 rgba(255, 255, 255, 0.96);
    color: #1F2937;
  }
  .atk-aim-keys {
    display: grid;
    grid-template-columns: repeat(3, 18px);
    grid-template-rows: repeat(2, 16px);
    gap: 2px;
  }
  .atk-aim-key {
    width: 18px;
    height: 16px;
    border-radius: 5px;
    font-size: 9px;
    font-weight: 800;
    display: inline-flex;
    align-items: center;
    justify-content: center;
    background: rgba(148, 163, 184, 0.18);
    border: 1px solid rgba(148, 163, 184, 0.25);
    transition: background 0.12s ease, color 0.12s ease, transform 0.12s ease;
  }
  .atk-aim-key.up { grid-column: 2; grid-row: 1; }
  .atk-aim-key.left { grid-column: 1; grid-row: 2; }
  .atk-aim-key.down { grid-column: 2; grid-row: 2; }
  .atk-aim-key.right { grid-column: 3; grid-row: 2; }
  .atk-aim-key.pressed {
    background: linear-gradient(180deg, #FF793F 0%, #FF6B2B 100%);
    border-color: rgba(255, 255, 255, 0.4);
    color: #FFFFFF;
    transform: scale(0.94);
  }
  .atk-aim-metrics {
    display: flex;
    align-items: center;
    gap: 9px;
    font-size: 10.5px;
    font-weight: 700;
  }
  .atk-aim-metrics span {
    color: #64748B;
    font-weight: 600;
    margin-right: 3px;
  }
  body.theme-dark .atk-aim-metrics span {
    color: rgba(235, 230, 220, 0.56);
  }
  .atk-aim-status {
    font-size: 9.5px;
    font-weight: 800;
    letter-spacing: 0.04em;
    padding: 4px 9px;
    border-radius: 999px;
    text-transform: uppercase;
  }
  .atk-aim-status.in-beam {
    background: linear-gradient(180deg, #FF793F 0%, #FF6B2B 100%);
    border: 1px solid rgba(255, 255, 255, 0.34);
    color: #FFFFFF;
    box-shadow: 0 4px 12px rgba(255, 107, 43, 0.38);
  }
  .atk-aim-status.off-beam {
    background: rgba(148, 163, 184, 0.16);
    border: 1px solid rgba(148, 163, 184, 0.28);
    color: #94A3B8;
  }
  #attack-sidebar .chip-btn {
    transition: background 0.28s var(--ios-spring), border-color 0.28s var(--ios-spring), color 0.28s var(--ios-spring), transform 0.28s var(--ios-spring), box-shadow 0.28s var(--ios-spring);
  }
  body.theme-dark #attack-sidebar .chip-btn:not(.active):hover {
    background: rgba(255, 255, 255, 0.14);
    border-color: rgba(255, 255, 255, 0.24);
    color: #FFFFFF;
    transform: translateY(-1px);
  }
  body.theme-light #attack-sidebar .chip-btn:not(.active):hover {
    background: rgba(255, 255, 255, 0.88);
    border-color: rgba(15, 23, 42, 0.16);
    transform: translateY(-1px);
  }
  #attack-sidebar .chip-btn.active {
    background: linear-gradient(180deg, #FF793F 0%, #FF6B2B 100%) !important;
    border: 1px solid rgba(255, 255, 255, 0.34) !important;
    box-shadow: 0 6px 18px rgba(255, 107, 43, 0.42), inset 0 1px 0 rgba(255, 255, 255, 0.32) !important;
    color: #FFFFFF !important;
  }
  .atk-toggle-row {
    display: flex;
    align-items: center;
    justify-content: space-between;
    font-size: 11.5px;
    font-weight: 600;
  }
  .atk-tabs {
    display: grid;
    grid-template-columns: repeat(3, 1fr);
    gap: 4px;
    margin: 10px 14px 0;
    padding: 4px;
    border-radius: 13px;
    background: rgba(15, 23, 42, 0.06);
    border: 1px solid rgba(15, 23, 42, 0.08);
    flex-shrink: 0;
  }
  body.theme-dark .atk-tabs {
    background: rgba(255, 255, 255, 0.05);
    border-color: rgba(255, 255, 255, 0.10);
  }
  .atk-tab-btn {
    appearance: none;
    height: 28px;
    padding: 0 4px;
    border-radius: 9px;
    border: none;
    background: transparent;
    color: #64748B;
    font-family: inherit;
    font-size: 10.5px;
    font-weight: 700;
    white-space: nowrap;
    cursor: pointer;
    transition: background 0.28s var(--ios-spring), color 0.28s var(--ios-spring), box-shadow 0.28s var(--ios-spring), transform 0.28s var(--ios-spring);
  }
  body.theme-dark .atk-tab-btn {
    color: rgba(235, 230, 220, 0.62);
  }
  .atk-tab-btn:hover:not(.active) {
    background: rgba(255, 255, 255, 0.72);
    color: #1F2937;
    transform: translateY(-0.5px);
  }
  body.theme-dark .atk-tab-btn:hover:not(.active) {
    background: rgba(255, 255, 255, 0.14);
    color: #FFFFFF;
    transform: translateY(-0.5px);
  }
  .atk-tab-btn.active,
  body.theme-dark .atk-tab-btn.active,
  body.theme-light .atk-tab-btn.active {
    background: linear-gradient(180deg, #FF793F 0%, #FF6B2B 100%) !important;
    border: 1px solid rgba(255, 255, 255, 0.34) !important;
    box-shadow: 0 6px 18px rgba(255, 107, 43, 0.42), inset 0 1px 0 rgba(255, 255, 255, 0.32) !important;
    color: #FFFFFF !important;
  }
  .atk-tab-pane {
    display: none;
    flex-direction: column;
    gap: 10px;
  }
  .atk-tab-pane.active {
    display: flex;
    animation: mpGlassPop 0.36s var(--ios-spring);
  }
  .atk-scroll {
    flex: 1;
    min-height: 0;
    overflow-y: auto;
    overflow-x: hidden;
    display: flex;
    flex-direction: column;
    gap: 11px;
    padding: 12px 14px 14px;
  }
  .atk-scroll::-webkit-scrollbar {
    width: 6px;
  }
  .atk-scroll::-webkit-scrollbar-track {
    background: transparent;
  }
  .atk-scroll::-webkit-scrollbar-thumb {
    background: rgba(15, 23, 42, 0.18);
    border-radius: 9999px;
  }
  body.theme-dark .atk-scroll::-webkit-scrollbar-thumb {
    background: rgba(255, 255, 255, 0.18);
  }
  .atk-lock-head {
    display: flex;
    align-items: center;
    justify-content: space-between;
    gap: 8px;
  }
  .atk-lock-overall {
    font-size: 10.5px;
    font-weight: 700;
    padding: 2px 8px;
    border-radius: 9999px;
    background: rgba(100, 116, 139, 0.16);
    color: #64748B;
  }
  .atk-lock-overall.locked {
    background: rgba(16, 185, 129, 0.16);
    color: #10B981;
  }
  .atk-lock-overall.degraded {
    background: rgba(245, 158, 11, 0.16);
    color: #F59E0B;
  }
  .atk-lock-overall.lost {
    background: rgba(239, 68, 68, 0.18);
    color: #EF4444;
  }
  .atk-lock-grid {
    display: grid;
    grid-template-columns: repeat(3, 1fr);
    gap: 6px;
  }
  .atk-lock-pill {
    display: flex;
    align-items: center;
    justify-content: space-between;
    padding: 6px 8px;
    border-radius: 10px;
    font-size: 10.5px;
    font-weight: 700;
    background: rgba(15, 23, 42, 0.05);
    border: 1px solid rgba(15, 23, 42, 0.08);
  }
  body.theme-dark .atk-lock-pill {
    background: rgba(255, 255, 255, 0.05);
    border-color: rgba(255, 255, 255, 0.10);
  }
  .atk-lock-pill.on {
    border-color: rgba(16, 185, 129, 0.42);
    color: #10B981;
  }
  .atk-lock-pill.off {
    border-color: rgba(239, 68, 68, 0.40);
    color: #EF4444;
  }
  .atk-chart-wrap {
    width: 100%;
    height: 184px;
    position: relative;
  }
  #attack-prop-chart {
    width: 100%;
    height: 100%;
    display: block;
    border-radius: 10px;
  }
  .atk-chart-legend {
    display: flex;
    flex-wrap: wrap;
    gap: 6px 10px;
    font-size: 9.5px;
    font-weight: 600;
    color: #64748B;
  }
  body.theme-dark .atk-chart-legend {
    color: rgba(235, 230, 220, 0.72);
  }
  .atk-leg-item {
    display: inline-flex;
    align-items: center;
    gap: 4px;
  }
  .atk-leg-swatch {
    width: 10px;
    height: 2.5px;
    border-radius: 2px;
  }
  .atk-prop-table {
    width: 100%;
    border-collapse: collapse;
    font-size: 10.5px;
    font-variant-numeric: tabular-nums;
  }
  .atk-prop-table th {
    text-align: left;
    font-size: 9.5px;
    font-weight: 700;
    text-transform: uppercase;
    letter-spacing: 0.04em;
    color: #64748B;
    padding: 0 4px 5px;
    border-bottom: 1px solid rgba(15, 23, 42, 0.08);
  }
  body.theme-dark .atk-prop-table th {
    color: rgba(235, 230, 220, 0.56);
    border-bottom-color: rgba(255, 255, 255, 0.10);
  }
  .atk-prop-table th:not(:first-child),
  .atk-prop-table td:not(:first-child) {
    text-align: right;
  }
  .atk-prop-table td {
    padding: 4px 4px;
    border-bottom: 1px solid rgba(15, 23, 42, 0.05);
  }
  body.theme-dark .atk-prop-table td {
    border-bottom-color: rgba(255, 255, 255, 0.06);
  }
  .atk-prop-table tr.active-model {
    background: rgba(255, 107, 43, 0.14);
    color: #FF6B2B;
    font-weight: 700;
  }
  /* Long 0-100% Environment Sync Progress Bar */
  #attack-sync-bar {
    position: fixed;
    left: 50%;
    bottom: 24px;
    transform: translate(-50%, 18px) scale(0.96);
    width: min(560px, calc(100vw - 48px));
    z-index: 9998;
    border-radius: 20px;
    padding: 12px 16px;
    display: flex;
    flex-direction: column;
    gap: 8px;
    pointer-events: none;
    opacity: 0;
    font-family: 'Plus Jakarta Sans', -apple-system, BlinkMacSystemFont, 'Segoe UI', sans-serif;
    backdrop-filter: blur(28px) saturate(180%);
    -webkit-backdrop-filter: blur(28px) saturate(180%);
    transition: opacity 0.56s var(--ios-spring), transform 0.64s var(--ios-spring);
  }
  #attack-sync-bar.visible {
    opacity: 1;
    transform: translate(-50%, 0) scale(1);
    transition-delay: 0.06s;
  }
  body.theme-dark #attack-sync-bar {
    background: rgba(16, 18, 22, 0.78);
    border: 1px solid rgba(255, 255, 255, 0.16);
    box-shadow: 0 20px 46px rgba(0, 0, 0, 0.50), inset 0 1px 0 rgba(255, 255, 255, 0.18);
    color: rgba(255, 255, 255, 0.92);
  }
  body.theme-light #attack-sync-bar {
    background: rgba(255, 255, 255, 0.78);
    border: 1px solid rgba(255, 255, 255, 0.90);
    box-shadow: 0 18px 42px rgba(15, 23, 42, 0.14), inset 0 1.5px 1px rgba(255, 255, 255, 0.96);
    color: #1F2937;
  }
  .atk-sync-top {
    display: flex;
    align-items: center;
    justify-content: space-between;
    gap: 12px;
    font-size: 12px;
    font-weight: 600;
  }
  #attack-sync-pct {
    font-variant-numeric: tabular-nums;
    font-weight: 700;
    color: #FF6B2B;
  }
  .atk-sync-track {
    width: 100%;
    height: 8px;
    border-radius: 9999px;
    overflow: hidden;
    background: rgba(148, 163, 184, 0.22);
  }
  #attack-sync-fill {
    width: 0%;
    height: 100%;
    border-radius: 9999px;
    background: linear-gradient(90deg, #FF6B2B 0%, #FF9559 100%);
    box-shadow: 0 0 12px rgba(255, 107, 43, 0.55);
    transition: width 0.45s var(--ios-spring);
  }

  /* =========================================================================
     UNIFIED APPLE iOS LIQUID GLASS SPATIAL UI (DARK & LIGHT MIRROR TWINS)
     Matches Gemini_Generated_Image_Dark.jpeg & Gemini_Generated_Image_Light.jpeg
     Strictly scoped to Home 3D (:not(.mission-active)); Mission untouched!
     ========================================================================= */
  /* 1) Unified Full-Width Floating Top Capsule Bar (#home-topbar) */
  /* Home uses the same minimalist top-center Home | Mission navbar (#center-mode-pill) as Mission */

  /* 2) Full-Bleed 3D Earth Globe Behind Floating Studio Panel in BOTH Dark & Light Mode */
  body.app-entered.home-panel-docked:not(.mission-active) #pymaplibregl,
  body.app-entered.home-panel-docked:not(.mission-active) #wind-canvas {
    width: 100vw !important;
    right: 0 !important;
    border-radius: 0 !important;
  }
  body.app-entered.home-panel-docked:not(.mission-active) #sim-control-bar {
    left: 50% !important;
  }
  body:not(.mission-active) .gnss-slot-meter {
    display: block;
  }

  /* 3) Slim Floating Vertical Capsule Left Dock in Home (Dark/Light) & Mission (Light-Only) */
  #side-glass-dock {
    left: 16px;
    width: 56px;
    height: auto;
    padding: 7px;
    gap: 8px;
    border-radius: 9999px;
    pointer-events: auto;
    backdrop-filter: blur(28px) saturate(170%);
    -webkit-backdrop-filter: blur(28px) saturate(170%);
  }
  #side-dock-glass,
  #side-dock-rim {
    display: none;
  }
  body.theme-dark #side-glass-dock {
    background: rgba(16, 18, 22, 0.68);
    border: 1px solid rgba(255, 255, 255, 0.16);
    box-shadow: 0 20px 46px rgba(0, 0, 0, 0.48), inset 0 1px 0 rgba(255, 255, 255, 0.22);
  }
  body.theme-light #side-glass-dock {
    background: rgba(255, 255, 255, 0.62);
    border: 1px solid rgba(255, 255, 255, 0.86);
    box-shadow: 0 16px 36px rgba(15, 23, 42, 0.10), inset 0 1.5px 1px rgba(255, 255, 255, 0.96);
  }
  .dock-btn {
    width: 42px;
    height: 42px;
    box-shadow: none;
  }
  body.theme-light .dock-btn {
    background: rgba(255, 255, 255, 0.45);
    border: 1px solid rgba(15, 23, 42, 0.06);
    color: #334155;
  }
  body.theme-light .dock-btn:hover {
    background: rgba(255, 107, 43, 0.12);
    border-color: rgba(255, 107, 43, 0.34);
    color: #FF6B2B;
  }
  .dock-btn.open {
    background: linear-gradient(180deg, #FF793F 0%, #FF6B2B 100%) !important;
    border-color: rgba(255, 255, 255, 0.36) !important;
    color: #FFFFFF !important;
    box-shadow: 0 6px 18px rgba(255, 107, 43, 0.46) !important;
  }

  /* 4) Left Floating Glass Popover Card (#dock-popover) */
  #dock-popover {
    left: 84px;
    border-radius: 22px;
    backdrop-filter: blur(28px) saturate(140%);
    -webkit-backdrop-filter: blur(28px) saturate(140%);
  }
  body.theme-dark #dock-popover {
    background: rgba(16, 18, 22, 0.72);
    border: 1px solid rgba(255, 255, 255, 0.16);
  }
  body.theme-light #dock-popover {
    background: rgba(255, 255, 255, 0.68);
    border: 1px solid rgba(255, 255, 255, 0.88);
    box-shadow: 0 20px 44px rgba(15, 23, 42, 0.12), inset 0 1.5px 1px rgba(255, 255, 255, 0.96);
    color: #1F2937;
  }
  [data-theme].chip-btn.active,
  body.mission-active .chip-btn.active,
  body:not(.mission-active) .chip-btn.active {
    background: linear-gradient(180deg, #FF793F 0%, #FF6B2B 100%) !important;
    border: 1px solid rgba(255, 255, 255, 0.34) !important;
    color: #FFFFFF !important;
    box-shadow: 0 6px 18px rgba(255, 107, 43, 0.42), inset 0 1px 0 rgba(255, 255, 255, 0.32) !important;
  }
  .ios-switch.on {
    background: linear-gradient(180deg, #FF793F 0%, #FF6B2B 100%) !important;
    box-shadow: 0 6px 18px rgba(255, 107, 43, 0.42), inset 0 1px 0 rgba(255, 255, 255, 0.32) !important;
  }

  /* 5) Floating Right Bento Glass Studio Panel (#home-sidebar) — BOTH Dark & Light Mode */
  body:not(.mission-active) #home-sidebar:not(.floating) {
    top: 78px !important;
    right: 16px !important;
    bottom: 16px !important;
    width: calc(var(--home-side-w) - 24px);
    border-radius: 24px;
  }
  body:not(.mission-active) #home-resize-sidebar {
    top: 78px;
    bottom: 16px;
    right: calc(var(--home-side-w) - 4px);
  }
  body.theme-dark:not(.mission-active) #home-sidebar {
    background: rgba(16, 18, 22, 0.58);
    border: 1px solid rgba(255, 255, 255, 0.16);
    backdrop-filter: blur(28px) saturate(160%);
    -webkit-backdrop-filter: blur(28px) saturate(160%);
    box-shadow: 0 26px 56px rgba(0, 0, 0, 0.52), inset 0 1px 0 rgba(255, 255, 255, 0.22);
  }
  body.theme-light:not(.mission-active) #home-sidebar {
    background: rgba(255, 255, 255, 0.58);
    border: 1px solid rgba(255, 255, 255, 0.88);
    backdrop-filter: blur(28px) saturate(180%);
    -webkit-backdrop-filter: blur(28px) saturate(180%);
    box-shadow: 0 22px 48px rgba(15, 23, 42, 0.11), inset 0 1.5px 1px rgba(255, 255, 255, 0.96);
    color: #1F2937;
  }
  body.theme-light:not(.mission-active) .home-side-header {
    background: rgba(255, 255, 255, 0.36);
    border-bottom-color: rgba(15, 23, 42, 0.07);
  }
  body.theme-light:not(.mission-active) .home-card {
    background: rgba(255, 255, 255, 0.52);
    border: 1px solid rgba(255, 255, 255, 0.86);
    border-radius: 18px;
    box-shadow: 0 8px 22px rgba(15, 23, 42, 0.06), inset 0 1px 0 rgba(255, 255, 255, 0.94);
  }
  body.theme-light:not(.mission-active) .home-card.is-detached {
    background: rgba(255, 255, 255, 0.78);
    border: 1px solid rgba(255, 255, 255, 0.94);
    box-shadow: 0 20px 48px rgba(15, 23, 42, 0.14), inset 0 1px 0 rgba(255, 255, 255, 0.98);
  }
  body.theme-light:not(.mission-active) .gnss-dop-box,
  body.theme-light:not(.mission-active) .gnss-const-pill {
    background: rgba(255, 255, 255, 0.68);
    border-color: rgba(15, 23, 42, 0.08);
    color: #1F2937;
  }
  body.theme-light:not(.mission-active) .gnss-fix-badge:not(.nofix) {
    background: linear-gradient(180deg, #FF793F 0%, #FF6B2B 100%);
    border-color: rgba(255, 255, 255, 0.34);
    color: #FFFFFF;
    box-shadow: 0 4px 12px rgba(255, 107, 43, 0.36), inset 0 1px 0 rgba(255, 255, 255, 0.30);
  }
  body.theme-light:not(.mission-active) .ekf-status-chip {
    background: rgba(255, 107, 43, 0.14);
    border-color: rgba(255, 107, 43, 0.36);
    color: #FF6B2B;
  }
  body.theme-light:not(.mission-active) #gnss-skyplot {
    background: rgba(248, 250, 252, 0.78);
    border-color: rgba(15, 23, 42, 0.10);
    box-shadow: inset 0 2px 6px rgba(15, 23, 42, 0.06);
  }
  body.theme-light:not(.mission-active) .gnss-slot-meter {
    border-top-color: rgba(15, 23, 42, 0.08);
  }
  body.theme-light:not(.mission-active) .gnss-slot-head {
    color: #64748B;
  }
  body.theme-light:not(.mission-active) .gnss-slot-head strong {
    color: #1F2937;
  }
  body.theme-light:not(.mission-active) .gnss-slot-seg {
    background: rgba(15, 23, 42, 0.08);
    border-color: rgba(15, 23, 42, 0.06);
  }
  body:not(.mission-active) .gnss-slot-seg > span {
    background: linear-gradient(90deg, #FF6B2B 0%, #FF8C52 100%);
  }

  /* 6) Bottom Playback HUD & Panel Switcher in Luminous Light & Smoked Dark Glass */
  body.theme-light:not(.mission-active) #sim-control-bar,
  body.theme-light:not(.mission-active) #home-panel-btn,
  body.theme-light:not(.mission-active) #home-panel-menu {
    background: rgba(255, 255, 255, 0.66);
    border: 1px solid rgba(255, 255, 255, 0.88);
    backdrop-filter: blur(28px) saturate(180%);
    -webkit-backdrop-filter: blur(28px) saturate(180%);
    box-shadow: 0 18px 42px rgba(15, 23, 42, 0.11), inset 0 1.5px 1px rgba(255, 255, 255, 0.96);
    color: #1F2937;
  }
  body:not(.mission-active) .sim-btn-start {
    background: linear-gradient(180deg, #FF793F 0%, #FF6B2B 100%);
    box-shadow: 0 6px 18px rgba(255, 107, 43, 0.42);
  }
  body:not(.mission-active) #sim-prog-fill {
    background: linear-gradient(90deg, #FF6B2B 0%, #FF9A66 100%);
  }
  body:not(.mission-active) #sim-prog-thumb {
    border-color: #FF6B2B;
  }
  body.theme-dark:not(.mission-active) #home-topbar #home-notif-dot,
  body.theme-light:not(.mission-active) #home-topbar #home-notif-dot {
    background: #FF6B2B;
    box-shadow: 0 0 8px rgba(255, 107, 43, 0.72);
  }

  /* Left-edge drag-to-resize handle (1:1 match with #mp-resize-sidebar!) */
  #home-resize-sidebar {
    display: none;
    position: fixed;
    top: 0;
    bottom: 0;
    right: calc(var(--home-side-w) - 4px);
    width: 8px;
    z-index: 9997;
    cursor: ew-resize;
    touch-action: none;
  }
  body.app-entered.home-panel-docked:not(.mission-active) #home-resize-sidebar {
    display: block;
  }
  #home-resize-sidebar::before {
    content: "";
    position: absolute;
    top: 0;
    bottom: 0;
    left: 3px;
    width: 2px;
    background: transparent;
    transition: background 0.14s ease;
  }
  #home-resize-sidebar:hover::before,
  #home-resize-sidebar.active::before {
    background: transparent;
  }
  #home-resize-sidebar::after {
    display: none;
  }

  /* Flexible Home Panel (1:1 BRANJA Organic Orange-Cream-White Mesh + Liquid Glass Cards) */
  #home-sidebar {
    display: none;
    box-sizing: border-box;
    position: fixed;
    top: 8px;
    right: 8px;
    bottom: 8px;
    width: calc(var(--home-side-w) - 16px);
    z-index: 9995;
    border-radius: 22px;
    background:
      radial-gradient(ellipse 98% 46% at 96% 6%, rgba(241, 106, 54, 0.30) 0%, rgba(255, 174, 118, 0.16) 44%, rgba(255, 248, 238, 0) 76%),
      radial-gradient(ellipse 88% 44% at 4% 48%, rgba(255, 206, 156, 0.34) 0%, rgba(255, 240, 220, 0.14) 52%, rgba(255, 255, 255, 0) 80%),
      radial-gradient(ellipse 92% 40% at 92% 94%, rgba(232, 93, 42, 0.24) 0%, rgba(253, 194, 142, 0.14) 48%, rgba(255, 255, 255, 0) 78%),
      linear-gradient(175deg, #FFFDFB 0%, #FAF3E8 52%, #FDF8F1 100%);
    border: 1px solid rgba(255, 255, 255, 0.88);
    box-shadow: 0 10px 30px rgba(28, 20, 14, 0.12), inset 0 1px 0 rgba(255, 255, 255, 0.94);
    color: var(--ft-ink);
    font-family: 'Plus Jakarta Sans', 'Segoe UI', system-ui, sans-serif;
    flex-direction: column;
    overflow: hidden;
    user-select: none;
  }
  body.app-entered.home-panel-open:not(.mission-active) #home-sidebar {
    display: flex;
    animation: mpGlassPop 0.46s var(--ios-spring);
  }
  #home-sidebar.floating {
    bottom: auto;
    right: auto;
    box-shadow:
      0 24px 60px rgba(28, 20, 14, 0.24),
      0 6px 18px rgba(28, 20, 14, 0.10),
      inset 0 1px 0 rgba(255, 255, 255, 0.96);
  }
  .home-side-header {
    padding: 14px 16px 12px;
    background: rgba(255, 253, 250, 0.56);
    border-bottom: 1px solid rgba(255, 255, 255, 0.72);
    display: flex;
    align-items: center;
    justify-content: space-between;
    gap: 8px;
    cursor: grab;
    flex-shrink: 0;
  }
  .home-side-header:active {
    cursor: grabbing;
  }
  .home-side-brand {
    display: flex;
    align-items: center;
    gap: 8px;
    min-width: 0;
  }
  .home-side-title {
    font-size: 13.5px;
    font-weight: 700;
    letter-spacing: -0.015em;
    color: var(--ft-ink);
    white-space: nowrap;
  }
  .home-side-actions {
    display: flex;
    align-items: center;
    gap: 5px;
  }
  .home-hdr-btn {
    appearance: none;
    width: 26px;
    height: 26px;
    border-radius: 9px;
    border: 1px solid rgba(232, 93, 42, 0.16);
    background: rgba(255, 255, 255, 0.64);
    color: var(--ft-muted);
    display: inline-flex;
    align-items: center;
    justify-content: center;
    cursor: pointer;
    transition: background 0.15s ease, color 0.15s ease, transform 0.15s ease;
  }
  .home-hdr-btn:hover {
    background: rgba(255, 255, 255, 0.92);
    color: var(--ft-orange);
    transform: scale(1.06);
  }
  .home-hdr-btn svg {
    width: 13px;
    height: 13px;
    stroke: currentColor;
    fill: none;
    stroke-width: 2;
    stroke-linecap: round;
    stroke-linejoin: round;
  }
  #home-dock-btn {
    display: none;
  }
  #home-sidebar.floating #home-dock-btn {
    display: inline-flex;
  }
  .home-side-scroll {
    flex: 1;
    min-height: 0;
    overflow-y: auto;
    overflow-x: hidden;
    padding: 12px 14px;
    display: flex;
    flex-direction: column;
    gap: 11px;
  }
  .home-side-scroll::-webkit-scrollbar {
    width: 6px;
  }
  .home-side-scroll::-webkit-scrollbar-thumb {
    background: rgba(182, 152, 126, 0.42);
    border-radius: 9999px;
  }
  .home-card {
    display: none;
    background: linear-gradient(
      145deg,
      rgba(255, 255, 255, 0.76) 0%,
      rgba(255, 252, 248, 0.54) 56%,
      rgba(255, 255, 255, 0.66) 100%
    );
    border: 1px solid rgba(255, 255, 255, 0.86);
    border-radius: 16px;
    padding: 12px 13px;
    box-shadow:
      0 8px 24px rgba(186, 108, 62, 0.08),
      0 2px 6px rgba(28, 22, 18, 0.04),
      inset 0 1.5px 1px rgba(255, 255, 255, 0.94),
      inset 1px 0 1px rgba(255, 255, 255, 0.55);
    contain: layout style;
    transition: border-color 0.16s ease, box-shadow 0.16s ease, transform 0.16s ease;
  }
  .home-card.active {
    display: block;
  }
  .home-card.is-dragging {
    opacity: 0.55;
    transform: scale(0.98);
  }
  .home-card.drag-over-before {
    box-shadow: 0 -3px 0 0 var(--ft-orange), 0 8px 24px rgba(186, 108, 62, 0.10);
  }
  .home-card.drag-over-after {
    box-shadow: 0 3px 0 0 var(--ft-orange), 0 8px 24px rgba(186, 108, 62, 0.10);
  }
  .home-card-head {
    display: flex;
    align-items: center;
    justify-content: space-between;
    gap: 6px;
    margin-bottom: 9px;
    cursor: grab;
    touch-action: none;
    user-select: none;
  }
  .home-card-head:active {
    cursor: grabbing;
  }
  .home-card-head:hover .mp-drag-grip {
    color: var(--ft-orange);
  }
  .home-card-title-wrap {
    display: inline-flex;
    align-items: center;
    gap: 5px;
  }
  .home-card-title {
    font-size: 11px;
    font-weight: 700;
    letter-spacing: 0.05em;
    text-transform: uppercase;
    color: var(--ft-ink);
  }
  .home-card-close {
    appearance: none;
    border: none;
    background: transparent;
    color: #A8A29E;
    font-size: 14px;
    line-height: 1;
    padding: 2px 4px;
    border-radius: 6px;
    cursor: pointer;
  }
  .home-card-close:hover {
    background: rgba(255, 107, 43, 0.12);
    color: var(--ft-orange);
  }
  .home-card.home-floating {
    position: fixed !important;
    z-index: 10050 !important;
    margin: 0 !important;
    pointer-events: none !important;
    border-color: rgba(255, 107, 43, 0.58) !important;
    box-shadow: 0 22px 48px rgba(0, 0, 0, 0.34), 0 6px 16px rgba(255, 107, 43, 0.16) !important;
    backdrop-filter: blur(16px) saturate(155%) !important;
    -webkit-backdrop-filter: blur(16px) saturate(155%) !important;
    transform: scale(1.025) rotate(0.4deg);
    transition: box-shadow 0.36s var(--ios-spring), border-color 0.34s var(--ios-spring), transform 0.38s var(--ios-spring), width 0.44s var(--ios-spring);
  }
  .home-card.home-settling {
    transition: left 0.46s var(--ios-spring), top 0.46s var(--ios-spring), width 0.46s var(--ios-spring), height 0.46s var(--ios-spring), transform 0.46s var(--ios-spring), box-shadow 0.42s var(--ios-spring) !important;
    transform: scale(1) rotate(0deg) !important;
  }
  .home-card-placeholder {
    border-radius: 14px;
    border: 1.5px dashed rgba(255, 107, 43, 0.52);
    background: rgba(255, 107, 43, 0.08);
    box-sizing: border-box;
    flex-shrink: 0;
    transition: height 0.40s var(--ios-spring);
  }
  .home-card.is-detached {
    position: fixed;
    z-index: 26;
    margin: 0;
    max-height: calc(100vh - 88px);
    overflow-y: auto;
    overflow-x: hidden;
    backdrop-filter: blur(28px) saturate(165%);
    -webkit-backdrop-filter: blur(28px) saturate(165%);
    transition: border-color 0.34s var(--ios-spring), box-shadow 0.34s var(--ios-spring);
    will-change: transform, left, top;
  }
  #home-dock-dropzone {
    position: fixed;
    top: 72px;
    right: 16px;
    bottom: 66px;
    width: var(--home-side-w, 312px);
    border-radius: 22px;
    border: 1.5px dashed rgba(255, 107, 43, 0.62);
    background: rgba(255, 107, 43, 0.08);
    backdrop-filter: blur(12px);
    -webkit-backdrop-filter: blur(12px);
    box-shadow: 0 18px 46px rgba(255, 107, 43, 0.12), inset 0 0 28px rgba(255, 107, 43, 0.08);
    z-index: 25;
    pointer-events: none;
    display: flex;
    align-items: center;
    justify-content: center;
    opacity: 0;
    transform: translateX(14px) scale(0.975);
    transition: opacity 0.38s var(--ios-spring), transform 0.44s var(--ios-spring);
  }
  #home-dock-dropzone.visible {
    opacity: 1;
    transform: translateX(0) scale(1);
  }
  #home-dock-dropzone span {
    font-size: 11px;
    font-weight: 700;
    letter-spacing: 0.04em;
    color: #FF6B2B;
    background: rgba(16, 18, 22, 0.72);
    border: 1px solid rgba(255, 107, 43, 0.35);
    padding: 6px 12px;
    border-radius: 999px;
  }
  body.theme-light:not(.mission-active) #home-dock-dropzone span {
    background: rgba(255, 255, 255, 0.88);
  }
  .home-card.is-detached::-webkit-scrollbar {
    width: 5px;
    height: 5px;
  }
  .home-card.is-detached::-webkit-scrollbar-track {
    background: transparent;
    margin: 10px 0;
  }
  .home-card.is-detached::-webkit-scrollbar-thumb {
    background: rgba(148, 163, 184, 0.36);
    border-radius: 9999px;
  }
  .home-card.is-detached::-webkit-scrollbar-thumb:hover {
    background: rgba(255, 107, 43, 0.72);
  }
  .home-card.is-detached::-webkit-scrollbar-button {
    display: none;
    width: 0;
    height: 0;
  }
  body.theme-dark:not(.mission-active) .home-card.is-detached::-webkit-scrollbar-thumb {
    background: rgba(255, 255, 255, 0.22);
  }
  body.theme-light:not(.mission-active) .home-card.is-detached::-webkit-scrollbar-thumb {
    background: rgba(15, 23, 42, 0.18);
  }
  body.mission-active .home-card.is-detached {
    display: none !important;
  }
  .home-card.is-detached.home-graph-card {
    flex-direction: column;
  }
  .home-card.is-detached.home-graph-card.active {
    display: flex;
  }
  .home-card.is-detached.home-graph-card .ekf-sub-slot {
    flex: 1;
    min-height: 0;
    display: flex;
    flex-direction: column;
  }
  .home-card.is-detached.home-graph-card .ekf-sub-canvas {
    flex: 1;
    min-height: 150px;
    height: 100%;
  }
  .home-ctrl-row {
    padding: 7px 0;
    border-top: 1px solid rgba(186, 146, 114, 0.14);
  }
  .home-ctrl-row:first-of-type {
    border-top: none;
    padding-top: 2px;
  }
  .home-ctrl-flex {
    display: flex;
    align-items: center;
    justify-content: space-between;
    gap: 8px;
  }
  .home-ctrl-lbl {
    font-size: 12px;
    font-weight: 600;
    color: var(--ft-ink);
  }
  .home-ctrl-sub {
    font-size: 10.5px;
    color: var(--ft-muted);
    margin-top: 1px;
  }
  /* Live GNSS Receiver HUD (now natively housed inside #home-card-gnss!) */
  #gnss-rx-hud {
    position: static;
    width: 100%;
    padding: 0;
    border-radius: 0;
    background: transparent;
    border: none;
    box-shadow: none;
    backdrop-filter: none;
    -webkit-backdrop-filter: none;
    color: var(--ft-ink);
    font-family: 'Plus Jakarta Sans', 'Segoe UI', system-ui, sans-serif;
    opacity: 1;
    transform: none;
    pointer-events: auto;
  }
  .gnss-hud-head {
    display: flex;
    align-items: center;
    justify-content: space-between;
    gap: 8px;
    margin-bottom: 8px;
  }
  .gnss-hud-title {
    font-size: 11px;
    font-weight: 700;
    letter-spacing: 0.06em;
    text-transform: uppercase;
    color: #334155;
  }
  .gnss-fix-badge {
    font-size: 10px;
    font-weight: 700;
    padding: 2px 8px;
    border-radius: 999px;
    background: rgba(255, 255, 255, 0.72);
    color: var(--ft-ink);
    border: 1px solid rgba(28, 22, 18, 0.12);
  }
  .gnss-fix-badge.nofix {
    background: rgba(232, 93, 42, 0.14);
    color: var(--ft-orange-lo);
    border-color: rgba(232, 93, 42, 0.34);
  }
  .gnss-dop-grid {
    display: grid;
    grid-template-columns: repeat(4, minmax(0, 1fr));
    gap: 6px;
    margin-bottom: 8px;
  }
  .gnss-dop-box {
    background: rgba(255, 255, 255, 0.72);
    border: 1px solid rgba(28, 22, 18, 0.08);
    border-radius: 11px;
    padding: 6px 4px;
    text-align: center;
  }
  .gnss-dop-lbl {
    font-size: 9.5px;
    font-weight: 600;
    color: var(--ft-muted);
    letter-spacing: 0.02em;
  }
  .gnss-dop-val {
    font-size: 13px;
    font-weight: 700;
    font-variant-numeric: tabular-nums;
    color: var(--ft-ink);
    margin-top: 2px;
  }
  .gnss-dop-val.good,
  .gnss-dop-val.warn,
  .gnss-dop-val.bad {
    color: var(--ft-ink);
  }
  .gnss-hud-body {
    display: flex;
    align-items: center;
    gap: 11px;
  }
  #gnss-skyplot {
    width: 96px;
    height: 96px;
    flex-shrink: 0;
    border-radius: 50%;
    background: rgba(15, 23, 42, 0.86);
    border: 1px solid rgba(255, 255, 255, 0.48);
    box-shadow: inset 0 2px 8px rgba(0, 0, 0, 0.38);
  }
  .gnss-hud-stats {
    flex: 1;
    min-width: 0;
    display: flex;
    flex-direction: column;
    gap: 4px;
    font-size: 11px;
    font-weight: 500;
    color: var(--ft-muted);
  }
  .gnss-stat-row {
    display: flex;
    justify-content: space-between;
    align-items: center;
    gap: 4px;
  }
  .gnss-stat-row strong {
    font-weight: 700;
    color: var(--ft-ink);
    font-variant-numeric: tabular-nums;
  }
  .gnss-const-row {
    display: grid;
    grid-template-columns: repeat(4, minmax(0, 1fr));
    gap: 5px;
    margin-bottom: 9px;
  }
  .gnss-const-pill {
    appearance: none;
    display: flex;
    flex-direction: column;
    align-items: center;
    justify-content: center;
    gap: 1px;
    padding: 5px 3px;
    border-radius: 10px;
    border: 1px solid rgba(28, 22, 18, 0.08);
    background: rgba(255, 255, 255, 0.72);
    color: var(--ft-ink);
    cursor: pointer;
    font-family: inherit;
    font-variant-numeric: tabular-nums;
    transition: background 0.16s ease, color 0.16s ease, border-color 0.16s ease, box-shadow 0.16s ease;
  }
  .gnss-const-pill:hover {
    background: rgba(255, 255, 255, 0.94);
    border-color: rgba(232, 93, 42, 0.30);
  }
  .gnss-const-name {
    font-size: 8.5px;
    font-weight: 600;
    color: var(--ft-muted);
    letter-spacing: 0.01em;
    line-height: 1.1;
  }
  .gnss-const-cnt {
    font-size: 12px;
    font-weight: 700;
    color: var(--ft-ink);
    line-height: 1.2;
  }
  body.theme-dark:not(.mission-active) .gnss-const-pill.active,
  body.theme-light:not(.mission-active) .gnss-const-pill.active,
  .gnss-const-pill.active {
    background: linear-gradient(180deg, #FF793F 0%, #FF6B2B 100%) !important;
    color: #FFFFFF !important;
    border-color: rgba(255, 255, 255, 0.34) !important;
    box-shadow: 0 6px 18px rgba(255, 107, 43, 0.40), inset 0 1px 0 rgba(255, 255, 255, 0.32) !important;
  }
  .gnss-const-pill.active .gnss-const-name,
  .gnss-const-pill.active .gnss-const-cnt {
    color: #FFFFFF;
  }
  #gnss-skyplot {
    cursor: pointer;
  }
  #gnss-sel-box {
    display: none;
    margin-top: 8px;
    padding: 8px 9px;
    border-radius: 12px;
    background: rgba(15, 23, 42, 0.88);
    color: #e2e8f0;
    border: 1px solid rgba(255, 255, 255, 0.16);
    font-size: 10px;
    line-height: 1.42;
  }
  #gnss-sel-box.visible {
    display: block;
  }
  .gnss-sel-head {
    display: flex;
    align-items: center;
    justify-content: space-between;
    gap: 6px;
    margin-bottom: 4px;
  }
  .gnss-sel-title {
    display: inline-flex;
    align-items: center;
    gap: 5px;
    font-weight: 700;
    font-size: 11px;
    color: #ffffff;
  }
  .gnss-sel-close {
    appearance: none;
    border: none;
    background: none;
    color: #94a3b8;
    font-size: 14px;
    line-height: 1;
    cursor: pointer;
    padding: 0 2px;
  }
  .gnss-sel-close:hover { color: #ffffff; }
  .gnss-sel-sub {
    color: #94a3b8;
    font-size: 9.5px;
    margin-bottom: 4px;
  }
  .gnss-sel-peers {
    margin-top: 4px;
    padding-top: 4px;
    border-top: 1px solid rgba(148, 163, 184, 0.22);
    color: #cbd5e1;
    font-size: 9.5px;
  }
  .gnss-sel-peers strong {
    color: #ffffff;
  }
  .gnss-op-row {
    display: flex;
    align-items: center;
    gap: 8px;
    margin-top: 7px;
  }
  .gnss-op-lbl {
    font-size: 9.5px;
    font-weight: 600;
    color: #475569;
    white-space: nowrap;
  }
  .gnss-op-val {
    font-size: 10px;
    font-weight: 700;
    color: #0f172a;
    min-width: 30px;
    text-align: right;
    font-variant-numeric: tabular-nums;
  }
  .glass-range {
    -webkit-appearance: none;
    appearance: none;
    flex: 1;
    height: 4px;
    border-radius: 999px;
    background: rgba(15, 23, 42, 0.16);
    outline: none;
    cursor: pointer;
  }
  .glass-range::-webkit-slider-thumb {
    -webkit-appearance: none;
    appearance: none;
    width: 14px;
    height: 14px;
    border-radius: 50%;
    background: #F16A36;
    border: 2px solid #ffffff;
    box-shadow: 0 2px 6px rgba(15, 23, 42, 0.28);
    cursor: pointer;
    transition: transform 0.12s ease;
  }
  .glass-range::-webkit-slider-thumb:hover {
    transform: scale(1.12);
  }

  /* Base Map visual thumbnail selector inside Mission Right Sidebar */
  .mp-basemap-grid {
    display: grid;
    grid-template-columns: repeat(2, minmax(0, 1fr));
    gap: 8px;
  }
  .mp-bm-card {
    position: relative;
    appearance: none;
    border: 1.5px solid rgba(28, 22, 18, 0.09);
    background: rgba(255, 255, 255, 0.62);
    box-shadow: inset 0 1px 0 rgba(255, 255, 255, 0.90);
    border-radius: 13px;
    padding: 5px 5px 7px;
    display: flex;
    flex-direction: column;
    align-items: center;
    gap: 6px;
    cursor: pointer;
    font-family: inherit;
    text-align: center;
    min-width: 0;
    transition: border-color 0.16s ease, background 0.16s ease, box-shadow 0.16s ease, transform 0.16s cubic-bezier(0.22, 1, 0.36, 1);
  }
  .mp-bm-card:hover {
    border-color: rgba(232, 93, 42, 0.48);
    background: rgba(255, 248, 242, 0.88);
    transform: translateY(-1px);
  }
  .mp-bm-card.active {
    border-color: rgba(255, 255, 255, 0.34);
    background: linear-gradient(180deg, #FF793F 0%, #FF6B2B 100%);
    box-shadow: 0 6px 18px rgba(255, 107, 43, 0.40), inset 0 1px 0 rgba(255, 255, 255, 0.32);
  }
  .mp-bm-thumb {
    position: relative;
    width: 100%;
    aspect-ratio: 16 / 10;
    border-radius: 8px;
    overflow: hidden;
    background: #DDD6C9;
  }
  .mp-bm-thumb img {
    width: 100%;
    height: 100%;
    object-fit: cover;
    display: block;
    transition: transform 0.28s cubic-bezier(0.22, 1, 0.36, 1);
  }
  .mp-bm-card:hover .mp-bm-thumb img {
    transform: scale(1.05);
  }
  .mp-bm-check {
    position: absolute;
    top: 5px;
    right: 5px;
    width: 20px;
    height: 20px;
    border-radius: 50%;
    background: linear-gradient(180deg, var(--ft-orange-hi) 0%, var(--ft-orange-lo) 100%);
    border: 1.5px solid #FFFFFF;
    box-shadow: 0 2px 8px rgba(232, 93, 42, 0.45);
    display: inline-flex;
    align-items: center;
    justify-content: center;
    opacity: 0;
    transform: scale(0.55);
    pointer-events: none;
    transition: opacity 0.16s ease, transform 0.2s cubic-bezier(0.22, 1, 0.36, 1);
  }
  .mp-bm-check svg {
    width: 11px;
    height: 11px;
    stroke: #FFFFFF;
    fill: none;
    stroke-width: 2.8;
    stroke-linecap: round;
    stroke-linejoin: round;
  }
  .mp-bm-card.active .mp-bm-check {
    opacity: 1;
    transform: scale(1);
  }
  .mp-bm-label {
    font-size: 11.5px;
    font-weight: 600;
    color: var(--ft-ink);
    line-height: 1.2;
    white-space: nowrap;
    overflow: hidden;
    text-overflow: ellipsis;
    max-width: 100%;
  }
  .mp-bm-card.active .mp-bm-label {
    color: #FFFFFF;
    font-weight: 700;
    text-shadow: 0 1px 2px rgba(0, 0, 0, 0.18);
  }
  body.theme-dark .mp-bm-card {
    background: rgba(255, 255, 255, 0.06);
    border-color: rgba(255, 255, 255, 0.12);
    box-shadow: inset 0 1px 0 rgba(255, 255, 255, 0.08);
  }
  body.theme-dark .mp-bm-card:hover {
    background: rgba(255, 255, 255, 0.11);
    border-color: rgba(255, 107, 43, 0.56);
  }
  body.theme-dark .mp-bm-card.active {
    background: linear-gradient(180deg, #FF793F 0%, #FF6B2B 100%);
    border-color: rgba(255, 255, 255, 0.34);
    box-shadow: 0 6px 18px rgba(255, 107, 43, 0.42), inset 0 1px 0 rgba(255, 255, 255, 0.32);
  }
  body.theme-dark .mp-bm-thumb {
    background: rgba(15, 23, 42, 0.65);
  }
  body.theme-dark .mp-bm-label {
    color: rgba(255, 255, 255, 0.88);
  }
  body.theme-dark .mp-bm-card.active .mp-bm-label {
    color: #FFFFFF;
  }
  body.theme-dark .mp-bm-check {
    background: linear-gradient(180deg, #FF793F 0%, #FF6B2B 100%);
    border-color: rgba(255, 255, 255, 0.85);
    box-shadow: 0 3px 10px rgba(255, 107, 43, 0.52);
  }
  body.app-entered #side-glass-dock .dock-btn {
    opacity: 1;
    transform: scale(1);
    transition:
      opacity 0.46s var(--ios-spring),
      transform 0.48s var(--ios-spring),
      background 0.32s var(--ios-spring),
      color 0.32s var(--ios-spring),
      box-shadow 0.32s var(--ios-spring),
      border-color 0.32s var(--ios-spring);
  }
  body.app-entered #side-glass-dock .dock-btn:nth-of-type(1) { transition-delay: 0.24s, 0.24s, 0s, 0s, 0s, 0s; }
  body.app-entered #side-glass-dock .dock-btn:nth-of-type(2) { transition-delay: 0.30s, 0.30s, 0s, 0s, 0s, 0s; }
  body.app-entered #side-glass-dock .dock-btn:nth-of-type(3) { transition-delay: 0.36s, 0.36s, 0s, 0s, 0s, 0s; }
  body.app-entered #side-glass-dock .dock-btn:nth-of-type(4) { transition-delay: 0.42s, 0.42s, 0s, 0s, 0s, 0s; }
  body.app-entered #side-glass-dock .dock-btn:not(.locked):hover {
    transition-delay: 0s !important;
    transform: scale(1.05);
  }

  /* =========================================================================
     HOME 3D SIMULATION CONTROL BAR (Start / Stop / End — iPhone Liquid Glass)
     ========================================================================= */
  #sim-control-bar {
    display: none;
    position: fixed;
    left: 50%;
    bottom: 24px;
    transform: translateX(-50%);
    z-index: 9996;
    min-width: 390px;
    padding: 10px 14px 11px;
    border-radius: 22px;
    background: linear-gradient(
      145deg,
      rgba(255, 255, 255, 0.56) 0%,
      rgba(255, 252, 248, 0.34) 55%,
      rgba(255, 255, 255, 0.46) 100%
    );
    border: 1px solid rgba(255, 255, 255, 0.72);
    backdrop-filter: blur(18px) saturate(210%) brightness(1.08);
    -webkit-backdrop-filter: blur(18px) saturate(210%) brightness(1.08);
    box-shadow:
      0 18px 44px rgba(15, 12, 10, 0.24),
      0 4px 12px rgba(15, 12, 10, 0.10),
      inset 0 1.5px 1px rgba(255, 255, 255, 0.92),
      inset 1px 0 1px rgba(255, 255, 255, 0.52),
      inset 0 -1.5px 2px rgba(255, 255, 255, 0.24);
    color: #181412;
    user-select: none;
    flex-direction: column;
    gap: 8px;
  }
  body.app-entered.home-show-playback:not(.mission-active) #sim-control-bar,
  body.app-entered.attack-active #sim-control-bar {
    display: flex;
    animation: simBarRise 0.62s var(--ios-spring);
    transition: opacity 0.58s var(--ios-spring) 0.16s, transform 0.66s var(--ios-spring) 0.16s;
  }
  body.env-sync-active #sim-control-bar {
    opacity: 0 !important;
    transform: translate(-50%, 22px) scale(0.96) !important;
    pointer-events: none !important;
    transition-delay: 0s !important;
  }
  @keyframes simBarRise {
    from { opacity: 0; transform: translate(-50%, 22px) scale(0.96); }
    to   { opacity: 1; transform: translate(-50%, 0) scale(1); }
  }
  .sim-telem-strip {
    display: flex;
    align-items: center;
    justify-content: space-between;
    gap: 10px;
    font-size: 11px;
    font-weight: 600;
    font-variant-numeric: tabular-nums;
    color: #3F3A35;
  }
  .sim-telem-group {
    display: flex;
    align-items: center;
    gap: 8px;
  }
  .sim-telem-accent {
    color: var(--ft-orange-lo);
    font-weight: 700;
  }
  .sim-src-badge {
    padding: 1px 7px;
    border-radius: 9999px;
    background: rgba(255, 255, 255, 0.64);
    border: 1px solid rgba(28, 22, 18, 0.08);
    font-size: 9.5px;
    font-weight: 700;
    letter-spacing: 0.03em;
    color: #57534E;
  }
  .sim-prog-track {
    position: relative;
    width: 100%;
    height: 18px;
    display: flex;
    align-items: center;
    cursor: pointer;
    touch-action: none;
  }
  .sim-prog-rail {
    width: 100%;
    height: 5px;
    border-radius: 9999px;
    background: rgba(28, 22, 18, 0.14);
    overflow: hidden;
    transition: height 0.14s ease, background 0.14s ease;
  }
  .sim-prog-track:hover .sim-prog-rail,
  .sim-prog-track.scrubbing .sim-prog-rail {
    height: 7px;
    background: rgba(28, 22, 18, 0.18);
  }
  #sim-prog-fill {
    width: 0%;
    height: 100%;
    border-radius: 9999px;
    background: linear-gradient(90deg, #F16A36 0%, #FFB06E 100%);
    transition: width 0.08s linear;
  }
  .sim-prog-track.scrubbing #sim-prog-fill {
    transition: none;
  }
  #sim-prog-thumb {
    position: absolute;
    top: 50%;
    left: 0%;
    width: 14px;
    height: 14px;
    border-radius: 50%;
    transform: translate(-50%, -50%) scale(0.86);
    background: #FFFFFF;
    border: 2.5px solid #F16A36;
    box-shadow: 0 2px 8px rgba(241, 106, 54, 0.38);
    pointer-events: none;
    transition: transform 0.14s cubic-bezier(0.22, 1, 0.36, 1), left 0.08s linear;
  }
  .sim-prog-track:hover #sim-prog-thumb,
  .sim-prog-track.scrubbing #sim-prog-thumb {
    transform: translate(-50%, -50%) scale(1.12);
  }
  .sim-prog-track.scrubbing #sim-prog-thumb {
    transition: transform 0.12s ease;
  }
  #sim-prog-tip {
    position: absolute;
    bottom: calc(100% + 4px);
    left: 0%;
    transform: translate(-50%, 4px);
    padding: 2px 7px;
    border-radius: 8px;
    background: rgba(15, 23, 42, 0.90);
    color: #F8FAFC;
    font-size: 10px;
    font-weight: 700;
    font-variant-numeric: tabular-nums;
    white-space: nowrap;
    pointer-events: none;
    opacity: 0;
    box-shadow: 0 4px 12px rgba(0, 0, 0, 0.24);
    transition: opacity 0.12s ease, transform 0.12s ease;
  }
  #sim-prog-tip.visible {
    opacity: 1;
    transform: translate(-50%, 0);
  }
  #sim-stat-time {
    cursor: pointer;
    padding: 1px 6px;
    border-radius: 7px;
    transition: background 0.14s ease, color 0.14s ease;
  }
  #sim-stat-time:hover {
    background: rgba(255, 255, 255, 0.65);
    color: var(--ft-orange-lo);
  }
  .sim-time-jump-inp {
    width: 58px;
    height: 19px;
    padding: 0 5px;
    border-radius: 6px;
    border: 1.5px solid #F16A36;
    background: rgba(255, 255, 255, 0.94);
    color: #1C1917;
    font-family: inherit;
    font-size: 11px;
    font-weight: 700;
    font-variant-numeric: tabular-nums;
    outline: none;
  }
  .sim-btn-row {
    display: flex;
    align-items: center;
    justify-content: center;
    gap: 8px;
  }
  .sim-btn {
    appearance: none;
    height: 36px;
    padding: 0 16px;
    border-radius: 9999px;
    border: 1px solid rgba(255, 255, 255, 0.80);
    background: rgba(255, 255, 255, 0.66);
    color: #1C1917;
    font-family: inherit;
    font-size: 12.5px;
    font-weight: 600;
    display: inline-flex;
    align-items: center;
    justify-content: center;
    gap: 6px;
    cursor: pointer;
    box-shadow: 0 2px 8px rgba(24, 18, 12, 0.10), inset 0 1px 0 rgba(255, 255, 255, 0.90);
    transition: transform 0.15s cubic-bezier(0.22, 1, 0.36, 1), background 0.15s ease, box-shadow 0.15s ease, opacity 0.15s ease;
  }
  .sim-btn:hover:not(:disabled) {
    transform: translateY(-1px) scale(1.03);
    background: rgba(255, 255, 255, 0.88);
  }
  .sim-btn:disabled {
    opacity: 0.45;
    cursor: not-allowed;
    transform: none;
  }
  .sim-btn svg {
    width: 13px;
    height: 13px;
    fill: currentColor;
    flex-shrink: 0;
  }
  .sim-btn-start {
    background: linear-gradient(180deg, #F16A36 0%, #DF521E 100%);
    border-color: rgba(255, 255, 255, 0.32);
    color: #FFFFFF;
    min-width: 96px;
    box-shadow: 0 4px 14px rgba(232, 93, 42, 0.40), inset 0 1px 0 rgba(255, 255, 255, 0.32);
  }
  .sim-btn-start:hover:not(:disabled) {
    background: linear-gradient(180deg, #F57542 0%, #E65924 100%);
    box-shadow: 0 6px 18px rgba(232, 93, 42, 0.50);
  }
  .sim-btn-end {
    background: rgba(255, 240, 236, 0.78);
    border-color: rgba(220, 38, 38, 0.28);
    color: #B91C1C;
  }
  .sim-btn-end:hover:not(:disabled) {
    background: rgba(254, 226, 226, 0.95);
  }
  .sim-btn-speed {
    min-width: 44px;
    padding: 0 11px;
    font-size: 11.5px;
    font-weight: 700;
    color: var(--ft-orange-lo);
  }

  /* Minimal Tactical EO/IR 3D Drone Camera (FPV) HUD Overlay */
  #fpv-hud-overlay {
    display: none;
    position: fixed;
    inset: 0;
    z-index: 9992;
    pointer-events: none;
    user-select: none;
  }
  #fpv-hud-overlay.visible {
    display: block;
  }
  .fpv-corner {
    position: absolute;
    width: 24px;
    height: 24px;
    border-color: rgba(255, 246, 235, 0.65);
    border-style: solid;
  }
  .fpv-c-tl { top: 22px; left: 92px; border-width: 2px 0 0 2px; }
  .fpv-c-tr { top: 22px; right: 24px; border-width: 2px 2px 0 0; }
  .fpv-c-bl { bottom: 24px; left: 92px; border-width: 0 0 2px 2px; }
  .fpv-c-br { bottom: 24px; right: 24px; border-width: 0 2px 2px 0; }
  .fpv-reticle {
    position: absolute;
    left: 50%;
    top: 50%;
    width: 240px;
    height: 160px;
    transform: translate(-50%, -50%);
    opacity: 0.86;
    overflow: visible;
  }
  .fpv-center-dot {
    position: absolute;
    left: 50%;
    top: 50%;
    width: 14px;
    height: 14px;
    transform: translate(-50%, -50%);
    border: 1.5px solid rgba(241, 106, 54, 0.95);
    border-radius: 50%;
    box-shadow: 0 0 8px rgba(241, 106, 54, 0.55);
  }
  .fpv-center-dot::after {
    content: "";
    position: absolute;
    left: 50%;
    top: 50%;
    width: 3px;
    height: 3px;
    border-radius: 50%;
    background: #FFFFFF;
    transform: translate(-50%, -50%);
  }
  #fpv-horizon-bar {
    position: absolute;
    left: 50%;
    top: 50%;
    width: 190px;
    height: 2px;
    transform: translate(-50%, -50%);
    transform-origin: center center;
    transition: transform 0.06s linear;
  }
  #fpv-horizon-bar::before,
  #fpv-horizon-bar::after {
    content: "";
    position: absolute;
    top: 0;
    width: 66px;
    height: 2px;
    background: rgba(255, 246, 235, 0.82);
    box-shadow: 0 0 6px rgba(0, 0, 0, 0.55);
  }
  #fpv-horizon-bar::before { left: 0; }
  #fpv-horizon-bar::after { right: 0; }
  .fpv-pitch-tick {
    position: absolute;
    left: 50%;
    width: 44px;
    height: 1px;
    transform: translateX(-50%);
    background: rgba(255, 246, 235, 0.42);
  }
  .fpv-pitch-tick.t-up { top: -24px; }
  .fpv-pitch-tick.t-dn { top: 24px; }
  .fpv-hint-pill {
    position: absolute;
    right: 36px;
    bottom: 36px;
    padding: 6px 11px;
    border-radius: 10px;
    background: rgba(18, 16, 15, 0.54);
    border: 1px solid rgba(255, 246, 235, 0.18);
    backdrop-filter: blur(10px);
    color: rgba(246, 240, 230, 0.78);
    font-size: 10.5px;
    font-weight: 500;
  }
  .fpv-top-badge {
    position: absolute;
    top: 24px;
    right: 36px;
    display: flex;
    align-items: center;
    gap: 8px;
    padding: 6px 12px;
    border-radius: 9999px;
    background: rgba(20, 18, 16, 0.64);
    border: 1px solid rgba(255, 246, 235, 0.22);
    backdrop-filter: blur(12px);
    color: #FCF8F2;
    font-size: 11px;
    font-weight: 700;
    letter-spacing: 0.08em;
    pointer-events: auto;
  }
  .fpv-live-dot {
    width: 7px;
    height: 7px;
    border-radius: 50%;
    background: #F16A36;
    box-shadow: 0 0 10px #F16A36;
  }
  #fpv-exit-btn {
    appearance: none;
    border: 1px solid rgba(255, 255, 255, 0.25);
    background: rgba(255, 255, 255, 0.14);
    color: #FFFFFF;
    border-radius: 9999px;
    padding: 2px 8px;
    font-family: inherit;
    font-size: 10.5px;
    font-weight: 600;
    cursor: pointer;
  }
  #fpv-exit-btn:hover {
    background: #E85D2A;
    border-color: #E85D2A;
  }
  .fpv-telemetry-card {
    position: absolute;
    left: 104px;
    bottom: 36px;
    padding: 10px 13px;
    border-radius: 14px;
    background: rgba(18, 16, 15, 0.62);
    border: 1px solid rgba(255, 246, 235, 0.20);
    backdrop-filter: blur(12px);
    color: #FCF8F2;
    font-family: Consolas, "Plus Jakarta Sans", monospace;
    font-size: 11px;
    line-height: 1.55;
    font-variant-numeric: tabular-nums;
  }
  .fpv-telemetry-card span.k {
    color: rgba(246, 240, 230, 0.62);
    margin-right: 4px;
  }
  .fpv-telemetry-card span.o {
    color: #FF8B54;
    font-weight: 700;
  }

  #intro-overlay {
    position: fixed;
    inset: 0;
    z-index: 10020;
    pointer-events: none;
    display: flex;
    flex-direction: column;
    justify-content: flex-end;
    align-items: flex-start;
    padding: clamp(32px, 5vw, 60px);
    background: linear-gradient(
      72deg,
      rgba(16, 18, 26, 0.54) 0%,
      rgba(16, 18, 26, 0.18) 34%,
      rgba(16, 18, 26, 0.0) 60%
    );
    will-change: opacity;
    transition: opacity 0.38s cubic-bezier(0.22, 1, 0.36, 1);
    user-select: none;
  }
  #intro-overlay.leaving {
    opacity: 0;
    pointer-events: none !important;
  }
  #intro-overlay.leaving .intro-hero {
    transform: translate3d(0, 14px, 0);
    opacity: 0;
  }
  #intro-overlay.hidden {
    display: none;
  }
  .intro-hero {
    width: min(390px, 86vw);
    will-change: transform, opacity;
    transition: transform 0.36s cubic-bezier(0.22, 1, 0.36, 1), opacity 0.32s ease;
  }
  .intro-eyebrow {
    display: block;
    margin-bottom: 12px;
    font-size: 11px;
    font-weight: 600;
    letter-spacing: 0.18em;
    text-transform: uppercase;
    color: rgba(251, 246, 238, 0.78);
    animation: introRise 0.65s cubic-bezier(0.22, 1, 0.36, 1) 0.05s both;
  }
  .intro-title {
    margin: 0;
    font-size: clamp(38px, 4.3vw, 52px);
    font-weight: 700;
    line-height: 1.02;
    letter-spacing: -0.04em;
    color: #FBF6EE;
    text-shadow: 0 8px 28px rgba(10, 12, 18, 0.42);
    animation: introRise 0.72s cubic-bezier(0.22, 1, 0.36, 1) 0.12s both;
  }
  .intro-title .intro-dot {
    color: #F16A36;
    text-shadow: 0 0 20px rgba(241, 106, 54, 0.55);
  }
  .intro-sub {
    margin: 16px 0 24px;
    width: 100%;
    font-size: 14px;
    font-weight: 400;
    line-height: 1.55;
    letter-spacing: -0.005em;
    color: rgba(246, 240, 230, 0.80);
    text-shadow: 0 2px 12px rgba(10, 12, 18, 0.42);
    animation: introRise 0.72s cubic-bezier(0.22, 1, 0.36, 1) 0.20s both;
  }
  #btn-start-simulate {
    pointer-events: auto;
    appearance: none;
    height: 46px;
    padding: 0 22px 0 8px;
    border-radius: 9999px;
    background: linear-gradient(
      135deg,
      rgba(255, 255, 255, 0.26) 0%,
      rgba(255, 255, 255, 0.09) 55%,
      rgba(255, 255, 255, 0.18) 100%
    );
    border: 1px solid rgba(255, 255, 255, 0.42);
    backdrop-filter: blur(14px) saturate(210%) brightness(1.06);
    -webkit-backdrop-filter: blur(14px) saturate(210%) brightness(1.06);
    box-shadow:
      0 12px 30px rgba(8, 10, 16, 0.34),
      inset 0 1.5px 1px rgba(255, 255, 255, 0.68),
      inset 1px 0 1px rgba(255, 255, 255, 0.32);
    color: #FCF8F2;
    font-family: "Plus Jakarta Sans", -apple-system, BlinkMacSystemFont, "Segoe UI", sans-serif;
    font-size: 14px;
    font-weight: 600;
    letter-spacing: -0.01em;
    display: inline-flex;
    align-items: center;
    gap: 11px;
    cursor: pointer;
    animation: introRise 0.85s cubic-bezier(0.22, 1, 0.36, 1) 0.36s both;
    transition: transform 0.22s cubic-bezier(0.22, 1, 0.36, 1), background 0.22s ease, border-color 0.22s ease, box-shadow 0.22s ease;
  }
  #btn-start-simulate:hover {
    transform: translateY(-2px) scale(1.03);
    background: linear-gradient(
      135deg,
      rgba(255, 255, 255, 0.36) 0%,
      rgba(255, 255, 255, 0.16) 55%,
      rgba(255, 255, 255, 0.26) 100%
    );
    border-color: rgba(241, 106, 54, 0.72);
    box-shadow:
      0 14px 34px rgba(232, 93, 42, 0.30),
      inset 0 1.5px 1px rgba(255, 255, 255, 0.84);
  }
  #btn-start-simulate:active {
    transform: scale(0.98);
  }
  .intro-play-badge {
    width: 30px;
    height: 30px;
    border-radius: 50%;
    background: linear-gradient(180deg, #F16A36 0%, #D94F1C 100%);
    box-shadow: 0 3px 12px rgba(232, 93, 42, 0.55), inset 0 1px 0 rgba(255, 255, 255, 0.32);
    display: inline-flex;
    align-items: center;
    justify-content: center;
    flex-shrink: 0;
    transition: transform 0.22s cubic-bezier(0.22, 1, 0.36, 1);
  }
  #btn-start-simulate:hover .intro-play-badge {
    transform: scale(1.08);
  }
  .intro-play-badge svg {
    width: 11px;
    height: 11px;
    fill: #FFFFFF;
    margin-left: 1.5px;
    transition: transform 0.22s ease;
  }
  #btn-start-simulate:hover .intro-play-badge svg {
    transform: translateX(1px);
  }
  .intro-drag-hint {
    margin-top: 16px;
    font-size: 11px;
    font-weight: 500;
    letter-spacing: 0.04em;
    color: rgba(246, 240, 230, 0.48);
    animation: introRise 0.85s cubic-bezier(0.22, 1, 0.36, 1) 0.46s both;
  }
  @keyframes introRise {
    from {
      opacity: 0;
      transform: translateY(18px);
    }
    to {
      opacity: 1;
      transform: translateY(0);
    }
  }
</style>
"""

    ui_markup_and_script = f"""
<canvas id="starfield"></canvas>
<canvas id="wind-canvas"></canvas>

<!-- Cinematic Start Screen Overlay (Earth stays 100% interactive behind it) -->
<section id="intro-overlay" aria-label="Welcome">
  <div class="intro-hero">
    <div class="intro-eyebrow">
      <span>INS / GNSS Navigation Simulator</span>
    </div>
    <h1 class="intro-title">Anti Jam-Spoof<br>Studio<span class="intro-dot">.</span></h1>
    <p class="intro-sub">Resilient inertial &amp; satellite navigation, engineered for contested skies across the globe.</p>
    <button id="btn-start-simulate" type="button">
      <span class="intro-play-badge" aria-hidden="true">
        <svg viewBox="0 0 12 12"><polygon points="2.5,1.5 10.5,6 2.5,10.5"/></svg>
      </span>
      <span>Simulate</span>
    </button>
  </div>
</section>

<nav id="center-mode-pill" data-active="3d" role="tablist" aria-label="Workspace Mode">
  <button id="tab-3d" class="pill-tab active" type="button" role="tab" aria-selected="true" data-mode="3d">
    <span>Home</span>
  </button>
  <button id="tab-mission" class="pill-tab" type="button" role="tab" aria-selected="false" data-mode="mission">
    <span>Mission</span>
  </button>
  <button id="tab-attack" class="pill-tab" type="button" role="tab" aria-selected="false" data-mode="attack">
    <span>Attack</span>
  </button>
</nav>
<div id="sat-detail-card"></div>
<div id="sat-hover-card" aria-hidden="true"></div>

<!-- Home uses the same minimalist top-center Home | Mission navbar (#center-mode-pill) as Mission -->

<!-- Home 3D iPhone Liquid Glass "Panel" Switcher (bottom-right of 3D viewport) -->
<div id="home-panel-wrap">
  <div id="home-panel-menu" role="menu" aria-label="Home 3D Panels">
    <div class="mp-pm-head">Panel</div>
    <button class="mp-pm-item" type="button" role="menuitemcheckbox" aria-checked="false" data-home-panel-toggle="gnss">
      <div class="mp-pm-label">GNSS Receiver</div>
      <span class="mp-pm-check" aria-hidden="true">
        <svg viewBox="0 0 24 24"><polyline points="20 6 9 17 4 12"/></svg>
      </span>
    </button>
    <div class="mp-pm-group-row">
      <button class="mp-pm-item" type="button" role="menuitemcheckbox" aria-checked="false" data-home-panel-toggle="ekf">
        <div class="mp-pm-label">Graph</div>
        <span class="mp-pm-check" aria-hidden="true">
          <svg viewBox="0 0 24 24"><polyline points="20 6 9 17 4 12"/></svg>
        </span>
      </button>
      <button class="mp-pm-expand" type="button" data-sublist-expand="ekf" aria-label="Expand Graph sub-panels" title="Sub-panel Graph">
        <svg viewBox="0 0 24 24"><polyline points="6 9 12 15 18 9"/></svg>
      </button>
    </div>
    <div class="mp-pm-sublist" id="sublist-ekf">
      <button class="mp-pm-subitem" type="button" role="menuitemcheckbox" aria-checked="false" data-sub-toggle="ekf:height"><span>Height (Altitude)</span><span class="mp-pm-subcheck"><svg viewBox="0 0 24 24"><polyline points="20 6 9 17 4 12"/></svg></span></button>
      <button class="mp-pm-subitem" type="button" role="menuitemcheckbox" aria-checked="false" data-sub-toggle="ekf:map"><span>Trajectory Map</span><span class="mp-pm-subcheck"><svg viewBox="0 0 24 24"><polyline points="20 6 9 17 4 12"/></svg></span></button>
      <button class="mp-pm-subitem" type="button" role="menuitemcheckbox" aria-checked="false" data-sub-toggle="ekf:vD"><span>Velocity Down</span><span class="mp-pm-subcheck"><svg viewBox="0 0 24 24"><polyline points="20 6 9 17 4 12"/></svg></span></button>
      <button class="mp-pm-subitem" type="button" role="menuitemcheckbox" aria-checked="false" data-sub-toggle="ekf:vE"><span>Velocity East</span><span class="mp-pm-subcheck"><svg viewBox="0 0 24 24"><polyline points="20 6 9 17 4 12"/></svg></span></button>
      <button class="mp-pm-subitem" type="button" role="menuitemcheckbox" aria-checked="false" data-sub-toggle="ekf:vN"><span>Velocity North</span><span class="mp-pm-subcheck"><svg viewBox="0 0 24 24"><polyline points="20 6 9 17 4 12"/></svg></span></button>
    </div>
    <button class="mp-pm-item" type="button" role="menuitemcheckbox" aria-checked="false" data-home-panel-toggle="playback">
      <div class="mp-pm-label">Mission Playback</div>
      <span class="mp-pm-check" aria-hidden="true">
        <svg viewBox="0 0 24 24"><polyline points="20 6 9 17 4 12"/></svg>
      </span>
    </button>
    <button class="mp-pm-item" type="button" role="menuitemcheckbox" aria-checked="false" data-home-panel-toggle="signal">
      <div class="mp-pm-label">Signal &amp; Tracking</div>
      <span class="mp-pm-check" aria-hidden="true">
        <svg viewBox="0 0 24 24"><polyline points="20 6 9 17 4 12"/></svg>
      </span>
    </button>
  </div>
  <button id="home-panel-btn" type="button" aria-haspopup="true" aria-expanded="false">
    <svg viewBox="0 0 24 24" aria-hidden="true">
      <rect x="3" y="4" width="18" height="16" rx="3"/>
      <line x1="15" y1="4" x2="15" y2="20"/>
      <line x1="3" y1="14" x2="15" y2="14"/>
    </svg>
    <span>Panel</span>
    <span id="home-panel-badge">0</span>
  </button>
</div>

<!-- Left-edge drag-to-resize handle for docked Home Liquid Glass panel -->
<div id="home-resize-sidebar" title="Drag to resize panel (double-click to reset)"></div>

<!-- Flexible Liquid Glass Home 3D Panel (Docked Right or Free-Floating Anywhere) -->
<aside id="home-sidebar" aria-label="Home 3D Flexible Panel">
  <div class="home-side-header" id="home-side-drag-bar" title="Drag to move panel anywhere · Double-click to dock right">
    <div class="home-side-brand">
      <svg class="mp-drag-grip" viewBox="0 0 12 12" fill="currentColor" aria-hidden="true"><circle cx="3.5" cy="2.5" r="1"/><circle cx="8.5" cy="2.5" r="1"/><circle cx="3.5" cy="6" r="1"/><circle cx="8.5" cy="6" r="1"/><circle cx="3.5" cy="9.5" r="1"/><circle cx="8.5" cy="9.5" r="1"/></svg>
      <span class="mp-brand-dot"></span>
      <span class="home-side-title">Studio Panel</span>
    </div>
    <div class="home-side-actions">
      <button id="home-dock-btn" class="home-hdr-btn" type="button" title="Dock to right edge" aria-label="Dock panel">
        <svg viewBox="0 0 24 24"><rect x="3" y="4" width="18" height="16" rx="2"/><line x1="15" y1="4" x2="15" y2="20"/></svg>
      </button>
      <button id="home-close-all-btn" class="home-hdr-btn" type="button" title="Hide panel" aria-label="Hide panel">
        <svg viewBox="0 0 24 24"><line x1="18" y1="6" x2="6" y2="18"/><line x1="6" y1="6" x2="18" y2="18"/></svg>
      </button>
    </div>
  </div>

  <div class="home-side-scroll" id="home-cards-list">
    <!-- Card 1: GNSS Receiver HUD -->
    <section class="home-card" id="home-card-gnss" data-home-card="gnss">
      <div class="home-card-head" title="Drag to reorder or pull outside Panel">
        <span class="home-card-title-wrap">
          <svg class="mp-drag-grip" viewBox="0 0 12 12" fill="currentColor" aria-hidden="true"><circle cx="3.5" cy="2.5" r="1"/><circle cx="8.5" cy="2.5" r="1"/><circle cx="3.5" cy="6" r="1"/><circle cx="8.5" cy="6" r="1"/><circle cx="3.5" cy="9.5" r="1"/><circle cx="8.5" cy="9.5" r="1"/></svg>
          <span class="home-card-title">GNSS Receiver</span>
        </span>
        <div style="display:flex;align-items:center;gap:5px;">
          <span id="gnss-hud-fix" class="gnss-fix-badge">WAITING</span>
          <button class="home-card-close" type="button" data-home-card-close="gnss" aria-label="Hide GNSS Receiver">&times;</button>
        </div>
      </div>
      <div id="gnss-rx-hud" aria-label="GNSS Receiver Telemetry">
        <div class="gnss-dop-grid">
          <div class="gnss-dop-box"><div class="gnss-dop-lbl">HDOP</div><div class="gnss-dop-val" id="hud-hdop">--</div></div>
          <div class="gnss-dop-box"><div class="gnss-dop-lbl">VDOP</div><div class="gnss-dop-val" id="hud-vdop">--</div></div>
          <div class="gnss-dop-box"><div class="gnss-dop-lbl">PDOP</div><div class="gnss-dop-val" id="hud-pdop">--</div></div>
          <div class="gnss-dop-box"><div class="gnss-dop-lbl">GDOP</div><div class="gnss-dop-val" id="hud-gdop">--</div></div>
        </div>
        <div class="gnss-const-row" title="Locked satellites per constellation (click to filter)">
          <button class="gnss-const-pill" type="button" data-hud-const="GPS"><span class="gnss-const-name">GPS</span><span class="gnss-const-cnt" id="hud-c-gps">0</span></button>
          <button class="gnss-const-pill" type="button" data-hud-const="GLONASS"><span class="gnss-const-name">GLONASS</span><span class="gnss-const-cnt" id="hud-c-glo">0</span></button>
          <button class="gnss-const-pill" type="button" data-hud-const="Galileo"><span class="gnss-const-name">Galileo</span><span class="gnss-const-cnt" id="hud-c-gal">0</span></button>
          <button class="gnss-const-pill" type="button" data-hud-const="BeiDou"><span class="gnss-const-name">BeiDou</span><span class="gnss-const-cnt" id="hud-c-bds">0</span></button>
        </div>
        <div class="gnss-hud-body">
          <canvas id="gnss-skyplot" width="192" height="192" title="Click any satellite dot to inspect origin &amp; constellation"></canvas>
          <div class="gnss-hud-stats">
            <div class="gnss-stat-row"><span>Locked</span><strong id="hud-sats-locked">--</strong></div>
            <div class="gnss-stat-row"><span>NLOS Blocked</span><strong id="hud-sats-nlos">0</strong></div>
            <div class="gnss-stat-row"><span>EPH (WLS)</span><strong id="hud-eph">-- m</strong></div>
            <div class="gnss-stat-row"><span>EPV (WLS)</span><strong id="hud-epv">-- m</strong></div>
            <div class="gnss-stat-row"><span>Mask</span><strong id="hud-mask">10°</strong></div>
          </div>
        </div>
        <div id="gnss-sel-box"></div>
      </div>
    </section>

    <!-- Card 2: Signal & Tracking Controls -->
    <section class="home-card" id="home-card-signal" data-home-card="signal">
      <div class="home-card-head" title="Drag to reorder or pull outside Panel">
        <span class="home-card-title-wrap">
          <svg class="mp-drag-grip" viewBox="0 0 12 12" fill="currentColor" aria-hidden="true"><circle cx="3.5" cy="2.5" r="1"/><circle cx="8.5" cy="2.5" r="1"/><circle cx="3.5" cy="6" r="1"/><circle cx="8.5" cy="6" r="1"/><circle cx="3.5" cy="9.5" r="1"/><circle cx="8.5" cy="9.5" r="1"/></svg>
          <span class="home-card-title">Signal &amp; Tracking</span>
        </span>
        <div style="display:flex;align-items:center;gap:5px;">
          <button class="home-card-close" type="button" data-home-card-close="signal" aria-label="Hide Signal &amp; Tracking">&times;</button>
        </div>
      </div>
      <div class="home-ctrl-row home-ctrl-flex">
        <div>
          <div class="home-ctrl-lbl">Signal Sine Wave (3D)</div>
        </div>
        <button id="sw-gnss-rays" class="ios-switch" type="button" aria-label="Toggle 3D Signal Sine Wave"></button>
      </div>
      <div class="home-ctrl-row home-ctrl-flex">
        <div>
          <div class="home-ctrl-lbl">Satellite Coverage</div>
        </div>
        <button id="sw-gnss-footprint" class="ios-switch" type="button" aria-label="Toggle Satellite Coverage"></button>
      </div>
      <div class="home-ctrl-row">
        <div class="home-ctrl-lbl">Elevation Mask</div>
        <div class="chip-group" style="margin-top:6px;">
          <button class="chip-btn" type="button" data-gnss-mask="5">5°</button>
          <button class="chip-btn active" type="button" data-gnss-mask="10">10°</button>
          <button class="chip-btn" type="button" data-gnss-mask="15">15°</button>
        </div>
      </div>
      <div class="home-ctrl-row">
        <div class="home-ctrl-lbl">Receiver Active SVs</div>
        <div class="chip-group" style="margin-top:6px;">
          <button class="chip-btn" type="button" data-gnss-maxch="12">12 SV</button>
          <button class="chip-btn active" type="button" data-gnss-maxch="16">16 SV</button>
          <button class="chip-btn" type="button" data-gnss-maxch="24">24 SV</button>
          <button class="chip-btn" type="button" data-gnss-maxch="0">All</button>
        </div>
      </div>
    </section>

    <!-- Card 3a: Trajectory Map -->
    <section class="home-card home-graph-card" id="home-card-ekfMap" data-home-card="ekfMap">
      <div class="home-card-head" title="Drag to reorder or pull outside Panel">
        <span class="home-card-title-wrap">
          <svg class="mp-drag-grip" viewBox="0 0 12 12" fill="currentColor" aria-hidden="true"><circle cx="3.5" cy="2.5" r="1"/><circle cx="8.5" cy="2.5" r="1"/><circle cx="3.5" cy="6" r="1"/><circle cx="8.5" cy="6" r="1"/><circle cx="3.5" cy="9.5" r="1"/><circle cx="8.5" cy="9.5" r="1"/></svg>
          <span class="home-card-title">Trajectory Map</span>
        </span>
        <button class="home-card-close" type="button" data-home-card-close="ekfMap" aria-label="Hide Trajectory Map">&times;</button>
      </div>
      <div class="ekf-panel-top">
        <div class="ekf-panel-legend">
          <span class="ekf-leg-dot">EKF</span>
          <span class="ekf-leg-line">GNSS</span>
        </div>
      </div>
      <div class="ekf-sub-slot" id="ekf-slot-ekf-map">
        <canvas class="ekf-sub-canvas map-canvas" data-ekf-grp="ekf" data-ekf-kind="map"></canvas>
      </div>
    </section>

    <!-- Card 3b: Velocity North -->
    <section class="home-card home-graph-card" id="home-card-ekfVn" data-home-card="ekfVn">
      <div class="home-card-head" title="Drag to reorder or pull outside Panel">
        <span class="home-card-title-wrap">
          <svg class="mp-drag-grip" viewBox="0 0 12 12" fill="currentColor" aria-hidden="true"><circle cx="3.5" cy="2.5" r="1"/><circle cx="8.5" cy="2.5" r="1"/><circle cx="3.5" cy="6" r="1"/><circle cx="8.5" cy="6" r="1"/><circle cx="3.5" cy="9.5" r="1"/><circle cx="8.5" cy="9.5" r="1"/></svg>
          <span class="home-card-title">Velocity North</span>
        </span>
        <button class="home-card-close" type="button" data-home-card-close="ekfVn" aria-label="Hide Velocity North">&times;</button>
      </div>
      <div class="ekf-panel-top">
        <div class="ekf-panel-legend">
          <span class="ekf-leg-dot">EKF</span>
          <span class="ekf-leg-line">GNSS</span>
        </div>
      </div>
      <div class="ekf-sub-slot" id="ekf-slot-ekf-vN">
        <canvas class="ekf-sub-canvas" data-ekf-grp="ekf" data-ekf-kind="vN"></canvas>
      </div>
    </section>

    <!-- Card 3c: Velocity East -->
    <section class="home-card home-graph-card" id="home-card-ekfVe" data-home-card="ekfVe">
      <div class="home-card-head" title="Drag to reorder or pull outside Panel">
        <span class="home-card-title-wrap">
          <svg class="mp-drag-grip" viewBox="0 0 12 12" fill="currentColor" aria-hidden="true"><circle cx="3.5" cy="2.5" r="1"/><circle cx="8.5" cy="2.5" r="1"/><circle cx="3.5" cy="6" r="1"/><circle cx="8.5" cy="6" r="1"/><circle cx="3.5" cy="9.5" r="1"/><circle cx="8.5" cy="9.5" r="1"/></svg>
          <span class="home-card-title">Velocity East</span>
        </span>
        <button class="home-card-close" type="button" data-home-card-close="ekfVe" aria-label="Hide Velocity East">&times;</button>
      </div>
      <div class="ekf-panel-top">
        <div class="ekf-panel-legend">
          <span class="ekf-leg-dot">EKF</span>
          <span class="ekf-leg-line">GNSS</span>
        </div>
      </div>
      <div class="ekf-sub-slot" id="ekf-slot-ekf-vE">
        <canvas class="ekf-sub-canvas" data-ekf-grp="ekf" data-ekf-kind="vE"></canvas>
      </div>
    </section>

    <!-- Card 3d: Velocity Down -->
    <section class="home-card home-graph-card" id="home-card-ekfVd" data-home-card="ekfVd">
      <div class="home-card-head" title="Drag to reorder or pull outside Panel">
        <span class="home-card-title-wrap">
          <svg class="mp-drag-grip" viewBox="0 0 12 12" fill="currentColor" aria-hidden="true"><circle cx="3.5" cy="2.5" r="1"/><circle cx="8.5" cy="2.5" r="1"/><circle cx="3.5" cy="6" r="1"/><circle cx="8.5" cy="6" r="1"/><circle cx="3.5" cy="9.5" r="1"/><circle cx="8.5" cy="9.5" r="1"/></svg>
          <span class="home-card-title">Velocity Down</span>
        </span>
        <button class="home-card-close" type="button" data-home-card-close="ekfVd" aria-label="Hide Velocity Down">&times;</button>
      </div>
      <div class="ekf-panel-top">
        <div class="ekf-panel-legend">
          <span class="ekf-leg-dot">EKF</span>
          <span class="ekf-leg-line">GNSS</span>
        </div>
      </div>
      <div class="ekf-sub-slot" id="ekf-slot-ekf-vD">
        <canvas class="ekf-sub-canvas" data-ekf-grp="ekf" data-ekf-kind="vD"></canvas>
      </div>
    </section>

    <!-- Card 3e: Height (Altitude) -->
    <section class="home-card home-graph-card" id="home-card-ekfHeight" data-home-card="ekfHeight">
      <div class="home-card-head" title="Drag to reorder or pull outside Panel">
        <span class="home-card-title-wrap">
          <svg class="mp-drag-grip" viewBox="0 0 12 12" fill="currentColor" aria-hidden="true"><circle cx="3.5" cy="2.5" r="1"/><circle cx="8.5" cy="2.5" r="1"/><circle cx="3.5" cy="6" r="1"/><circle cx="8.5" cy="6" r="1"/><circle cx="3.5" cy="9.5" r="1"/><circle cx="8.5" cy="9.5" r="1"/></svg>
          <span class="home-card-title">Height (Altitude)</span>
        </span>
        <button class="home-card-close" type="button" data-home-card-close="ekfHeight" aria-label="Hide Height (Altitude)">&times;</button>
      </div>
      <div class="ekf-panel-top">
        <div class="ekf-panel-legend">
          <span class="ekf-leg-dot">EKF</span>
          <span class="ekf-leg-line">GNSS</span>
        </div>
      </div>
      <div class="ekf-sub-slot" id="ekf-slot-ekf-height">
        <canvas class="ekf-sub-canvas" data-ekf-grp="ekf" data-ekf-kind="height"></canvas>
      </div>
    </section>

  </div>
</aside>

<!-- Left-edge Liquid Glass Dock: Map, Satellite, Wind, Camera -->
<aside id="side-glass-dock" aria-label="Layer Controls">
  <div id="side-dock-glass" aria-hidden="true"></div>
  <svg id="side-dock-rim" viewBox="0 0 76 336" fill="none" aria-hidden="true">
    <path d="M 0.5 0 C 0.5 20 16 34 38 34 A 37.5 37.5 0 0 1 75.5 72 L 75.5 264 A 37.5 37.5 0 0 1 38 302 C 16 302 0.5 316 0.5 336" stroke="rgba(255, 255, 255, 0.85)" stroke-width="1.25" />
  </svg>
  <button class="dock-btn" type="button" data-panel="map" data-label="Map" aria-label="Map">
    <svg viewBox="0 0 24 24" aria-hidden="true">
      <polygon points="3 6 9 3 15 6 21 3 21 18 15 21 9 18 3 21 3 6"/>
      <line x1="9" y1="3" x2="9" y2="18"/>
      <line x1="15" y1="6" x2="15" y2="21"/>
    </svg>
  </button>
  <button class="dock-btn" type="button" data-panel="satellite" data-label="Satellite" aria-label="Satellite">
    <svg viewBox="0 0 24 24" aria-hidden="true">
      <circle cx="12" cy="12" r="2"/>
      <path d="M12 14v7"/>
      <path d="M8.5 8.5a5 5 0 0 0 0 7"/>
      <path d="M15.5 8.5a5 5 0 0 1 0 7"/>
      <path d="M5.6 5.6a9 9 0 0 0 0 12.8"/>
      <path d="M18.4 5.6a9 9 0 0 1 0 12.8"/>
    </svg>
  </button>
  <button class="dock-btn" type="button" data-panel="wind" data-label="Wind" aria-label="Wind">
    <svg viewBox="0 0 24 24" aria-hidden="true">
      <path d="M17.7 7.7A2.5 2.5 0 1 1 19.5 12H3"/>
      <path d="M9.6 4.6A2 2 0 1 1 11 8H3"/>
      <path d="M12.6 19.4A2 2 0 1 0 14 16H3"/>
    </svg>
  </button>
  <button id="dock-btn-camera" class="dock-btn locked" type="button" data-label="Camera (Start Mission First)" aria-label="Drone 3D Camera" aria-disabled="true">
    <svg class="icon-cam-on" viewBox="0 0 24 24" aria-hidden="true">
      <path d="M15 8a2 2 0 0 0-2-2H5a2 2 0 0 0-2 2v8a2 2 0 0 0 2 2h8a2 2 0 0 0 2-2v-2.2l5 2.7V5.5l-5 2.7Z"/>
    </svg>
    <svg class="icon-cam-off" viewBox="0 0 24 24" aria-hidden="true">
      <path d="M10.6 6H13a2 2 0 0 1 2 2v2.2l5-2.7v9l-2.6-1.4"/>
      <path d="M15 16a2 2 0 0 1-2 2H5a2 2 0 0 1-2-2V8a2 2 0 0 1 2-2h.8"/>
      <line x1="2.5" y1="2.5" x2="21.5" y2="21.5"/>
    </svg>
  </button>
</aside>

<!-- Home 3D Simulation Control Bar (Start / Stop / End) -->
<div id="sim-control-bar" role="region" aria-label="Drone Simulation Controls">
  <div class="sim-telem-strip">
    <div class="sim-telem-group">
      <span class="sim-telem-accent" id="sim-stat-spd">0.0 m/s</span>
      <span>·</span>
      <span id="sim-stat-alt">0 m AGL</span>
      <span>·</span>
      <span id="sim-stat-asl">0 m ASL</span>
    </div>
    <div class="sim-telem-group">
      <span class="sim-src-badge" id="sim-stat-src">KINEMATIC</span>
      <span id="sim-stat-time" title="Click to jump to exact MM:SS or seconds">00:00 / 00:00</span>
    </div>
  </div>
  <div id="sim-prog-track" class="sim-prog-track" title="Click or drag to scrub mission time">
    <div class="sim-prog-rail"><div id="sim-prog-fill"></div></div>
    <div id="sim-prog-thumb"></div>
    <div id="sim-prog-tip">00:00</div>
  </div>
  <div class="sim-btn-row">
    <button id="sim-btn-start" class="sim-btn sim-btn-start" type="button">
      <svg viewBox="0 0 12 12"><polygon points="2.5,1.5 10.5,6 2.5,10.5"/></svg>
      <span>Start</span>
    </button>
    <button id="sim-btn-stop" class="sim-btn" type="button" disabled>
      <svg viewBox="0 0 12 12"><rect x="2" y="2" width="3" height="8" rx="0.6"/><rect x="7" y="2" width="3" height="8" rx="0.6"/></svg>
      <span>Stop</span>
    </button>
    <button id="sim-btn-end" class="sim-btn sim-btn-end" type="button" disabled>
      <svg viewBox="0 0 12 12"><rect x="2.2" y="2.2" width="7.6" height="7.6" rx="1.2"/></svg>
      <span>End</span>
    </button>
    <button id="sim-btn-speed" class="sim-btn sim-btn-speed" type="button" title="Simulation Speed (1x / 2x / 5x)">1x</button>
  </div>
</div>

<!-- Minimal Tactical 3D Drone Camera (FPV) HUD -->
<div id="fpv-hud-overlay" aria-live="polite">
  <div class="fpv-corner fpv-c-tl"></div>
  <div class="fpv-corner fpv-c-tr"></div>
  <div class="fpv-corner fpv-c-bl"></div>
  <div class="fpv-corner fpv-c-br"></div>
  <div class="fpv-reticle">
    <div id="fpv-horizon-bar">
      <div class="fpv-pitch-tick t-up"></div>
      <div class="fpv-pitch-tick t-dn"></div>
    </div>
    <div class="fpv-center-dot"></div>
  </div>
  <div class="fpv-top-badge">
    <span class="fpv-live-dot"></span>
    <span id="fpv-cam-label">ONBOARD DRONE CAM · FOV 60° · TILT -8°</span>
    <button id="fpv-exit-btn" type="button">Chase View</button>
  </div>
  <div class="fpv-hint-pill">Scroll: Gimbal Tilt · Drag: Look Around</div>
  <div class="fpv-telemetry-card">
    <div><span class="k">HDG</span><span class="o" id="fpv-hdg">000°</span> &nbsp; <span class="k">SPD</span><span class="o" id="fpv-spd">0.0 m/s</span></div>
    <div><span class="k">ALT AGL</span><span id="fpv-agl">0.0 m</span> &nbsp; <span class="k">MSL</span><span id="fpv-msl">0.0 m</span></div>
    <div><span class="k">TERRAIN</span><span id="fpv-terr">0.0 m</span> &nbsp; <span class="k">ATT</span><span id="fpv-att">R 0.0° · P 0.0°</span></div>
    <div><span class="k">WGS84</span><span id="fpv-coord">0.000000, 0.000000</span></div>
  </div>
</div>

<!-- Frosted Popover Panel -->
<div id="dock-popover" role="dialog" aria-label="Settings Panel">
  <!-- 1. MAP PANEL -->
  <div class="pop-section" id="panel-map">
    <div id="map-opts-home">
      <div class="pop-row">
        <div class="pop-title">Map Theme</div>
        <div class="chip-group">
          <button class="chip-btn active" type="button" data-theme="dark">Dark 3D</button>
          <button class="chip-btn" type="button" data-theme="light">Light 3D</button>
        </div>
      </div>
      <div class="pop-row pop-row-flex">
        <div>
          <div class="pop-title">GeoColor Earth</div>
        </div>
        <button id="sw-geocolor" class="ios-switch on" type="button" aria-label="Toggle GeoColor Earth"></button>
      </div>
      <div class="pop-row pop-row-flex">
        <div>
          <div class="pop-title trees-title-row">
            <span>3D Trees</span>
            <span id="trees-loading-spinner" class="trees-spinner" aria-hidden="true" title="Loading 3D trees...">
              <svg viewBox="0 0 20 20" fill="none">
                <circle class="ts-track" cx="10" cy="10" r="7.5" stroke-width="2.2" />
                <circle class="ts-arc" cx="10" cy="10" r="7.5" stroke-width="2.2" />
              </svg>
            </span>
          </div>
        </div>
        <button id="sw-trees" class="ios-switch on" type="button" aria-label="Toggle 3D Trees"></button>
      </div>
    </div>
    <div id="map-opts-mission" style="display:none">
      <div class="pop-row">
        <div class="pop-title">Mission 2D Map</div>
        <div class="pop-sub" id="pop-mission-map-sub">Tactical Sand — golden relief &amp; slate-blue ocean</div>
        <div class="chip-group">
          <button class="chip-btn active" type="button" data-mission-map="tactical_sand">Tactical Sand</button>
          <button class="chip-btn" type="button" data-mission-map="google_terrain">Topography</button>
          <button class="chip-btn" type="button" data-mission-map="google_hybrid">Satellite</button>
        </div>
      </div>
    </div>
  </div>

  <!-- 2. SATELLITE PANEL -->
  <div class="pop-section" id="panel-satellite">
    <div class="pop-row pop-row-flex">
      <div>
        <div class="pop-title">Live GNSS Satellites</div>
        <div class="pop-sub" id="pop-gnss-sub">126 active GNSS satellites in real time</div>
      </div>
      <button id="sw-gnss" class="ios-switch on" type="button" aria-label="Toggle Live GNSS Satellites"></button>
    </div>
    <div class="pop-row">
      <div class="pop-title">Constellation</div>
      <div class="chip-group">
        <button class="chip-btn active" type="button" data-gnss-const="ALL">All</button>
        <button class="chip-btn" type="button" data-gnss-const="GPS">GPS</button>
        <button class="chip-btn" type="button" data-gnss-const="GLONASS">GLONASS</button>
        <button class="chip-btn" type="button" data-gnss-const="Galileo">Galileo</button>
        <button class="chip-btn" type="button" data-gnss-const="BeiDou">BeiDou</button>
      </div>
    </div>
    <div class="pop-row">
      <div class="pop-title">Orbit Track</div>
      <div class="chip-group">
        <button class="chip-btn active" type="button" data-track-mode="arc">Arc</button>
        <button class="chip-btn" type="button" data-track-mode="full">Full 12h</button>
        <button class="chip-btn" type="button" data-track-mode="off">Off</button>
      </div>
    </div>
  </div>

  <!-- 3. WIND PANEL -->
  <div class="pop-section" id="panel-wind">
    <div class="pop-row pop-row-flex">
      <div>
        <div class="pop-title">Live Wind</div>
        <div class="pop-sub">Open-Meteo global wind streamlines</div>
      </div>
      <button id="sw-wind" class="ios-switch on" type="button" aria-label="Toggle Live Wind"></button>
    </div>
    <div class="pop-row">
      <div class="pop-title trees-title-row">
        <span>Map Center Wind Data</span>
        <span id="wind-loading-spinner" class="trees-spinner" aria-hidden="true" title="Loading wind data...">
          <svg viewBox="0 0 20 20" fill="none">
            <circle class="ts-track" cx="10" cy="10" r="7.5" stroke-width="2.2" />
            <circle class="ts-arc" cx="10" cy="10" r="7.5" stroke-width="2.2" />
          </svg>
        </span>
      </div>
      <div class="wind-metric-grid">
        <div class="wind-metric-box">
          <div class="wind-metric-val" id="pop-wind-spd">-- m/s</div>
          <div class="wind-metric-lbl" id="pop-wind-kmh">-- km/h</div>
        </div>
        <div class="wind-metric-box">
          <div class="wind-metric-val" id="pop-wind-dir">--°</div>
          <div class="wind-metric-lbl" id="pop-wind-gust">Gust -- m/s</div>
        </div>
      </div>
    </div>
  </div>
</div>

<!-- iPhone Liquid Glass "Panel" Switcher (bottom-right of Mission 2D map viewport) -->
<div id="mp-panel-wrap">
  <div id="mp-panel-menu" role="menu" aria-label="Mission Panels">
    <div class="mp-pm-head">Panel</div>
    <button class="mp-pm-item" type="button" role="menuitemcheckbox" aria-checked="false" data-mp-panel-toggle="basemap">
      <div class="mp-pm-label">Base Map</div>
      <span class="mp-pm-check" aria-hidden="true">
        <svg viewBox="0 0 24 24"><polyline points="20 6 9 17 4 12"/></svg>
      </span>
    </button>
    <button class="mp-pm-item" type="button" role="menuitemcheckbox" aria-checked="false" data-mp-panel-toggle="global">
      <div class="mp-pm-label">Global Parameters</div>
      <span class="mp-pm-check" aria-hidden="true">
        <svg viewBox="0 0 24 24"><polyline points="20 6 9 17 4 12"/></svg>
      </span>
    </button>
    <button class="mp-pm-item" type="button" role="menuitemcheckbox" aria-checked="false" data-mp-panel-toggle="home">
      <div class="mp-pm-label">Home Location</div>
      <span class="mp-pm-check" aria-hidden="true">
        <svg viewBox="0 0 24 24"><polyline points="20 6 9 17 4 12"/></svg>
      </span>
    </button>
    <button class="mp-pm-item" type="button" role="menuitemcheckbox" aria-checked="false" data-mp-panel-toggle="command">
      <div class="mp-pm-label">Command</div>
      <span class="mp-pm-check" aria-hidden="true">
        <svg viewBox="0 0 24 24"><polyline points="20 6 9 17 4 12"/></svg>
      </span>
    </button>
    <button class="mp-pm-item" type="button" role="menuitemcheckbox" aria-checked="false" data-mp-panel-toggle="table">
      <div class="mp-pm-label">Route Table</div>
      <span class="mp-pm-check" aria-hidden="true">
        <svg viewBox="0 0 24 24"><polyline points="20 6 9 17 4 12"/></svg>
      </span>
    </button>
  </div>
  <button id="mp-panel-btn" type="button" aria-haspopup="true" aria-expanded="false">
    <svg viewBox="0 0 24 24" aria-hidden="true">
      <rect x="3" y="4" width="18" height="16" rx="3"/>
      <line x1="15" y1="4" x2="15" y2="20"/>
      <line x1="3" y1="14" x2="15" y2="14"/>
    </svg>
    <span>Panel</span>
    <span id="mp-panel-badge">0</span>
  </button>
</div>

<!-- Drag-to-resize split handles (double-click to reset) -->
<div id="mp-resize-sidebar" title="Drag to resize sidebar (double-click to reset)"></div>
<div id="mp-resize-table" title="Drag to resize route table (double-click to reset)"></div>

<!-- Mission Mode Right Sidebar (FireTrace Light Inspector) -->
<aside id="mission-sidebar" aria-label="Mission Parameters">
  <div class="mp-side-header">
    <div class="mp-side-brand">
      <span class="mp-brand-dot"></span>
      <span class="mp-side-title">Mission Plan</span>
    </div>
    <span class="mp-count-pill" id="mp-side-wp-pill">0 WP</span>
  </div>

  <div class="mp-side-scroll" id="mp-right-cards">
    <!-- Base Map (Visual Real Map Thumbnails) -->
    <section class="mp-card" id="mp-card-basemap" data-mp-card="basemap">
      <div class="mp-card-head" title="Drag to reorder card">
        <span class="mp-card-title-wrap">
          <svg class="mp-drag-grip" viewBox="0 0 12 12" fill="currentColor" aria-hidden="true"><circle cx="3.5" cy="2.5" r="1"/><circle cx="8.5" cy="2.5" r="1"/><circle cx="3.5" cy="6" r="1"/><circle cx="8.5" cy="6" r="1"/><circle cx="3.5" cy="9.5" r="1"/><circle cx="8.5" cy="9.5" r="1"/></svg>
          <span class="mp-card-title">Base Map</span>
        </span>
      </div>
      <div class="mp-basemap-grid">
        <button class="mp-bm-card active" type="button" data-mission-map="tactical_sand">
          <div class="mp-bm-thumb">
            <img src="./assets/thumbs/tactical_sand.jpg" alt="Tactical Sand preview" loading="lazy">
            <span class="mp-bm-check" aria-hidden="true"><svg viewBox="0 0 24 24"><polyline points="20 6 9 17 4 12"/></svg></span>
          </div>
          <span class="mp-bm-label">Tactical Sand</span>
        </button>
        <button class="mp-bm-card" type="button" data-mission-map="google_terrain">
          <div class="mp-bm-thumb">
            <img src="./assets/thumbs/topography.jpg" alt="Topography preview" loading="lazy">
            <span class="mp-bm-check" aria-hidden="true"><svg viewBox="0 0 24 24"><polyline points="20 6 9 17 4 12"/></svg></span>
          </div>
          <span class="mp-bm-label">Topography</span>
        </button>
        <button class="mp-bm-card" type="button" data-mission-map="google_hybrid">
          <div class="mp-bm-thumb">
            <img src="./assets/thumbs/satellite.jpg" alt="Satellite preview" loading="lazy">
            <span class="mp-bm-check" aria-hidden="true"><svg viewBox="0 0 24 24"><polyline points="20 6 9 17 4 12"/></svg></span>
          </div>
          <span class="mp-bm-label">Satellite</span>
        </button>
      </div>
    </section>

    <!-- Global Parameters -->
    <section class="mp-card" id="mp-card-global" data-mp-card="global">
      <div class="mp-card-head" title="Drag to reorder card">
        <span class="mp-card-title-wrap">
          <svg class="mp-drag-grip" viewBox="0 0 12 12" fill="currentColor" aria-hidden="true"><circle cx="3.5" cy="2.5" r="1"/><circle cx="8.5" cy="2.5" r="1"/><circle cx="3.5" cy="6" r="1"/><circle cx="8.5" cy="6" r="1"/><circle cx="3.5" cy="9.5" r="1"/><circle cx="8.5" cy="9.5" r="1"/></svg>
          <span class="mp-card-title">Global Parameters</span>
        </span>
      </div>
      <div class="mp-field-grid">
        <div class="mp-field">
          <label for="mp-default-alt">Default Alt (m)</label>
          <input id="mp-default-alt" class="mp-input" type="number" step="5" min="0" value="100">
        </div>
        <div class="mp-field">
          <label for="mp-cruise-speed">Cruise Speed (m/s)</label>
          <input id="mp-cruise-speed" class="mp-input" type="number" step="1" min="1" value="15">
        </div>
        <div class="mp-field">
          <label for="mp-wp-radius">WP Radius (m)</label>
          <input id="mp-wp-radius" class="mp-input" type="number" step="5" min="1" value="30">
        </div>
        <div class="mp-field">
          <label for="mp-loiter-radius">Loiter Radius (m)</label>
          <input id="mp-loiter-radius" class="mp-input" type="number" step="5" min="5" value="45">
        </div>
        <div class="mp-field full">
          <label>Altitude Frame</label>
          <div class="mp-seg-toggle" id="mp-frame-toggle">
            <button class="mp-seg-btn active" type="button" data-mp-frame="Relative">Relative</button>
            <button class="mp-seg-btn" type="button" data-mp-frame="Absolute">Absolute</button>
          </div>
        </div>
      </div>
    </section>

    <!-- Home Location -->
    <section class="mp-card" id="mp-card-home" data-mp-card="home">
      <div class="mp-card-head" title="Drag to reorder card">
        <span class="mp-card-title-wrap">
          <svg class="mp-drag-grip" viewBox="0 0 12 12" fill="currentColor" aria-hidden="true"><circle cx="3.5" cy="2.5" r="1"/><circle cx="8.5" cy="2.5" r="1"/><circle cx="3.5" cy="6" r="1"/><circle cx="8.5" cy="6" r="1"/><circle cx="3.5" cy="9.5" r="1"/><circle cx="8.5" cy="9.5" r="1"/></svg>
          <span class="mp-card-title">Home Location (H)</span>
        </span>
        <button id="mp-btn-set-home" class="mp-mini-btn" type="button">Set Home</button>
      </div>
      <div class="mp-home-coords">
        <div class="mp-home-stat"><span>Latitude</span><input id="mp-home-lat" class="mp-home-input" type="number" step="0.000001" placeholder="Not set" /></div>
        <div class="mp-home-stat"><span>Longitude</span><input id="mp-home-lon" class="mp-home-input" type="number" step="0.000001" placeholder="Not set" /></div>
      </div>
    </section>

    <!-- Map Click Command -->
    <section class="mp-card" id="mp-card-command" data-mp-card="command">
      <div class="mp-card-head" title="Drag to reorder card">
        <span class="mp-card-title-wrap">
          <svg class="mp-drag-grip" viewBox="0 0 12 12" fill="currentColor" aria-hidden="true"><circle cx="3.5" cy="2.5" r="1"/><circle cx="8.5" cy="2.5" r="1"/><circle cx="3.5" cy="6" r="1"/><circle cx="8.5" cy="6" r="1"/><circle cx="3.5" cy="9.5" r="1"/><circle cx="8.5" cy="9.5" r="1"/></svg>
          <span class="mp-card-title">Map Click Command</span>
        </span>
      </div>
      <div class="mp-cmd-grid" id="mp-cmd-palette">
        <button class="mp-cmd-chip active" type="button" data-draw-cmd="WAYPOINT">WAYPOINT</button>
        <button class="mp-cmd-chip" type="button" data-draw-cmd="TAKEOFF">TAKEOFF</button>
        <button class="mp-cmd-chip" type="button" data-draw-cmd="LOITER_TURNS">LOITER_TURNS</button>
        <button class="mp-cmd-chip" type="button" data-draw-cmd="LOITER_TIME">LOITER_TIME</button>
        <button class="mp-cmd-chip" type="button" data-draw-cmd="DELAY">DELAY</button>
        <button class="mp-cmd-chip" type="button" data-draw-cmd="RETURN_TO_LAUNCH">RTL</button>
        <button class="mp-cmd-chip" type="button" data-draw-cmd="LAND">LAND</button>
        <button class="mp-cmd-chip" type="button" data-draw-cmd="CONDITION_YAW">COND_YAW</button>
      </div>
      <div class="mp-hint" id="mp-draw-hint">Click the 2D map to add <strong>WAYPOINT</strong>. Drag pins to reposition.</div>
    </section>

    <div id="mp-status-toast"></div>
  </div>

  <!-- Action Buttons -->
  <div class="mp-side-footer">
    <input id="mp-file-input" type="file" accept=".ulg,.waypoints,.txt" style="display:none">
    <div class="mp-action-row">
      <button id="mp-btn-upload" class="mp-btn mp-btn-secondary" type="button">
        <svg viewBox="0 0 24 24"><path d="M21 15v4a2 2 0 0 1-2 2H5a2 2 0 0 1-2-2v-4"/><polyline points="17 8 12 3 7 8"/><line x1="12" y1="3" x2="12" y2="15"/></svg>
        <span>Upload (.ulg / .waypoints)</span>
      </button>
      <button id="mp-btn-clear" class="mp-btn mp-btn-danger" type="button" title="Clear all waypoints">Clear</button>
    </div>
    <button id="mp-btn-save-3d" class="mp-btn mp-btn-primary" type="button">
      <svg viewBox="0 0 24 24"><path d="M12 2.75 4.25 7.2v9.6L12 21.25l7.75-4.45V7.2L12 2.75Z"/><path d="M4.25 7.2 12 11.65 19.75 7.2"/><path d="M12 11.65v9.6"/></svg>
      <span>Save &amp; Open in 3D Map</span>
    </button>
  </div>
</aside>

<!-- Mission Mode Bottom Route Table Dock -->
<section id="mission-table-dock" aria-label="Mission Route Table">
  <div class="mp-table-bar">
    <div class="mp-table-bar-left">
      <span class="mp-table-heading">Route Table</span>
      <div class="mp-summary-chips">
        <span>Dist: <b class="orange" id="mp-sum-dist">0 m</b></span>
        <span>·</span>
        <span>Duration: <b id="mp-sum-time">0m 00s</b></span>
        <span>·</span>
        <span>Frame: <b id="mp-sum-frame">Relative</b></span>
      </div>
    </div>
    <div class="mp-table-bar-right">
      <button id="mp-btn-add-row" class="mp-mini-btn" type="button">+ Add Row</button>
    </div>
  </div>
  <div class="mp-table-wrap">
    <table id="mp-route-table">
      <colgroup id="mp-route-colgroup">
        <col data-col-key="no" style="width:48px">
        <col data-col-key="cmd" style="width:158px">
        <col data-col-key="lat" style="width:118px">
        <col data-col-key="lon" style="width:124px">
        <col data-col-key="alt" style="width:82px">
        <col data-col-key="param" style="width:154px">
        <col data-col-key="dist" style="width:82px">
        <col data-col-key="az" style="width:68px">
        <col data-col-key="act" style="width:102px">
      </colgroup>
      <thead>
        <tr>
          <th data-col-idx="0">No.<span class="mp-col-resizer" title="Drag to resize column (double-click to reset)"></span></th>
          <th data-col-idx="1">Command<span class="mp-col-resizer" title="Drag to resize column (double-click to reset)"></span></th>
          <th data-col-idx="2">Lat<span class="mp-col-resizer" title="Drag to resize column (double-click to reset)"></span></th>
          <th data-col-idx="3">Lon<span class="mp-col-resizer" title="Drag to resize column (double-click to reset)"></span></th>
          <th data-col-idx="4">Alt (m)<span class="mp-col-resizer" title="Drag to resize column (double-click to reset)"></span></th>
          <th data-col-idx="5">Param (Radius / Turns / Sec)<span class="mp-col-resizer" title="Drag to resize column (double-click to reset)"></span></th>
          <th data-col-idx="6">Dist (m)<span class="mp-col-resizer" title="Drag to resize column (double-click to reset)"></span></th>
          <th data-col-idx="7">AZ (°)<span class="mp-col-resizer" title="Drag to resize column (double-click to reset)"></span></th>
          <th data-col-idx="8">Actions</th>
        </tr>
      </thead>
      <tbody id="mp-route-tbody">
        <tr><td colspan="9" class="mp-empty-state">Click the 2D map above to start building a mission route, or click <strong>Upload (.ulg / .waypoints)</strong>.</td></tr>
      </tbody>
    </table>
  </div>
</section>

<div id="mode-transition-veil" aria-hidden="true"></div>
<!-- Attack Mode Inspector Card & 0-100% Environment Sync Progress Bar -->
<aside id="attack-sidebar" aria-label="Attack Environment">
  <div class="atk-head">
    <span class="atk-title-wrap"><span class="atk-dot"></span><span>Attack Mode</span></span>
  </div>
  <div class="atk-tabs" role="tablist">
    <button class="atk-tab-btn active" type="button" data-attack-tab="emitter">Propagation</button>
    <button class="atk-tab-btn" type="button" data-attack-tab="rf">Correlator</button>
    <button class="atk-tab-btn" type="button" data-attack-tab="telemetry">Tracking Loop</button>
  </div>

  <div class="atk-scroll">
  <!-- TAB 1: EMITTER -->
  <div class="atk-tab-pane active" id="atk-pane-emitter">
    <div class="atk-card" data-atk-card="map-view">
      <div class="atk-card-head" title="Drag to reorder or pull outside Panel">
        <span class="atk-card-title-wrap">
          <svg class="mp-drag-grip" viewBox="0 0 12 12" fill="currentColor" aria-hidden="true"><circle cx="3.5" cy="2.5" r="1"/><circle cx="8.5" cy="2.5" r="1"/><circle cx="3.5" cy="6" r="1"/><circle cx="8.5" cy="6" r="1"/><circle cx="3.5" cy="9.5" r="1"/><circle cx="8.5" cy="9.5" r="1"/></svg>
          <span class="atk-lbl">Map View</span>
        </span>
      </div>
      <div class="chip-group" style="margin-top:0;">
        <button class="chip-btn active" type="button" data-attack-dim="3d">3D</button>
        <button class="chip-btn" type="button" data-attack-dim="2d">2D</button>
      </div>
    </div>
    <div class="atk-card" data-atk-card="mission-env">
      <div class="atk-card-head" title="Drag to reorder or pull outside Panel">
        <span class="atk-card-title-wrap">
          <svg class="mp-drag-grip" viewBox="0 0 12 12" fill="currentColor" aria-hidden="true"><circle cx="3.5" cy="2.5" r="1"/><circle cx="8.5" cy="2.5" r="1"/><circle cx="3.5" cy="6" r="1"/><circle cx="8.5" cy="6" r="1"/><circle cx="3.5" cy="9.5" r="1"/><circle cx="8.5" cy="9.5" r="1"/></svg>
          <span class="atk-lbl">Mission Environment</span>
        </span>
      </div>
      <div class="atk-kv"><span>Saved Route</span><strong id="attack-route-stat">No saved mission</strong></div>
      <div class="atk-kv"><span>Radio Horizon</span><strong id="attack-horizon-val">—</strong></div>
      <div class="atk-kv"><span>3D Trees Synced</span><strong id="attack-tree-count">0</strong></div>
      <button id="attack-resync-btn" class="atk-resync-btn" type="button">Sync Environment</button>
    </div>
    <div class="atk-card" data-atk-card="operator-prop">
      <div class="atk-card-head" title="Drag to reorder or pull outside Panel">
        <span class="atk-card-title-wrap">
          <svg class="mp-drag-grip" viewBox="0 0 12 12" fill="currentColor" aria-hidden="true"><circle cx="3.5" cy="2.5" r="1"/><circle cx="8.5" cy="2.5" r="1"/><circle cx="3.5" cy="6" r="1"/><circle cx="8.5" cy="6" r="1"/><circle cx="3.5" cy="9.5" r="1"/><circle cx="8.5" cy="9.5" r="1"/></svg>
          <span class="atk-lbl">Jammer &amp; Propagation</span>
        </span>
      </div>
      <div class="atk-btn-row">
        <button id="attack-place-jammer-btn" class="atk-btn-place" type="button">Place Jammer</button>
        <button id="attack-clear-jammer-btn" class="atk-btn-sec" type="button">Clear</button>
      </div>
      <div class="atk-field">
        <label for="attack-jammer-preset">Jammer Preset</label>
        <select id="attack-jammer-preset" class="atk-select">
          <option value="edm4s" selected>EDM4S SkyWiper (10W / 8 dBi / 35°)</option>
          <option value="dronegun">DroneGun Tactical (15W / 10 dBic / 30°)</option>
          <option value="helical_turret">Helical Pan-Tilt Turret (25W / 15 dBic / 20°)</option>
          <option value="pocket_omni">Pocket Omni Jammer (1W / 0 dBi / 360°)</option>
          <option value="handheld_gun">Handheld Jammer Gun (10W / 10 dBic / 35°)</option>
          <option value="long_range_helical">Long-Range Helical (20W / 15 dBic / 20°)</option>
          <option value="custom">Custom Spec</option>
        </select>
      </div>
      <div class="atk-field">
        <label for="attack-prop-model">Propagation Model</label>
        <select id="attack-prop-model" class="atk-select">
          <option value="3D_LOS" selected>Free Space &amp; Blockage</option>
          <option value="FREE_SPACE">Free Space (FSPL)</option>
          <option value="HATA_URBAN_SMALL_MED_CITY">Hata Urban (Small/Med)</option>
          <option value="HATA_URBAN_LARGE_CITY">Hata Urban (Large)</option>
          <option value="HATA_SUBURBAN">Hata Suburban</option>
          <option value="HATA_OPEN_AREA">Hata Open Area</option>
          <option value="ERCEG_HILLY_MOD_HEAVY_TREE">Erceg Hilly / Heavy</option>
          <option value="ERCEG_HILLY_LIGHT_TREE">Erceg Hilly / Light</option>
          <option value="ERCEG_FLAT_LIGHT_TREE">Erceg Flat / Light</option>
        </select>
      </div>
      <div class="atk-field-grid">
        <div class="atk-field">
          <label for="attack-tx-power">TX Power (W)</label>
          <input id="attack-tx-power" class="atk-input" type="number" min="0.01" max="10000" step="0.5" value="10" />
        </div>
        <div class="atk-field">
          <label for="attack-ant-gain">Antenna Gain (dBic)</label>
          <input id="attack-ant-gain" class="atk-input" type="number" min="-20" max="40" step="0.5" value="6" />
        </div>
      </div>
      <div class="atk-field">
        <label for="attack-jammer-height">Height AGL (m)</label>
        <input id="attack-jammer-height" class="atk-input" type="number" min="0.5" max="300" step="0.5" value="2" />
      </div>
      <div class="atk-toggle-row">
        <span>In Leaf (+30% dB)</span>
        <button class="ios-switch on" id="attack-in-leaf" type="button" role="switch" aria-checked="true"></button>
      </div>
      <div class="atk-toggle-row">
        <span>Live Keyboard Aiming (↑↓←→)</span>
        <button class="ios-switch" id="attack-live-aim-toggle" type="button" role="switch" aria-checked="false"></button>
      </div>
    </div>
    <div class="atk-card" data-atk-card="prop-summary">
      <div class="atk-card-head" title="Drag to reorder or pull outside Panel">
        <span class="atk-card-title-wrap">
          <svg class="mp-drag-grip" viewBox="0 0 12 12" fill="currentColor" aria-hidden="true"><circle cx="3.5" cy="2.5" r="1"/><circle cx="8.5" cy="2.5" r="1"/><circle cx="3.5" cy="6" r="1"/><circle cx="8.5" cy="6" r="1"/><circle cx="3.5" cy="9.5" r="1"/><circle cx="8.5" cy="9.5" r="1"/></svg>
          <span class="atk-lbl">Link Budget</span>
        </span>
        <span id="attack-link-budget-spinner" class="trees-spinner" aria-hidden="true" title="Computing link budget...">
          <svg viewBox="0 0 20 20" fill="none">
            <circle class="ts-track" cx="10" cy="10" r="7.5" stroke-width="2.2" />
            <circle class="ts-arc" cx="10" cy="10" r="7.5" stroke-width="2.2" />
          </svg>
        </span>
      </div>
      <div class="atk-kv"><span>Jammer Pos</span><strong id="attack-jammer-pos">Not placed</strong></div>
      <div class="atk-kv"><span>Slant Range</span><strong id="attack-slant-range">—</strong></div>
      <div class="atk-kv"><span>LOS Horizon</span><strong id="attack-prop-horizon">—</strong></div>
      <div class="atk-kv"><span>Veg. Depth</span><strong id="attack-veg-depth">—</strong></div>
      <div class="atk-kv"><span>Buildings Hit</span><strong id="attack-bldg-hits">—</strong></div>
      <div class="atk-kv"><span>Path Loss (dB)</span><strong id="attack-prop-path-loss">—</strong></div>
      <div class="atk-kv"><span>Blockage Loss (dB)</span><strong id="attack-prop-block-loss">—</strong></div>
      <div class="atk-kv"><span>Incident Jr (dBW)</span><strong id="attack-prop-jr">—</strong></div>
      <div class="atk-kv"><span>Threat Radius</span><strong id="attack-threat-radius">—</strong></div>
    </div>
  </div>

  <!-- TAB 2: RF SIGNAL -->
  <div class="atk-tab-pane" id="atk-pane-rf">
    <div class="atk-card" data-atk-card="signal-antenna">
      <div class="atk-card-head" title="Drag to reorder or pull outside Panel">
        <span class="atk-card-title-wrap">
          <svg class="mp-drag-grip" viewBox="0 0 12 12" fill="currentColor" aria-hidden="true"><circle cx="3.5" cy="2.5" r="1"/><circle cx="8.5" cy="2.5" r="1"/><circle cx="3.5" cy="6" r="1"/><circle cx="8.5" cy="6" r="1"/><circle cx="3.5" cy="9.5" r="1"/><circle cx="8.5" cy="9.5" r="1"/></svg>
          <span class="atk-lbl">Signal &amp; Antenna</span>
        </span>
      </div>
      <div class="atk-field">
        <label for="attack-waveform">Waveform</label>
        <select id="attack-waveform" class="atk-select">
          <option value="NARROWBAND_CW">CW (Narrowband Tone)</option>
          <option value="MATCHED_SPECTRUM">Matched Spectrum</option>
          <option value="WIDEBAND_BLWN_NULL" selected>BLWN (Null-to-Null)</option>
          <option value="WIDEBAND_BLWN_CUSTOM">BLWN (Custom BW)</option>
          <option value="WIDEBAND_PULSED">Pulsed</option>
        </select>
      </div>
      <div class="atk-field">
        <label for="attack-polarization">Polarization</label>
        <select id="attack-polarization" class="atk-select">
          <option value="RHCP" selected>RHCP</option>
          <option value="LINEAR">Linear (~3 dB mismatch)</option>
        </select>
      </div>
      <div class="atk-field-grid">
        <div class="atk-field">
          <label for="attack-freq-mhz">Frequency (MHz)</label>
          <input id="attack-freq-mhz" class="atk-input" type="number" min="100" max="6000" step="0.01" value="1575.42" />
        </div>
        <div class="atk-field">
          <label for="attack-beamwidth">Beamwidth (°)</label>
          <input id="attack-beamwidth" class="atk-input" type="number" min="5" max="360" step="1" value="35" />
        </div>
      </div>
    </div>
  </div>

  <!-- TAB 3: TELEMETRY -->
  <div class="atk-tab-pane" id="atk-pane-telemetry">
    <div class="atk-card" data-atk-card="lock-state">
      <div class="atk-card-head" title="Drag to reorder or pull outside Panel">
        <span class="atk-card-title-wrap">
          <svg class="mp-drag-grip" viewBox="0 0 12 12" fill="currentColor" aria-hidden="true"><circle cx="3.5" cy="2.5" r="1"/><circle cx="8.5" cy="2.5" r="1"/><circle cx="3.5" cy="6" r="1"/><circle cx="8.5" cy="6" r="1"/><circle cx="3.5" cy="9.5" r="1"/><circle cx="8.5" cy="9.5" r="1"/></svg>
          <span class="atk-lbl">Lock State</span>
        </span>
        <span class="atk-lock-overall" id="attack-lock-overall">IDLE</span>
      </div>
      <div class="atk-lock-grid">
        <div class="atk-lock-pill" id="attack-lock-pll"><span>PLL</span><strong>—</strong></div>
        <div class="atk-lock-pill" id="attack-lock-fll"><span>FLL</span><strong>—</strong></div>
        <div class="atk-lock-pill" id="attack-lock-dll"><span>DLL</span><strong>—</strong></div>
      </div>
    </div>
    <div class="atk-card" data-atk-card="link-budget">
      <div class="atk-card-head" title="Drag to reorder or pull outside Panel">
        <span class="atk-card-title-wrap">
          <svg class="mp-drag-grip" viewBox="0 0 12 12" fill="currentColor" aria-hidden="true"><circle cx="3.5" cy="2.5" r="1"/><circle cx="8.5" cy="2.5" r="1"/><circle cx="3.5" cy="6" r="1"/><circle cx="8.5" cy="6" r="1"/><circle cx="3.5" cy="9.5" r="1"/><circle cx="8.5" cy="9.5" r="1"/></svg>
          <span class="atk-lbl">Link Budget</span>
        </span>
      </div>
      <div class="atk-kv"><span>Slant Range</span><strong id="attack-tel-range">—</strong></div>
      <div class="atk-kv"><span>LOS Horizon</span><strong id="attack-los-status">—</strong></div>
      <div class="atk-kv"><span>EIRP</span><strong id="attack-eirp-val">—</strong></div>
      <div class="atk-kv"><span>Path / Block</span><strong id="attack-loss-val">—</strong></div>
      <div class="atk-kv"><span>Incident Jr</span><strong id="attack-jr-val">—</strong></div>
      <div class="atk-kv"><span>J/S Ratio</span><strong id="attack-js-val">—</strong></div>
      <div class="atk-kv"><span>Effective C/N0</span><strong id="attack-cn0-val">—</strong></div>
    </div>
    <div class="atk-card atk-chart-card" data-atk-card="prop-chart">
      <div class="atk-card-head" title="Drag to reorder or pull outside Panel">
        <span class="atk-card-title-wrap">
          <svg class="mp-drag-grip" viewBox="0 0 12 12" fill="currentColor" aria-hidden="true"><circle cx="3.5" cy="2.5" r="1"/><circle cx="8.5" cy="2.5" r="1"/><circle cx="3.5" cy="6" r="1"/><circle cx="8.5" cy="6" r="1"/><circle cx="3.5" cy="9.5" r="1"/><circle cx="8.5" cy="9.5" r="1"/></svg>
          <span class="atk-lbl">Propagation Loss vs. Distance</span>
        </span>
      </div>
      <div class="atk-chart-wrap">
        <canvas id="attack-prop-chart"></canvas>
      </div>
      <div class="atk-chart-legend">
        <span class="atk-leg-item"><svg width="16" height="6" viewBox="0 0 16 6"><line x1="0" y1="3" x2="16" y2="3" stroke="currentColor" stroke-width="2" /></svg>Hata</span>
        <span class="atk-leg-item"><svg width="16" height="6" viewBox="0 0 16 6"><line x1="0" y1="3" x2="16" y2="3" stroke="#CBD5E1" stroke-width="1.5" stroke-dasharray="6 4" /></svg>Erceg A</span>
        <span class="atk-leg-item"><svg width="16" height="6" viewBox="0 0 16 6"><line x1="0" y1="3" x2="16" y2="3" stroke="#94A3B8" stroke-width="1.5" stroke-dasharray="8 3 2 3" /></svg>Erceg B</span>
        <span class="atk-leg-item"><svg width="16" height="6" viewBox="0 0 16 6"><line x1="0" y1="3" x2="16" y2="3" stroke="#64748B" stroke-width="1.5" stroke-dasharray="2 4" /></svg>Erceg C</span>
        <span class="atk-leg-item"><svg width="16" height="6" viewBox="0 0 16 6"><line x1="0" y1="3" x2="16" y2="3" stroke="#475569" stroke-width="1.2" /></svg>FSPL</span>
        <span class="atk-leg-item"><span class="atk-leg-swatch" style="width:7px;height:7px;border-radius:50%;background:#FF6B2B"></span>Total Link Loss</span>
      </div>
    </div>
    <div class="atk-card" data-atk-card="models-table">
      <div class="atk-card-head" title="Drag to reorder or pull outside Panel">
        <span class="atk-card-title-wrap">
          <svg class="mp-drag-grip" viewBox="0 0 12 12" fill="currentColor" aria-hidden="true"><circle cx="3.5" cy="2.5" r="1"/><circle cx="8.5" cy="2.5" r="1"/><circle cx="3.5" cy="6" r="1"/><circle cx="8.5" cy="6" r="1"/><circle cx="3.5" cy="9.5" r="1"/><circle cx="8.5" cy="9.5" r="1"/></svg>
          <span class="atk-lbl">All Models Comparison</span>
        </span>
      </div>
      <table class="atk-prop-table">
        <thead>
          <tr><th>Model</th><th>Loss (dB)</th><th>Jr (dBW)</th></tr>
        </thead>
        <tbody id="attack-prop-tbody"></tbody>
      </table>
    </div>
  </div>
  </div>
</aside>

<div id="attack-catalog-panel" aria-label="Jammer Catalog">
  <div class="atk-cat-head">
    <div>
      <div class="atk-cat-title">Jammer Catalog</div>
      <div class="atk-cat-sub">4 Models Available</div>
    </div>
    <button id="attack-catalog-collapse" class="atk-cat-collapse-btn" type="button" title="Collapse Catalog" aria-label="Collapse Catalog">&lsaquo;</button>
  </div>
  <div class="atk-cat-list">
    <button class="atk-cat-card active" type="button" data-jammer-preset="edm4s">
      <div class="atk-cat-card-top">
        <span class="atk-cat-name">EDM4S SkyWiper</span>
        <span class="atk-cat-active-pill">ACTIVE</span>
      </div>
      <div class="atk-cat-spec">10 W · 8 dBi · 35° · Linear · BLWN</div>
      <div class="atk-cat-art" aria-hidden="true">
        <svg viewBox="0 0 120 40" fill="none"><path d="M8 22h22l6-4h28l44-8v14l-44-2H44l-5 12h-7l4-10H16l-8 4v-6z" fill="currentColor" opacity="0.72"/><rect x="44" y="10" width="16" height="5" rx="2" fill="#FF6B2B"/></svg>
      </div>
    </button>
    <button class="atk-cat-card" type="button" data-jammer-preset="dronegun">
      <div class="atk-cat-card-top">
        <span class="atk-cat-name">DroneGun Tactical</span>
        <span class="atk-cat-active-pill">ACTIVE</span>
      </div>
      <div class="atk-cat-spec">15 W · 10 dBic · 30° · RHCP · Matched</div>
      <div class="atk-cat-art" aria-hidden="true">
        <svg viewBox="0 0 120 40" fill="none"><path d="M10 20h26l8-6h62v7H62v3h38v6H50l-6 8h-8l5-10H18l-8 3V20z" fill="currentColor" opacity="0.72"/><rect x="46" y="8" width="18" height="4" rx="2" fill="#FF6B2B"/></svg>
      </div>
    </button>
    <button class="atk-cat-card" type="button" data-jammer-preset="helical_turret">
      <div class="atk-cat-card-top">
        <span class="atk-cat-name">Helical Pan-Tilt Turret</span>
        <span class="atk-cat-active-pill">ACTIVE</span>
      </div>
      <div class="atk-cat-spec">25 W · 15 dBic · 20° · RHCP · CW</div>
      <div class="atk-cat-art" aria-hidden="true">
        <svg viewBox="0 0 120 40" fill="none"><rect x="34" y="28" width="28" height="7" rx="2" fill="currentColor" opacity="0.55"/><rect x="42" y="14" width="14" height="14" rx="3" fill="currentColor" opacity="0.75"/><path d="M58 10l38-4v22l-38-4V10z" fill="currentColor" opacity="0.72"/><circle cx="96" cy="17" r="4" fill="#FF6B2B"/></svg>
      </div>
    </button>
    <button class="atk-cat-card" type="button" data-jammer-preset="pocket_omni">
      <div class="atk-cat-card-top">
        <span class="atk-cat-name">Pocket Omni Jammer</span>
        <span class="atk-cat-active-pill">ACTIVE</span>
      </div>
      <div class="atk-cat-spec">1 W · 0 dBi · 360° · Linear · CW</div>
      <div class="atk-cat-art" aria-hidden="true">
        <svg viewBox="0 0 120 40" fill="none"><ellipse cx="76" cy="28" rx="24" ry="8" fill="currentColor" opacity="0.72"/><rect x="52" y="17" width="48" height="11" rx="5" fill="currentColor" opacity="0.82"/><ellipse cx="76" cy="17" rx="24" ry="7" fill="currentColor" opacity="0.62"/><ellipse cx="76" cy="17" rx="18" ry="4.5" stroke="#FF6B2B" stroke-width="2"/></svg>
      </div>
    </button>
    <button id="attack-cat-custom-btn" class="atk-cat-custom-btn" type="button">+ Custom Spec</button>
  </div>
</div>
<button id="attack-catalog-reopen" type="button" title="Open Jammer Catalog">&rsaquo; Jammer Catalog</button>

<div id="attack-aim-hud" role="status" aria-label="Live Keyboard Aiming HUD">
  <div class="atk-aim-keys" aria-hidden="true">
    <span class="atk-aim-key up" data-aim-key="ArrowUp">&uarr;</span>
    <span class="atk-aim-key left" data-aim-key="ArrowLeft">&larr;</span>
    <span class="atk-aim-key down" data-aim-key="ArrowDown">&darr;</span>
    <span class="atk-aim-key right" data-aim-key="ArrowRight">&rarr;</span>
  </div>
  <div class="atk-aim-metrics">
    <div><span>AZ</span><strong id="atk-aim-az">0°</strong></div>
    <div><span>EL</span><strong id="atk-aim-el">10°</strong></div>
    <div><span>&Delta;&theta;</span><strong id="atk-aim-dtheta">0.0°</strong></div>
  </div>
  <span class="atk-aim-status in-beam" id="atk-aim-status">IN BEAM · LIVE</span>
</div>

<div id="attack-sync-bar" role="status" aria-live="polite">
  <div class="atk-sync-top">
    <span id="attack-sync-stage">Synchronizing 3D environment...</span>
    <span id="attack-sync-pct">0%</span>
  </div>
  <div class="atk-sync-track">
    <div id="attack-sync-fill"></div>
  </div>
</div>

<script src="./assets/satellite.min.js"></script>
<script src="./assets/three.min.js"></script>
<script src="./assets/live_layers.js"></script>
<script src="./assets/mission_planner.js"></script>
<script src="./assets/jammer_3d.js"></script>
<script src="./assets/attack_mode.js"></script>
<script src="./assets/drone_3d.js"></script>
<script src="./assets/ekf_charts.js"></script>
<script>
(() => {{
  document.body.classList.add("intro-active", "theme-dark");
  // --- 1) 3D Celestial Sphere Starfield (ikut berputar realistis sesuai rotasi kamera Bumi) ---
  // Berjalan hanya saat ruang angkasa terlihat (zoom < 7) & kamera bergerak (< 0.2 ms/frame, 0 VRAM)
  const starCanvas = document.getElementById("starfield");
  const starCtx = starCanvas ? starCanvas.getContext("2d", {{ alpha: false }}) : null;
  let starW = 1, starH = 1, starDpr = 1;

  // Bangkitkan 3200 bintang seragam pada bola langit satuan 3D (celestial sphere) sekali saja
  const STAR_COUNT = 3200;
  const starX = new Float32Array(STAR_COUNT);
  const starY = new Float32Array(STAR_COUNT);
  const starZ = new Float32Array(STAR_COUNT);
  const starSize = new Float32Array(STAR_COUNT);
  const starFill = new Array(STAR_COUNT);
  const starBright = new Uint8Array(STAR_COUNT);
  (() => {{
    let seed = 133742;
    const rand = () => {{
      seed = (seed * 1664525 + 1013904223) >>> 0;
      return seed / 4294967296;
    }};
    const tints = [
      [255, 255, 255],
      [238, 240, 255],
      [226, 224, 252],
      [255, 246, 232]
    ];
    for (let i = 0; i < STAR_COUNT; i++) {{
      const u = rand() * 2 - 1;
      const phi = rand() * Math.PI * 2;
      const s = Math.sqrt(Math.max(0, 1 - u * u));
      starX[i] = s * Math.cos(phi);
      starY[i] = s * Math.sin(phi);
      starZ[i] = u;
      const p = rand();
      const t = tints[Math.floor(rand() * tints.length)];
      let sz = 1.0, a = 0.55;
      if (p < 0.62) {{
        sz = 0.95 + rand() * 0.45;
        a = 0.36 + rand() * 0.36;
      }} else if (p < 0.91) {{
        sz = 1.35 + rand() * 0.55;
        a = 0.65 + rand() * 0.28;
      }} else {{
        sz = 1.9 + rand() * 0.7;
        a = 0.96;
        starBright[i] = 1;
      }}
      starSize[i] = sz;
      starFill[i] = `rgba(${{t[0]}},${{t[1]}},${{t[2]}},${{a.toFixed(2)}})`;
    }}
  }})();

  let lastStarCamKey = "";

  function resizeStarfield() {{
    if (!starCanvas || !starCtx) return;
    starDpr = Math.min(window.devicePixelRatio || 1, 1.25);
    starW = Math.max(1, window.innerWidth);
    starH = Math.max(1, window.innerHeight);
    starCanvas.width = Math.floor(starW * starDpr);
    starCanvas.height = Math.floor(starH * starDpr);
    starCtx.setTransform(starDpr, 0, 0, starDpr, 0, 0);
    lastStarCamKey = "";
    renderStarfield(window.__simMap);
  }}

  function renderStarfield(map) {{
    if (!starCtx) return;
    if (window.__activeViewMode === "mission") return;

    const zoom = map ? map.getZoom() : {INITIAL_ZOOM};
    const pitchDeg = map ? map.getPitch() : {INITIAL_PITCH};
    if (zoom >= 4.2) {{
      const mapWrap = document.getElementById("pymaplibregl");
      if (mapWrap && mapWrap.style.filter !== "none") mapWrap.style.filter = "none";
    }}
    // Hemat CPU saat zoom kota top-down ATAU saat simulasi drone 3D aktif di ketinggian jalan/gedung
    if (map && ((zoom >= 7.2 && pitchDeg < 45) || (window.__drone3dActiveFlight && zoom >= 12.5))) return;

    const c = map ? map.getCenter() : {{ lng: {SURABAYA_LON}, lat: {SURABAYA_LAT} }};
    const bearingDeg = map ? map.getBearing() : {INITIAL_BEARING};

    const isLightMode = document.body.classList.contains("theme-light");
    const camKey = `${{isLightMode ? "light" : "dark"}}|${{c.lng.toFixed(3)}}|${{c.lat.toFixed(3)}}|${{bearingDeg.toFixed(2)}}|${{pitchDeg.toFixed(2)}}|${{zoom.toFixed(2)}}`;
    if (camKey === lastStarCamKey) return;
    lastStarCamKey = camKey;

    // Light Mode: latar studio terang #EEF2F5 (pancaran atmosfer dirender oleh WebGL dual-color layer)
    if (isLightMode) {{
      starCtx.fillStyle = "#EEF2F5";
      starCtx.fillRect(0, 0, starW, starH);
      const mapWrapDay = document.getElementById("pymaplibregl");
      if (mapWrapDay && mapWrapDay.style.filter !== "none") {{
        mapWrapDay.style.filter = "none";
      }}
      return;
    }}

    // Dark Mode: deep obsidian orbital space backdrop (#050814)
    const spaceGrad = starCtx.createRadialGradient(
      starW * 0.5, starH * 0.52, Math.min(starW, starH) * 0.12,
      starW * 0.5, starH * 0.52, Math.max(starW, starH) * 0.78
    );
    spaceGrad.addColorStop(0, "#0C1324");
    spaceGrad.addColorStop(0.55, "#070C1A");
    spaceGrad.addColorStop(1, "#050814");
    starCtx.fillStyle = spaceGrad;
    starCtx.fillRect(0, 0, starW, starH);

    // Bangun basis kamera 3D pada bola langit dari (lon, lat, bearing, pitch)
    const DEG = Math.PI / 180;
    const lon = c.lng * DEG;
    const lat = c.lat * DEG;
    const bear = bearingDeg * DEG;
    const tilt = pitchDeg * DEG * (zoom >= 7.2 ? 0.85 : 0.55);

    const cLon = Math.cos(lon), sLon = Math.sin(lon);
    const cLat = Math.cos(lat), sLat = Math.sin(lat);

    // Vektor arah pandang kamera dari orbit menembus pusat Bumi ke bola langit di belakangnya (-r_cam)
    const fx0 = -cLat * cLon, fy0 = -cLat * sLon, fz0 = -sLat;
    // Basis lokal East & North di titik pusat peta
    const ex0 = -sLon, ey0 = cLon, ez0 = 0;
    const nx0 = -sLat * cLon, ny0 = -sLat * sLon, nz0 = cLat;

    // Rotasi bearing di bidang tangent (East, North)
    const cB = Math.cos(bear), sB = Math.sin(bear);
    const rx = ex0 * cB - nx0 * sB;
    const ry = ey0 * cB - ny0 * sB;
    const rz = ez0 * cB - nz0 * sB;

    const ux0 = ex0 * sB + nx0 * cB;
    const uy0 = ey0 * sB + ny0 * cB;
    const uz0 = ez0 * sB + nz0 * cB;

    // Terapkan pitch (miringkan arah pandang ke arah up/horizon)
    const cP = Math.cos(tilt), sP = Math.sin(tilt);
    const fwdX = fx0 * cP + ux0 * sP;
    const fwdY = fy0 * cP + uy0 * sP;
    const fwdZ = fz0 * cP + uz0 * sP;

    const upX = ux0 * cP - fx0 * sP;
    const upY = uy0 * cP - fy0 * sP;
    const upZ = uz0 * cP - fz0 * sP;

    const cx = starW * 0.5;
    const cy = starH * 0.5;
    const focal = Math.max(starW, starH) * 0.72;

    // Proyeksi 1650 bintang tajam pada bola langit 3D
    for (let i = 0; i < STAR_COUNT; i++) {{
      const x = starX[i], y = starY[i], z = starZ[i];
      const dz = x * fwdX + y * fwdY + z * fwdZ;
      if (dz <= 0.14) continue;
      const dx = x * rx + y * ry + z * rz;
      const dy = x * upX + y * upY + z * upZ;
      const sx = cx + (dx / dz) * focal;
      const sy = cy - (dy / dz) * focal;
      if (sx < -4 || sx > starW + 4 || sy < -4 || sy > starH + 4) continue;

      const sz = starSize[i];
      starCtx.fillStyle = starFill[i];
      if (starBright[i]) {{
        starCtx.beginPath();
        starCtx.arc(sx, sy, sz * 0.65, 0, Math.PI * 2);
        starCtx.fill();
      }} else {{
        starCtx.fillRect(sx - sz * 0.5, sy - sz * 0.5, sz, sz);
      }}
    }}

    // Atmosfer 3D Bola Bumi dirender oleh WebGL dual-color layer (laut biru, daratan emas) — bebas CSS drop-shadow
    const mapWrap = document.getElementById("pymaplibregl");
    if (mapWrap && mapWrap.style.filter !== "none") {{
      mapWrap.style.filter = "none";
    }}
  }}

  resizeStarfield();
  window.addEventListener("resize", resizeStarfield);

  const DARK_LOCAL_URL = "./cache/style_dark_base.json";
  const LIGHT_LOCAL_URL = "./cache/style_light_base.json";
  const DARK_REMOTE_URL = {json.dumps(OPENFREEMAP_DARK_BASE_URL)};
  const LIGHT_REMOTE_URL = {json.dumps(OPENFREEMAP_LIGHT_BASE_URL)};
  const OFM_SPRITE_URL = {json.dumps(OPENFREEMAP_SPRITE_URL)};

  let currentMode = null;
  let currentMissionMap = "tactical_sand";
  let isSwitching = false;
  let geoColorEnabled = true;
  let savedHomeCam = null;
  let savedMissionCam = null;
  window.__activeViewMode = "3d";
  const styleCache = {{ dark: null, light: null }};
  let cursorLat = {SURABAYA_LAT};
  let cursorLon = {SURABAYA_LON};
  let hudScheduled = false;
  let lastHudText = "";

  const btnDark = document.getElementById("btn-dark");
  const btnLight = document.getElementById("btn-light");
  const btnGeoColor = document.getElementById("btn-geocolor");
  const hudBox = document.getElementById("wgs84-box");

  const GEOCOLOR_SOURCE_ID = "geocolor-earth";
  const GEOCOLOR_LAYER_ID = "geocolor-earth-layer";
  const GEOCOLOR_REMOTE_URL =
    "https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/{{z}}/{{y}}/{{x}}";
  const GEOCOLOR_TILE_URL =
    window.location.origin && window.location.origin.startsWith("http")
      ? `${{window.location.origin}}/api/tiles/geocolor/{{z}}/{{y}}/{{x}}`
      : GEOCOLOR_REMOTE_URL;

  function syncGeoColorLayer(map) {{
    if (!map) return;

    if (!geoColorEnabled) {{
      // Teardown penuh source & layer agar 0 MB VRAM saat dimatikan
      if (map.getLayer(GEOCOLOR_LAYER_ID)) map.removeLayer(GEOCOLOR_LAYER_ID);
      if (map.getSource(GEOCOLOR_SOURCE_ID)) map.removeSource(GEOCOLOR_SOURCE_ID);
      return;
    }}

    if (!map.getSource(GEOCOLOR_SOURCE_ID)) {{
      map.addSource(GEOCOLOR_SOURCE_ID, {{
        type: "raster",
        tiles: [GEOCOLOR_TILE_URL],
        tileSize: 256,
        minzoom: 0,
        maxzoom: 6, // Offline-first local cache z 0..6 (tajam & cepat di skala orbital)
        attribution: "Esri / NASA Earth"
      }});
    }}

    // Sisipkan tepat di BAWAH batas negara, label peta, & satelit GNSS (orbit/ikon tetap di atas!)
    const layers = map.getStyle()?.layers || [];
    let beforeId = undefined;
    for (const l of layers) {{
      if ((l.id || "").includes("boundary") || l.type === "symbol" || (l.id || "").startsWith("gnss-")) {{
        beforeId = l.id;
        break;
      }}
    }}

    if (!map.getLayer(GEOCOLOR_LAYER_ID)) {{
      map.addLayer(
        {{
          id: GEOCOLOR_LAYER_ID,
          type: "raster",
          source: GEOCOLOR_SOURCE_ID,
          minzoom: 0,
          maxzoom: 6.2,
          paint: {{
            "raster-opacity": [
              "interpolate",
              ["linear"],
              ["zoom"],
              0, 0.96,
              4.0, 0.92,
              5.0, 0.48,
              5.8, 0.0
            ],
            "raster-contrast": 0.15,
            "raster-saturation": 0.10,
            "raster-brightness-min": 0.05,
            "raster-brightness-max": currentMode === "dark" ? 0.92 : 1.0,
            "raster-fade-duration": 0
          }}
        }},
        beforeId
      );
    }} else {{
      map.setPaintProperty(GEOCOLOR_LAYER_ID, "raster-contrast", 0.15);
      map.setPaintProperty(GEOCOLOR_LAYER_ID, "raster-saturation", 0.10);
      map.setPaintProperty(GEOCOLOR_LAYER_ID, "raster-brightness-min", 0.05);
      map.setPaintProperty(
        GEOCOLOR_LAYER_ID,
        "raster-brightness-max",
        currentMode === "dark" ? 0.92 : 1.0
      );
    }}
  }}

  document.body.classList.add("theme-dark");

  function setActiveButtons(mode, busy = false) {{
    if (btnDark) {{
      btnDark.classList.toggle("active", mode === "dark");
      btnDark.disabled = busy;
    }}
    if (btnLight) {{
      btnLight.classList.toggle("active", mode === "light");
      btnLight.disabled = busy;
    }}
  }}

  // Throttle DOM HUD agar tidak pernah mengganggu frame WebGL saat zoom cepat
  function scheduleHudUpdate(map) {{
    if (!hudBox || hudScheduled || !map) return;
    hudScheduled = true;
    requestAnimationFrame(() => {{
      hudScheduled = false;
      const pitch = map.getPitch();
      const zoom = map.getZoom();
      const txt =
        `WGS-84 | Lat: ${{cursorLat.toFixed(6)}}  Lon: ${{cursorLon.toFixed(6)}} | Pitch: ${{pitch.toFixed(1)}}° | Zoom: ${{zoom.toFixed(2)}}`;
      if (txt !== lastHudText) {{
        lastHudText = txt;
        hudBox.textContent = txt;
      }}
    }});
  }}

  async function fetchBaseStyle(isDark) {{
    const localUrl = isDark ? DARK_LOCAL_URL : LIGHT_LOCAL_URL;
    const remoteUrl = isDark ? DARK_REMOTE_URL : LIGHT_REMOTE_URL;
    try {{
      const rLocal = await fetch(localUrl);
      if (rLocal.ok) return await rLocal.json();
    }} catch (_) {{}}
    const rRemote = await fetch(remoteUrl);
    if (!rRemote.ok) throw new Error("Gagal memuat style OpenFreeMap: " + rRemote.status);
    return await rRemote.json();
  }}

  function stripRastersAndDem(style) {{
    delete style.terrain;
    if (style.sources) {{
      for (const [k, src] of Object.entries(style.sources)) {{
        if (src && (src.type === "raster" || src.type === "raster-dem")) {{
          delete style.sources[k];
        }}
      }}
    }}
    if (Array.isArray(style.layers)) {{
      style.layers = style.layers.filter((l) => {{
        if (l.type === "raster" || l.type === "hillshade") return false;
        if (l.source && style.sources && !style.sources[l.source]) return false;
        return true;
      }});
    }}
  }}

  function findFirstSymbolIndex(layers) {{
    const idx = layers.findIndex((l) => l.type === "symbol");
    return idx === -1 ? layers.length : idx;
  }}

  function makeBuilding3DLayer(isDark) {{
    return {{
      id: "building-3d-colored",
      type: "fill-extrusion",
      source: "openmaptiles",
      "source-layer": "building",
      minzoom: 13.5,
      filter: ["!", ["has", "hide_3d"]],
      paint: {{
        "fill-extrusion-base": ["coalesce", ["get", "render_min_height"], 0],
        "fill-extrusion-height": ["coalesce", ["get", "render_height"], 8],
        "fill-extrusion-opacity": 0.95,
        "fill-extrusion-vertical-gradient": isDark,
        "fill-extrusion-color": isDark
          ? [
              "step",
              ["coalesce", ["get", "render_height"], ["get", "height"], 0],
              "#759BAF",
              30, "#EAD9B7"
            ]
          : [
              "step",
              ["coalesce", ["get", "render_height"], ["get", "height"], 0],
              "#EBF2F8",
              30, "#F6E9CE"
            ]
      }}
    }};
  }}

  const BUILDING_MIN_ZOOM = 13.5;

  function makeRealTreeLayers(isDark) {{
    return [
      {{
        id: "real-trees-trunk",
        type: "fill-extrusion",
        source: "real-trees",
        minzoom: BUILDING_MIN_ZOOM,
        filter: ["==", ["get", "part"], "trunk"],
        paint: {{
          "fill-extrusion-base": ["coalesce", ["get", "base"], 0],
          "fill-extrusion-height": ["coalesce", ["get", "height"], 2],
          "fill-extrusion-color": isDark ? "#4A3728" : "#6D4C3D",
          "fill-extrusion-opacity": 0.94,
          "fill-extrusion-vertical-gradient": isDark
        }}
      }},
      {{
        id: "real-trees-canopy",
        type: "fill-extrusion",
        source: "real-trees",
        minzoom: BUILDING_MIN_ZOOM,
        filter: ["==", ["get", "part"], "canopy"],
        paint: {{
          "fill-extrusion-base": ["coalesce", ["get", "base"], 2],
          "fill-extrusion-height": ["coalesce", ["get", "height"], 6],
          "fill-extrusion-color": isDark ? "#224436" : "#3B7A57",
          "fill-extrusion-opacity": 0.92,
          "fill-extrusion-vertical-gradient": isDark
        }}
      }}
    ];
  }}

  let _treesFetchTimer = null;
  let _treesAbortCtrl = null;
  let _lastTreesKey = "";
  let _lastTreesGeoJson = {{ type: "FeatureCollection", features: [] }};
  let treesEnabled = true;

  function setTreesLoading(loading) {{
    const sp = document.getElementById("trees-loading-spinner");
    if (sp) sp.classList.toggle("active", Boolean(loading));
  }}

  function syncTreesLayerVisibility(map) {{
    if (!map) return;
    const vis = treesEnabled ? "visible" : "none";
    for (const lid of ["real-trees-trunk", "real-trees-canopy"]) {{
      if (map.getLayer(lid)) {{
        map.setLayoutProperty(lid, "visibility", vis);
      }}
    }}
  }}

  function buildTreesGeoJsonFromCompact(trees) {{
    if (!Array.isArray(trees) || trees.length === 0) {{
      return {{ type: "FeatureCollection", features: [] }};
    }}
    const M_PER_DEG = 111320.0;
    const features = new Array(trees.length * 2);
    const cosArr = new Array(8);
    const sinArr = new Array(8);
    for (let k = 0; k < 8; k++) {{
      const a = (Math.PI * 2 * k) / 8;
      cosArr[k] = Math.cos(a);
      sinArr[k] = Math.sin(a);
    }}
    let fi = 0;
    for (let i = 0; i < trees.length; i++) {{
      const item = trees[i];
      if (!item || item.length < 3) continue;
      const lon = +item[0], lat = +item[1], h = +item[2];
      const trunkH = Math.round(Math.max(1.2, h * 0.35) * 100) / 100;
      let canopyH = Math.round(h * 100) / 100;
      if (canopyH <= trunkH) canopyH = Math.round((trunkH + 0.5) * 100) / 100;
      const cosLat = Math.max(1e-6, Math.cos(lat * Math.PI / 180));
      const rT = Math.min(0.75, Math.max(0.25, 0.18 + 0.025 * h));
      const rC = Math.min(5.5, Math.max(1.4, 0.90 + 0.22 * h));
      const dLatT = rT / M_PER_DEG, dLonT = rT / (M_PER_DEG * cosLat);
      const dLatC = rC / M_PER_DEG, dLonC = rC / (M_PER_DEG * cosLat);
      const ringT = new Array(9), ringC = new Array(9);
      for (let k = 0; k < 8; k++) {{
        ringT[k] = [lon + dLonT * cosArr[k], lat + dLatT * sinArr[k]];
        ringC[k] = [lon + dLonC * cosArr[k], lat + dLatC * sinArr[k]];
      }}
      ringT[8] = ringT[0];
      ringC[8] = ringC[0];
      features[fi++] = {{
        type: "Feature",
        properties: {{ part: "trunk", base: 0, height: trunkH }},
        geometry: {{ type: "Polygon", coordinates: [ringT] }}
      }};
      features[fi++] = {{
        type: "Feature",
        properties: {{ part: "canopy", base: trunkH, height: canopyH }},
        geometry: {{ type: "Polygon", coordinates: [ringC] }}
      }};
    }}
    if (fi !== features.length) features.length = fi;
    return {{ type: "FeatureCollection", features }};
  }}

  window.__buildTreesGeoJsonFromCompact = buildTreesGeoJsonFromCompact;

  function scheduleRealTreesFetch(map, force = false, delayMs = 200) {{
    if (!map || !treesEnabled) return;
    if (_treesFetchTimer) clearTimeout(_treesFetchTimer);
    _treesFetchTimer = setTimeout(async () => {{
      if (!treesEnabled || window.__activeViewMode === "mission" || window.__activeViewMode === "attack") return;
      const src = map.getSource("real-trees");
      if (!src || typeof src.setData !== "function") return;
      if (map.getZoom() < BUILDING_MIN_ZOOM) return;

      const b = map.getBounds();
      const c = map.getCenter();
      const sb = window.__missionSyncedBounds;
      const syncedGeo = window.__missionSyncedTreesGeoJson;
      if (
        Array.isArray(sb) && sb.length === 4 &&
        syncedGeo && Array.isArray(syncedGeo.features) && syncedGeo.features.length > 0 &&
        c.lng >= sb[0] - 0.002 && c.lng <= sb[2] + 0.002 &&
        c.lat >= sb[1] - 0.002 && c.lat <= sb[3] + 0.002
      ) {{
        _lastTreesKey = "mission_synced";
        _lastTreesGeoJson = syncedGeo;
        src.setData(syncedGeo);
        setTreesLoading(false);
        return;
      }}
      // Pada pitch 3D tinggi, getBounds() memanjang ke cakrawala sehingga midpoint-nya meleset jauh dari kamera.
      // Selalu clamp bbox di sekitar map.getCenter() agar pohon di depan kamera/drone selalu terambil!
      const maxSpan = map.getZoom() >= 15.5 ? 0.012 : 0.020;
      let w = b.getWest();
      let s = b.getSouth();
      let e = b.getEast();
      let n = b.getNorth();
      if (e - w > maxSpan) {{
        w = c.lng - maxSpan * 0.5;
        e = c.lng + maxSpan * 0.5;
      }}
      if (n - s > maxSpan) {{
        s = c.lat - maxSpan * 0.5;
        n = c.lat + maxSpan * 0.5;
      }}

      const q = 0.004;
      const key = `${{Math.floor(w / q)}}_${{Math.floor(s / q)}}_${{Math.ceil(e / q)}}_${{Math.ceil(n / q)}}`;
      if (!force && key === _lastTreesKey) {{
        if (_lastTreesGeoJson && _lastTreesGeoJson.features && _lastTreesGeoJson.features.length > 0) {{
          src.setData(_lastTreesGeoJson);
        }}
        return;
      }}

      if (_treesAbortCtrl) {{
        try {{ _treesAbortCtrl.abort(); }} catch (_) {{}}
      }}
      const myCtrl = new AbortController();
      _treesAbortCtrl = myCtrl;
      setTreesLoading(true);
      try {{
        const url = `/api/trees?west=${{w.toFixed(5)}}&south=${{s.toFixed(5)}}&east=${{e.toFixed(5)}}&north=${{n.toFixed(5)}}`;
        const resp = await fetch(url, {{ signal: myCtrl.signal }});
        if (!resp.ok) return;
        const payload = await resp.json();
        let geo = null;
        if (payload && Array.isArray(payload.trees)) {{
          geo = buildTreesGeoJsonFromCompact(payload.trees);
        }} else if (payload && payload.type === "FeatureCollection") {{
          geo = payload;
        }}
        if (geo) {{
          _lastTreesKey = key;
          _lastTreesGeoJson = geo;
          const liveSrc = map.getSource("real-trees");
          if (liveSrc && typeof liveSrc.setData === "function") {{
            liveSrc.setData(geo);
          }}
        }}
      }} catch (err) {{
        if (err && err.name === "AbortError") return;
      }} finally {{
        if (_treesAbortCtrl === myCtrl) {{
          setTreesLoading(false);
        }}
      }}
    }}, Math.max(0, delayMs | 0));
  }}
  window.__refreshRealTrees = (delayMs = 100) => {{
    if (window.__simMap) scheduleRealTreesFetch(window.__simMap, false, delayMs);
  }};

  function makeBridgeHighlightLayers(isDark) {{
    return [
      {{
        id: "nav-bridges-casing",
        type: "line",
        source: "openmaptiles",
        "source-layer": "transportation",
        minzoom: 11.5,
        filter: ["==", ["get", "brunnel"], "bridge"],
        layout: {{ "line-cap": "butt", "line-join": "round" }},
        paint: {{
          "line-color": isDark ? "#1a2836" : "#334155",
          "line-width": ["interpolate", ["exponential", 1.5], ["zoom"], 11.5, 2.5, 15, 7.0, 18, 14.0],
          "line-opacity": 0.85
        }}
      }},
      {{
        id: "nav-bridges-deck",
        type: "line",
        source: "openmaptiles",
        "source-layer": "transportation",
        minzoom: 11.5,
        filter: ["==", ["get", "brunnel"], "bridge"],
        layout: {{ "line-cap": "butt", "line-join": "round" }},
        paint: {{
          "line-color": isDark ? "#769be0" : "#3b82f6",
          "line-width": ["interpolate", ["exponential", 1.5], ["zoom"], 11.5, 1.4, 15, 4.4, 18, 9.5],
          "line-opacity": 0.92
        }}
      }}
    ];
  }}

  function makeHighwayShieldLayers() {{
    const shieldLayoutCommon = {{
      "icon-rotation-alignment": "viewport",
      "icon-pitch-alignment": "viewport",
      "text-rotation-alignment": "viewport",
      "text-pitch-alignment": "viewport",
      "icon-allow-overlap": false,
      "text-allow-overlap": false,
      "icon-padding": 12,
      "text-padding": 12,
      "symbol-spacing": 380,
      "text-font": ["Noto Sans Bold"],
      "text-size": 10
    }};
    return [
      {{
        id: "highway-shield-us-interstate",
        type: "symbol",
        source: "openmaptiles",
        "source-layer": "transportation_name",
        minzoom: 6.5,
        filter: [
          "all",
          ["<=", ["get", "ref_length"], 3],
          ["match", ["geometry-type"], ["LineString", "MultiLineString"], true, false],
          ["==", ["get", "network"], "us-interstate"]
        ],
        layout: Object.assign({{}}, shieldLayoutCommon, {{
          "icon-image": ["concat", "us-interstate_", ["get", "ref_length"]],
          "icon-size": 1.0,
          "symbol-placement": ["step", ["zoom"], "point", 7, "line"],
          "text-field": ["to-string", ["get", "ref"]]
        }}),
        paint: {{
          "text-color": "#ffffff",
          "icon-opacity": ["interpolate", ["linear"], ["zoom"], 15, 0.9, 18.5, 0.5],
          "text-opacity": ["interpolate", ["linear"], ["zoom"], 15, 0.9, 18.5, 0.5]
        }}
      }},
      {{
        id: "road_shield_us",
        type: "symbol",
        source: "openmaptiles",
        "source-layer": "transportation_name",
        minzoom: 8,
        filter: [
          "all",
          ["<=", ["get", "ref_length"], 3],
          ["match", ["geometry-type"], ["LineString", "MultiLineString"], true, false],
          ["match", ["get", "network"], ["us-highway", "us-state"], true, false]
        ],
        layout: Object.assign({{}}, shieldLayoutCommon, {{
          "icon-image": ["concat", ["get", "network"], "_", ["get", "ref_length"]],
          "icon-size": 0.95,
          "symbol-placement": ["step", ["zoom"], "point", 10, "line"],
          "text-field": ["to-string", ["get", "ref"]]
        }}),
        paint: {{
          "text-color": "#1e293b",
          "icon-opacity": ["interpolate", ["linear"], ["zoom"], 15, 0.9, 18.5, 0.5],
          "text-opacity": ["interpolate", ["linear"], ["zoom"], 15, 0.9, 18.5, 0.5]
        }}
      }},
      {{
        id: "highway-shield-non-us",
        type: "symbol",
        source: "openmaptiles",
        "source-layer": "transportation_name",
        minzoom: 7.5,
        filter: [
          "all",
          [">", ["get", "ref_length"], 0],
          ["<=", ["get", "ref_length"], 6],
          ["match", ["geometry-type"], ["LineString", "MultiLineString"], true, false],
          ["match", ["get", "network"], ["us-highway", "us-interstate", "us-state"], false, true]
        ],
        layout: Object.assign({{}}, shieldLayoutCommon, {{
          "icon-image": ["concat", "road_", ["get", "ref_length"]],
          "icon-size": 0.95,
          "symbol-placement": ["step", ["zoom"], "point", 10, "line"],
          "text-field": ["to-string", ["get", "ref"]]
        }}),
        paint: {{
          "text-color": "#1e293b",
          "icon-opacity": ["interpolate", ["linear"], ["zoom"], 15, 0.9, 18.5, 0.5],
          "text-opacity": ["interpolate", ["linear"], ["zoom"], 15, 0.9, 18.5, 0.5]
        }}
      }}
    ];
  }}

  function makeDarkPoiLandmarkLayer() {{
    return {{
      id: "poi-landmark-dark",
      type: "symbol",
      source: "openmaptiles",
      "source-layer": "poi",
      minzoom: 13.5,
      filter: [
        "match", ["geometry-type"], ["MultiPoint", "Point"], true, false
      ],
      layout: {{
        "icon-image": [
          "match",
          ["get", "subclass"],
          ["florist", "furniture"],
          ["get", "subclass"],
          ["get", "class"]
        ],
        "icon-size": 0.85,
        "icon-optional": true,
        "text-anchor": "top",
        "text-offset": [0, 0.55],
        "text-field": ["coalesce", ["get", "name:latin"], ["get", "name:en"], ["get", "name"]],
        "text-font": ["Noto Sans Regular"],
        "text-size": ["interpolate", ["linear"], ["zoom"], 13.5, 10.5, 16.5, 11.5, 18.5, 12.5],
        "text-max-width": 9,
        "text-padding": 6,
        "text-allow-overlap": false,
        "text-ignore-placement": false
      }},
      paint: {{
        "text-color": "#e6eff5",
        "text-halo-color": "#1b2429",
        "text-halo-width": 1.4,
        "text-opacity": 0.94
      }}
    }};
  }}

  async function buildNavigation3DStyle(mode) {{
    if (styleCache[mode]) {{
      return JSON.parse(JSON.stringify(styleCache[mode]));
    }}

    const isDark = mode === "dark";
    const style = await fetchBaseStyle(isDark);
    stripRastersAndDem(style);

    // Offline-first: arahkan sprite, fonts/glyphs, dan vector tiles ke cache lokal HTTP server Studio
    if (window.location.origin && window.location.origin.startsWith("http")) {{
      style.sprite = `${{window.location.origin}}/api/sprite/ofm`;
      style.glyphs = `${{window.location.origin}}/api/fonts/{{fontstack}}/{{range}}.pbf`;
      if (style.sources && style.sources.openmaptiles) {{
        style.sources.openmaptiles.url = `${{window.location.origin}}/api/tiles/ofm/planet.json`;
      }}
    }} else {{
      style.sprite = OFM_SPRITE_URL;
    }}
    style.projection = {{ type: "globe" }};
    style.light = {{
      anchor: "viewport",
      color: isDark ? "#F8FAFC" : "#FFFFFF",
      intensity: isDark ? 0.55 : 0.22,
      position: isDark ? [1.35, 315, 42] : [1.35, 315, 55]
    }};
    // Atmosfer realistis MapLibre v5 sky dibuat halus di zoom orbital agar pancaran dual-color WebGL (laut biru, daratan emas) menonjol alami
    style.sky = isDark
      ? {{
          "sky-color": "rgba(5, 8, 20, 0.0)",
          "horizon-color": "#1E4B85",
          "fog-color": "#0A192F",
          "sky-horizon-blend": 0.5,
          "horizon-fog-blend": 0.6,
          "fog-ground-blend": 0.4,
          "atmosphere-blend": ["interpolate", ["linear"], ["zoom"], 0, 0.14, 4.5, 0.12, 7, 0]
        }}
      : {{
          "sky-color": ["interpolate", ["linear"], ["zoom"], 0, "rgba(202, 228, 250, 0.0)", 5.5, "rgba(202, 228, 250, 0.0)", 7, "#BFE0FA"],
          "horizon-color": "#FFFFFF",
          "fog-color": "#EAF4FD",
          "sky-horizon-blend": 0.72,
          "horizon-fog-blend": 0.75,
          "fog-ground-blend": 0.5,
          "atmosphere-blend": ["interpolate", ["linear"], ["zoom"], 0, 0.18, 4.5, 0.14, 7, 0.65]
        }};

    const addNoMaritimeFilter = (layer) => {{
      const noMaritime = ["!=", ["get", "maritime"], 1];
      layer.filter = layer.filter ? ["all", layer.filter, noMaritime] : noMaritime;
    }};

    if (isDark && Array.isArray(style.layers)) {{
      style.layers = style.layers.filter((l) => l.id !== "park_outline");

      // Pindahkan landuse/landcover/park ke BAWAH water agar lautan 100% bebas bercak marine park
      const underWaterIds = new Set(["landuse_residential", "landcover_wood", "park"]);
      const underWaterLayers = style.layers.filter((l) => underWaterIds.has(l.id));
      const remainingLayers = style.layers.filter((l) => !underWaterIds.has(l.id));
      const waterIdx = remainingLayers.findIndex((l) => l.id === "water");
      if (waterIdx !== -1) {{
        remainingLayers.splice(waterIdx, 0, ...underWaterLayers);
        style.layers = remainingLayers;
      }}

      // Palet Mapbox Navigation Night / FireMap.live:
      // - Motorway/Tol : Biru Navigasi (#4682b4 -> #5aa0dc)
      // - Trunk/Primary: Ungu-Biru Navigasi (#7668a8 / #6374a8)
      // - Secondary    : Slate-Biru (#4e6678)
      // - Batas Negara : Ungu Lavender (#8a78ba)
      for (const layer of style.layers) {{
        const id = layer.id || "";
        const paint = layer.paint || (layer.paint = {{}});
        const layout = layer.layout || (layer.layout = {{}});

        if (layer.type === "background") {{
          paint["background-color"] = "#384546";
        }} else if (id === "water") {{
          paint["fill-color"] = "#56656c";
        }} else if (id === "waterway") {{
          paint["line-color"] = "#56656c";
        }} else if (id === "landcover_wood") {{
          layer.minzoom = 9;
          paint["fill-color"] = "#3e4f4b";
          paint["fill-opacity"] = 0.45;
        }} else if (id === "park") {{
          layer.minzoom = 9;
          paint["fill-color"] = "#40544e";
          paint["fill-opacity"] = 0.45;
        }} else if (id === "landuse_residential") {{
          layer.minzoom = 10;
          paint["fill-color"] = "#3d4b4d";
          paint["fill-opacity"] = 0.45;
        }} else if (id === "building") {{
          paint["fill-color"] = "#2c383c";
          paint["fill-opacity"] = 0.65;
        }} else if (id === "highway_motorway_subtle") {{
          // Urat jalan tol biru lembut mulai zoom regional (z=5) seperti FireMap
          layer.minzoom = 5;
          paint["line-color"] = "#4a7fa8";
          paint["line-opacity"] = ["interpolate", ["linear"], ["zoom"], 5, 0.55, 8, 0.85];
        }} else if (id === "highway_motorway_inner") {{
          layer.minzoom = 6;
          paint["line-color"] = [
            "interpolate", ["linear"], ["zoom"],
            6, "#467aa6",
            10, "#4f8ec4",
            14, "#60a5e8"
          ];
        }} else if (id === "highway_motorway_casing") {{
          layer.minzoom = 6;
          paint["line-color"] = "#1f3242";
        }} else if (id === "highway_major_subtle") {{
          // Arteri trunk ungu-biru & primary biru-ungu mulai zoom 5.5
          layer.minzoom = 5.5;
          paint["line-color"] = [
            "match", ["get", "class"],
            "trunk", "#7b6ca8",
            "primary", "#6474a6",
            "secondary", "#4e677a",
            "#465a66"
          ];
          paint["line-opacity"] = ["interpolate", ["linear"], ["zoom"], 5.5, 0.45, 9, 0.85];
        }} else if (id === "highway_major_inner") {{
          paint["line-color"] = [
            "match", ["get", "class"],
            "trunk", "#8876bd",
            "primary", "#6c7eb8",
            "secondary", "#54728a",
            "#495f6e"
          ];
        }} else if (id === "highway_major_casing") {{
          paint["line-color"] = "#232e38";
        }} else if (id === "highway_minor") {{
          layer.minzoom = 11;
          paint["line-color"] = "#455761";
        }} else if (id === "highway_path") {{
          layer.minzoom = 13;
          paint["line-color"] = "#435259";
        }} else if (id.startsWith("boundary_country")) {{
          addNoMaritimeFilter(layer);
          paint["line-color"] = "#8a78ba";
          paint["line-opacity"] = 0.9;
        }} else if (id === "boundary_state") {{
          addNoMaritimeFilter(layer);
          layer.minzoom = 5;
          paint["line-color"] = "#565d73";
          paint["line-opacity"] = 0.58;
        }} else if (layer.type === "symbol") {{
          if (id === "place_state") {{
            layer.minzoom = 7;
          }}
          if (id === "place_continent") {{
            layer.minzoom = 1;
            layer.maxzoom = 3;
          }}
          if (id === "place_other" || id === "place_suburb") {{
            layer.maxzoom = 18;
          }}
          if (id === "highway_name_other") {{
            layer.filter = ["match", ["geometry-type"], ["LineString", "MultiLineString"], true, false];
            layout["text-size"] = ["interpolate", ["linear"], ["zoom"], 13, 10.5, 16, 11.5, 18, 12.5];
          }}
          if (layout["text-transform"]) {{
            layout["text-transform"] = "none";
          }}
          if (id === "water_name") {{
            paint["text-color"] = "#FFFFFF";
            paint["text-halo-color"] = "rgba(9, 14, 22, 0.88)";
            paint["text-halo-width"] = 1.4;
            paint["text-halo-blur"] = 0.35;
          }} else {{
            paint["text-color"] = "#FFFFFF";
            paint["text-halo-color"] = "rgba(9, 14, 22, 0.92)";
            paint["text-halo-width"] = id === "highway_name_other" ? 1.6 : 1.35;
            paint["text-halo-blur"] = 0.35;
          }}
        }}
      }}
    }} else if (!isDark && Array.isArray(style.layers)) {{
      for (const layer of style.layers) {{
        if ((layer.id || "").includes("boundary")) {{
          addNoMaritimeFilter(layer);
        }}
      }}
    }}

    if (Array.isArray(style.layers)) {{
      // Bersihkan layer 3D & shield lama agar konsisten di kedua mode
      const replacedIds = new Set([
        "building-3d",
        "highway_ref",
        "highway-shield-non-us",
        "highway-shield-us-interstate",
        "road_shield_us",
        "poi-landmark-dark"
      ]);
      style.layers = style.layers.filter(
        (l) => !replacedIds.has(l.id) && l.type !== "fill-extrusion"
      );

      // Klasifikasi simbol:
      // 1) Macro regional/global (negara, provinsi, kota besar) tetap di atas untuk zoom globe (fade out saat street-canyon z>=15)
      // 2) Nama jalan, shield jalan, POI/gedung, & nama tempat lokal ditaruh SEBELUM building-3d-colored
      //    agar 100% TERTUTUP gedung 3D secara natural & kepadatan nama jalan dikurangi secara signifikan!
      const macroPlaceIds = new Set([
        "place_continent",
        "place_country_major",
        "place_country_minor",
        "place_country_other",
        "place_state",
        "place_city_large",
        "place_city",
        "label_country_1",
        "label_country_2",
        "label_country_3",
        "label_state",
        "label_city_capital",
        "label_city"
      ]);

      const baseNonSymbolLayers = [];
      const groundSymbolLayers = [];
      const macroSymbolLayers = [];

      for (const l of style.layers) {{
        if (l.type !== "symbol") {{
          baseNonSymbolLayers.push(l);
          continue;
        }}
        const id = l.id || "";
        const srcLyr = l["source-layer"] || "";
        const lay = l.layout || (l.layout = {{}});
        const pnt = l.paint || (l.paint = {{}});

        if (macroPlaceIds.has(id)) {{
          // Paksa label English-only (hapus bug teks Arab terputus / bilingual) & gaya putih tajam ber-halo gelap (Dark & Light)
          lay["text-field"] = ["coalesce", ["get", "name:en"], ["get", "name"]];
          lay["text-font"] = ["Noto Sans Bold"];
          lay["text-transform"] = "none";
          lay["text-allow-overlap"] = false;
          lay["text-ignore-placement"] = false;
          lay["text-padding"] = id.includes("country") || id.includes("continent") ? 18 : 12;
          pnt["text-color"] = "#FFFFFF";
          pnt["text-halo-color"] = "rgba(9, 14, 22, 0.92)";
          pnt["text-halo-width"] = id.includes("country") || id.includes("continent") ? 1.7 : 1.5;
          pnt["text-halo-blur"] = 0.35;
          if (id.includes("country")) {{
            lay["text-size"] = ["interpolate", ["linear"], ["zoom"], 1, 10.5, 3, 12.5, 6, 14.5];
            if (id.includes("minor") || id.includes("other") || id.endsWith("_3")) {{
              l.minzoom = Math.max(l.minzoom || 0, 3.8);
            }}
          }} else if (id.includes("city")) {{
            lay["text-size"] = ["interpolate", ["linear"], ["zoom"], 3, 10.0, 6, 12.0, 11, 13.5];
            l.minzoom = Math.max(l.minzoom || 0, 3.6);
          }} else if (id.includes("continent")) {{
            lay["text-size"] = ["interpolate", ["linear"], ["zoom"], 1, 10.5, 3, 12.0];
          }}
          // Sembunyikan nama kota/negara raksasa saat sudah masuk lorong gedung (z>=15)
          l.maxzoom = Math.min(l.maxzoom || 24, 15.2);
          macroSymbolLayers.push(l);
          continue;
        }}
        // Paksa English-only juga untuk semua label symbol lainnya (water_name, poi, road, dll.)
        if (lay["text-field"] && !id.includes("shield") && !id.includes("ref")) {{
          lay["text-field"] = ["coalesce", ["get", "name:en"], ["get", "name"]];
        }}
        if (id === "water_name" || id === "water_name_ocean" || id === "water_name_sea") {{
          lay["text-font"] = ["Noto Sans Regular"];
          lay["text-transform"] = "none";
          pnt["text-color"] = "#FFFFFF";
          pnt["text-halo-color"] = "rgba(9, 14, 22, 0.88)";
          pnt["text-halo-width"] = 1.4;
          pnt["text-halo-blur"] = 0.35;
        }}

        // Default / Idle Home: nama jalan dan nama bangunan/tempat tampil LENGKAP & JELAS di atas gedung 3D.
        // Saat tombol Play ditekan, drone_3d.js otomatis memindahkannya ke bawah gedung 3D, mengurangi kepadatan jalan,
        // menyembunyikan POI 2D datar, dan menampilkan badge 3D rooftop hanya di sekitar drone!
        if (srcLyr === "transportation_name") {{
          lay["symbol-spacing"] = 320;
          lay["text-padding"] = 6;
          lay["text-pitch-alignment"] = "viewport";
          lay["text-allow-overlap"] = false;
          lay["text-ignore-placement"] = false;
          pnt["text-opacity"] = 0.92;
        }} else if (srcLyr === "poi" || srcLyr === "place" || srcLyr === "aerodrome_label") {{
          if (id === "poi_r1") l.minzoom = 14;
          else if (id === "poi_r7") l.minzoom = 15;
          else if (id === "poi_r20") l.minzoom = 16;
          lay["text-padding"] = 6;
          lay["text-allow-overlap"] = false;
          lay["text-ignore-placement"] = false;
        }}
        groundSymbolLayers.push(l);
      }}

      const shields = makeHighwayShieldLayers();
      const extraPoi = isDark ? [makeDarkPoiLandmarkLayer()] : [];

      // Daftarkan source GeoJSON pohon 3D global on-demand (Meta/WRI 1m Canopy Height + Overpass fallback)
      if (!style.sources) style.sources = {{}};
      style.sources["real-trees"] = {{
        type: "geojson",
        data: _lastTreesGeoJson
      }};

      // Susunan Default (Idle Home):
      // [Permukaan Tanah & Jalan] -> [Jembatan] -> [Gedung 3D] -> [Pohon 3D] -> [Nama Jalan, Shield & Nama Bangunan/Tempat Lengkap] -> [Macro Global]
      // Saat Play aktif, drone_3d.js memindahkan layer urban ke sebelum building-3d-colored agar tertutup gedung & hanya di sekitar drone!
      style.layers = [
        ...baseNonSymbolLayers,
        ...makeBridgeHighlightLayers(isDark),
        makeBuilding3DLayer(isDark),
        ...makeRealTreeLayers(isDark),
        ...groundSymbolLayers,
        ...shields,
        ...extraPoi,
        ...macroSymbolLayers
      ];
    }}

    styleCache[mode] = style;
    return JSON.parse(JSON.stringify(style));
  }}

  // WebGL Custom Layers: pancaran atmosfer Bumi 3D dua warna (biru di lautan, emas kekuningan di daratan/pulau)
  function attachEarthAtmosphereLayers(map) {{
    if (!map) return;

    const GLOW_ID = "earth-atmosphere-glow";
    if (map.getLayer(GLOW_ID)) return;

    function mulMat4(a, b) {{
      const out = new Float32Array(16);
      for (let c = 0; c < 4; c++) {{
        const c4 = c * 4;
        const b0 = b[c4], b1 = b[c4 + 1], b2 = b[c4 + 2], b3 = b[c4 + 3];
        out[c4]     = a[0] * b0 + a[4] * b1 + a[8]  * b2 + a[12] * b3;
        out[c4 + 1] = a[1] * b0 + a[5] * b1 + a[9]  * b2 + a[13] * b3;
        out[c4 + 2] = a[2] * b0 + a[6] * b1 + a[10] * b2 + a[14] * b3;
        out[c4 + 3] = a[3] * b0 + a[7] * b1 + a[11] * b2 + a[15] * b3;
      }}
      return out;
    }}

    function invMat4(m) {{
      const inv = new Float32Array(16);
      const m00 = m[0],  m01 = m[1],  m02 = m[2],  m03 = m[3];
      const m04 = m[4],  m05 = m[5],  m06 = m[6],  m07 = m[7];
      const m08 = m[8],  m09 = m[9],  m10 = m[10], m11 = m[11];
      const m12 = m[12], m13 = m[13], m14 = m[14], m15 = m[15];

      inv[0]  =  m05*m10*m15 - m05*m11*m14 - m09*m06*m15 + m09*m07*m14 + m13*m06*m11 - m13*m07*m10;
      inv[4]  = -m04*m10*m15 + m04*m11*m14 + m08*m06*m15 - m08*m07*m14 - m12*m06*m11 + m12*m07*m10;
      inv[8]  =  m04*m09*m15 - m04*m11*m13 - m08*m05*m15 + m08*m07*m13 + m12*m05*m11 - m12*m07*m09;
      inv[12] = -m04*m09*m14 + m04*m10*m13 + m08*m05*m14 - m08*m06*m13 - m12*m05*m10 + m12*m06*m09;
      inv[1]  = -m01*m10*m15 + m01*m11*m14 + m09*m02*m15 - m09*m03*m14 - m13*m02*m11 + m13*m03*m10;
      inv[5]  =  m00*m10*m15 - m00*m11*m14 - m08*m02*m15 + m08*m03*m14 + m12*m02*m11 - m12*m03*m10;
      inv[9]  = -m00*m09*m15 + m00*m11*m13 + m08*m01*m15 - m08*m03*m13 - m12*m01*m11 + m12*m03*m09;
      inv[13] =  m00*m09*m14 - m00*m10*m13 - m08*m01*m14 + m08*m02*m13 + m12*m01*m10 - m12*m02*m09;
      inv[2]  =  m01*m06*m15 - m01*m07*m14 - m05*m02*m15 + m05*m03*m14 + m13*m02*m07 - m13*m03*m06;
      inv[6]  = -m00*m06*m15 + m00*m07*m14 + m04*m02*m15 - m04*m03*m14 - m12*m02*m07 + m12*m03*m06;
      inv[10] =  m00*m05*m15 - m00*m07*m13 - m04*m01*m15 + m04*m03*m13 + m12*m01*m07 - m12*m03*m05;
      inv[14] = -m00*m05*m14 + m00*m06*m13 + m04*m01*m14 - m04*m02*m13 - m12*m01*m06 + m12*m02*m05;
      inv[3]  = -m01*m06*m11 + m01*m07*m10 + m05*m02*m11 - m05*m03*m10 - m09*m02*m07 + m09*m03*m06;
      inv[7]  =  m00*m06*m11 - m00*m07*m10 - m04*m02*m11 + m04*m03*m10 + m08*m02*m07 - m08*m03*m06;
      inv[11] = -m00*m05*m11 + m00*m07*m09 + m04*m01*m11 - m04*m03*m09 - m08*m01*m07 + m08*m03*m05;
      inv[15] =  m00*m05*m10 - m00*m06*m09 - m04*m01*m10 + m04*m02*m09 + m08*m01*m06 - m08*m02*m05;

      const det = m00*inv[0] + m01*inv[4] + m02*inv[8] + m03*inv[12];
      if (!Number.isFinite(det) || Math.abs(det) < 1e-12) return null;
      const invDet = 1.0 / det;
      for (let i = 0; i < 16; i++) inv[i] *= invDet;
      return inv;
    }}

    function computeGlobeFrame(m, mainMatrix) {{
      if (!m || !m.transform || typeof m.transform.getMatrixForModel !== "function") return null;
      if (m.transform.isGlobeRendering === false) return null;
      const m0 = m.transform.getMatrixForModel([0, 0], 0);
      const m90 = m.transform.getMatrixForModel([90, 0], 0);
      const mN = m.transform.getMatrixForModel([0, 90], 0);
      const m180 = m.transform.getMatrixForModel([180, 0], 0);
      if (!m0 || !m90 || !mN || !m180) return null;

      const p0x = m0[12], p0y = m0[13], p0z = m0[14];
      const p90x = m90[12], p90y = m90[13], p90z = m90[14];
      const pNx = mN[12], pNy = mN[13], pNz = mN[14];
      const p180x = m180[12], p180y = m180[13], p180z = m180[14];
      if (!Number.isFinite(pNx) || !Number.isFinite(pNy) || !Number.isFinite(pNz)) return null;

      const c0x = 0.5 * (p0x + p180x);
      const c0y = 0.5 * (p0y + p180y);
      const c0z = 0.5 * (p0z + p180z);

      const b0x = p0x - c0x, b0y = p0y - c0y, b0z = p0z - c0z;
      const b1x = p90x - c0x, b1y = p90y - c0y, b1z = p90z - c0z;
      const b2x = pNx - c0x, b2y = pNy - c0y, b2z = pNz - c0z;

      const cx = b1y * b2z - b1z * b2y;
      const cy = b1z * b2x - b1x * b2z;
      const cz = b1x * b2y - b1y * b2x;
      const det = b0x * cx + b0y * cy + b0z * cz;
      if (!Number.isFinite(det) || Math.abs(det) < 1e-18) return null;

      const modelMat = new Float32Array([
        b0x, b0y, b0z, 0,
        b1x, b1y, b1z, 0,
        b2x, b2y, b2z, 0,
        c0x, c0y, c0z, 1
      ]);
      const mvp = mulMat4(mainMatrix, modelMat);
      const invMvp = invMat4(mvp);
      if (!invMvp) return null;
      return {{ invMvp }};
    }}

    function compileProgram(gl, vsSrc, fsSrc) {{
      const compile = (type, src) => {{
        const s = gl.createShader(type);
        gl.shaderSource(s, src);
        gl.compileShader(s);
        return s;
      }};
      const vs = compile(gl.VERTEX_SHADER, vsSrc);
      const fs = compile(gl.FRAGMENT_SHADER, fsSrc);
      const prog = gl.createProgram();
      gl.attachShader(prog, vs);
      gl.attachShader(prog, fs);
      gl.linkProgram(prog);
      gl.deleteShader(vs);
      gl.deleteShader(fs);
      return prog;
    }}

    // Cache resource bersama per WebGL context pada map (fullscreen quad + land mask texture)
    if (!map.__earthAtmoShared || map.__earthAtmoShared.disposed) {{
      const shared = {{
        gl: null,
        tex: null,
        vbo: null,
        refs: 0,
        disposed: false,
        imgStarted: false,
        ensure(m, gl) {{
          if (!this.vbo) {{
            this.gl = gl;
            this.vbo = gl.createBuffer();
            gl.bindBuffer(gl.ARRAY_BUFFER, this.vbo);
            gl.bufferData(
              gl.ARRAY_BUFFER,
              new Float32Array([-1, -1, 1, -1, -1, 1, -1, 1, 1, -1, 1, 1]),
              gl.STATIC_DRAW
            );
          }}
          if (!this.tex) {{
            this.tex = gl.createTexture();
            gl.bindTexture(gl.TEXTURE_2D, this.tex);
            gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_S, gl.REPEAT);
            gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_T, gl.CLAMP_TO_EDGE);
            gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.LINEAR);
            gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MAG_FILTER, gl.LINEAR);
            gl.texImage2D(
              gl.TEXTURE_2D, 0, gl.RGBA, 1, 1, 0,
              gl.RGBA, gl.UNSIGNED_BYTE, new Uint8Array([0, 0, 0, 255])
            );
          }}
          if (!this.imgStarted) {{
            this.imgStarted = true;
            const img = new Image();
            img.crossOrigin = "anonymous";
            img.onload = () => {{
              if (this.disposed || !this.tex || !this.gl) return;
              const g = this.gl;
              g.bindTexture(g.TEXTURE_2D, this.tex);
              g.pixelStorei(g.UNPACK_FLIP_Y_WEBGL, false);
              g.pixelStorei(g.UNPACK_PREMULTIPLY_ALPHA_WEBGL, false);
              g.texImage2D(g.TEXTURE_2D, 0, g.RGBA, g.RGBA, g.UNSIGNED_BYTE, img);
              g.bindTexture(g.TEXTURE_2D, null);
              m.triggerRepaint();
            }};
            img.src = "./assets/earth_land_mask.png";
          }}
        }},
        release(gl) {{
          this.refs = Math.max(0, this.refs - 1);
          if (this.refs === 0 && !this.disposed) {{
            this.disposed = true;
            if (this.vbo) gl.deleteBuffer(this.vbo);
            if (this.tex) gl.deleteTexture(this.tex);
            this.vbo = null;
            this.tex = null;
          }}
        }}
      }};
      map.__earthAtmoShared = shared;
    }}
    const shared = map.__earthAtmoShared;

    // Analytical ray-cast fullscreen quad: tidak pernah ter-clip oleh horizon farZ MapLibre!
    const quadVsSrc = `
      attribute vec2 a_pos;
      varying vec2 v_ndc;
      void main() {{
        v_ndc = a_pos;
        gl_Position = vec4(a_pos, 0.0, 1.0);
      }}
    `;

    const glowFsSrc = `
      precision highp float;
      varying vec2 v_ndc;
      uniform mat4 u_invMvp;
      uniform float u_outerRadius;
      uniform float u_zoomFade;
      uniform float u_isDark;
      uniform sampler2D u_landMask;

      float sampleLandMix(vec3 N) {{
        float lon = atan(N.y, N.x);
        float lat = asin(clamp(N.z, -1.0, 1.0));
        vec2 uv = vec2(lon / 6.28318530718 + 0.5, 0.5 - lat / 3.14159265359);
        float land = texture2D(u_landMask, uv).r;
        return smoothstep(0.14, 0.72, land);
      }}

      void main() {{
        vec4 p0 = u_invMvp * vec4(v_ndc, -0.5, 1.0);
        vec4 p1 = u_invMvp * vec4(v_ndc,  0.5, 1.0);
        vec3 ro = p0.xyz / p0.w;
        vec3 rd = normalize(p1.xyz / p1.w - ro);
        float tClosest = dot(-ro, rd);
        if (tClosest <= 0.0) discard;
        vec3 Pclosest = ro + rd * tClosest;
        float dist = length(Pclosest);
        if (dist >= u_outerRadius) discard;

        vec3 col;
        float alpha;

        if (dist >= 1.0) {{
          // Halo atmosfer luar (di luar permukaan Bumi -> ruang angkasa)
          float h = clamp((dist - 1.0) / (u_outerRadius - 1.0), 0.0, 1.0);
          float halo = exp(-h * 3.6) * (1.0 - h * h);
          vec3 Nlimb = normalize(Pclosest);
          float landMix = sampleLandMix(Nlimb);
          float edgePow = pow(1.0 - h, 1.35);

          vec3 oceanDark = mix(vec3(0.10, 0.44, 0.94), vec3(0.42, 0.80, 1.00), edgePow);
          vec3 landDark  = mix(vec3(0.86, 0.62, 0.24), vec3(1.00, 0.92, 0.68), edgePow);
          float aDark    = clamp(halo * 0.95 * u_zoomFade, 0.0, 0.96);

          vec3 oceanLight = mix(vec3(0.20, 0.58, 0.96), vec3(0.46, 0.80, 1.00), edgePow);
          vec3 landLight  = mix(vec3(0.86, 0.65, 0.28), vec3(0.98, 0.86, 0.54), edgePow);
          float aLight    = clamp(halo * 0.58 * u_zoomFade, 0.0, 0.82);

          col = mix(mix(oceanLight, landLight, landMix), mix(oceanDark, landDark, landMix), u_isDark);
          alpha = mix(aLight, aDark, u_isDark);
        }} else {{
          // Rim Fresnel dalam (di atas tepi lengkungan permukaan Bumi)
          float thc = sqrt(max(0.0, 1.0 - dist * dist));
          vec3 N = normalize(ro + rd * (tClosest - thc));
          float ndotv = max(dot(N, -rd), 0.0);
          float rim = pow(1.0 - ndotv, 3.0);
          if (rim < 0.004) discard;
          float landMix = sampleLandMix(N);

          vec3 oceanDark = vec3(0.38, 0.78, 1.00);
          vec3 landDark  = vec3(1.00, 0.89, 0.60);
          float aDark    = clamp(rim * 0.78 * u_zoomFade, 0.0, 0.88);

          vec3 oceanLight = vec3(0.30, 0.68, 0.98);
          vec3 landLight  = vec3(0.96, 0.82, 0.46);
          float aLight    = clamp(rim * 0.46 * u_zoomFade, 0.0, 0.74);

          col = mix(mix(oceanLight, landLight, landMix), mix(oceanDark, landDark, landMix), u_isDark);
          alpha = mix(aLight, aDark, u_isDark);
        }}

        if (alpha < 0.004) discard;
        gl_FragColor = vec4(col * alpha, alpha);
      }}
    `;

    const glowLayer = {{
      id: GLOW_ID,
      type: "custom",
      renderingMode: "2d",
      onAdd(m, gl) {{
        this._map = m;
        shared.refs += 1;
        shared.ensure(m, gl);
        this._prog = compileProgram(gl, quadVsSrc, glowFsSrc);
        this._aPos = gl.getAttribLocation(this._prog, "a_pos");
        this._uInvMvp = gl.getUniformLocation(this._prog, "u_invMvp");
        this._uOuterRadius = gl.getUniformLocation(this._prog, "u_outerRadius");
        this._uZoomFade = gl.getUniformLocation(this._prog, "u_zoomFade");
        this._uIsDark = gl.getUniformLocation(this._prog, "u_isDark");
        this._uLandMask = gl.getUniformLocation(this._prog, "u_landMask");
      }},
      render(gl, options) {{
        const m = this._map;
        if (!m || !this._prog || !shared.vbo || !shared.tex) return;
        if (window.__activeViewMode === "mission") return;
        const zoom = m.getZoom();
        if (zoom >= 5.4) return;
        const projData = options && options.defaultProjectionData;
        const mainMatrix = projData && projData.mainMatrix ? projData.mainMatrix : options;
        if (!mainMatrix || mainMatrix.length !== 16) return;
        const projTrans = (projData && typeof projData.projectionTransition === "number")
          ? projData.projectionTransition
          : 1.0;
        if (projTrans < 0.05) return;

        const frame = computeGlobeFrame(m, mainMatrix);
        if (!frame) return;

        const isDark = currentMode === "dark";
        const zoomFade = Math.max(0.0, Math.min(1.0, 1.0 - Math.max(0.0, (zoom - 3.3) / 1.9))) * projTrans;
        if (zoomFade < 0.004) return;
        const outerRadius = isDark ? 1.095 : 1.072;

        gl.useProgram(this._prog);
        gl.bindBuffer(gl.ARRAY_BUFFER, shared.vbo);
        gl.enableVertexAttribArray(this._aPos);
        gl.vertexAttribPointer(this._aPos, 2, gl.FLOAT, false, 0, 0);

        gl.activeTexture(gl.TEXTURE0);
        gl.bindTexture(gl.TEXTURE_2D, shared.tex);
        gl.uniform1i(this._uLandMask, 0);

        gl.uniformMatrix4fv(this._uInvMvp, false, frame.invMvp);
        gl.uniform1f(this._uOuterRadius, outerRadius);
        gl.uniform1f(this._uZoomFade, zoomFade);
        gl.uniform1f(this._uIsDark, isDark ? 1.0 : 0.0);

        gl.disable(gl.DEPTH_TEST);
        gl.depthMask(false);
        gl.disable(gl.CULL_FACE);
        gl.enable(gl.BLEND);
        gl.blendFunc(gl.ONE, gl.ONE_MINUS_SRC_ALPHA);

        gl.drawArrays(gl.TRIANGLES, 0, 6);

        gl.depthMask(true);
        gl.disableVertexAttribArray(this._aPos);
        gl.bindTexture(gl.TEXTURE_2D, null);
      }},
      onRemove(m, gl) {{
        if (this._prog) gl.deleteProgram(this._prog);
        this._prog = null;
        shared.release(gl);
      }}
    }};

    const styleLayers = map.getStyle()?.layers || [];
    let beforeLabelId = undefined;
    for (const l of styleLayers) {{
      const lid = l.id || "";
      if (lid.includes("boundary") || l.type === "symbol" || lid.startsWith("gnss-")) {{
        beforeLabelId = lid;
        break;
      }}
    }}
    map.addLayer(glowLayer, beforeLabelId);
  }}

  // WebGL CustomLayer kabut horizon KHUSUS permukaan tanah/jalan/sungai — diletakkan tepat SEBELUM building-3d-colored
  // sehingga gedung tinggi TIDAK PERNAH terpotong garis kabut 2D di tengahnya!
  function attachGroundHorizonFogLayer(map) {{
    if (!map || map.getLayer("ground-horizon-fog")) return;
    if (!map.getLayer("building-3d-colored")) return;

    const fogLayer = {{
      id: "ground-horizon-fog",
      type: "custom",
      renderingMode: "2d",
      onAdd(m, gl) {{
        this._map = m;
        const vsSrc = `
          attribute vec2 a_pos;
          varying vec2 v_ndc;
          void main() {{
            v_ndc = a_pos;
            gl_Position = vec4(a_pos, 0.0, 1.0);
          }}
        `;
        const fsSrc = `
          precision mediump float;
          varying vec2 v_ndc;
          uniform float u_horY;
          uniform float u_strength;
          uniform vec3 u_color;
          void main() {{
            // Jarak vertikal NDC dari garis horizon (+ ke bawah menuju daratan)
            float d = u_horY - v_ndc.y;
            // Di atas horizon sedikit memudar cepat agar langit berbintang 100% tajam
            float topFade = smoothstep(-0.22, -0.02, d);
            // Ke arah daratan memudar eksponensial mulus dari puncak kabut (d ~ 0.0..0.08) ke foreground (d ~ 0.65)
            float groundFade = 1.0 - smoothstep(0.04, 0.68, d);
            float alpha = clamp(topFade * groundFade * groundFade * u_strength * 0.98, 0.0, 0.98);
            if (alpha < 0.004) discard;
            gl_FragColor = vec4(u_color * alpha, alpha);
          }}
        `;
        const compile = (type, src) => {{
          const s = gl.createShader(type);
          gl.shaderSource(s, src);
          gl.compileShader(s);
          return s;
        }};
        const vs = compile(gl.VERTEX_SHADER, vsSrc);
        const fs = compile(gl.FRAGMENT_SHADER, fsSrc);
        const prog = gl.createProgram();
        gl.attachShader(prog, vs);
        gl.attachShader(prog, fs);
        gl.linkProgram(prog);
        gl.deleteShader(vs);
        gl.deleteShader(fs);

        this._prog = prog;
        this._aPos = gl.getAttribLocation(prog, "a_pos");
        this._uHorY = gl.getUniformLocation(prog, "u_horY");
        this._uStrength = gl.getUniformLocation(prog, "u_strength");
        this._uColor = gl.getUniformLocation(prog, "u_color");

        this._buf = gl.createBuffer();
        gl.bindBuffer(gl.ARRAY_BUFFER, this._buf);
        gl.bufferData(
          gl.ARRAY_BUFFER,
          new Float32Array([-1, -1, 1, -1, -1, 1, -1, 1, 1, -1, 1, 1]),
          gl.STATIC_DRAW
        );
      }},
      render(gl) {{
        const m = this._map;
        if (!m || !this._prog) return;
        const zoom = m.getZoom();
        const pitch = m.getPitch();
        if (zoom < 6.5 || pitch < 52) return;

        const fovRad = (m.transform && m.transform._fovInRadians) ? m.transform._fovInRadians : 0.6435011;
        const tanHalfFov = Math.tan(fovRad * 0.5);
        const tanPitch = Math.tan(pitch * (Math.PI / 180));
        // Posisi NDC garis horizon (+1 top, -1 bottom), diturunkan sedikit (-0.06) pas menutupi far-clip tanah
        const horNdcY = (1.0 / (tanHalfFov * Math.max(tanPitch, 0.01))) - 0.06;
        const strength = Math.min(1.0, Math.max(0.0, (pitch - 52.0) / 16.0));
        const isDark = currentMode !== "light";

        gl.useProgram(this._prog);
        gl.bindBuffer(gl.ARRAY_BUFFER, this._buf);
        gl.enableVertexAttribArray(this._aPos);
        gl.vertexAttribPointer(this._aPos, 2, gl.FLOAT, false, 0, 0);

        gl.disable(gl.DEPTH_TEST);
        gl.enable(gl.BLEND);
        gl.blendFunc(gl.ONE, gl.ONE_MINUS_SRC_ALPHA);

        gl.uniform1f(this._uHorY, horNdcY);
        gl.uniform1f(this._uStrength, strength);
        if (isDark) {{
          gl.uniform3f(this._uColor, 0.192, 0.212, 0.267); // #313644 Dark Sky
        }} else {{
          gl.uniform3f(this._uColor, 0.875, 0.945, 0.996); // #DFF1FE Light Sky-White
        }}

        gl.drawArrays(gl.TRIANGLES, 0, 6);
        gl.disableVertexAttribArray(this._aPos);
      }},
      onRemove(m, gl) {{
        if (this._buf) gl.deleteBuffer(this._buf);
        if (this._prog) gl.deleteProgram(this._prog);
        this._buf = null;
        this._prog = null;
      }}
    }};

    map.addLayer(fogLayer, "building-3d-colored");
  }}

  function attachTacticalSandGradeLayer(map) {{
    const beforeId = map && map.getLayer("mission-hillshade")
      ? "mission-hillshade"
      : (map && map.getLayer("mission-water-mask") ? "mission-water-mask" : null);
    if (!map || !beforeId) return;
    if (map.getLayer("tactical-ochre-grade")) return;

    const gradeLayer = {{
      id: "tactical-ochre-grade",
      type: "custom",
      renderingMode: "2d",
      onAdd(m, gl) {{
        const vsSrc = `
          attribute vec2 a_pos;
          void main() {{
            gl_Position = vec4(a_pos, 0.0, 1.0);
          }}
        `;
        const fsSrc = `
          precision mediump float;
          uniform vec4 u_color;
          void main() {{
            gl_FragColor = u_color;
          }}
        `;
        const compile = (type, src) => {{
          const s = gl.createShader(type);
          gl.shaderSource(s, src);
          gl.compileShader(s);
          return s;
        }};
        const prog = gl.createProgram();
        gl.attachShader(prog, compile(gl.VERTEX_SHADER, vsSrc));
        gl.attachShader(prog, compile(gl.FRAGMENT_SHADER, fsSrc));
        gl.linkProgram(prog);
        this._prog = prog;
        this._aPos = gl.getAttribLocation(prog, "a_pos");
        this._uColor = gl.getUniformLocation(prog, "u_color");
        this._buf = gl.createBuffer();
        gl.bindBuffer(gl.ARRAY_BUFFER, this._buf);
        gl.bufferData(
          gl.ARRAY_BUFFER,
          new Float32Array([-1, -1, 1, -1, -1, 1, -1, 1, 1, -1, 1, 1]),
          gl.STATIC_DRAW
        );
      }},
      render(gl) {{
        if (!this._prog || !this._buf) return;
        gl.useProgram(this._prog);
        gl.bindBuffer(gl.ARRAY_BUFFER, this._buf);
        gl.enableVertexAttribArray(this._aPos);
        gl.vertexAttribPointer(this._aPos, 2, gl.FLOAT, false, 0, 0);
        gl.enable(gl.BLEND);

        // Pass 1: Balanced Exposure Gain (keeps fine micro-detail without clipping bright plains!)
        gl.blendFunc(gl.DST_COLOR, gl.ONE);
        gl.uniform4f(this._uColor, 0.46, 0.34, 0.08, 1.0);
        gl.drawArrays(gl.TRIANGLES, 0, 6);

        // Pass 2: Gentle Warm Sand Screen Lift
        gl.blendFunc(gl.ONE_MINUS_DST_COLOR, gl.ONE);
        gl.uniform4f(this._uColor, 0.24, 0.19, 0.07, 1.0);
        gl.drawArrays(gl.TRIANGLES, 0, 6);

        // Pass 3: Champagne Gold Highlight Cap
        gl.blendFunc(gl.DST_COLOR, gl.ZERO);
        gl.uniform4f(this._uColor, 1.0, 0.95, 0.80, 1.0);
        gl.drawArrays(gl.TRIANGLES, 0, 6);

        gl.blendFunc(gl.ONE, gl.ONE_MINUS_SRC_ALPHA);
        gl.disableVertexAttribArray(this._aPos);
      }},
      onRemove(m, gl) {{
        if (this._buf) gl.deleteBuffer(this._buf);
        if (this._prog) gl.deleteProgram(this._prog);
        this._buf = null;
        this._prog = null;
      }}
    }};

    map.addLayer(gradeLayer, beforeId);
  }}

  function buildMission2DStyle(provider) {{
    if (provider === "tactical_sand") {{
      return {{
        version: 8,
        projection: {{ type: "mercator" }},
        glyphs: "https://tiles.openfreemap.org/fonts/{{fontstack}}/{{range}}.pbf",
        sources: {{
          "mission-raster": {{
            type: "raster",
            tiles: [
              "https://mt0.google.com/vt/lyrs=s&x={{x}}&y={{y}}&z={{z}}",
              "https://mt1.google.com/vt/lyrs=s&x={{x}}&y={{y}}&z={{z}}",
              "https://mt2.google.com/vt/lyrs=s&x={{x}}&y={{y}}&z={{z}}",
              "https://mt3.google.com/vt/lyrs=s&x={{x}}&y={{y}}&z={{z}}"
            ],
            tileSize: 256,
            maxzoom: 20,
            attribution: "Tactical Sand Relief"
          }},
          "terrarium-dem": {{
            type: "raster-dem",
            tiles: [
              "https://s3.amazonaws.com/elevation-tiles-prod/terrarium/{{z}}/{{x}}/{{y}}.png"
            ],
            tileSize: 256,
            maxzoom: 15,
            encoding: "terrarium"
          }},
          openmaptiles: {{
            type: "vector",
            url: "https://tiles.openfreemap.org/planet"
          }}
        }},
        layers: [
          {{
            id: "mission-bg",
            type: "background",
            paint: {{ "background-color": "#778E98" }}
          }},
          {{
            id: "mission-raster-layer",
            type: "raster",
            source: "mission-raster",
            paint: {{
              "raster-saturation": -0.92,
              "raster-contrast": 0.14,
              "raster-brightness-min": 0.06,
              "raster-brightness-max": 1.0
            }}
          }},
          {{
            id: "mission-hillshade",
            type: "hillshade",
            source: "terrarium-dem",
            paint: {{
              "hillshade-illumination-direction": 315,
              "hillshade-exaggeration": 0.68,
              "hillshade-shadow-color": "#4A3618",
              "hillshade-highlight-color": "#FFF5D6",
              "hillshade-accent-color": "#7C5F30"
            }}
          }},
          {{
            id: "mission-waterway",
            type: "line",
            source: "openmaptiles",
            "source-layer": "waterway",
            minzoom: 8,
            paint: {{
              "line-color": "#778E98",
              "line-width": ["interpolate", ["linear"], ["zoom"], 8, 0.6, 14, 2.2],
              "line-opacity": 0.85
            }}
          }},
          {{
            id: "mission-water-mask",
            type: "fill",
            source: "openmaptiles",
            "source-layer": "water",
            paint: {{
              "fill-color": "#778E98"
            }}
          }},
          {{
            id: "mission-roads",
            type: "line",
            source: "openmaptiles",
            "source-layer": "transportation",
            minzoom: 8,
            filter: ["in", "class", "motorway", "trunk", "primary", "secondary", "tertiary", "minor"],
            layout: {{ "line-cap": "round", "line-join": "round" }},
            paint: {{
              "line-color": "#FBF0D4",
              "line-opacity": ["interpolate", ["linear"], ["zoom"], 8, 0.35, 13, 0.72],
              "line-width": ["interpolate", ["linear"], ["zoom"], 8, 0.5, 12, 1.4, 16, 3.2]
            }}
          }},
          {{
            id: "mission-boundaries",
            type: "line",
            source: "openmaptiles",
            "source-layer": "boundary",
            filter: ["!=", ["get", "maritime"], 1],
            paint: {{
              "line-color": "#6E5734",
              "line-opacity": 0.52,
              "line-width": ["interpolate", ["linear"], ["zoom"], 3, 0.7, 10, 1.2],
              "line-dasharray": [3, 2]
            }}
          }},
          {{
            id: "mission-place-labels",
            type: "symbol",
            source: "openmaptiles",
            "source-layer": "place",
            minzoom: 6,
            filter: ["in", "class", "city", "town", "village"],
            layout: {{
              "text-field": ["coalesce", ["get", "name:latin"], ["get", "name"]],
              "text-font": ["Noto Sans Regular"],
              "text-size": ["interpolate", ["linear"], ["zoom"], 6, 10, 12, 13],
              "text-max-width": 8
            }},
            paint: {{
              "text-color": "#3B2D1A",
              "text-halo-color": "rgba(248, 236, 206, 0.88)",
              "text-halo-width": 1.3
            }}
          }}
        ]
      }};
    }}

    const isTerrain = provider === "google_terrain";
    return {{
      version: 8,
      projection: {{ type: "mercator" }},
      sources: {{
        "mission-raster": {{
          type: "raster",
          tiles: isTerrain
            ? [
                "https://mt0.google.com/vt/lyrs=p&x={{x}}&y={{y}}&z={{z}}",
                "https://mt1.google.com/vt/lyrs=p&x={{x}}&y={{y}}&z={{z}}",
                "https://mt2.google.com/vt/lyrs=p&x={{x}}&y={{y}}&z={{z}}",
                "https://mt3.google.com/vt/lyrs=p&x={{x}}&y={{y}}&z={{z}}"
              ]
            : [
                "https://mt0.google.com/vt/lyrs=y&x={{x}}&y={{y}}&z={{z}}",
                "https://mt1.google.com/vt/lyrs=y&x={{x}}&y={{y}}&z={{z}}",
                "https://mt2.google.com/vt/lyrs=y&x={{x}}&y={{y}}&z={{z}}",
                "https://mt3.google.com/vt/lyrs=y&x={{x}}&y={{y}}&z={{z}}"
              ],
          tileSize: 256,
          maxzoom: isTerrain ? 16 : 20,
          attribution: isTerrain ? "Google Terrain" : "Google Hybrid"
        }}
      }},
      layers: [
        {{
          id: "mission-bg",
          type: "background",
          paint: {{ "background-color": isTerrain ? "#e8ece5" : "#182028" }}
        }},
        {{
          id: "mission-raster-layer",
          type: "raster",
          source: "mission-raster"
        }}
      ]
    }};
  }}

  function switchMissionMap(provider, force = false) {{
    const map = window.__simMap;
    const valid = ["tactical_sand", "google_terrain", "google_hybrid"];
    const next = valid.includes(provider) ? provider : "tactical_sand";
    if (!map) return;
    if (!force && (isSwitching || (window.__activeViewMode === "mission" && next === currentMissionMap))) return;

    isSwitching = true;
    currentMissionMap = next;
    document.querySelectorAll("[data-mission-map]").forEach((b) => {{
      b.classList.toggle("active", b.getAttribute("data-mission-map") === next);
    }});
    const subEl = document.getElementById("pop-mission-map-sub");
    if (subEl) {{
      if (next === "tactical_sand") {{
        subEl.textContent = "Tactical Sand — golden relief & slate-blue ocean";
      }} else if (next === "google_terrain") {{
        subEl.textContent = "Google Terrain topographic relief & contours";
      }} else {{
        subEl.textContent = "Google Hybrid satellite imagery & road labels";
      }}
    }}

    /* Mission mode follows Home theme (dark or light) */
    const activeTheme = currentMode || "dark";
    document.body.classList.toggle("theme-dark", activeTheme === "dark");
    document.body.classList.toggle("theme-light", activeTheme === "light");

    map.setStyle(buildMission2DStyle(next), {{ diff: false }});
    map.once("style.load", () => {{
      if (typeof map.setProjection === "function") {{
        map.setProjection({{ type: "mercator" }});
      }}
      if (next === "tactical_sand") {{
        attachTacticalSandGradeLayer(map);
      }}
      if (window.__liveLayers) {{
        window.__liveLayers.onStyleLoaded(map, next === "google_hybrid", true);
      }}
      if (window.__missionPlanner) {{
        window.__missionPlanner.onStyleLoaded(map, window.__activeViewMode === "mission");
      }}
      if (window.__drone3d) {{
        window.__drone3d.onStyleLoaded(map, window.__activeViewMode === "mission");
      }}
      isSwitching = false;
      scheduleHudUpdate(map);
    }});
  }}

  async function switchMode(targetMode, force = false) {{
    const map = window.__simMap;
    if (!map || isSwitching || (!force && targetMode === currentMode)) return;

    isSwitching = true;
    setActiveButtons(targetMode, true);

    try {{
      const freshStyle = await buildNavigation3DStyle(targetMode);
      map.setStyle(freshStyle, {{ diff: false }});
      currentMode = targetMode;
      document.body.classList.toggle("theme-dark", targetMode === "dark");
      document.body.classList.toggle("theme-light", targetMode === "light");
      const opsSubEl = document.getElementById("home-ops-sub");
      if (opsSubEl) {{
        opsSubEl.textContent = targetMode === "dark" ? "Dark 3D · INS/GNSS" : "Light 3D · INS/GNSS";
      }}
      if (window.__ekfCharts && typeof window.__ekfCharts.redraw === "function") {{
        window.__ekfCharts.redraw();
      }}
      lastStarCamKey = "";
      renderStarfield(map);
      window.dispatchEvent(new CustomEvent("studio:theme-changed", {{ detail: {{ mode: targetMode }} }}));
    }} catch (err) {{
      console.error("Gagal mengganti mode Navigation 3D:", err);
      setActiveButtons(currentMode || "dark", false);
      isSwitching = false;
      return;
    }}

    map.once("style.load", () => {{
      if (typeof map.setProjection === "function") {{
        map.setProjection({{ type: "globe" }});
      }}
      if (typeof map.setLight === "function") {{
        if (currentMode === "dark") {{
          map.setLight({{ anchor: "viewport", color: "#F8FAFC", intensity: 0.55, position: [1.35, 315, 42] }});
        }} else {{
          map.setLight({{ anchor: "viewport", color: "#FFFFFF", intensity: 0.22, position: [1.35, 315, 55] }});
        }}
      }}
      syncGeoColorLayer(map);
      attachEarthAtmosphereLayers(map);
      attachGroundHorizonFogLayer(map);
      if (window.__liveLayers) {{
        window.__liveLayers.onStyleLoaded(map, currentMode === "dark", false);
      }}
      if (window.__missionPlanner) {{
        window.__missionPlanner.onStyleLoaded(map, false);
        if (window.__pendingMission3DFocus) {{
          window.__pendingMission3DFocus = false;
          window.__missionPlanner.flyToMission3D(map);
        }}
      }}
      if (window.__drone3d) {{
        window.__drone3d.onStyleLoaded(map, false);
      }}
      isSwitching = false;
      setActiveButtons(currentMode, false);
      scheduleHudUpdate(map);
    }});
  }}

  window.__onSimMapReady = function(map) {{
    const targetDpr = Math.min(window.devicePixelRatio || 1, {MAX_DPR});
    if (typeof map.setPixelRatio === "function") {{
      map.setPixelRatio(targetDpr);
    }}
    // Smooth scroll zoom rate ala Mapbox / FireMap.live
    if (map.scrollZoom && typeof map.scrollZoom.setWheelZoomRate === "function") {{
      map.scrollZoom.setWheelZoomRate(1 / 300);
    }}

    map.on("mousemove", (e) => {{
      cursorLat = e.lngLat.lat;
      cursorLon = e.lngLat.lng;
      scheduleHudUpdate(map);
    }});

    map.on("move", () => {{
      if (!window.__drone3dActiveFlight) {{
        renderStarfield(map);
        scheduleHudUpdate(map);
      }}
    }});

    map.on("render", () => {{
      if (!window.__drone3dActiveFlight) {{
        renderStarfield(map);
      }}
    }});

    if (btnDark) btnDark.addEventListener("click", () => switchMode("dark"));
    if (btnLight) btnLight.addEventListener("click", () => switchMode("light"));
    if (btnGeoColor) {{
      btnGeoColor.addEventListener("click", () => {{
        geoColorEnabled = !geoColorEnabled;
        btnGeoColor.classList.toggle("active", geoColorEnabled);
        syncGeoColorLayer(map);
      }});
    }}

    // Top-center segmented pill: Home (3D Globe) | Mission (2D Plan Map) | Attack (3D/2D Jamming)
    let activeViewMode = "3d";
    const modePill = document.getElementById("center-mode-pill");
    const tab3d = document.getElementById("tab-3d");
    const tabMission = document.getElementById("tab-mission");
    const tabAttack = document.getElementById("tab-attack");
    const mapOptsHome = document.getElementById("map-opts-home");
    const mapOptsMission = document.getElementById("map-opts-mission");

    let _veilTimer = 0;
    let _veilSafetyTimer = 0;
    function beginMapTransition(workFn) {{
      const veil = document.getElementById("mode-transition-veil");
      if (_veilTimer) {{ clearTimeout(_veilTimer); _veilTimer = 0; }}
      if (_veilSafetyTimer) {{ clearTimeout(_veilSafetyTimer); _veilSafetyTimer = 0; }}
      if (!veil) {{
        workFn();
        return;
      }}
      requestAnimationFrame(() => {{
        veil.classList.add("active");
      }});
      const finishVeil = () => {{
        if (_veilSafetyTimer) {{ clearTimeout(_veilSafetyTimer); _veilSafetyTimer = 0; }}
        requestAnimationFrame(() => {{
          veil.classList.remove("active");
        }});
      }};
      _veilTimer = setTimeout(() => {{
        _veilTimer = 0;
        let done = false;
        const onReady = () => {{
          if (done) return;
          done = true;
          finishVeil();
        }};
        map.once("style.load", onReady);
        _veilSafetyTimer = setTimeout(onReady, 750);
        workFn();
      }}, 290);
    }}

    window.__studioSwitchAttackStyle = (dim, fromMode = "") => {{
      const is2d = dim === "2d";
      if (starCanvas) starCanvas.style.display = "none";
      if (!is2d && fromMode === "3d") {{
        if (typeof map.setMaxPitch === "function") map.setMaxPitch(72);
        if (typeof map.setMaxZoom === "function") map.setMaxZoom(19.8);
        if (map.dragRotate) map.dragRotate.enable();
        if (map.touchPitch) map.touchPitch.enable();
        if (window.__attackMode) window.__attackMode.onStyleLoaded(map, true);
        return;
      }}
      const mpCenter = window.__missionPlanner && typeof window.__missionPlanner.getMissionCenter === "function"
        ? window.__missionPlanner.getMissionCenter()
        : null;
      const runStyleWork = () => {{
        if (mpCenter && fromMode === "mission") {{
          map.jumpTo({{
            center: mpCenter,
            zoom: 13.0,
            pitch: is2d ? 0 : 38,
            bearing: is2d ? 0 : -6
          }});
        }}
        if (is2d) {{
          const activeTheme = currentMode || "dark";
          document.body.classList.toggle("theme-dark", activeTheme === "dark");
          document.body.classList.toggle("theme-light", activeTheme === "light");
          if (map.dragRotate) map.dragRotate.disable();
          if (map.touchPitch) map.touchPitch.disable();
          if (typeof map.setMaxPitch === "function") map.setMaxPitch(0);
          if (typeof map.setMaxZoom === "function") map.setMaxZoom(20);
          switchMissionMap(currentMissionMap, true);
          map.once("style.load", () => {{
            setTimeout(() => {{
              if (window.__attackMode) window.__attackMode.onStyleLoaded(map, true);
            }}, 80);
          }});
        }} else {{
          if (typeof map.setMaxPitch === "function") map.setMaxPitch(72);
          if (typeof map.setMaxZoom === "function") map.setMaxZoom(19.8);
          if (map.dragRotate) map.dragRotate.enable();
          if (map.touchPitch) map.touchPitch.enable();
          switchMode(currentMode || "dark", true);
          map.once("style.load", () => {{
            setTimeout(() => {{
              if (window.__attackMode) window.__attackMode.onStyleLoaded(map, true);
            }}, 80);
          }});
        }}
      }};
      if (fromMode === "mission") {{
        beginMapTransition(runStyleWork);
      }} else {{
        runStyleWork();
      }}
    }};

    function setViewMode(mode, opts = {{}}) {{
      const next = mode === "mission" ? "mission" : mode === "attack" ? "attack" : "3d";
      const prev = activeViewMode;
      activeViewMode = next;
      window.__activeViewMode = next;
      if (modePill) modePill.setAttribute("data-active", next);
      if (tab3d) {{
        tab3d.classList.toggle("active", next === "3d");
        tab3d.setAttribute("aria-selected", String(next === "3d"));
      }}
      if (tabMission) {{
        tabMission.classList.toggle("active", next === "mission");
        tabMission.setAttribute("aria-selected", String(next === "mission"));
      }}
      if (tabAttack) {{
        tabAttack.classList.toggle("active", next === "attack");
        tabAttack.setAttribute("aria-selected", String(next === "attack"));
      }}
      if (mapOptsHome) mapOptsHome.style.display = next === "3d" ? "" : "none";
      if (mapOptsMission) mapOptsMission.style.display = next === "mission" ? "" : "none";
      if (next !== "3d" && typeof setOpenPanel === "function" && openPanel) {{
        setOpenPanel(null);
      }}
      document.body.classList.toggle("mission-active", next === "mission");
      document.body.classList.toggle("attack-active", next === "attack");
      if (next === "mission") {{
        const activeTheme = currentMode || "dark";
        document.body.classList.toggle("theme-dark", activeTheme === "dark");
        document.body.classList.toggle("theme-light", activeTheme === "light");
      }}

      if (prev === "attack" && next !== "attack") {{
        if (window.__attackMode) window.__attackMode.setActive(false);
        if (typeof map.setMaxBounds === "function") map.setMaxBounds(null);
      }}

      if (next === "attack") {{
        if (prev === "3d") {{
          savedHomeCam = {{
            center: map.getCenter(),
            zoom: map.getZoom(),
            pitch: map.getPitch(),
            bearing: map.getBearing()
          }};
        }} else if (prev === "mission") {{
          savedMissionCam = {{
            center: map.getCenter(),
            zoom: map.getZoom()
          }};
        }}
        if (starCanvas) starCanvas.style.display = "none";
        requestAnimationFrame(() => {{
          map.resize();
          window.dispatchEvent(new Event("resize"));
        }});
        if (window.__liveLayers && typeof window.__liveLayers.setMissionMode === "function") {{
          window.__liveLayers.setMissionMode(true);
        }}
        if (window.__missionPlanner) {{
          window.__missionPlanner.setMode("3d");
        }}
        if (window.__drone3d) {{
          window.__drone3d.setMode("attack");
        }}
        if (window.__attackMode) {{
          window.__attackMode.setActive(true, prev);
        }}
        window.dispatchEvent(new CustomEvent("studio:viewmode", {{ detail: {{ mode: next }} }}));
        return;
      }}

      if (prev !== next) {{
        const mapWrap = document.getElementById("pymaplibregl");
        if (next === "mission") {{
          savedHomeCam = {{
            center: map.getCenter(),
            zoom: map.getZoom(),
            pitch: map.getPitch(),
            bearing: map.getBearing()
          }};
          if (starCanvas) starCanvas.style.display = "none";
          if (mapWrap) mapWrap.style.filter = "none";
          if (map.dragRotate) map.dragRotate.disable();
          if (map.touchPitch) map.touchPitch.disable();
          if (typeof map.setMaxPitch === "function") map.setMaxPitch(0);
          if (typeof map.setMaxZoom === "function") map.setMaxZoom(20);
          requestAnimationFrame(() => {{
            map.resize();
            window.dispatchEvent(new Event("resize"));
          }});
          const mpCenter = window.__missionPlanner && typeof window.__missionPlanner.getMissionCenter === "function"
            ? window.__missionPlanner.getMissionCenter()
            : null;
          const targetCam = savedMissionCam || {{
            center: mpCenter ? mpCenter : (map.getZoom() < 7 ? [{SURABAYA_LON}, {SURABAYA_LAT}] : map.getCenter()),
            zoom: mpCenter ? 15 : Math.max(map.getZoom(), 13)
          }};
          beginMapTransition(() => {{
            if (activeViewMode !== "mission") return;
            const startZoom = Math.max(2.0, (Number(targetCam.zoom) || 14) - 1.45);
            map.jumpTo({{
              center: targetCam.center,
              zoom: startZoom,
              pitch: 0,
              bearing: 0
            }});
            switchMissionMap(currentMissionMap, true);
            map.once("style.load", () => {{
              if (activeViewMode !== "mission") return;
              if (!savedMissionCam && mpCenter && window.__missionPlanner && typeof window.__missionPlanner.flyToMission2D === "function") {{
                window.__missionPlanner.flyToMission2D(map);
              }} else {{
                map.easeTo({{
                  center: targetCam.center,
                  zoom: targetCam.zoom,
                  pitch: 0,
                  bearing: 0,
                  duration: 820,
                  easing: (t) => 1 - Math.pow(1 - t, 3)
                }});
              }}
            }});
          }});
        }} else {{
          if (prev === "mission") {{
            savedMissionCam = {{
              center: map.getCenter(),
              zoom: map.getZoom()
            }};
          }}
          if (starCanvas) starCanvas.style.display = "block";
          if (typeof map.setMaxPitch === "function") map.setMaxPitch(window.__drone3dActiveFlight ? 84.5 : 72);
          if (typeof map.setMaxZoom === "function") map.setMaxZoom(window.__drone3dActiveFlight ? 21.2 : 19.8);
          if (map.dragRotate) map.dragRotate.enable();
          if (map.touchPitch) map.touchPitch.enable();
          if (prev === "attack") {{
            map.resize();
          }}
          requestAnimationFrame(() => {{
            map.resize();
            window.dispatchEvent(new Event("resize"));
          }});
          const mpState = window.__missionPlanner ? window.__missionPlanner.getState() : null;
          const hasRoute = !!(mpState && mpState.waypoints && mpState.waypoints.length > 0);
          if ((opts && opts.focusMission) || hasRoute) {{
            if (window.__missionPlanner && typeof window.__missionPlanner.syncTo3D === "function") {{
              window.__missionPlanner.syncTo3D();
            }}
            window.__pendingMission3DFocus = true;
          }} else if (savedHomeCam) {{
            map.jumpTo(savedHomeCam);
          }}
          if (prev === "mission") {{
            beginMapTransition(() => {{
              if (activeViewMode === "3d") switchMode(currentMode || "dark", true);
            }});
          }} else {{
            const wasAttack2d = !!(window.__attackMode && window.__attackMode.getState && window.__attackMode.getState().dim === "2d");
            if (wasAttack2d) {{
              switchMode(currentMode || "dark", true);
            }} else if (window.__pendingMission3DFocus && window.__missionPlanner) {{
              window.__pendingMission3DFocus = false;
              window.__missionPlanner.flyToMission3D(map);
            }}
          }}
          lastStarCamKey = "";
          renderStarfield(map);
        }}
      }} else if (next === "3d" && opts && opts.focusMission && window.__missionPlanner) {{
        window.__missionPlanner.flyToMission3D(map);
      }}
      if (window.__liveLayers && typeof window.__liveLayers.setMissionMode === "function") {{
        window.__liveLayers.setMissionMode(next === "mission");
      }}
      if (window.__missionPlanner) {{
        window.__missionPlanner.setMode(next);
      }}
      if (window.__drone3d) {{
        window.__drone3d.setMode(next);
      }}
      window.dispatchEvent(new CustomEvent("studio:viewmode", {{ detail: {{ mode: next }} }}));
    }}

    if (tab3d) {{
      tab3d.addEventListener("click", () => setViewMode("3d"));
      tab3d.addEventListener("mouseenter", () => modePill && modePill.setAttribute("data-hover", "3d"));
    }}
    if (tabMission) {{
      tabMission.addEventListener("click", () => setViewMode("mission"));
      tabMission.addEventListener("mouseenter", () => modePill && modePill.setAttribute("data-hover", "mission"));
    }}
    if (tabAttack) {{
      tabAttack.addEventListener("click", () => setViewMode("attack"));
      tabAttack.addEventListener("mouseenter", () => modePill && modePill.setAttribute("data-hover", "attack"));
    }}
    if (modePill) {{
      modePill.addEventListener("mouseleave", () => modePill.removeAttribute("data-hover"));
    }}

    // --- Left Liquid Glass Dock & Popover Controls ---
    const dockBtns = Array.from(document.querySelectorAll("#side-glass-dock .dock-btn[data-panel]"));
    const popoverEl = document.getElementById("dock-popover");
    let openPanel = null;

    function setOpenPanel(panelId) {{
      openPanel = openPanel === panelId ? null : panelId;
      dockBtns.forEach((b) => b.classList.toggle("open", b.getAttribute("data-panel") === openPanel));
      document.querySelectorAll("#dock-popover .pop-section").forEach((sec) => {{
        sec.classList.toggle("active", sec.id === `panel-${{openPanel}}`);
      }});
      if (popoverEl) {{
        popoverEl.classList.toggle("visible", !!openPanel);
      }}
    }}

    dockBtns.forEach((btn) => {{
      btn.addEventListener("click", (e) => {{
        e.stopPropagation();
        setOpenPanel(btn.getAttribute("data-panel"));
      }});
    }});

    document.addEventListener("click", (e) => {{
      if (!openPanel) return;
      const t = e.target;
      if (popoverEl && popoverEl.contains(t)) return;
      if (t && t.closest && t.closest("#side-glass-dock")) return;
      setOpenPanel(null);
    }});

    // Map Panel bindings (Home 3D + Mission 2D)
    document.querySelectorAll("[data-theme]").forEach((btn) => {{
      btn.addEventListener("click", () => {{
        const theme = btn.getAttribute("data-theme") || "dark";
        document.querySelectorAll("[data-theme]").forEach((b) => {{
          b.classList.toggle("active", b.getAttribute("data-theme") === theme);
        }});
        switchMode(theme);
      }});
    }});

    document.querySelectorAll("[data-mission-map]").forEach((btn) => {{
      btn.addEventListener("click", () => {{
        const provider = btn.getAttribute("data-mission-map") || "google_hybrid";
        switchMissionMap(provider);
      }});
    }});

    const swGeoColor = document.getElementById("sw-geocolor");
    if (swGeoColor) {{
      swGeoColor.addEventListener("click", () => {{
        geoColorEnabled = !geoColorEnabled;
        swGeoColor.classList.toggle("on", geoColorEnabled);
        syncGeoColorLayer(map);
      }});
    }}

    const swTrees = document.getElementById("sw-trees");
    if (swTrees) {{
      swTrees.addEventListener("click", () => {{
        treesEnabled = !treesEnabled;
        swTrees.classList.toggle("on", treesEnabled);
        syncTreesLayerVisibility(map);
        if (treesEnabled) {{
          scheduleRealTreesFetch(map, true, 0);
        }} else {{
          setTreesLoading(false);
        }}
      }});
    }}

    // Satellite Panel bindings
    const swGnss = document.getElementById("sw-gnss");
    if (swGnss) {{
      swGnss.addEventListener("click", () => {{
        const next = !swGnss.classList.contains("on");
        swGnss.classList.toggle("on", next);
        if (window.__liveLayers) window.__liveLayers.setGnssEnabled(next);
      }});
    }}

    document.querySelectorAll("[data-gnss-const]").forEach((btn) => {{
      btn.addEventListener("click", () => {{
        const val = btn.getAttribute("data-gnss-const") || "ALL";
        document.querySelectorAll("[data-gnss-const]").forEach((b) => {{
          b.classList.toggle("active", b.getAttribute("data-gnss-const") === val);
        }});
        if (window.__liveLayers) window.__liveLayers.setConstellation(val);
        if (window.__drone3d && typeof window.__drone3d.triggerGnssEval === "function") {{
          window.__drone3d.triggerGnssEval();
        }}
      }});
    }});

    document.querySelectorAll("[data-track-mode]").forEach((btn) => {{
      btn.addEventListener("click", () => {{
        const mode = btn.getAttribute("data-track-mode") || "arc";
        document.querySelectorAll("[data-track-mode]").forEach((b) => {{
          b.classList.toggle("active", b.getAttribute("data-track-mode") === mode);
        }});
        if (window.__liveLayers) window.__liveLayers.setTrackMode(mode);
      }});
    }});

    // Signal Sine Wave 3D, Satellite Coverage Footprint, GNSS Receiver HUD & Elevation Mask bindings
    const swGnssRays = document.getElementById("sw-gnss-rays");
    let gnssRaysOn = false;
    function setGnssRaysUi(next) {{
      gnssRaysOn = !!next;
      if (swGnssRays) swGnssRays.classList.toggle("on", gnssRaysOn);
      if (window.__drone3d && typeof window.__drone3d.setSignalRaysEnabled === "function") {{
        window.__drone3d.setSignalRaysEnabled(gnssRaysOn);
      }}
    }}
    if (swGnssRays) swGnssRays.addEventListener("click", () => setGnssRaysUi(!gnssRaysOn));

    const swGnssFp = document.getElementById("sw-gnss-footprint");
    let gnssFpOn = false;
    function setGnssFootprintUi(next) {{
      gnssFpOn = !!next;
      if (swGnssFp) swGnssFp.classList.toggle("on", gnssFpOn);
      if (window.__liveLayers && typeof window.__liveLayers.setFootprintsEnabled === "function") {{
        window.__liveLayers.setFootprintsEnabled(gnssFpOn);
      }}
    }}
    if (swGnssFp) swGnssFp.addEventListener("click", () => setGnssFootprintUi(!gnssFpOn));

    const swGnssHud = document.getElementById("sw-gnss-hud");

    // =========================================================================
    // HOME 3D FLEXIBLE LIQUID GLASS PANEL SYSTEM
    // (Bottom-Right "Panel" Switcher, Dock/Float Move, Resize, Drag-to-Reorder)
    // =========================================================================
    const homePanelState = {{
      gnss: false,
      signal: false,
      playback: false,
      ekfMap: false,
      ekfVn: false,
      ekfVe: false,
      ekfVd: false,
      ekfHeight: false
    }};
    const homeSubState = {{
      ekf: {{ map: false, vN: false, vE: false, vD: false, height: false }}
    }};
    const GRAPH_CARD_KEYS = ["ekfMap", "ekfVn", "ekfVe", "ekfVd", "ekfHeight"];
    const GRAPH_CARD_BY_KIND = {{
      map: "ekfMap",
      vN: "ekfVn",
      vE: "ekfVe",
      vD: "ekfVd",
      height: "ekfHeight"
    }};
    const HOME_SIDEBAR_KEYS = ["gnss", "signal", ...GRAPH_CARD_KEYS];
    let homePanelFloating = false;
    let homeDockWidthPx = 312;
    let homeUserResized = false;

    const homePanelBtn = document.getElementById("home-panel-btn");
    const homePanelMenu = document.getElementById("home-panel-menu");
    const homePanelBadge = document.getElementById("home-panel-badge");
    const homeSidebar = document.getElementById("home-sidebar");
    const homeResizeEdge = document.getElementById("home-resize-sidebar");
    const homeDragBar = document.getElementById("home-side-drag-bar");
    const homeDockBtn = document.getElementById("home-dock-btn");
    const homeCloseAllBtn = document.getElementById("home-close-all-btn");
    const homeCardsList = document.getElementById("home-cards-list");

    let homeMapResizeRaf = 0;
    function scheduleHomeMapResize() {{
      if (homeMapResizeRaf) return;
      homeMapResizeRaf = requestAnimationFrame(() => {{
        homeMapResizeRaf = 0;
        if (window.__simMap && typeof window.__simMap.resize === "function") {{
          window.__simMap.resize();
        }}
        if (window.__liveLayers && typeof window.__liveLayers.resizeWind === "function") {{
          window.__liveLayers.resizeWind();
        }}
        if (window.__ekfCharts && typeof window.__ekfCharts.redraw === "function") {{
          window.__ekfCharts.redraw();
        }}
      }});
    }}

    let lastGnssSolDetail = null;
    function syncHomePanelUi() {{
      let activeCount = 0;
      let rightCardCount = 0;
      for (const [k, on] of Object.entries(homePanelState)) {{
        const card = document.getElementById(`home-card-${{k}}`);
        if (on) {{
          activeCount++;
          if (HOME_SIDEBAR_KEYS.includes(k) && !(card && card.classList.contains("is-detached"))) {{
            rightCardCount++;
          }}
        }}
        if (card) card.classList.toggle("active", !!on);
        const item = document.querySelector(`[data-home-panel-toggle="${{k}}"]`);
        if (item) item.setAttribute("aria-checked", on ? "true" : "false");
      }}
      for (const [kind, cKey] of Object.entries(GRAPH_CARD_BY_KIND)) {{
        const on = !!homePanelState[cKey];
        homeSubState.ekf[kind] = on;
        const subBtn = document.querySelector(`[data-sub-toggle="ekf:${{kind}}"]`);
        if (subBtn) subBtn.setAttribute("aria-checked", on ? "true" : "false");
      }}
      const anyRightOpen = rightCardCount > 0;
      const anyEkfOpen = GRAPH_CARD_KEYS.some((k) => !!homePanelState[k]);
      const ekfDockedOpen = GRAPH_CARD_KEYS.some((k) => {{
        if (!homePanelState[k]) return false;
        const el = document.getElementById(`home-card-${{k}}`);
        return !(el && el.classList.contains("is-detached"));
      }});
      const graphMenuBtn = document.querySelector('[data-home-panel-toggle="ekf"]');
      if (graphMenuBtn) graphMenuBtn.setAttribute("aria-checked", anyEkfOpen ? "true" : "false");
      if (ekfDockedOpen && !homePanelFloating && !homeUserResized && homeDockWidthPx < 378) {{
        homeDockWidthPx = 378;
        document.documentElement.style.setProperty("--home-side-w", `${{homeDockWidthPx}}px`);
      }}
      document.body.classList.toggle("home-panel-open", anyRightOpen);
      document.body.classList.toggle("home-panel-docked", anyRightOpen && !homePanelFloating);
      document.body.classList.toggle("home-show-playback", !!homePanelState.playback);
      document.body.classList.toggle("gnss-hud-on", !!homePanelState.gnss);
      document.body.classList.toggle("ekf-panel-on", anyEkfOpen);
      if (swGnssHud) swGnssHud.classList.toggle("on", !!homePanelState.gnss);
      if (homePanelBadge) {{
        homePanelBadge.textContent = String(activeCount);
        homePanelBadge.classList.toggle("has-count", activeCount > 0);
      }}
      if (homePanelState.gnss || anyEkfOpen) {{
        if (homePanelState.gnss && typeof renderGnssHud === "function" && lastGnssSolDetail) renderGnssHud(lastGnssSolDetail);
        if (window.__drone3d && typeof window.__drone3d.triggerGnssEval === "function") {{
          window.__drone3d.triggerGnssEval();
        }}
      }}
      if (window.__ekfCharts && typeof window.__ekfCharts.syncState === "function") {{
        window.__ekfCharts.syncState({{ ekf: anyEkfOpen }}, homeSubState);
      }}
      scheduleHomeMapResize();
    }}
    window.__ensureMissionPlaybackVisible = () => {{
      if (!homePanelState.playback) {{
        homePanelState.playback = true;
        const pbBtn = document.querySelector('[data-home-panel-toggle="playback"]');
        if (pbBtn) pbBtn.setAttribute("aria-checked", "true");
        syncHomePanelUi();
      }}
    }};
    // Sub-panel expand/collapse & per-chart toggles inside #home-panel-menu
    document.querySelectorAll("[data-sublist-expand]").forEach((btn) => {{
      btn.addEventListener("click", (e) => {{
        e.stopPropagation();
        const key = btn.getAttribute("data-sublist-expand");
        const list = document.getElementById(`sublist-${{key}}`);
        if (!list) return;
        const open = !list.classList.contains("open");
        list.classList.toggle("open", open);
        btn.classList.toggle("open", open);
      }});
    }});
    document.querySelectorAll("[data-sub-toggle]").forEach((btn) => {{
      btn.addEventListener("click", (e) => {{
        e.stopPropagation();
        const raw = btn.getAttribute("data-sub-toggle") || "";
        const [grp, kind] = raw.split(":");
        const cKey = GRAPH_CARD_BY_KIND[kind];
        if (!grp || !cKey) return;
        homePanelState[cKey] = !homePanelState[cKey];
        syncHomePanelUi();
      }});
    }});
    window.__closeEkfGraphs = () => {{
      for (const k of GRAPH_CARD_KEYS) homePanelState[k] = false;
      syncHomePanelUi();
    }};

    function setHomePanelDocked() {{
      homePanelFloating = false;
      if (homeSidebar) {{
        homeSidebar.classList.remove("floating");
        homeSidebar.style.left = "";
        homeSidebar.style.top = "";
        homeSidebar.style.width = "";
        homeSidebar.style.height = "";
      }}
      document.documentElement.style.setProperty("--home-side-w", `${{homeDockWidthPx}}px`);
      syncHomePanelUi();
    }}

    if (swGnssHud) {{
      swGnssHud.addEventListener("click", () => {{
        homePanelState.gnss = !homePanelState.gnss;
        syncHomePanelUi();
      }});
    }}

    if (homePanelBtn && homePanelMenu) {{
      homePanelBtn.addEventListener("click", (e) => {{
        e.stopPropagation();
        const open = !homePanelMenu.classList.contains("visible");
        homePanelMenu.classList.toggle("visible", open);
        homePanelBtn.classList.toggle("open", open);
        homePanelBtn.setAttribute("aria-expanded", open ? "true" : "false");
      }});
      document.addEventListener("pointerdown", (e) => {{
        if (!homePanelMenu.classList.contains("visible")) return;
        if (e.target && e.target.closest && e.target.closest("#home-panel-wrap")) return;
        homePanelMenu.classList.remove("visible");
        homePanelBtn.classList.remove("open");
        homePanelBtn.setAttribute("aria-expanded", "false");
      }});
    }}

    document.querySelectorAll("[data-home-panel-toggle]").forEach((btn) => {{
      btn.addEventListener("click", (e) => {{
        e.stopPropagation();
        const key = btn.getAttribute("data-home-panel-toggle");
        if (key === "ekf") {{
          const anyOn = GRAPH_CARD_KEYS.some((k) => !!homePanelState[k]);
          for (const k of GRAPH_CARD_KEYS) homePanelState[k] = !anyOn;
          syncHomePanelUi();
          return;
        }}
        if (!key || !(key in homePanelState)) return;
        homePanelState[key] = !homePanelState[key];
        syncHomePanelUi();
      }});
    }});

    document.querySelectorAll("[data-home-card-close]").forEach((btn) => {{
      btn.addEventListener("click", (e) => {{
        e.stopPropagation();
        const key = btn.getAttribute("data-home-card-close");
        if (!key || !(key in homePanelState)) return;
        homePanelState[key] = false;
        syncHomePanelUi();
      }});
    }});

    if (homeCloseAllBtn) {{
      homeCloseAllBtn.addEventListener("click", (e) => {{
        e.stopPropagation();
        for (const k of HOME_SIDEBAR_KEYS) {{
          const card = document.getElementById(`home-card-${{k}}`);
          if (!(card && card.classList.contains("is-detached"))) {{
            homePanelState[k] = false;
          }}
        }}
        syncHomePanelUi();
      }});
    }}
    if (homeDockBtn) {{
      homeDockBtn.addEventListener("click", (e) => {{
        e.stopPropagation();
        setHomePanelDocked();
      }});
    }}

    // Left-edge drag-to-resize when docked (rAF 60 FPS + blur-safe, double-click resets width)
    if (homeResizeEdge) {{
      let resizing = false, edgeRaf = 0, edgeClientX = 0;
      const applyEdgeResize = () => {{
        edgeRaf = 0;
        if (!resizing) return;
        const vw = window.innerWidth || 1280;
        const nextW = Math.max(260, Math.min(480, Math.round(vw - edgeClientX)));
        homeDockWidthPx = nextW;
        document.documentElement.style.setProperty("--home-side-w", `${{nextW}}px`);
        scheduleHomeMapResize();
      }};
      homeResizeEdge.addEventListener("pointerdown", (e) => {{
        if (e.button !== 0 || homePanelFloating) return;
        e.preventDefault();
        resizing = true;
        homeResizeEdge.classList.add("active");
        document.body.classList.add("home-resizing", "home-card-interacting");
        if (homeResizeEdge.setPointerCapture) {{
          try {{ homeResizeEdge.setPointerCapture(e.pointerId); }} catch (_e) {{}}
        }}
      }});
      homeResizeEdge.addEventListener("pointermove", (e) => {{
        if (!resizing) return;
        edgeClientX = e.clientX;
        if (!edgeRaf) edgeRaf = requestAnimationFrame(applyEdgeResize);
      }});
      const endEdgeResize = () => {{
        if (!resizing) return;
        resizing = false;
        if (edgeRaf) {{ cancelAnimationFrame(edgeRaf); edgeRaf = 0; }}
        homeResizeEdge.classList.remove("active");
        document.body.classList.remove("home-resizing", "home-card-interacting");
        scheduleHomeMapResize();
      }};
      homeResizeEdge.addEventListener("pointerup", endEdgeResize);
      homeResizeEdge.addEventListener("pointercancel", endEdgeResize);
      window.addEventListener("blur", endEdgeResize);
      homeResizeEdge.addEventListener("dblclick", () => {{
        homeDockWidthPx = 312;
        document.documentElement.style.setProperty("--home-side-w", "312px");
        scheduleHomeMapResize();
      }});
    }}

    // Drag header to move panel anywhere on screen (rAF 60 FPS + blur-safe)
    if (homeDragBar && homeSidebar) {{
      let dragging = false, sbRaf = 0, sbX = 0, sbY = 0;
      let startX = 0, startY = 0, origL = 0, origT = 0;
      const applySbMove = () => {{
        sbRaf = 0;
        if (!dragging) return;
        const vw = window.innerWidth || 1280;
        const vh = window.innerHeight || 760;
        const rect = homeSidebar.getBoundingClientRect();
        const nextL = Math.max(10, Math.min(vw - rect.width - 10, origL + (sbX - startX)));
        const nextT = Math.max(10, Math.min(vh - 60, origT + (sbY - startY)));
        homeSidebar.style.left = `${{Math.round(nextL)}}px`;
        homeSidebar.style.top = `${{Math.round(nextT)}}px`;
      }};
      homeDragBar.addEventListener("pointerdown", (e) => {{
        if (e.button !== 0) return;
        if (e.target && e.target.closest && e.target.closest("button")) return;
        e.preventDefault();
        const rect = homeSidebar.getBoundingClientRect();
        dragging = true;
        startX = sbX = e.clientX;
        startY = sbY = e.clientY;
        origL = rect.left;
        origT = rect.top;
        document.body.classList.add("home-card-interacting");
        if (!homePanelFloating) {{
          homePanelFloating = true;
          homeSidebar.classList.add("floating");
          homeSidebar.style.left = `${{Math.round(rect.left)}}px`;
          homeSidebar.style.top = `${{Math.round(rect.top)}}px`;
          homeSidebar.style.width = `${{Math.round(rect.width)}}px`;
          homeSidebar.style.height = `${{Math.min(Math.round(rect.height), Math.round((window.innerHeight || 760) * 0.78))}}px`;
          syncHomePanelUi();
        }}
        if (homeDragBar.setPointerCapture) {{
          try {{ homeDragBar.setPointerCapture(e.pointerId); }} catch (_e) {{}}
        }}
      }});
      homeDragBar.addEventListener("pointermove", (e) => {{
        if (!dragging) return;
        sbX = e.clientX; sbY = e.clientY;
        if (!sbRaf) sbRaf = requestAnimationFrame(applySbMove);
      }});
      const endMove = () => {{
        if (!dragging) return;
        dragging = false;
        if (sbRaf) {{ cancelAnimationFrame(sbRaf); sbRaf = 0; }}
        document.body.classList.remove("home-card-interacting");
      }};
      homeDragBar.addEventListener("pointerup", endMove);
      homeDragBar.addEventListener("pointercancel", endMove);
      window.addEventListener("blur", endMove);
      homeDragBar.addEventListener("dblclick", () => setHomePanelDocked());
    }}

    // 8-way edge & corner width/height resize when #home-sidebar is floating (matches detached cards, zero corner icon)
    if (homeSidebar) {{
      const detectPanelEdge = (e) => {{
        if (!homePanelFloating) return "";
        const rect = homeSidebar.getBoundingClientRect();
        const pad = 10;
        const x = e.clientX - rect.left;
        const y = e.clientY - rect.top;
        const onL = x >= -4 && x <= pad;
        const onR = x >= rect.width - pad && x <= rect.width + 4;
        const onT = y >= -4 && y <= pad;
        const onB = y >= rect.height - pad && y <= rect.height + 4;
        if (onT && onL) return "tl";
        if (onT && onR) return "tr";
        if (onB && onL) return "bl";
        if (onB && onR) return "br";
        if (onL) return "l";
        if (onR) return "r";
        if (onT) return "t";
        if (onB) return "b";
        return "";
      }};
      const cursorForPanelEdge = (edge) => {{
        if (edge === "l" || edge === "r") return "ew-resize";
        if (edge === "t" || edge === "b") return "ns-resize";
        if (edge === "tl" || edge === "br") return "nwse-resize";
        if (edge === "tr" || edge === "bl") return "nesw-resize";
        return "";
      }};

      let fResizing = false, fEdge = "", fPid = null, frRaf = 0, frX = 0, frY = 0;
      let sX = 0, sY = 0, sL = 0, sT = 0, sW = 0, sH = 0;

      const applyFResize = () => {{
        frRaf = 0;
        if (!fResizing) return;
        const dx = frX - sX;
        const dy = frY - sY;
        const vw = window.innerWidth || 1280;
        const vh = window.innerHeight || 760;
        const minW = 244, maxW = Math.min(540, vw - 24);
        const minH = 210, maxH = Math.max(minH, vh - 80);

        let nl = sL, nt = sT, nw = sW, nh = sH;
        if (fEdge.includes("r")) {{
          nw = Math.max(minW, Math.min(maxW, sW + dx));
        }}
        if (fEdge.includes("l")) {{
          nw = Math.max(minW, Math.min(maxW, sW - dx));
          nl = Math.max(8, sL + (sW - nw));
        }}
        if (fEdge.includes("b")) {{
          nh = Math.max(minH, Math.min(maxH, sH + dy));
        }}
        if (fEdge.includes("t")) {{
          nh = Math.max(minH, Math.min(maxH, sH - dy));
          const rawT = sT + (sH - nh);
          if (rawT < 66) {{
            nh = Math.max(minH, sH + (sT - 66));
            nt = 66;
          }} else {{
            nt = rawT;
          }}
        }}

        if (fEdge.includes("l")) {{
          homeSidebar.style.left = `${{Math.round(nl)}}px`;
          homeSidebar.style.right = "auto";
        }}
        if (fEdge.includes("t")) {{
          homeSidebar.style.top = `${{Math.round(nt)}}px`;
          homeSidebar.style.bottom = "auto";
        }}
        if (fEdge.includes("l") || fEdge.includes("r")) homeSidebar.style.width = `${{Math.round(nw)}}px`;
        if (fEdge.includes("t") || fEdge.includes("b")) homeSidebar.style.height = `${{Math.round(nh)}}px`;
        if (window.__ekfCharts && typeof window.__ekfCharts.redraw === "function") {{
          window.__ekfCharts.redraw();
        }}
      }};

      homeSidebar.addEventListener("pointermove", (e) => {{
        if (fResizing || !homePanelFloating) {{
          if (!homePanelFloating) homeSidebar.style.cursor = "";
          return;
        }}
        homeSidebar.style.cursor = cursorForPanelEdge(detectPanelEdge(e));
      }});
      homeSidebar.addEventListener("pointerleave", () => {{
        if (!fResizing) homeSidebar.style.cursor = "";
      }});

      const onWinFResizeMove = (e) => {{
        if (!fResizing || (fPid !== null && e.pointerId !== fPid)) return;
        frX = e.clientX; frY = e.clientY;
        if (!frRaf) frRaf = requestAnimationFrame(applyFResize);
      }};
      const endFResize = (e) => {{
        if (!fResizing || (e && e.pointerId !== undefined && fPid !== null && e.pointerId !== fPid)) return;
        fResizing = false;
        fEdge = "";
        fPid = null;
        homeSidebar.style.cursor = "";
        if (frRaf) {{ cancelAnimationFrame(frRaf); frRaf = 0; }}
        document.body.classList.remove("home-card-interacting");
        window.removeEventListener("pointermove", onWinFResizeMove);
        window.removeEventListener("pointerup", endFResize);
        window.removeEventListener("pointercancel", endFResize);
        window.removeEventListener("blur", endFResize);
      }};

      homeSidebar.addEventListener("pointerdown", (e) => {{
        if (e.button !== 0 || !homePanelFloating) return;
        const edge = detectPanelEdge(e);
        if (!edge) return;
        e.preventDefault();
        e.stopPropagation();
        const rect = homeSidebar.getBoundingClientRect();
        fResizing = true;
        fEdge = edge;
        fPid = e.pointerId;
        sX = frX = e.clientX; sY = frY = e.clientY;
        sL = rect.left; sT = rect.top; sW = rect.width; sH = rect.height;
        homeSidebar.style.cursor = cursorForPanelEdge(edge);
        document.body.classList.add("home-card-interacting");
        window.addEventListener("pointermove", onWinFResizeMove);
        window.addEventListener("pointerup", endFResize);
        window.addEventListener("pointercancel", endFResize);
        window.addEventListener("blur", endFResize);
      }}, true);
    }}

    // Mission-style FLIP + Lift + Placeholder + Fly-to-Settle for Studio Panel cards (reorder, tear-out, & dock-back)
    if (homeCardsList) {{
      let topFloatZ = 26;
      const dockDropZone = document.createElement("div");
      dockDropZone.id = "home-dock-dropzone";
      dockDropZone.innerHTML = "<span>Drop to Dock into Panel</span>";
      document.body.appendChild(dockDropZone);

      const getDockedCards = () =>
        Array.from(homeCardsList.querySelectorAll(":scope > .home-card[data-home-card]"));

      function flipAnimate(siblings, mutateDom) {{
        const firstRects = new Map();
        siblings.forEach((el) => firstRects.set(el, el.getBoundingClientRect()));
        mutateDom();
        siblings.forEach((el) => {{
          const first = firstRects.get(el);
          if (!first) return;
          const last = el.getBoundingClientRect();
          const dy = first.top - last.top;
          const dx = first.left - last.left;
          if (Math.abs(dy) < 0.5 && Math.abs(dx) < 0.5) return;
          el.style.transition = "none";
          el.style.transform = `translate3d(${{dx}}px, ${{dy}}px, 0)`;
          el.getBoundingClientRect();
          el.style.transition = "transform 0.46s var(--ios-spring)";
          el.style.transform = "translate3d(0, 0, 0)";
          const clear = () => {{
            el.style.transition = "";
            el.style.transform = "";
            el.removeEventListener("transitionend", clear);
          }};
          el.addEventListener("transitionend", clear);
        }});
      }}

      function isInDockDropZone(clientX, clientY) {{
        if (clientY < 64) return false;
        const sideRc = homeSidebar && document.body.classList.contains("home-panel-open")
          ? homeSidebar.getBoundingClientRect()
          : null;
        if (sideRc && sideRc.width > 40) {{
          return clientX >= sideRc.left - 16 && clientX <= sideRc.right + 16 && clientY >= sideRc.top - 12;
        }}
        const zoneW = Math.max(homeDockWidthPx || 312, 260);
        return clientX >= window.innerWidth - zoneW - 18;
      }}

      function setDockDropVisible(show) {{
        dockDropZone.classList.toggle("visible", !!show);
      }}

      function clampDetachedCard(card, left, top) {{
        const w = card.offsetWidth || 340;
        const maxL = Math.max(8, window.innerWidth - w - 8);
        const maxT = Math.max(66, window.innerHeight - 56);
        card.style.left = `${{Math.max(8, Math.min(maxL, left))}}px`;
        card.style.top = `${{Math.max(66, Math.min(maxT, top))}}px`;
      }}

      function syncCardWideClass(card) {{
        if (!card) return;
        const w = card.offsetWidth || parseFloat(card.style.width) || 0;
        card.classList.toggle("is-wide", w >= 460);
      }}

      homeCardsList.querySelectorAll(".home-card").forEach((card) => {{

        card.addEventListener("pointerdown", () => {{
          if (card.classList.contains("is-detached")) {{
            topFloatZ += 1;
            card.style.zIndex = String(topFloatZ);
          }}
        }});

        // 8-way edge & corner resize when detached (drag left/right for width, top/bottom for height, or corners for both)
        function detectCardResizeEdge(clientX, clientY) {{
          if (!card.classList.contains("is-detached")) return "";
          const rc = card.getBoundingClientRect();
          const pad = 9;
          const sbPad = (card.scrollHeight > card.clientHeight + 2) ? 6 : 0;
          const onL = clientX - rc.left <= pad;
          const onR = (rc.right - clientX > sbPad) && (rc.right - clientX <= sbPad + pad);
          const onT = clientY - rc.top <= pad;
          const onB = rc.bottom - clientY <= pad;
          if (onT && onL) return "tl";
          if (onT && onR) return "tr";
          if (onB && onL) return "bl";
          if (onB && onR) return "br";
          if (onL) return "l";
          if (onR) return "r";
          if (onT) return "t";
          if (onB) return "b";
          return "";
        }}

        function cursorForEdge(edge) {{
          if (edge === "l" || edge === "r") return "ew-resize";
          if (edge === "t" || edge === "b") return "ns-resize";
          if (edge === "tl" || edge === "br") return "nwse-resize";
          if (edge === "tr" || edge === "bl") return "nesw-resize";
          return "";
        }}

        let rActive = false, rEdge = "", rPid = null, rX = 0, rY = 0, rL = 0, rT = 0, rW = 0, rH = 0;
        let rRaf = 0, rLastClientX = 0, rLastClientY = 0;

        const applyCardResize = () => {{
          rRaf = 0;
          if (!rActive) return;
          const dx = rLastClientX - rX;
          const dy = rLastClientY - rY;
          const minW = 260, maxW = Math.round(window.innerWidth * 0.94);
          const minH = 150, maxH = Math.round(window.innerHeight - 88);

          let nl = rL, nt = rT, nw = rW, nh = rH;
          if (rEdge.includes("r")) {{
            nw = Math.max(minW, Math.min(maxW, rW + dx));
          }}
          if (rEdge.includes("l")) {{
            const rawW = rW - dx;
            nw = Math.max(minW, Math.min(maxW, rawW));
            nl = Math.max(8, rL + (rW - nw));
          }}
          if (rEdge.includes("b")) {{
            nh = Math.max(minH, Math.min(maxH, rH + dy));
          }}
          if (rEdge.includes("t")) {{
            const rawH = rH - dy;
            nh = Math.max(minH, Math.min(maxH, rawH));
            const rawT = rT + (rH - nh);
            if (rawT < 66) {{
              nh = Math.max(minH, rH + (rT - 66));
              nt = 66;
            }} else {{
              nt = rawT;
            }}
          }}

          if (rEdge.includes("l")) card.style.left = `${{Math.round(nl)}}px`;
          if (rEdge.includes("t")) card.style.top = `${{Math.round(nt)}}px`;
          if (rEdge.includes("l") || rEdge.includes("r")) card.style.width = `${{Math.round(nw)}}px`;
          if (rEdge.includes("t") || rEdge.includes("b")) card.style.height = `${{Math.round(nh)}}px`;
          syncCardWideClass(card);
          if (window.__ekfCharts && typeof window.__ekfCharts.redraw === "function") {{
            window.__ekfCharts.redraw();
          }}
        }};

        const onWinResizeMove = (e) => {{
          if (!rActive || (rPid !== null && e.pointerId !== rPid)) return;
          rLastClientX = e.clientX;
          rLastClientY = e.clientY;
          if (!rRaf) rRaf = requestAnimationFrame(applyCardResize);
        }};

        const onWinResizeEnd = (e) => {{
          if (!rActive || (e && e.pointerId !== undefined && rPid !== null && e.pointerId !== rPid)) return;
          rActive = false;
          rEdge = "";
          rPid = null;
          if (rRaf) {{ cancelAnimationFrame(rRaf); rRaf = 0; }}
          document.body.classList.remove("home-card-interacting");
          window.removeEventListener("pointermove", onWinResizeMove);
          window.removeEventListener("pointerup", onWinResizeEnd);
          window.removeEventListener("pointercancel", onWinResizeEnd);
          window.removeEventListener("blur", onWinResizeEnd);
        }};

        card.addEventListener("pointermove", (e) => {{
          if (rActive || !card.classList.contains("is-detached")) {{
            if (!rActive && card.style.cursor) card.style.cursor = "";
            return;
          }}
          const edge = detectCardResizeEdge(e.clientX, e.clientY);
          card.style.cursor = cursorForEdge(edge);
        }});

        card.addEventListener("pointerleave", () => {{
          if (!rActive) card.style.cursor = "";
        }});

        card.addEventListener("pointerdown", (e) => {{
          if (e.button !== 0 || !card.classList.contains("is-detached")) return;
          const edge = detectCardResizeEdge(e.clientX, e.clientY);
          if (!edge) return;
          e.preventDefault();
          e.stopPropagation();
          rActive = true;
          rEdge = edge;
          rPid = e.pointerId;
          rX = rLastClientX = e.clientX;
          rY = rLastClientY = e.clientY;
          const rc = card.getBoundingClientRect();
          rL = rc.left;
          rT = rc.top;
          rW = rc.width;
          rH = rc.height;
          topFloatZ += 1;
          card.style.zIndex = String(topFloatZ);
          document.body.classList.add("home-card-interacting");
          window.addEventListener("pointermove", onWinResizeMove);
          window.addEventListener("pointerup", onWinResizeEnd);
          window.addEventListener("pointercancel", onWinResizeEnd);
          window.addEventListener("blur", onWinResizeEnd);
        }});

        // Mission-style pointer drag: 60 FPS rAF coalescing + blur-safe + settle-interrupt-safe
        const head = card.querySelector(".home-card-head");
        if (!head) return;
        const cardKey = card.getAttribute("data-home-card");
        let started = false, dragPid = null, startX = 0, startY = 0, offX = 0, offY = 0;
        let origRect = null, placeholder = null, wasDetached = false;
        let dragRaf = 0, lastDragX = 0, lastDragY = 0;

        function ensurePlaceholder(refRect, dropY) {{
          if (!placeholder) {{
            placeholder = document.createElement("div");
            placeholder.className = "home-card-placeholder";
            placeholder.style.height = `${{Math.min(240, Math.max(84, refRect.height || 140))}}px`;
            const siblings = getDockedCards().filter((c) => c !== card && c.classList.contains("active"));
            let inserted = false;
            if (typeof dropY === "number") {{
              for (const sib of siblings) {{
                const r = sib.getBoundingClientRect();
                if (dropY < r.top + r.height * 0.5) {{
                  flipAnimate(siblings, () => homeCardsList.insertBefore(placeholder, sib));
                  inserted = true;
                  break;
                }}
              }}
            }}
            if (!inserted) {{
              flipAnimate(siblings, () => homeCardsList.appendChild(placeholder));
            }}
          }}
        }}

        function removePlaceholder() {{
          if (!placeholder) return;
          const ph = placeholder;
          placeholder = null;
          const siblings = getDockedCards().filter((c) => c !== card && c.classList.contains("active"));
          flipAnimate(siblings, () => {{
            if (ph.parentNode) ph.remove();
          }});
        }}

        function startDrag(clientX, clientY) {{
          if (card.__settleTimer) {{
            clearTimeout(card.__settleTimer);
            card.__settleTimer = 0;
            card.classList.remove("home-settling");
          }}
          started = true;
          wasDetached = card.classList.contains("is-detached");
          origRect = card.getBoundingClientRect();
          offX = Math.min(startX - origRect.left, Math.max(40, origRect.width * 0.6));
          offY = startY - origRect.top;

          if (!wasDetached) {{
            placeholder = document.createElement("div");
            placeholder.className = "home-card-placeholder";
            placeholder.style.height = `${{origRect.height}}px`;
            homeCardsList.insertBefore(placeholder, card);
            card.style.width = `${{origRect.width}}px`;
            card.style.boxSizing = "border-box";
            card.style.left = `${{origRect.left}}px`;
            card.style.top = `${{origRect.top}}px`;
            document.body.appendChild(card);
          }} else {{
            card.style.boxSizing = "border-box";
          }}
          card.classList.add("home-floating");
          topFloatZ += 1;
          card.style.zIndex = String(Math.max(10050, topFloatZ));
          moveDrag(clientX, clientY);
        }}

        function moveDrag(clientX, clientY) {{
          const curLeft = clientX - offX;
          const curTop = clientY - offY;
          card.style.left = `${{curLeft}}px`;
          card.style.top = `${{Math.max(66, Math.min(window.innerHeight - 56, curTop))}}px`;

          const inZone = isInDockDropZone(clientX, clientY);
          const siblings = getDockedCards().filter((c) => c !== card && c.classList.contains("active"));

          if (inZone) {{
            if (siblings.length > 0) {{
              setDockDropVisible(false);
              ensurePlaceholder(origRect, clientY);
              const dragMidY = curTop + (card.offsetHeight || origRect.height) * 0.5;
              for (const sib of siblings) {{
                const r = sib.getBoundingClientRect();
                const sibMidY = r.top + r.height * 0.5;
                const phIdx = Array.from(homeCardsList.children).indexOf(placeholder);
                const sibIdx = Array.from(homeCardsList.children).indexOf(sib);
                if (dragMidY < sibMidY && phIdx > sibIdx) {{
                  flipAnimate(siblings, () => homeCardsList.insertBefore(placeholder, sib));
                  break;
                }} else if (dragMidY > sibMidY && phIdx < sibIdx) {{
                  flipAnimate(siblings, () => homeCardsList.insertBefore(placeholder, sib.nextSibling));
                  break;
                }}
              }}
            }} else {{
              removePlaceholder();
              setDockDropVisible(true);
            }}
          }} else {{
            setDockDropVisible(false);
            removePlaceholder();
            if (!card.classList.contains("is-detached")) {{
              card.classList.add("is-detached");
              if (GRAPH_CARD_KEYS.includes(cardKey)) {{
                const wideW = Math.min(480, Math.max(380, window.innerWidth - 160));
                const tallH = cardKey === "ekfMap" ? 320 : 276;
                card.style.width = `${{wideW}}px`;
                card.style.height = `${{Math.min(tallH, window.innerHeight - 120)}}px`;
                syncCardWideClass(card);
                if (window.__ekfCharts && typeof window.__ekfCharts.redraw === "function") {{
                  requestAnimationFrame(() => window.__ekfCharts.redraw());
                }}
              }}
              syncHomePanelUi();
            }}
          }}
        }}

        const applyDragFrame = () => {{
          dragRaf = 0;
          if (dragPid === null) return;
          if (!started) {{
            if (Math.hypot(lastDragX - startX, lastDragY - startY) < 4) return;
            startDrag(lastDragX, lastDragY);
          }} else {{
            moveDrag(lastDragX, lastDragY);
          }}
        }};

        const onWinMove = (e) => {{
          if (dragPid === null || e.pointerId !== dragPid) return;
          lastDragX = e.clientX;
          lastDragY = e.clientY;
          if (!dragRaf) dragRaf = requestAnimationFrame(applyDragFrame);
        }};

        const onWinEnd = (e) => {{
          if (dragPid === null || (e && e.pointerId !== undefined && e.pointerId !== dragPid)) return;
          dragPid = null;
          if (dragRaf) {{ cancelAnimationFrame(dragRaf); dragRaf = 0; }}
          document.body.classList.remove("home-card-interacting");
          window.removeEventListener("pointermove", onWinMove);
          window.removeEventListener("pointerup", onWinEnd);
          window.removeEventListener("pointercancel", onWinEnd);
          window.removeEventListener("blur", onWinEnd);
          setDockDropVisible(false);
          if (!started) return;
          started = false;

          const endX = (e && typeof e.clientX === "number") ? e.clientX : lastDragX;
          const endY = (e && typeof e.clientY === "number") ? e.clientY : lastDragY;
          const inZone = isInDockDropZone(endX, endY);
          if (inZone) {{
            const targetRect = placeholder
              ? placeholder.getBoundingClientRect()
              : (dockDropZone ? dockDropZone.getBoundingClientRect() : origRect);
            card.classList.add("home-settling");
            card.style.left = `${{targetRect.left}}px`;
            card.style.top = `${{targetRect.top}}px`;
            card.style.width = `${{Math.min(targetRect.width || 312, homeDockWidthPx || 312)}}px`;
            card.__settleTimer = setTimeout(() => {{
              card.__settleTimer = 0;
              card.classList.remove("home-floating", "home-settling", "is-detached", "is-wide");
              card.style.width = "";
              card.style.height = "";
              card.style.left = "";
              card.style.top = "";
              card.style.boxSizing = "";
              card.style.zIndex = "";
              if (placeholder && placeholder.parentNode === homeCardsList) {{
                homeCardsList.insertBefore(card, placeholder);
                placeholder.remove();
              }} else {{
                homeCardsList.appendChild(card);
              }}
              placeholder = null;
              syncHomePanelUi();
              if (window.__ekfCharts && typeof window.__ekfCharts.redraw === "function") {{
                requestAnimationFrame(() => window.__ekfCharts.redraw());
              }}
            }}, 470);
          }} else {{
            removePlaceholder();
            card.classList.add("is-detached", "home-settling");
            if (GRAPH_CARD_KEYS.includes(cardKey) && !card.style.height) {{
              const wideW = Math.min(480, Math.max(380, window.innerWidth - 160));
              const tallH = cardKey === "ekfMap" ? 320 : 276;
              card.style.width = `${{wideW}}px`;
              card.style.height = `${{Math.min(tallH, window.innerHeight - 120)}}px`;
              syncCardWideClass(card);
            }}
            clampDetachedCard(card, parseFloat(card.style.left) || (endX - offX), parseFloat(card.style.top) || (endY - offY));
            syncHomePanelUi();
            card.__settleTimer = setTimeout(() => {{
              card.__settleTimer = 0;
              card.classList.remove("home-floating", "home-settling");
              card.style.zIndex = String(topFloatZ);
              if (window.__ekfCharts && typeof window.__ekfCharts.redraw === "function") {{
                requestAnimationFrame(() => window.__ekfCharts.redraw());
              }}
            }}, 470);
          }}
        }};

        head.addEventListener("pointerdown", (e) => {{
          if (e.button !== 0) return;
          if (e.target && e.target.closest("button, input, select")) return;
          if (card.classList.contains("is-detached") && detectCardResizeEdge(e.clientX, e.clientY)) return;
          e.preventDefault();
          started = false;
          dragPid = e.pointerId;
          startX = lastDragX = e.clientX;
          startY = lastDragY = e.clientY;
          document.body.classList.add("home-card-interacting");
          window.addEventListener("pointermove", onWinMove);
          window.addEventListener("pointerup", onWinEnd);
          window.addEventListener("pointercancel", onWinEnd);
          window.addEventListener("blur", onWinEnd);
        }});
      }});
    }}

    // 2-way sync mirrored switches inside Home Panel with Left Dock switches
    document.querySelectorAll("[data-sync-switch]").forEach((mirrorSw) => {{
      const targetId = mirrorSw.getAttribute("data-sync-switch");
      const srcSw = targetId ? document.getElementById(targetId) : null;
      if (!srcSw) return;
      mirrorSw.classList.toggle("on", srcSw.classList.contains("on"));
      mirrorSw.addEventListener("click", () => {{
        srcSw.click();
      }});
      const mo = new MutationObserver(() => {{
        mirrorSw.classList.toggle("on", srcSw.classList.contains("on"));
      }});
      mo.observe(srcSw, {{ attributes: true, attributeFilter: ["class"] }});
    }});

      syncHomePanelUi();

    document.querySelectorAll("[data-gnss-mask]").forEach((btn) => {{
      btn.addEventListener("click", () => {{
        const deg = Number(btn.getAttribute("data-gnss-mask") || "10");
        document.querySelectorAll("[data-gnss-mask]").forEach((b) => {{
          b.classList.toggle("active", Number(b.getAttribute("data-gnss-mask")) === deg);
        }});
        const hudMask = document.getElementById("hud-mask");
        if (hudMask) hudMask.textContent = `${{deg}}°`;
        if (window.__liveLayers && typeof window.__liveLayers.setElevationMaskDeg === "function") {{
          window.__liveLayers.setElevationMaskDeg(deg);
        }}
        if (window.__drone3d && typeof window.__drone3d.setElevationMaskDeg === "function") {{
          window.__drone3d.setElevationMaskDeg(deg);
        }}
      }});
    }});

    document.querySelectorAll("[data-gnss-maxch]").forEach((btn) => {{
      btn.addEventListener("click", () => {{
        const maxCh = parseInt(btn.getAttribute("data-gnss-maxch") || "16", 10);
        document.querySelectorAll("[data-gnss-maxch]").forEach((b) => {{
          b.classList.toggle("active", parseInt(b.getAttribute("data-gnss-maxch") || "16", 10) === maxCh);
        }});
        if (window.__drone3d && typeof window.__drone3d.setMaxChannels === "function") {{
          window.__drone3d.setMaxChannels(maxCh);
        }}
      }});
    }});

    // Click constellation pills in HUD to filter/toggle a single constellation (or back to ALL)
    let activeHudConst = "ALL";
    document.querySelectorAll("[data-hud-const]").forEach((pill) => {{
      pill.addEventListener("click", () => {{
        const target = pill.getAttribute("data-hud-const") || "ALL";
        activeHudConst = activeHudConst === target ? "ALL" : target;
        document.querySelectorAll("[data-hud-const]").forEach((p) => {{
          p.classList.toggle("active", p.getAttribute("data-hud-const") === activeHudConst);
        }});
        document.querySelectorAll("[data-gnss-const]").forEach((b) => {{
          b.classList.toggle("active", b.getAttribute("data-gnss-const") === activeHudConst);
        }});
        if (window.__liveLayers) window.__liveLayers.setConstellation(activeHudConst);
        if (window.__drone3d && typeof window.__drone3d.triggerGnssEval === "function") {{
          window.__drone3d.triggerGnssEval();
        }}
      }});
    }});

    const HUD_CONST_COLORS = {{
      GPS: "#22d3ee",
      GLONASS: "#34d399",
      Galileo: "#a78bfa",
      BeiDou: "#fbbf24"
    }};
    let lastSkyplotDots = [];
    let selectedHudNorad = null;

    function drawGnssSkyplot(channels) {{
      const cv = document.getElementById("gnss-skyplot");
      if (!cv) return;
      const ctx = cv.getContext("2d");
      const W = cv.width, H = cv.height;
      const cx = W * 0.5, cy = H * 0.5;
      const R = W * 0.43;
      lastSkyplotDots = [];

      const isLightSky = document.body.classList.contains("theme-light") && !document.body.classList.contains("mission-active");
      ctx.clearRect(0, 0, W, H);
      ctx.strokeStyle = isLightSky ? "rgba(100, 116, 139, 0.28)" : "rgba(148, 163, 184, 0.26)";
      ctx.lineWidth = 1.5;
      for (const frac of [1.0, 0.6667, 0.3333]) {{
        ctx.beginPath();
        ctx.arc(cx, cy, R * frac, 0, Math.PI * 2);
        ctx.stroke();
      }}
      ctx.beginPath();
      ctx.moveTo(cx - R, cy); ctx.lineTo(cx + R, cy);
      ctx.moveTo(cx, cy - R); ctx.lineTo(cx, cy + R);
      ctx.stroke();

      ctx.fillStyle = isLightSky ? "rgba(51, 65, 85, 0.78)" : "rgba(226, 232, 240, 0.72)";
      ctx.font = "700 13px 'Plus Jakarta Sans', sans-serif";
      ctx.textAlign = "center";
      ctx.textBaseline = "middle";
      ctx.fillText("N", cx, cy - R + 10);

      if (!Array.isArray(channels)) return;

      const selCh = selectedHudNorad ? channels.find((c) => c.noradId === selectedHudNorad) : null;
      const ptsByConst = {{ GPS: [], GLONASS: [], Galileo: [], BeiDou: [] }};

      for (let i = 0; i < channels.length; i++) {{
        const ch = channels[i];
        const elev = Math.max(0, Math.min(90, Number(ch.elev) || 0));
        const azRad = ((Number(ch.azim) || 0) * Math.PI) / 180;
        const r = R * (1.0 - elev / 90.0);
        const x = cx + r * Math.sin(azRad);
        const y = cy - r * Math.cos(azRad);
        lastSkyplotDots.push({{ x, y, ch }});
        if (ch.used && ptsByConst[ch.const]) {{
          ptsByConst[ch.const].push({{ x, y, ch }});
        }}
      }}

      // Draw constellation geometry links connecting satellites in the same constellation!
      for (const [cName, arr] of Object.entries(ptsByConst)) {{
        if (arr.length < 2) continue;
        const isSelConst = selCh && selCh.const === cName;
        ctx.save();
        ctx.strokeStyle = HUD_CONST_COLORS[cName] || "#22d3ee";
        ctx.globalAlpha = selCh ? (isSelConst ? 0.72 : 0.12) : 0.24;
        ctx.lineWidth = isSelConst ? 2.0 : 1.1;
        ctx.beginPath();
        for (let k = 0; k < arr.length; k++) {{
          const a = arr[k];
          const b = arr[(k + 1) % arr.length];
          ctx.moveTo(a.x, a.y);
          ctx.lineTo(b.x, b.y);
        }}
        ctx.stroke();
        ctx.restore();
      }}

      for (let i = 0; i < lastSkyplotDots.length; i++) {{
        const d = lastSkyplotDots[i];
        const ch = d.ch;
        const isSel = selectedHudNorad === ch.noradId;
        let fillCol = "#FF6B2B";
        if (ch.vis === "OBSTRUCTED_NLOS") fillCol = "#94a3b8";
        else if (ch.vis === "JAMMED_LOST_LOCK") fillCol = "#f87171";
        else if (ch.vis === "LOCKED_DEGRADED") fillCol = "#fb923c";

        const isDim = selCh && ch.const !== selCh.const;
        ctx.save();
        ctx.globalAlpha = isSel ? 1.0 : isDim ? 0.25 : ch.used ? 0.96 : 0.42;
        ctx.beginPath();
        ctx.arc(d.x, d.y, isSel ? 6.4 : ch.used ? 4.8 : 3.0, 0, Math.PI * 2);
        ctx.fillStyle = fillCol;
        ctx.fill();
        ctx.lineWidth = isSel ? 2.4 : 1.2;
        ctx.strokeStyle = isSel ? "#ffffff" : (isLightSky ? "#ffffff" : "rgba(15, 23, 42, 0.9)");
        ctx.stroke();
        ctx.restore();
      }}
    }}

    const skyplotCv = document.getElementById("gnss-skyplot");
    if (skyplotCv) {{
      skyplotCv.addEventListener("click", (e) => {{
        const rect = skyplotCv.getBoundingClientRect();
        const sx = ((e.clientX - rect.left) / Math.max(1, rect.width)) * skyplotCv.width;
        const sy = ((e.clientY - rect.top) / Math.max(1, rect.height)) * skyplotCv.height;
        let best = null, bestD2 = 16 * 16;
        for (const d of lastSkyplotDots) {{
          const d2 = (d.x - sx) * (d.x - sx) + (d.y - sy) * (d.y - sy);
          if (d2 < bestD2) {{
            bestD2 = d2;
            best = d;
          }}
        }}
        if (window.__drone3d && typeof window.__drone3d.selectSatellite === "function") {{
          window.__drone3d.selectSatellite(best ? best.ch.noradId : null);
        }}
      }});
    }}

    function renderSelectedGnssBox(detail) {{
      const box = document.getElementById("gnss-sel-box");
      if (!box) return;
      const ch = detail && detail.channel;
      if (!ch) {{
        box.classList.remove("visible");
        box.innerHTML = "";
        return;
      }}
      const col = HUD_CONST_COLORS[ch.const] || "#22d3ee";
      const peers = Array.isArray(detail.peers) ? detail.peers : [];
      const peerNames = peers.length ? peers.map((p) => p.name).join(", ") : "None";
      const lbc = (detail.solution && detail.solution.lockedByConst) || {{}};
      const coParts = [];
      for (const [k, v] of Object.entries(lbc)) {{
        if (k !== ch.const && v > 0) coParts.push(`${{k}} (${{v}})`);
      }}
      const statusTxt =
        ch.vis === "OBSTRUCTED_NLOS"
          ? "NLOS Blocked"
          : ch.vis === "JAMMED_LOST_LOCK"
          ? "Jammed (Lost)"
          : ch.vis === "LOCKED_DEGRADED"
          ? "Degraded"
          : ch.used
          ? "Locked (Active Fix)"
          : "Visible (Standby)";

      box.classList.add("visible");
      box.innerHTML =
        `<div class="gnss-sel-head">` +
        `  <span class="gnss-sel-title">${{ch.name}} · ${{ch.const}}</span>` +
        `  <button id="gnss-sel-close" class="gnss-sel-close" type="button" aria-label="Close">×</button>` +
        `</div>` +
        `<div class="gnss-sel-sub">NORAD ${{ch.noradId}} · ${{ch.band || "L1"}} · ${{statusTxt}}</div>` +
        `<div>El <strong>${{Number(ch.elev).toFixed(1)}}°</strong> · Az <strong>${{Number(ch.azim).toFixed(0)}}°</strong> · C/N₀ <strong>${{Number(ch.cn0).toFixed(1)}} dB-Hz</strong></div>` +
        `<div>Range <strong>${{Math.round(Number(ch.rangeKm) || 0).toLocaleString()}} km</strong> · Gain <strong>${{Number(ch.gain).toFixed(1)}} dBic</strong></div>` +
        `<div class="gnss-sel-peers"><strong>${{ch.const}} Peers (${{peers.length}}):</strong> ${{peerNames}}</div>` +
        (coParts.length ? `<div class="gnss-sel-peers"><strong>Co-Fix Constellations:</strong> ${{coParts.join(" · ")}}</div>` : "");

      const btnX = document.getElementById("gnss-sel-close");
      if (btnX) {{
        btnX.onclick = () => {{
          if (window.__drone3d && typeof window.__drone3d.selectSatellite === "function") {{
            window.__drone3d.selectSatellite(null);
          }}
        }};
      }}
    }}

    window.addEventListener("studio:gnss-select", (ev) => {{
      const d = ev.detail || {{}};
      selectedHudNorad = d.noradId || null;
      renderSelectedGnssBox(d);
      if (lastGnssSolDetail) drawGnssSkyplot(lastGnssSolDetail.channels || []);
    }});

    // Instant smooth hover tooltip card when cursor moves over any satellite label/wave or Globe icon
    let lastHoverNoradRendered = null;
    window.addEventListener("studio:gnss-hover", (ev) => {{
      const card = document.getElementById("sat-hover-card");
      if (!card) return;
      const d = ev.detail || {{}};
      const ch = d.channel;
      if (!d.noradId || !ch) {{
        lastHoverNoradRendered = null;
        card.classList.remove("visible");
        return;
      }}

      // Clamp card cleanly inside viewport edges beside hovered satellite text
      const vw = window.innerWidth || 1280;
      const vh = window.innerHeight || 760;
      const cardW = 268;
      const cardH = 152;
      let left = (Number(d.screenX) || 0) + 18;
      let top = (Number(d.screenY) || 0) - 24;
      if (left + cardW > vw - 14) left = Math.max(14, (Number(d.screenX) || 0) - cardW - 18);
      if (top + cardH > vh - 14) top = Math.max(14, vh - cardH - 14);
      if (top < 14) top = 14;
      card.style.left = `${{Math.round(left)}}px`;
      card.style.top = `${{Math.round(top)}}px`;

      if (lastHoverNoradRendered !== d.noradId) {{
        lastHoverNoradRendered = d.noradId;
        const peers = Array.isArray(d.peers) ? d.peers : [];
        const peerStr = peers.length ? peers.map((p) => p.name).join(", ") : "";
        const statusHtml =
          ch.vis === "OBSTRUCTED_NLOS"
            ? `<span class="shc-st-nlos">NLOS BLOCKED</span>`
            : ch.vis === "JAMMED_LOST_LOCK"
            ? `<span class="shc-st-bad">JAMMED (LOST)</span>`
            : ch.vis === "LOCKED_DEGRADED"
            ? `<span class="shc-st-warn">DEGRADED</span>`
            : `<span class="shc-st-ok">LOCKED (ACTIVE FIX)</span>`;

        const rows = [];
        rows.push(`<span class="shc-k">Constellation</span><span>${{ch.const || "GNSS"}} (NORAD ${{ch.noradId}})</span>`);
        if (ch.band) rows.push(`<span class="shc-k">Signal Band</span><span>${{ch.band}}</span>`);
        if (Number.isFinite(Number(ch.elev))) {{
          rows.push(`<span class="shc-k">Look Angle</span><span>El ${{Number(ch.elev).toFixed(1)}}° · Az ${{Number(ch.azim || 0).toFixed(0)}}°</span>`);
        }} else if (Number.isFinite(Number(ch.lat))) {{
          rows.push(`<span class="shc-k">Sub-Sat WGS84</span><span>${{Number(ch.lat).toFixed(3)}}°, ${{Number(ch.lon).toFixed(3)}}°</span>`);
        }}
        if (Number.isFinite(Number(ch.cn0))) {{
          rows.push(`<span class="shc-k">Signal</span><span>${{Number(ch.cn0).toFixed(1)}} dB-Hz · ${{Number(ch.gain || 0).toFixed(1)}} dBic</span>`);
        }} else if (Number.isFinite(Number(ch.altKm))) {{
          rows.push(`<span class="shc-k">Altitude</span><span>${{Number(ch.altKm).toFixed(0)}} km · ${{Number(ch.velKmS || 0).toFixed(2)}} km/s</span>`);
        }}
        if (Number.isFinite(Number(ch.rangeKm))) {{
          rows.push(`<span class="shc-k">Slant Range</span><span>${{Math.round(Number(ch.rangeKm)).toLocaleString()}} km</span>`);
        }}
        rows.push(`<span class="shc-k">Status</span><span>${{statusHtml}}</span>`);

        card.innerHTML =
          `<div class="shc-head"><span class="shc-name">${{ch.name}}</span></div>` +
          `<div class="shc-grid">${{rows.join("")}}</div>` +
          (peerStr ? `<div class="shc-peers"><strong>${{ch.const}} Peers (${{peers.length}}):</strong> ${{peerStr}}</div>` : "");
      }}
      card.classList.add("visible");
    }});

    function fmtDop(el, val, ok) {{
      if (!el) return;
      el.classList.remove("good", "warn", "bad");
      if (!ok || !Number.isFinite(val) || val > 50) {{
        el.textContent = "—";
        el.classList.add("bad");
        return;
      }}
      el.textContent = val.toFixed(2);
      if (val <= 1.5) el.classList.add("good");
      else if (val <= 3.0) el.classList.add("warn");
      else el.classList.add("bad");
    }}

    function renderGnssHud(d) {{
      if (!d || !homePanelState.gnss) return;
      const fixEl = document.getElementById("gnss-hud-fix");
      if (fixEl) {{
        if (d.fix3d) {{
          fixEl.textContent = "FIXED";
          fixEl.classList.remove("nofix");
        }} else {{
          fixEl.textContent = "NO FIX";
          fixEl.classList.add("nofix");
        }}
      }}
      fmtDop(document.getElementById("hud-hdop"), Number(d.hdop), d.fix3d);
      fmtDop(document.getElementById("hud-vdop"), Number(d.vdop), d.fix3d);
      fmtDop(document.getElementById("hud-pdop"), Number(d.pdop), d.fix3d);
      fmtDop(document.getElementById("hud-gdop"), Number(d.gdop), d.fix3d);
      const lbc = d.lockedByConst || {{}};
      const gEl = document.getElementById("hud-c-gps"); if (gEl) gEl.textContent = String(lbc.GPS ?? 0);
      const rEl = document.getElementById("hud-c-glo"); if (rEl) rEl.textContent = String(lbc.GLONASS ?? 0);
      const eEl = document.getElementById("hud-c-gal"); if (eEl) eEl.textContent = String(lbc.Galileo ?? 0);
      const bEl = document.getElementById("hud-c-bds"); if (bEl) bEl.textContent = String(lbc.BeiDou ?? 0);

      const lockedEl = document.getElementById("hud-sats-locked");
      if (lockedEl) lockedEl.textContent = `${{d.locked ?? 0}} / ${{(d.visible ?? 0) + (d.obstructed ?? 0)}}`;
      const nlosEl = document.getElementById("hud-sats-nlos");
      if (nlosEl) nlosEl.textContent = String(d.obstructed ?? 0);
      const ephEl = document.getElementById("hud-eph");
      if (ephEl) ephEl.textContent = d.fix3d && Number.isFinite(d.ephTotal) ? `±${{Number(d.ephTotal).toFixed(2)}} m` : "—";
      const epvEl = document.getElementById("hud-epv");
      if (epvEl) epvEl.textContent = d.fix3d && Number.isFinite(d.epvTotal) ? `±${{Number(d.epvTotal).toFixed(2)}} m` : "—";
      // Update Falco-style 4-segment SV channel slot meter (visible in Dark Mode)
      const lockedCnt = Number(d.locked) || 0;
      const maxChBtn = document.querySelector("[data-gnss-maxch].active");
      const maxChRaw = maxChBtn ? parseInt(maxChBtn.getAttribute("data-gnss-maxch") || "16", 10) : 16;
      const cap = maxChRaw > 0 ? maxChRaw : Math.max(lockedCnt, (Number(d.visible) || 16));
      const ratioPct = cap > 0 ? Math.max(0, Math.min(100, Math.round((lockedCnt / cap) * 100))) : 0;
      const ratioEl = document.getElementById("gnss-slot-ratio");
      if (ratioEl) ratioEl.textContent = `${{lockedCnt}}/${{cap}}`;
      const pctEl = document.getElementById("gnss-slot-pct");
      if (pctEl) pctEl.textContent = `${{ratioPct}}%`;
      for (let i = 0; i < 4; i++) {{
        const segEl = document.getElementById(`gnss-seg-${{i}}`);
        if (segEl) {{
          const fill = Math.max(0, Math.min(100, (ratioPct - i * 25) * 4));
          segEl.style.width = `${{fill}}%`;
        }}
      }}
      drawGnssSkyplot(d.channels || []);

      if (selectedHudNorad && Array.isArray(d.channels)) {{
        const ch = d.channels.find((c) => c.noradId === selectedHudNorad);
        if (ch) {{
          const peers = d.channels
            .filter((c) => c.used && c.const === ch.const && c.noradId !== ch.noradId)
            .map((c) => ({{ noradId: c.noradId, name: c.name, elev: c.elev, cn0: c.cn0 }}));
          renderSelectedGnssBox({{ noradId: selectedHudNorad, channel: ch, peers, solution: d }});
        }}
      }}
    }}

    window.addEventListener("studio:gnss-solution", (ev) => {{
      const d = ev.detail || {{}};
      lastGnssSolDetail = d;
      if (homePanelState.gnss) renderGnssHud(d);
      if (typeof onAlertGnss === "function") onAlertGnss(d);
    }});
    window.addEventListener("studio:theme-changed", () => {{
      if (homePanelState.gnss && lastGnssSolDetail) renderGnssHud(lastGnssSolDetail);
      scheduleHomeMapResize();
    }});

    // =========================================================================
    // FALCO TOP BAR: Search Bar, Live Notification Feed & Theme Pill
    // =========================================================================
    const alertsFeed = [];
    let lastAlertFix = null;
    let lastWindAlertTs = 0;
    function nowClockShort() {{
      const dt = new Date();
      return `${{String(dt.getHours()).padStart(2, "0")}}:${{String(dt.getMinutes()).padStart(2, "0")}}`;
    }}
    function renderAlertFeeds() {{
      const html = alertsFeed.length
        ? alertsFeed.map((a) => `
          <div class="feed-item">
            <span class="feed-avatar ${{a.kind}}">${{a.code}}</span>
            <div class="feed-body">
              <div class="feed-row"><span class="feed-name">${{a.title}}</span><span class="feed-time">${{a.time}}</span></div>
              <div class="feed-msg">${{a.msg}}</div>
            </div>
          </div>`).join("")
        : `<div class="hsr-empty">No telemetry alerts yet</div>`;
      const notifList = document.getElementById("home-notif-list");
      const cardList = document.getElementById("home-feed-list");
      if (notifList) notifList.innerHTML = html;
      if (cardList) cardList.innerHTML = html;
    }}
    function pushStudioAlert(kind, code, title, msg, markUnread = true) {{
      alertsFeed.unshift({{ kind, code, title, msg, time: nowClockShort() }});
      if (alertsFeed.length > 10) alertsFeed.pop();
      renderAlertFeeds();
      if (markUnread) {{
        const dot = document.getElementById("home-notif-dot");
        if (dot) dot.classList.add("unread");
      }}
    }}
    function onAlertGnss(d) {{
      const fixStr = d.fix3d ? "FIXED" : "NO FIX";
      if (fixStr !== lastAlertFix) {{
        lastAlertFix = fixStr;
        const msg = d.fix3d
          ? `Locked ${{d.locked ?? 0}} SVs · HDOP ${{Number.isFinite(d.hdop) ? Number(d.hdop).toFixed(2) : "—"}} · EPH ±${{Number.isFinite(d.ephTotal) ? Number(d.ephTotal).toFixed(1) : "—"}} m`
          : `Signal lost or degraded · EKF running INS dead-reckoning`;
        pushStudioAlert(d.fix3d ? "ok" : "", d.fix3d ? "3D" : "NF", `GNSS ${{fixStr}}`, msg, true);
      }}
    }}
    pushStudioAlert("gnss", "KF", "C++ ExtendedKF", "Live event-driven ESKF ready & linked to GNSSConstellation.", true);
    pushStudioAlert("ok", "ST", "Anti Jam-Spoof Studio", "Home 3D Dark Liquid Glass workspace active.", false);

    const notifBtn = document.getElementById("home-notif-btn");
    const notifPop = document.getElementById("home-notif-popover");
    const markReadBtn = document.getElementById("home-notif-markread");
    if (notifBtn && notifPop) {{
      notifBtn.addEventListener("click", (e) => {{
        e.stopPropagation();
        const open = !notifPop.classList.contains("visible");
        notifPop.classList.toggle("visible", open);
        notifBtn.classList.toggle("open", open);
        notifBtn.setAttribute("aria-expanded", open ? "true" : "false");
        if (open) {{
          const dot = document.getElementById("home-notif-dot");
          if (dot) dot.classList.remove("unread");
        }}
      }});
      document.addEventListener("pointerdown", (e) => {{
        if (!notifPop.classList.contains("visible")) return;
        if (e.target && e.target.closest && e.target.closest("#home-notif-wrap")) return;
        notifPop.classList.remove("visible");
        notifBtn.classList.remove("open");
        notifBtn.setAttribute("aria-expanded", "false");
      }});
    }}
    if (markReadBtn) {{
      markReadBtn.addEventListener("click", () => {{
        const dot = document.getElementById("home-notif-dot");
        if (dot) dot.classList.remove("unread");
      }});
    }}

    const opsPill = document.getElementById("home-ops-pill");
    if (opsPill) {{
      opsPill.addEventListener("click", () => {{
        switchMode(currentMode === "dark" ? "light" : "dark");
      }});
    }}

    // Search Pill: live satellites, lat/lon coordinates, city presets, and panels
    const searchInp = document.getElementById("home-search-input");
    const searchRes = document.getElementById("home-search-results");
    const CITY_PRESETS = [
      {{ name: "Surabaya, ID", sub: "-7.2575, 112.7521", lat: -7.2575, lon: 112.7521, zoom: 11.5 }},
      {{ name: "Jakarta, ID", sub: "-6.2088, 106.8456", lat: -6.2088, lon: 106.8456, zoom: 11.5 }},
      {{ name: "Singapore", sub: "1.3521, 103.8198", lat: 1.3521, lon: 103.8198, zoom: 11.5 }},
      {{ name: "Global View", sub: "Full WGS-84 orbit globe", lat: -7.2575, lon: 112.7521, zoom: 2.6 }}
    ];
    function closeSearchResults() {{
      if (searchRes) searchRes.classList.remove("visible");
    }}
    function runHomeSearch(raw) {{
      if (!searchRes) return;
      const q = String(raw || "").trim();
      const ql = q.toLowerCase();
      const items = [];

      // Coordinate jump: "-7.25, 112.75"
      const coordMatch = q.match(/^(-?\\d+(?:\\.\\d+)?)\\s*,\\s*(-?\\d+(?:\\.\\d+)?)$/);
      if (coordMatch) {{
        const lat = parseFloat(coordMatch[1]);
        const lon = parseFloat(coordMatch[2]);
        if (Number.isFinite(lat) && Number.isFinite(lon) && Math.abs(lat) <= 90 && Math.abs(lon) <= 180) {{
          items.push({{
            title: `Fly to ${{lat.toFixed(4)}}, ${{lon.toFixed(4)}}`,
            sub: "WGS-84 Coordinate Jump",
            tag: "COORD",
            run: () => map.flyTo({{ center: [lon, lat], zoom: Math.max(map.getZoom(), 11), duration: 700 }})
          }});
        }}
      }}

      // Panel quick actions
      const panelDefs = [
        {{ key: "gnss", title: "GNSS Receiver", sub: "HDOP, Skyplot & telemetry" }},
        {{ key: "signal", title: "Signal & Tracking", sub: "Sine wave, coverage & mask" }},
        {{ key: "ekfMap", title: "Trajectory Map", sub: "East-North EKF & GNSS plot" }},
        {{ key: "ekfVn", title: "Velocity North", sub: "EKF & GNSS North velocity" }},
        {{ key: "ekfVe", title: "Velocity East", sub: "EKF & GNSS East velocity" }},
        {{ key: "ekfVd", title: "Velocity Down", sub: "EKF & GNSS Down velocity" }},
        {{ key: "ekfHeight", title: "Height (Altitude)", sub: "EKF & GNSS altitude plot" }}
      ];
      for (const p of panelDefs) {{
        if (!ql || p.title.toLowerCase().includes(ql) || p.sub.toLowerCase().includes(ql)) {{
          items.push({{
            title: p.title,
            sub: p.sub,
            tag: homePanelState[p.key] ? "OPEN" : "PANEL",
            run: () => {{ homePanelState[p.key] = !homePanelState[p.key]; syncHomePanelUi(); }}
          }});
        }}
      }}

      // Cities
      for (const c of CITY_PRESETS) {{
        if (!ql || c.name.toLowerCase().includes(ql)) {{
          items.push({{
            title: c.name,
            sub: c.sub,
            tag: "MAP",
            run: () => map.flyTo({{ center: [c.lon, c.lat], zoom: c.zoom, duration: 800 }})
          }});
        }}
      }}

      // Live Satellites
      if (window.__liveLayers && typeof window.__liveLayers.getSatelliteEcefSnapshot === "function") {{
        const snap = window.__liveLayers.getSatelliteEcefSnapshot();
        const sats = (snap && Array.isArray(snap.satellites)) ? snap.satellites : [];
        let satHits = 0;
        for (const s of sats) {{
          if (satHits >= 6) break;
          const nm = String(s.name || s.shortName || "");
          const cst = String(s.constellation || "");
          if (!ql || nm.toLowerCase().includes(ql) || cst.toLowerCase().includes(ql) || String(s.noradId || "").includes(ql)) {{
            satHits++;
            items.push({{
              title: nm || `NORAD ${{s.noradId}}`,
              sub: `${{cst}} · NORAD ${{s.noradId}}`,
              tag: "SAT",
              run: () => {{
                if (window.__drone3d && typeof window.__drone3d.selectSatellite === "function") {{
                  window.__drone3d.selectSatellite(s.noradId);
                }} else if (window.__liveLayers && typeof window.__liveLayers.selectSatellite === "function") {{
                  window.__liveLayers.selectSatellite(s.noradId);
                }}
              }}
            }});
          }}
        }}
      }}

      searchRes.innerHTML = "";
      if (!items.length) {{
        searchRes.innerHTML = `<div class="hsr-empty">No matches for "${{q}}"</div>`;
      }} else {{
        for (const it of items.slice(0, 10)) {{
          const btn = document.createElement("button");
          btn.type = "button";
          btn.className = "hsr-item";
          btn.innerHTML = `<div><div class="hsr-title">${{it.title}}</div><div class="hsr-sub">${{it.sub}}</div></div><span class="hsr-tag">${{it.tag}}</span>`;
          btn.addEventListener("click", () => {{
            it.run();
            closeSearchResults();
            if (searchInp) searchInp.blur();
          }});
          searchRes.appendChild(btn);
        }}
      }}
      searchRes.classList.add("visible");
    }}
    if (searchInp && searchRes) {{
      searchInp.addEventListener("focus", () => runHomeSearch(searchInp.value));
      searchInp.addEventListener("input", () => runHomeSearch(searchInp.value));
      searchInp.addEventListener("keydown", (e) => {{
        if (e.key === "Escape") {{ closeSearchResults(); searchInp.blur(); }}
      }});
      document.addEventListener("pointerdown", (e) => {{
        if (!searchRes.classList.contains("visible")) return;
        if (e.target && e.target.closest && e.target.closest("#home-search-wrap")) return;
        closeSearchResults();
      }});
    }}

    // Wind Panel bindings
    const swWind = document.getElementById("sw-wind");
    if (swWind) {{
      swWind.addEventListener("click", () => {{
        const next = !swWind.classList.contains("on");
        swWind.classList.toggle("on", next);
        if (window.__liveLayers) window.__liveLayers.setWindEnabled(next);
      }});
    }}

    // Live Telemetry -> update Angin & Satellite popover readouts
    window.addEventListener("studio:telemetry", (ev) => {{
      const d = ev.detail || {{}};
      const gnssSub = document.getElementById("pop-gnss-sub");
      if (gnssSub && typeof d.gnssActiveCount === "number") {{
        gnssSub.textContent = d.gnssEnabled
          ? `${{d.gnssActiveCount}} satellites (${{d.constellation}}) · ${{d.utc}} UTC`
          : "Disabled";
      }}
      if (d.wind) {{
        const w = d.wind;
        const spdEl = document.getElementById("pop-wind-spd");
        const kmhEl = document.getElementById("pop-wind-kmh");
        const dirEl = document.getElementById("pop-wind-dir");
        const gstEl = document.getElementById("pop-wind-gust");
        if (spdEl) spdEl.textContent = `${{w.speedMs.toFixed(1)}} m/s`;
        if (kmhEl) kmhEl.textContent = `${{w.speedKmh.toFixed(1)}} km/h`;
        if (dirEl) dirEl.textContent = `${{w.dirDeg.toFixed(0)}}° ${{w.cardinal}}`;
        if (gstEl) gstEl.textContent = `Gust ${{w.gustMs.toFixed(1)}} m/s`;
        const nowW = Date.now();
        if (typeof pushStudioAlert === "function" && nowW - lastWindAlertTs > 45000 && w.speedKmh > 0) {{
          lastWindAlertTs = nowW;
          pushStudioAlert("wind", "WX", "Weather Station", `Wind ${{w.speedKmh.toFixed(1)}} km/h (${{w.cardinal}}) · Gust ${{w.gustMs.toFixed(1)}} m/s`, false);
        }}
      }}
    }});

    // --- Cinematic Start Screen (Live Interactive Globe, 60 FPS GPU-composited exit) ---
    let introActive = true;
    let userDraggingGlobe = false;
    let idleSpinRaf = 0;
    let lastSpinTs = 0;

    function tickIdleGlobe(ts) {{
      if (!introActive) return;
      if (lastSpinTs && !userDraggingGlobe && !map.isMoving()) {{
        const dt = Math.min(0.05, (ts - lastSpinTs) / 1000);
        const c = map.getCenter();
        map.jumpTo({{ center: [c.lng + dt * 2.1, c.lat] }});
      }}
      lastSpinTs = ts;
      idleSpinRaf = requestAnimationFrame(tickIdleGlobe);
    }}
    map.on("mousedown", () => {{ userDraggingGlobe = true; }});
    map.on("touchstart", () => {{ userDraggingGlobe = true; }});
    map.on("mouseup", () => {{ userDraggingGlobe = false; }});
    map.on("touchend", () => {{ userDraggingGlobe = false; }});
    idleSpinRaf = requestAnimationFrame(tickIdleGlobe);

    function enterStudio() {{
      if (!introActive) return;
      introActive = false;
      if (idleSpinRaf) cancelAnimationFrame(idleSpinRaf);

      const overlay = document.getElementById("intro-overlay");
      if (overlay) {{
        overlay.classList.add("leaving");
        setTimeout(() => overlay.classList.add("hidden"), 410);
      }}

      // Pure GPU translate3d + opacity reveal (zero blur-filter stalls)
      requestAnimationFrame(() => {{
        document.body.classList.remove("intro-active");
        document.body.classList.add("app-entered");

        const z = map.getZoom();
        if (z < 3.4) {{
          map.easeTo({{
            zoom: Math.max(z, 2.95),
            pitch: Math.max(map.getPitch(), 34),
            duration: 580,
            easing: (t) => 1 - Math.pow(1 - t, 3)
          }});
        }}
      }});

      // Stage Wind & GNSS activation AFTER UI & camera transitions finish (prevents SGP4 frame hitch!)
      setTimeout(() => {{
        if (swWind) swWind.classList.add("on");
        if (window.__liveLayers) window.__liveLayers.setWindEnabled(true);
      }}, 640);
      setTimeout(() => {{
        if (swGnss) swGnss.classList.add("on");
        if (window.__liveLayers) window.__liveLayers.setGnssEnabled(true);
      }}, 760);
    }}

    const btnSimulate = document.getElementById("btn-start-simulate");
    if (btnSimulate) {{
      btnSimulate.addEventListener("pointerdown", () => {{
        if (idleSpinRaf) cancelAnimationFrame(idleSpinRaf);
      }});
      btnSimulate.addEventListener("click", enterStudio);
    }}

    // API bersih untuk sistem menu baru
    window.__studioApi = {{
      enterStudio,
      setViewMode,
      getViewMode: () => activeViewMode,
      setTheme: (mode) => switchMode(mode),
      getTheme: () => currentMode || "dark",
      setMissionMap: (provider) => switchMissionMap(provider),
      getMissionMap: () => currentMissionMap,
      setGeoColor: (enabled) => {{
        geoColorEnabled = !!enabled;
        syncGeoColorLayer(map);
      }},
      getGeoColor: () => geoColorEnabled,
      getCamera: () => ({{
        lat: cursorLat,
        lon: cursorLon,
        center: map.getCenter(),
        pitch: map.getPitch(),
        bearing: map.getBearing(),
        zoom: map.getZoom()
      }})
    }};

    renderStarfield(map);
    scheduleHudUpdate(map);
    map.on("moveend", () => scheduleRealTreesFetch(map, false, 180));
    map.on("zoomend", () => scheduleRealTreesFetch(map, false, 180));
    map.on("style.load", () => {{
      syncTreesLayerVisibility(map);
      if (treesEnabled && window.__activeViewMode !== "mission" && map.getZoom() >= BUILDING_MIN_ZOOM) {{
        const src = map.getSource("real-trees");
        if (src && _lastTreesGeoJson && _lastTreesGeoJson.features && _lastTreesGeoJson.features.length > 0) {{
          src.setData(_lastTreesGeoJson);
        }}
        scheduleRealTreesFetch(map, false, 0);
      }}
    }});
    if (window.__liveLayers) {{
      window.__liveLayers.init(map);
    }}
    if (window.__missionPlanner) {{
      window.__missionPlanner.init(map);
    }}
    if (window.__attackMode) {{
      window.__attackMode.init(map);
    }}
    if (window.__drone3d) {{
      if (typeof map.setMaxPitch === "function") map.setMaxPitch(72);
      if (typeof map.setMaxZoom === "function") map.setMaxZoom(19.8);
      window.__drone3d.init(map);
    }}

    switchMode("dark");
  }};
}})();
</script>
"""

    patched_html = patched_html.replace("</head>", ui_css + "\n</head>", 1)
    if "</head>" not in patched_html:
        patched_html = patched_html.replace("<style>", ui_css + "\n<style>", 1)

    patched_html = patched_html.replace(
        '<div id="pymaplibregl"',
        ui_markup_and_script + '\n<div id="pymaplibregl"',
        1,
    )
    # Fix upstream MapLibre GL JS v5.3.1 bugs at high pitch / high zoom (Chase & FPV 3D):
    # 1) Road-line labels pushing null glyphs into `q` when crossing behind the near plane.
    # 2) _updateRetainedTiles indexing z[0].key when S.children(maxzoom) is empty at z>=19.
    patched_html = patched_html.replace(
        "for(let ee of q)s.ao(T,ee.point,ee.angle);return{}",
        "if(q.some(g=>!g))return{notEnoughRoom:!0};for(let ee of q)s.ao(T,ee.point,ee.angle);return{}",
        1,
    )
    patched_html = patched_html.replace(
        "if(i+1>this._source.maxzoom){let z=S.children(this._source.maxzoom)[0],N=this.getTile(z);if(N&&N.hasData()){l[z.key]=z;continue}}else{let z=S.children(this._source.maxzoom);if(l[z[0].key]&&l[z[1].key]&&l[z[2].key]&&l[z[3].key])continue}",
        "if(i+1>this._source.maxzoom){let z=S.children(this._source.maxzoom)[0],N=z&&this.getTile(z);if(N&&N.hasData()){l[z.key]=z;continue}}else{let z=S.children(this._source.maxzoom);if(z.length===4&&l[z[0].key]&&l[z[1].key]&&l[z[2].key]&&l[z[3].key])continue}",
        1,
    )
    return patched_html


_GNSS_BRIDGE: gnss_bridge_client.GNSSBridgeClient | None = None
_EKF_BRIDGE: ekf_bridge_client.EKFBridgeClient | None = None
_JAMMING_BRIDGE: jamming_bridge_client.JammingBridgeClient | None = None
_SPRITE_MEM_CACHE: dict[str, bytes] = {}


def _get_gnss_bridge(studio_dir: Path) -> gnss_bridge_client.GNSSBridgeClient:
    global _GNSS_BRIDGE
    if _GNSS_BRIDGE is None:
        _GNSS_BRIDGE = gnss_bridge_client.GNSSBridgeClient(studio_dir)
    return _GNSS_BRIDGE


def _get_ekf_bridge(studio_dir: Path) -> ekf_bridge_client.EKFBridgeClient:
    global _EKF_BRIDGE
    if _EKF_BRIDGE is None:
        _EKF_BRIDGE = ekf_bridge_client.EKFBridgeClient(studio_dir)
    return _EKF_BRIDGE


def _get_jamming_bridge(studio_dir: Path) -> jamming_bridge_client.JammingBridgeClient:
    global _JAMMING_BRIDGE
    if _JAMMING_BRIDGE is None:
        _JAMMING_BRIDGE = jamming_bridge_client.JammingBridgeClient(studio_dir)
    return _JAMMING_BRIDGE


class _StudioHandler(http.server.SimpleHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def handle(self) -> None:
        try:
            super().handle()
        except (ConnectionAbortedError, ConnectionResetError, BrokenPipeError, OSError):
            pass

    def log_message(self, format: str, *args) -> None:
        return

    def end_headers(self) -> None:
        # Keep JS fresh across restarts while caching static fonts/thumbs/images
        if self.path.startswith("/assets/") and not self.path.split("?", 1)[0].endswith(".js"):
            self.send_header("Cache-Control", "public, max-age=3600")
        elif self.path.startswith("/assets/"):
            self.send_header("Cache-Control", "no-cache")
        super().end_headers()

    def _send_raw_json(self, body: bytes, status: int = 200) -> None:
        try:
            use_gzip = len(body) >= 4096 and "gzip" in (self.headers.get("Accept-Encoding") or "")
            out = gzip.compress(body, compresslevel=4) if use_gzip else body
            self.send_response(status)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            if use_gzip:
                self.send_header("Content-Encoding", "gzip")
            self.send_header("Content-Length", str(len(out)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(out)
        except (ConnectionAbortedError, BrokenPipeError, ConnectionResetError):
            pass

    def _send_json(self, payload: dict, status: int = 200) -> None:
        body = json.dumps(payload, separators=(",", ":")).encode("utf-8")
        self._send_raw_json(body, status=status)

    def _fetch_and_cache(self, local_file: Path, remote_url: str, timeout: int = 12) -> bytes:
        if local_file.exists() and local_file.stat().st_size > 0:
            return local_file.read_bytes()
        req = urllib.request.Request(remote_url, headers={"User-Agent": "AntiJamSpoofStudio/1.0"})
        with urllib.request.urlopen(req, timeout=timeout) as resp:
            raw = resp.read()
        if raw:
            local_file.parent.mkdir(parents=True, exist_ok=True)
            tmp_file = local_file.with_name(f"{local_file.name}.{threading.get_ident()}.tmp")
            tmp_file.write_bytes(raw)
            os.replace(tmp_file, local_file)
        return raw

    def _send_cached_bytes(
        self,
        body: bytes,
        content_type: str,
        max_age: int = 2592000,
        maybe_gzip: bool = False,
    ) -> None:
        try:
            self.send_response(200)
            self.send_header("Content-Type", content_type)
            if maybe_gzip and len(body) >= 2 and body[:2] == b"\x1f\x8b":
                self.send_header("Content-Encoding", "gzip")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", f"public, max-age={max_age}")
            self.end_headers()
            self.wfile.write(body)
        except (ConnectionAbortedError, BrokenPipeError, ConnectionResetError):
            pass

    def _get_ofm_tile_template(self, cache_dir: Path) -> str:
        ofm_dir = cache_dir / "tiles" / "ofm"
        tpl_file = ofm_dir / "planet_upstream.txt"
        raw_file = ofm_dir / "planet_raw.json"
        if tpl_file.exists() and tpl_file.stat().st_size > 0:
            return tpl_file.read_text(encoding="utf-8").strip()
        raw = self._fetch_and_cache(raw_file, "https://tiles.openfreemap.org/planet", timeout=15)
        data = json.loads(raw.decode("utf-8"))
        tiles = data.get("tiles") or []
        if not tiles:
            raise RuntimeError("OpenFreeMap planet TileJSON tidak memiliki field tiles")
        tpl = str(tiles[0]).strip()
        ofm_dir.mkdir(parents=True, exist_ok=True)
        tmp_file = tpl_file.with_name(f"{tpl_file.name}.{threading.get_ident()}.tmp")
        tmp_file.write_text(tpl, encoding="utf-8")
        os.replace(tmp_file, tpl_file)
        return tpl

    def do_GET(self) -> None:
        parsed = urllib.parse.urlparse(self.path)
        cache_dir = Path(self.directory) / "cache"

        if parsed.path in (
            "/api/sprite/ofm.json",
            "/api/sprite/ofm.png",
            "/api/sprite/ofm@2x.json",
            "/api/sprite/ofm@2x.png",
        ):
            fname = parsed.path.rsplit("/", 1)[-1]
            ctype = "application/json; charset=utf-8" if fname.endswith(".json") else "image/png"
            local_file = cache_dir / fname
            try:
                body = _SPRITE_MEM_CACHE.get(fname)
                if body is None:
                    remote_url = f"https://tiles.openfreemap.org/sprites/ofm_f384/{fname}"
                    body = self._fetch_and_cache(local_file, remote_url, timeout=15)
                    _SPRITE_MEM_CACHE[fname] = body
                self._send_cached_bytes(body, ctype, max_age=2592000)
            except Exception as exc:
                self._send_json({"error": str(exc)}, status=502)
            return

        m_geo = re.fullmatch(r"/api/tiles/geocolor/(\d+)/(\d+)/(\d+)", parsed.path)
        if m_geo:
            z, y, x = m_geo.group(1), m_geo.group(2), m_geo.group(3)
            local_file = cache_dir / "tiles" / "geocolor" / z / y / f"{x}.jpg"
            remote_url = (
                f"https://server.arcgisonline.com/ArcGIS/rest/services/"
                f"World_Imagery/MapServer/tile/{z}/{y}/{x}"
            )
            try:
                body = self._fetch_and_cache(local_file, remote_url, timeout=12)
                self._send_cached_bytes(body, "image/jpeg", max_age=2592000)
            except urllib.error.HTTPError as exc:
                if exc.code in (204, 404):
                    self.send_response(204)
                    self.send_header("Content-Length", "0")
                    self.end_headers()
                else:
                    self._send_json({"error": str(exc)}, status=502)
            except Exception as exc:
                self._send_json({"error": str(exc)}, status=502)
            return

        if parsed.path == "/api/tiles/ofm/planet.json":
            ofm_dir = cache_dir / "tiles" / "ofm"
            raw_file = ofm_dir / "planet_raw.json"
            tpl_file = ofm_dir / "planet_upstream.txt"
            try:
                raw = self._fetch_and_cache(raw_file, "https://tiles.openfreemap.org/planet", timeout=15)
                data = json.loads(raw.decode("utf-8"))
                tiles = data.get("tiles") or []
                if tiles and not tpl_file.exists():
                    ofm_dir.mkdir(parents=True, exist_ok=True)
                    tmp_file = tpl_file.with_name(f"{tpl_file.name}.{threading.get_ident()}.tmp")
                    tmp_file.write_text(str(tiles[0]).strip(), encoding="utf-8")
                    os.replace(tmp_file, tpl_file)
                host = self.headers.get("Host") or "127.0.0.1"
                data["tiles"] = [f"http://{host}/api/tiles/ofm/{{z}}/{{x}}/{{y}}.pbf"]
                self._send_raw_json(json.dumps(data, separators=(",", ":")).encode("utf-8"))
            except Exception as exc:
                self._send_json({"error": str(exc)}, status=502)
            return

        m_ofm = re.fullmatch(r"/api/tiles/ofm/(\d+)/(\d+)/(\d+)\.pbf", parsed.path)
        if m_ofm:
            z, x, y = m_ofm.group(1), m_ofm.group(2), m_ofm.group(3)
            local_file = cache_dir / "tiles" / "ofm" / z / x / f"{y}.pbf"
            try:
                if local_file.exists() and local_file.stat().st_size > 0:
                    body = local_file.read_bytes()
                    self._send_cached_bytes(body, "application/x-protobuf", max_age=2592000, maybe_gzip=True)
                    return
                tpl = self._get_ofm_tile_template(cache_dir)
                remote_url = tpl.replace("{z}", z).replace("{x}", x).replace("{y}", y)
                body = self._fetch_and_cache(local_file, remote_url, timeout=15)
                if not body:
                    self.send_response(204)
                    self.send_header("Content-Length", "0")
                    self.end_headers()
                    return
                self._send_cached_bytes(body, "application/x-protobuf", max_age=2592000, maybe_gzip=True)
            except urllib.error.HTTPError as exc:
                if exc.code in (204, 404):
                    self.send_response(204)
                    self.send_header("Content-Length", "0")
                    self.end_headers()
                else:
                    self._send_json({"error": str(exc)}, status=502)
            except Exception as exc:
                self._send_json({"error": str(exc)}, status=502)
            return

        m_font = re.fullmatch(r"/api/fonts/([^/]+)/(\d+-\d+)\.pbf", parsed.path)
        if m_font:
            fontstack = urllib.parse.unquote(m_font.group(1))
            font_range = m_font.group(2)
            if ".." in fontstack or "/" in fontstack or "\\" in fontstack or not fontstack.strip():
                self._send_json({"error": "Invalid fontstack"}, status=400)
                return
            local_file = cache_dir / "fonts" / fontstack / f"{font_range}.pbf"
            quoted_stack = urllib.parse.quote(fontstack, safe=",")
            remote_url = f"https://tiles.openfreemap.org/fonts/{quoted_stack}/{font_range}.pbf"
            try:
                body = self._fetch_and_cache(local_file, remote_url, timeout=15)
                self._send_cached_bytes(body, "application/x-protobuf", max_age=2592000, maybe_gzip=True)
            except urllib.error.HTTPError as exc:
                if exc.code in (204, 404):
                    self.send_response(204)
                    self.send_header("Content-Length", "0")
                    self.end_headers()
                else:
                    self._send_json({"error": str(exc)}, status=502)
            except Exception as exc:
                self._send_json({"error": str(exc)}, status=502)
            return

        if parsed.path == "/api/gnss":
            try:
                data = data_feeds.get_gnss_tle_payload(cache_dir)
                self._send_json(data)
            except Exception as exc:
                self._send_json({"error": str(exc)}, status=502)
            return

        if parsed.path == "/api/ekf/dataset":
            try:
                bridge = _get_ekf_bridge(Path(self.directory))
                raw_json = bridge.run_dataset_raw_json()
                self._send_raw_json(raw_json)
            except Exception as exc:
                self._send_json({"ok": False, "error": str(exc)}, status=500)
            return

        if parsed.path == "/api/jamming/models":
            self._send_json(jamming_bridge_client.get_metadata())
            return

        if parsed.path == "/api/trees":
            try:
                qs = urllib.parse.parse_qs(parsed.query)
                west = float(qs.get("west", ["0"])[0])
                south = float(qs.get("south", ["0"])[0])
                east = float(qs.get("east", ["0"])[0])
                north = float(qs.get("north", ["0"])[0])
                geo = trees_feed.get_trees_for_bbox(cache_dir, west, south, east, north)
                self._send_raw_json(json.dumps(geo, separators=(",", ":")).encode("utf-8"))
            except Exception as exc:
                self._send_json({"type": "FeatureCollection", "features": [], "error": str(exc)}, status=400)
            return

        if parsed.path == "/api/attack/env/status":
            try:
                qs = urllib.parse.parse_qs(parsed.query)
                mid = str(qs.get("missionId", ["empty"])[0])
                self._send_json(attack_env.get_status(cache_dir, mid))
            except Exception as exc:
                self._send_json({"ok": False, "error": str(exc)}, status=400)
            return

        if parsed.path == "/api/attack/env/trees":
            try:
                qs = urllib.parse.parse_qs(parsed.query)
                mid = str(qs.get("missionId", ["empty"])[0])
                self._send_raw_json(attack_env.get_trees_raw_json(cache_dir, mid))
            except Exception as exc:
                self._send_json({"v": 2, "treeCount": 0, "trees": [], "error": str(exc)}, status=400)
            return

        if parsed.path == "/api/wind/grid":
            try:
                data = data_feeds.get_global_wind_grid(cache_dir)
                self._send_json(data)
            except Exception as exc:
                self._send_json({"error": str(exc)}, status=502)
            return

        if parsed.path == "/api/wind/point":
            try:
                qs = urllib.parse.parse_qs(parsed.query)
                lat = float(qs.get("lat", [str(SURABAYA_LAT)])[0])
                lon = float(qs.get("lon", [str(SURABAYA_LON)])[0])
                data = data_feeds.get_point_wind(lat, lon)
                self._send_json(data)
            except Exception as exc:
                self._send_json({"error": str(exc)}, status=502)
            return

        if parsed.path == "/api/mission/load":
            try:
                data = mission_io.load_active_mission()
                self._send_json({"ok": True, "mission": data})
            except Exception as exc:
                self._send_json({"ok": False, "error": str(exc)}, status=500)
            return

        if parsed.path == "/api/elevation":
            try:
                qs = urllib.parse.parse_qs(parsed.query)
                lat = float(qs.get("lat", [str(SURABAYA_LAT)])[0])
                lon = float(qs.get("lon", [str(SURABAYA_LON)])[0])
                elev = mission_io.get_elevation_asl(lat, lon)
                self._send_json({"ok": True, "lat": lat, "lon": lon, "elevation_m": elev})
            except Exception as exc:
                self._send_json({"ok": False, "error": str(exc)}, status=400)
            return

        if parsed.path == "/api/pois/nearby":
            try:
                qs = urllib.parse.parse_qs(parsed.query)
                lat = float(qs.get("lat", [str(SURABAYA_LAT)])[0])
                lon = float(qs.get("lon", [str(SURABAYA_LON)])[0])
                rad = float(qs.get("radius", ["220"])[0])
                data = data_feeds.get_nearby_google_pois(cache_dir, lat, lon, rad)
                self._send_json(data)
            except Exception as exc:
                self._send_json({"ok": False, "error": str(exc), "places": []}, status=400)
            return

        if parsed.path == "/api/settings/google-key":
            has_key = bool(data_feeds.get_google_places_key(cache_dir))
            self._send_json({"ok": True, "hasKey": has_key})
            return

        super().do_GET()

    def do_POST(self) -> None:
        parsed = urllib.parse.urlparse(self.path)
        cache_dir = Path(self.directory) / "cache"
        content_len = int(self.headers.get("Content-Length", "0") or "0")
        if content_len > 64 * 1024 * 1024:
            self._send_json({"ok": False, "error": "File size exceeds 64 MB limit."}, status=413)
            return
        raw_body = self.rfile.read(content_len) if content_len > 0 else b""

        if parsed.path == "/api/gnss/evaluate":
            try:
                body = json.loads(raw_body.decode("utf-8")) if raw_body else {}
                bridge = _get_gnss_bridge(Path(self.directory))
                raw_json = bridge.evaluate_epoch_raw_json(body)
                self._send_raw_json(raw_json)
            except Exception as exc:
                self._send_json({"ok": False, "error": str(exc)}, status=400)
            return

        if parsed.path == "/api/ekf/mission":
            try:
                body = json.loads(raw_body.decode("utf-8")) if raw_body else {}
                bridge = _get_ekf_bridge(Path(self.directory))
                raw_json = bridge.run_mission_raw_json(body)
                self._send_raw_json(raw_json)
            except Exception as exc:
                self._send_json({"ok": False, "error": str(exc)}, status=400)
            return

        if parsed.path == "/api/ekf/live/reset":
            try:
                body = json.loads(raw_body.decode("utf-8")) if raw_body else {}
                bridge = _get_ekf_bridge(Path(self.directory))
                raw_json = bridge.live_reset_raw_json(body)
                self._send_raw_json(raw_json)
            except Exception as exc:
                self._send_json({"ok": False, "error": str(exc)}, status=400)
            return

        if parsed.path == "/api/ekf/live/step":
            try:
                body = json.loads(raw_body.decode("utf-8")) if raw_body else {}
                bridge = _get_ekf_bridge(Path(self.directory))
                raw_json = bridge.live_step_raw_json(body)
                self._send_raw_json(raw_json)
            except Exception as exc:
                self._send_json({"ok": False, "error": str(exc)}, status=400)
            return

        if parsed.path == "/api/jamming/configure":
            try:
                body = json.loads(raw_body.decode("utf-8")) if raw_body else {}
                bridge = _get_jamming_bridge(Path(self.directory))
                raw_json = bridge.configure_raw_json(body)
                self._send_raw_json(raw_json)
            except Exception as exc:
                self._send_json({"ok": False, "error": str(exc)}, status=400)
            return

        if parsed.path == "/api/jamming/jammers":
            try:
                body = json.loads(raw_body.decode("utf-8")) if raw_body else {}
                bridge = _get_jamming_bridge(Path(self.directory))
                raw_json = bridge.set_jammers_raw_json(body)
                self._send_raw_json(raw_json)
            except Exception as exc:
                self._send_json({"ok": False, "error": str(exc)}, status=400)
            return

        if parsed.path == "/api/jamming/threat-radius":
            try:
                body = json.loads(raw_body.decode("utf-8")) if raw_body else {}
                bridge = _get_jamming_bridge(Path(self.directory))
                raw_json = bridge.threat_radius_raw_json(body)
                self._send_raw_json(raw_json)
            except Exception as exc:
                self._send_json({"ok": False, "error": str(exc)}, status=400)
            return

        if parsed.path == "/api/jamming/step":
            try:
                body = json.loads(raw_body.decode("utf-8")) if raw_body else {}
                bridge = _get_jamming_bridge(Path(self.directory))
                raw_json = bridge.step_raw_json(body)
                self._send_raw_json(raw_json)
            except Exception as exc:
                self._send_json({"ok": False, "error": str(exc)}, status=400)
            return

        if parsed.path == "/api/attack/env/sync":
            try:
                body = json.loads(raw_body.decode("utf-8")) if raw_body else {}
                res = attack_env.start_sync(cache_dir, body)
                self._send_json(res)
            except Exception as exc:
                self._send_json({"ok": False, "error": str(exc)}, status=400)
            return

        if parsed.path == "/api/attack/env/jammer-trees":
            try:
                body = json.loads(raw_body.decode("utf-8")) if raw_body else {}
                res = attack_env.sync_jammer_vicinity_trees(cache_dir, body)
                self._send_json(res)
            except Exception as exc:
                self._send_json({"ok": False, "error": str(exc)}, status=400)
            return

        if parsed.path == "/api/attack/env/los-profile":
            try:
                body = json.loads(raw_body.decode("utf-8")) if raw_body else {}
                res = attack_env.profile_los_ray(cache_dir, body)
                self._send_json(res)
            except Exception as exc:
                self._send_json({"ok": False, "error": str(exc)}, status=400)
            return

        if parsed.path == "/api/settings/google-key":
            try:
                body = json.loads(raw_body.decode("utf-8")) if raw_body else {}
                has_key = data_feeds.save_google_places_key(cache_dir, str(body.get("apiKey") or ""))
                self._send_json({"ok": True, "hasKey": has_key})
            except Exception as exc:
                self._send_json({"ok": False, "error": str(exc)}, status=400)
            return

        if parsed.path == "/api/elevation/batch":
            try:
                body = json.loads(raw_body.decode("utf-8"))
                pts = body.get("points", [])
                elevs = mission_io.get_elevations_batch(pts)
                self._send_json({"ok": True, "elevations_m": elevs})
            except Exception as exc:
                self._send_json({"ok": False, "error": str(exc)}, status=400)
            return

        if parsed.path == "/api/mission/save":
            try:
                payload = json.loads(raw_body.decode("utf-8"))
                mission_io.save_active_mission(payload)
                self._send_json({"ok": True})
            except Exception as exc:
                self._send_json({"ok": False, "error": str(exc)}, status=400)
            return

        if parsed.path == "/api/mission/parse":
            try:
                qs = urllib.parse.parse_qs(parsed.query)
                filename = (qs.get("filename", ["mission.waypoints"])[0] or "").lower()
                if filename.endswith(".ulg"):
                    result = mission_io.parse_ulg_bytes(raw_body)
                else:
                    text = raw_body.decode("utf-8-sig", errors="replace")
                    result = mission_io.parse_waypoints_text(text)
                self._send_json({"ok": True, "mission": result})
            except Exception as exc:
                self._send_json({"ok": False, "error": str(exc)}, status=400)
            return

        self._send_json({"ok": False, "error": "Endpoint not found."}, status=404)


def start_local_server(directory: Path) -> tuple[http.server.ThreadingHTTPServer, int]:
    """Jalankan HTTP server lokal ringan (localhost only) + API live GNSS & Wind."""
    handler = functools.partial(_StudioHandler, directory=str(directory))
    server = http.server.ThreadingHTTPServer(("127.0.0.1", 0), handler)
    port = server.server_address[1]
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    return server, port


def launch_browser_app_fallback(url: str) -> None:
    """Fallback ringan: buka Microsoft Edge / Chrome dalam app mode jika pywebview gagal."""
    candidates = [
        shutil.which("msedge"),
        r"C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe",
        r"C:\Program Files\Microsoft\Edge\Application\msedge.exe",
        shutil.which("chrome"),
        r"C:\Program Files\Google\Chrome\Application\chrome.exe",
    ]
    for exe in candidates:
        if exe and os.path.exists(exe):
            subprocess.Popen([exe, f"--app={url}", "--window-size=1280,780"])
            return
    webbrowser.open(url)


def _acquire_storage_lock(storage_dir: Path):
    """Cegah error WebView2 0x800700AA bila 2 jendela dibuka bersamaan."""
    lock_path = storage_dir / ".instance.lock"
    fh = open(lock_path, "a+b")
    try:
        if os.name == "nt":
            import msvcrt
            msvcrt.locking(fh.fileno(), msvcrt.LK_NBLCK, 1)
        return fh
    except OSError:
        fh.close()
        return None


def main() -> None:
    app_dir = Path(__file__).resolve().parent
    cache_dir = app_dir / "cache"
    webview_storage = cache_dir / "webview_cache"
    webview_storage.mkdir(parents=True, exist_ok=True)
    lock_fh = _acquire_storage_lock(webview_storage)

    # Pre-cache style JSON lokal agar startup & switch Dark<->Light instan
    ensure_cached_styles(cache_dir)
    threading.Thread(
        target=trees_feed.warmup_index, args=(cache_dir,), daemon=True
    ).start()

    html_path = app_dir / "index.html"
    html_content = build_map_html()
    html_path.write_text(html_content, encoding="utf-8")

    server, port = start_local_server(app_dir)
    url = f"http://127.0.0.1:{port}/index.html"
    print(f"[studio] Globe Navigation 3D WGS-84 siap di {url}")

    try:
        import webview

        webview.create_window(
            title="Navigation 3D Globe — WGS-84",
            url=url,
            width=1280,
            height=780,
            resizable=True,
            background_color="#303542",
        )
        # private_mode=False + storage_path saat folder cache bebas; fallback aman jika sedang dipakai instance lain
        if lock_fh is not None:
            webview.start(
                gui="edgechromium",
                debug=False,
                private_mode=False,
                storage_path=str(webview_storage),
            )
        else:
            webview.start(
                gui="edgechromium",
                debug=False,
                private_mode=True,
            )
    except Exception as exc:
        print(f"[studio] PyWebView tidak tersedia ({exc}), memakai browser app mode...")
        launch_browser_app_fallback(url)
        try:
            input("Tekan Enter untuk menghentikan server lokal...")
        except EOFError:
            pass
    finally:
        server.shutdown()
        if _GNSS_BRIDGE is not None:
            _GNSS_BRIDGE.close()
        if _EKF_BRIDGE is not None:
            _EKF_BRIDGE.close()
        if _JAMMING_BRIDGE is not None:
            _JAMMING_BRIDGE.close()
        if lock_fh is not None:
            try:
                lock_fh.close()
            except Exception:
                pass


if __name__ == "__main__":
    main()
