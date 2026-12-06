"""
Persistent C++ GNSSConstellation bridge manager for Anti Jam-Spoof Studio.
Calls studio/gnss_bridge.exe (compiled directly from model/Spoof/GNSSConstellation.cpp
and model/Jam/*.cpp) over stdin/stdout with < 1 ms per-epoch latency.
"""

from __future__ import annotations

import json
import math
import subprocess
import threading
from pathlib import Path
from typing import Any

_CONST_TO_IDX = {
    "GPS": 0,
    "GLONASS": 1,
    "Galileo": 2,
    "GALILEO": 2,
    "BeiDou": 3,
    "BEIDOU": 3,
}


class GNSSBridgeClient:
    def __init__(self, studio_dir: Path) -> None:
        self.studio_dir = studio_dir
        v2 = studio_dir / "gnss_bridge_v2.exe"
        v1 = studio_dir / "gnss_bridge.exe"
        self.exe_path = v2 if v2.exists() else v1
        self._lock = threading.Lock()
        self._proc: subprocess.Popen[str] | None = None

    def _ensure_started(self) -> subprocess.Popen[str] | None:
        if not self.exe_path.exists():
            return None
        if self._proc is not None and self._proc.poll() is None:
            return self._proc
        creationflags = getattr(subprocess, "CREATE_NO_WINDOW", 0)
        self._proc = subprocess.Popen(
            [str(self.exe_path)],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL,
            text=True,
            encoding="utf-8",
            bufsize=1,
            creationflags=creationflags,
        )
        return self._proc

    def close(self) -> None:
        with self._lock:
            if self._proc is not None and self._proc.poll() is None:
                try:
                    if self._proc.stdin:
                        self._proc.stdin.write("QUIT\n")
                        self._proc.stdin.flush()
                    self._proc.wait(timeout=1.0)
                except Exception:
                    try:
                        self._proc.kill()
                    except Exception:
                        pass
            self._proc = None

    def evaluate_epoch_raw_json(self, req: dict[str, Any]) -> bytes:
        lat_rad = math.radians(float(req.get("latDeg", 0.0)))
        lon_rad = math.radians(float(req.get("lonDeg", 0.0)))
        alt_m = float(req.get("altMsl", 0.0))
        roll_rad = math.radians(float(req.get("rollDeg", 0.0)))
        pitch_rad = math.radians(float(req.get("pitchDeg", 0.0)))
        yaw_rad = math.radians(float(req.get("yawDeg", 0.0)))

        cfg = req.get("config") or {}
        mask_deg = float(cfg.get("elevationMaskDeg", 10.0))
        en_gps = 1 if cfg.get("enableGPS", True) else 0
        en_glo = 1 if cfg.get("enableGLONASS", True) else 0
        en_gal = 1 if cfg.get("enableGalileo", True) else 0
        en_bds = 1 if cfg.get("enableBeiDou", True) else 0
        body_mask = 1 if cfg.get("enableBodyMasking", True) else 0
        isb = 1 if cfg.get("solveInterSystemBias", False) else 0
        wls = 1 if cfg.get("useWeightedLeastSquares", True) else 0
        max_ch = int(cfg.get("maxTrackedChannels", 16))

        accel = req.get("accelNed") or [0.0, 0.0, 0.0]
        ax = float(accel[0]) if len(accel) > 0 else 0.0
        ay = float(accel[1]) if len(accel) > 1 else 0.0
        az = float(accel[2]) if len(accel) > 2 else 0.0

        sats = req.get("satellites") or []
        if not isinstance(sats, list):
            sats = []

        lines = [
            f"EPOCH {lat_rad:.10f} {lon_rad:.10f} {alt_m:.3f} "
            f"{roll_rad:.6f} {pitch_rad:.6f} {yaw_rad:.6f} "
            f"{mask_deg:.2f} {en_gps} {en_glo} {en_gal} {en_bds} "
            f"{body_mask} {isb} {wls} {max_ch} {ax:.4f} {ay:.4f} {az:.4f} {len(sats)}"
        ]
        for s in sats:
            cidx = _CONST_TO_IDX.get(str(s.get("constellation", "GPS")), 0)
            blocked = 1 if s.get("blocked", False) else 0
            ecef = s.get("ecef") or [0.0, 0.0, 0.0]
            ex = float(ecef[0])
            ey = float(ecef[1])
            ez = float(ecef[2])
            nid = str(s.get("noradId", "")).replace("\n", " ").replace("|", "")
            name = str(s.get("name", "")).replace("\n", " ").replace("|", "")
            lines.append(f"SAT {cidx} {blocked} {ex:.3f} {ey:.3f} {ez:.3f} {nid}|{name}")

        payload_txt = "\n".join(lines) + "\n"

        with self._lock:
            for attempt in range(2):
                proc = self._ensure_started()
                if proc is None or proc.stdin is None or proc.stdout is None:
                    break
                try:
                    proc.stdin.write(payload_txt)
                    proc.stdin.flush()
                    resp_line = proc.stdout.readline()
                    if resp_line:
                        cleaned = resp_line.strip()
                        if cleaned.startswith("{"):
                            return cleaned.encode("utf-8")
                except Exception:
                    pass
                # Restart once on broken pipe
                try:
                    proc.kill()
                except Exception:
                    pass
                self._proc = None
                if attempt == 1:
                    break

        return b'{"ok":false,"error":"gnss_bridge_unavailable"}'

    def evaluate_epoch(self, req: dict[str, Any]) -> dict[str, Any]:
        return json.loads(self.evaluate_epoch_raw_json(req).decode("utf-8"))
