"""
C++ ExtendedKF bridge client for Anti Jam-Spoof Studio.
Executes studio/ekf_bridge.exe (compiled directly from core/ExtendedKF.cpp,
core/INSMechanization.cpp, core/IMUPreProcessing.cpp, and sim/SensorReader.cpp).
"""

from __future__ import annotations

import collections
import hashlib
import json
import subprocess
import threading
from pathlib import Path
from typing import Any


class EKFBridgeClient:
    def __init__(self, studio_dir: Path) -> None:
        self.studio_dir = studio_dir
        self.repo_root = studio_dir.parent
        self.exe_path = studio_dir / "ekf_bridge.exe"
        self._lock = threading.Lock()
        self._dataset_cache: bytes | None = None
        self._mission_cache: collections.OrderedDict[str, bytes] = collections.OrderedDict()
        self._mission_cache_max = 8
        self._live_lock = threading.Lock()
        self._live_proc: subprocess.Popen[str] | None = None

    def _ensure_live_started(self) -> subprocess.Popen[str] | None:
        if not self.exe_path.exists():
            return None
        if self._live_proc is not None and self._live_proc.poll() is None:
            return self._live_proc
        creationflags = getattr(subprocess, "CREATE_NO_WINDOW", 0)
        self._live_proc = subprocess.Popen(
            [str(self.exe_path), "live"],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL,
            text=True,
            encoding="utf-8",
            bufsize=1,
            creationflags=creationflags,
        )
        return self._live_proc

    def close(self) -> None:
        with self._live_lock:
            if self._live_proc is not None and self._live_proc.poll() is None:
                try:
                    if self._live_proc.stdin:
                        self._live_proc.stdin.write("QUIT\n")
                        self._live_proc.stdin.flush()
                    self._live_proc.wait(timeout=1.0)
                except Exception:
                    try:
                        self._live_proc.kill()
                    except Exception:
                        pass
            self._live_proc = None

    def _send_live_cmd(self, line: str) -> bytes:
        with self._live_lock:
            for attempt in range(2):
                proc = self._ensure_live_started()
                if proc is None or proc.stdin is None or proc.stdout is None:
                    break
                try:
                    proc.stdin.write(line + "\n")
                    proc.stdin.flush()
                    resp_line = proc.stdout.readline()
                    if resp_line:
                        cleaned = resp_line.strip()
                        if cleaned.startswith("{"):
                            return cleaned.encode("utf-8")
                except Exception:
                    pass
                try:
                    proc.kill()
                except Exception:
                    pass
                self._live_proc = None
                if attempt == 1:
                    break
        return b'{"ok":false,"error":"ekf_live_bridge_unavailable"}'

    def live_reset_raw_json(self, req: dict[str, Any]) -> bytes:
        t = float(req.get("t", 0.0) or 0.0)
        lat = float(req.get("latDeg", req.get("lat", 0.0)) or 0.0)
        lon = float(req.get("lonDeg", req.get("lon", 0.0)) or 0.0)
        alt = float(req.get("altMsl", req.get("alt", 0.0)) or 0.0)
        v_n = float(req.get("vN", 0.0) or 0.0)
        v_e = float(req.get("vE", 0.0) or 0.0)
        v_d = float(req.get("vD", 0.0) or 0.0)
        roll = float(req.get("rollDeg", req.get("roll", 0.0)) or 0.0)
        pitch = float(req.get("pitchDeg", req.get("pitch", 0.0)) or 0.0)
        yaw = float(req.get("yawDeg", req.get("yaw", 0.0)) or 0.0)
        eph = float(req.get("eph", 2.0) or 2.0)
        epv = float(req.get("epv", 4.0) or 4.0)
        cmd = (
            f"RESET {t:.4f} {lat:.8f} {lon:.8f} {alt:.3f} "
            f"{v_n:.4f} {v_e:.4f} {v_d:.4f} "
            f"{roll:.3f} {pitch:.3f} {yaw:.3f} {eph:.3f} {epv:.3f}"
        )
        return self._send_live_cmd(cmd)

    def live_step_raw_json(self, req: dict[str, Any]) -> bytes:
        dt = float(req.get("dt", 0.2) or 0.2)
        t = float(req.get("t", 0.0) or 0.0)
        lat = float(req.get("latDeg", req.get("lat", 0.0)) or 0.0)
        lon = float(req.get("lonDeg", req.get("lon", 0.0)) or 0.0)
        alt = float(req.get("altMsl", req.get("alt", 0.0)) or 0.0)
        v_n = float(req.get("vN", 0.0) or 0.0)
        v_e = float(req.get("vE", 0.0) or 0.0)
        v_d = float(req.get("vD", 0.0) or 0.0)
        roll = float(req.get("rollDeg", req.get("roll", 0.0)) or 0.0)
        pitch = float(req.get("pitchDeg", req.get("pitch", 0.0)) or 0.0)
        yaw = float(req.get("yawDeg", req.get("yaw", 0.0)) or 0.0)
        has_gnss = 1 if req.get("hasGnss", True) else 0
        fix_type = int(req.get("fixType", 0) or 0)
        eph = float(req.get("eph", 2.5) or 2.5)
        epv = float(req.get("epv", 5.0) or 5.0)
        cmd = (
            f"STEP {dt:.4f} {t:.4f} {lat:.8f} {lon:.8f} {alt:.3f} "
            f"{v_n:.4f} {v_e:.4f} {v_d:.4f} "
            f"{roll:.3f} {pitch:.3f} {yaw:.3f} {has_gnss} {fix_type} {eph:.3f} {epv:.3f}"
        )
        return self._send_live_cmd(cmd)

    def _resolve_dataset_paths(self) -> tuple[Path, Path, Path | None] | None:
        data_dir = self.repo_root / "sim" / "data"
        out_dir = data_dir / "output_csv_dataset"

        imu_candidates = [
            data_dir / "Dataset_sensor_combined_0.csv",
            out_dir / "sensor_combined.csv",
            data_dir / "sensor_combined.csv",
            data_dir / "sensor_combined_0.csv",
        ]
        gps_candidates = [
            data_dir / "Dataset_vehicle_gps_position_0.csv",
            out_dir / "vehicle_gps_position.csv",
            data_dir / "vehicle_gps_position.csv",
            data_dir / "vehicle_gps_position_0.csv",
        ]
        att_candidates = [
            out_dir / "vehicle_attitude.csv",
            data_dir / "vehicle_attitude.csv",
            data_dir / "vehicle_attitude_0.csv",
        ]

        imu_path = next((p for p in imu_candidates if p.exists()), None)
        gps_path = next((p for p in gps_candidates if p.exists()), None)
        att_path = next((p for p in att_candidates if p.exists()), None)
        if imu_path is None or gps_path is None:
            return None
        return imu_path, gps_path, att_path

    def run_dataset_raw_json(self) -> bytes:
        with self._lock:
            if self._dataset_cache is not None:
                return self._dataset_cache

        if not self.exe_path.exists():
            return b'{"ok":false,"error":"ekf_bridge.exe not found"}'

        paths = self._resolve_dataset_paths()
        if paths is None:
            return b'{"ok":false,"error":"PX4 dataset CSV files not found in sim/data"}'

        imu_path, gps_path, att_path = paths
        cmd = [str(self.exe_path), "dataset", str(imu_path), str(gps_path)]
        if att_path is not None:
            cmd.append(str(att_path))

        creationflags = getattr(subprocess, "CREATE_NO_WINDOW", 0)
        try:
            proc = subprocess.run(
                cmd,
                capture_output=True,
                text=True,
                encoding="utf-8",
                timeout=30,
                creationflags=creationflags,
            )
            out = (proc.stdout or "").strip()
            if proc.returncode == 0 and out.startswith("{"):
                raw = out.encode("utf-8")
                with self._lock:
                    self._dataset_cache = raw
                return raw
            if out.startswith("{"):
                return out.encode("utf-8")
            err = (proc.stderr or "ekf_bridge dataset failed").strip()
            return json.dumps({"ok": False, "error": err}).encode("utf-8")
        except Exception as exc:
            return json.dumps({"ok": False, "error": str(exc)}).encode("utf-8")

    def run_mission_raw_json(self, req: dict[str, Any]) -> bytes:
        if not self.exe_path.exists():
            return b'{"ok":false,"error":"ekf_bridge.exe not found"}'

        poses = req.get("poses") or []
        if not isinstance(poses, list) or len(poses) < 2:
            return b'{"ok":false,"error":"Active mission needs at least 2 poses"}'

        eph = float(req.get("eph", 2.0) or 2.0)
        epv = float(req.get("epv", 4.0) or 4.0)
        vel_sigma = float(req.get("velSigma", 0.25) or 0.25)
        eph = max(0.4, min(25.0, eph))
        epv = max(0.8, min(40.0, epv))
        vel_sigma = max(0.08, min(5.0, vel_sigma))

        # Downsample very long pose lists before stdin transfer
        if len(poses) > 400:
            step = (len(poses) - 1) / 399.0
            poses = [poses[round(i * step)] for i in range(400)]

        lines = [f"MISSION {len(poses)} {eph:.3f} {epv:.3f} {vel_sigma:.3f}"]
        for p in poses:
            t = float(p.get("t", 0.0))
            lat = float(p.get("lat", 0.0))
            lon = float(p.get("lon", 0.0))
            alt = float(p.get("altMsl", p.get("alt", 0.0)))
            roll = float(p.get("roll", 0.0))
            pitch = float(p.get("pitch", 0.0))
            yaw = float(p.get("yaw", 0.0))
            lines.append(
                f"{t:.4f} {lat:.8f} {lon:.8f} {alt:.3f} {roll:.3f} {pitch:.3f} {yaw:.3f}"
            )
        stdin_txt = "\n".join(lines) + "\n"
        cache_key = hashlib.sha1(stdin_txt.encode("utf-8")).hexdigest()

        with self._lock:
            cached = self._mission_cache.get(cache_key)
            if cached is not None:
                self._mission_cache.move_to_end(cache_key)
                return cached

        creationflags = getattr(subprocess, "CREATE_NO_WINDOW", 0)
        try:
            proc = subprocess.run(
                [str(self.exe_path), "mission"],
                input=stdin_txt,
                capture_output=True,
                text=True,
                encoding="utf-8",
                timeout=30,
                creationflags=creationflags,
            )
            out = (proc.stdout or "").strip()
            if proc.returncode == 0 and out.startswith("{"):
                raw = out.encode("utf-8")
                with self._lock:
                    self._mission_cache[cache_key] = raw
                    self._mission_cache.move_to_end(cache_key)
                    while len(self._mission_cache) > self._mission_cache_max:
                        self._mission_cache.popitem(last=False)
                return raw
            if out.startswith("{"):
                return out.encode("utf-8")
            err = (proc.stderr or "ekf_bridge mission failed").strip()
            return json.dumps({"ok": False, "error": err}).encode("utf-8")
        except Exception as exc:
            return json.dumps({"ok": False, "error": str(exc)}).encode("utf-8")
