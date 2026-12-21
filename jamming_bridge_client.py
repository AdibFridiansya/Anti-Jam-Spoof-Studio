"""
Persistent C++ JammingEngine bridge manager for Anti Jam-Spoof Studio.
Calls studio/jamming_bridge.exe (compiled directly from model/Jam/*.cpp)
over stdin/stdout with sub-millisecond per-tick latency.
"""

from __future__ import annotations

import json
import math
import subprocess
import threading
from pathlib import Path
from typing import Any

PROPAGATION_MODELS: list[dict[str, Any]] = [
    {
        "id": "FREE_SPACE",
        "idx": 0,
        "label": "Free Space (FSPL)",
        "category": "open",
        "description": "Kaplan Eq. (9.27) line-of-sight free-space propagation loss.",
    },
    {
        "id": "HATA_URBAN_SMALL_MED_CITY",
        "idx": 1,
        "label": "Hata Urban (Small/Med City)",
        "category": "urban",
        "description": "Kaplan Eq. (9.28)–(9.30) urban empirical model for small/medium cities.",
    },
    {
        "id": "HATA_URBAN_LARGE_CITY",
        "idx": 2,
        "label": "Hata Urban (Large City)",
        "category": "urban",
        "description": "Kaplan Eq. (9.28)–(9.29) & (9.31) urban empirical model for large cities.",
    },
    {
        "id": "HATA_SUBURBAN",
        "idx": 3,
        "label": "Hata Suburban",
        "category": "suburban",
        "description": "Kaplan Eq. (9.32) modified Hata suburban environment.",
    },
    {
        "id": "HATA_OPEN_AREA",
        "idx": 4,
        "label": "Hata Open Area",
        "category": "open",
        "description": "Kaplan Eq. (9.33) modified Hata rural/open area.",
    },
    {
        "id": "ERCEG_HILLY_MOD_HEAVY_TREE",
        "idx": 5,
        "label": "Erceg Hilly / Heavy Tree (Type A)",
        "category": "terrain_tree",
        "description": "Kaplan Eq. (9.55) Table 9.12 Col 1 hilly terrain with moderate-to-heavy tree density.",
    },
    {
        "id": "ERCEG_HILLY_LIGHT_TREE",
        "idx": 6,
        "label": "Erceg Hilly / Light Tree (Type B)",
        "category": "terrain_tree",
        "description": "Kaplan Eq. (9.55) Table 9.12 Col 2 hilly terrain with light tree density.",
    },
    {
        "id": "ERCEG_FLAT_LIGHT_TREE",
        "idx": 7,
        "label": "Erceg Flat / Light Tree (Type C)",
        "category": "terrain_tree",
        "description": "Kaplan Eq. (9.55) Table 9.12 Col 3 flat terrain with light tree density.",
    },
]

GNSS_SIGNALS: list[dict[str, Any]] = [
    {"id": "GPS_L1_CA", "idx": 0, "label": "GPS L1 C/A", "freqMHz": 1575.42},
    {"id": "GPS_L1_PY", "idx": 1, "label": "GPS L1 P(Y)", "freqMHz": 1575.42},
    {"id": "GPS_L2_CL", "idx": 2, "label": "GPS L2 CL", "freqMHz": 1227.60},
    {"id": "GPS_L5_Q5", "idx": 3, "label": "GPS L5 Q5", "freqMHz": 1176.45},
    {"id": "GPS_L1_M_TDDM", "idx": 4, "label": "GPS L1M (TDDM)", "freqMHz": 1575.42},
    {"id": "GPS_L1C_PILOT", "idx": 5, "label": "GPS L1C Pilot", "freqMHz": 1575.42},
    {"id": "GALILEO_E1_OS", "idx": 6, "label": "Galileo E1 OS", "freqMHz": 1575.42},
    {"id": "BEIDOU_B1I", "idx": 7, "label": "BeiDou B1I", "freqMHz": 1561.098},
    {"id": "GLONASS_L1OF", "idx": 8, "label": "GLONASS L1OF", "freqMHz": 1602.0},
]

JAMMER_WAVEFORMS: list[dict[str, Any]] = [
    {"id": "NARROWBAND_CW", "idx": 0, "label": "Narrowband CW (Single Tone)"},
    {"id": "MATCHED_SPECTRUM", "idx": 1, "label": "Matched Spectrum"},
    {"id": "WIDEBAND_BLWN_NULL", "idx": 2, "label": "Wideband BLWN (Null-to-Null)"},
    {"id": "WIDEBAND_BLWN_CUSTOM", "idx": 3, "label": "Wideband BLWN (Custom BW)"},
    {"id": "WIDEBAND_PULSED", "idx": 4, "label": "Wideband Pulsed"},
]

JAMMER_POLARIZATIONS: list[dict[str, Any]] = [
    {"id": "RHCP", "idx": 0, "label": "RHCP"},
    {"id": "LINEAR", "idx": 1, "label": "Linear (~3 dB mismatch)"},
]

AIDING_MODES: list[dict[str, Any]] = [
    {"id": "UNAIDED", "idx": 0, "label": "Unaided (Commercial GNSS)"},
    {"id": "INS_VELOCITY_AIDED", "idx": 1, "label": "INS Velocity Aided"},
]

_PROP_TO_IDX = {m["id"]: m["idx"] for m in PROPAGATION_MODELS}
_SIG_TO_IDX = {m["id"]: m["idx"] for m in GNSS_SIGNALS}
_WAVE_TO_IDX = {m["id"]: m["idx"] for m in JAMMER_WAVEFORMS}
_POL_TO_IDX = {m["id"]: m["idx"] for m in JAMMER_POLARIZATIONS}
_AID_TO_IDX = {m["id"]: m["idx"] for m in AIDING_MODES}


def get_metadata() -> dict[str, Any]:
    """Return structured jamming model descriptors and default parameters for the Studio UI."""
    return {
        "ok": True,
        "propagationModels": PROPAGATION_MODELS,
        "gnssSignals": GNSS_SIGNALS,
        "waveforms": JAMMER_WAVEFORMS,
        "polarizations": JAMMER_POLARIZATIONS,
        "aidingModes": AIDING_MODES,
        "blockageParameters": {
            "vegetation": [
                {"key": "vegetationDepth_m", "label": "Vegetation Depth (m)", "default": 0.0},
                {"key": "isVegetationInLeaf", "label": "In Leaf (+30% dB loss)", "default": True},
            ],
            "building": [
                {"key": "roofLoss_dB", "label": "Roof Loss (dB)", "default": 0.0},
                {"key": "numFloorsPenetrated", "label": "Floors Penetrated", "default": 0},
                {"key": "floorLoss_dB", "label": "Floor Loss (dB/floor)", "default": 0.0},
                {"key": "exteriorWallLoss_dB", "label": "Exterior Wall Loss (dB)", "default": 0.0},
                {"key": "numInteriorWalls", "label": "Interior Walls", "default": 0},
                {"key": "interiorWallLoss_dB", "label": "Interior Wall Loss (dB/wall)", "default": 0.0},
            ],
            "horizon": {
                "model": "4/3 Effective Earth Radius",
                "formula": "sqrt(2 * R_eff * h_base) + sqrt(2 * R_eff * h_mobile)",
            },
        },
        "defaultReceiver": {
            "signalType": "GPS_L1_CA",
            "gainTowardSV_dBic": 1.5,
            "antennaNoiseTemp_K": 100.0,
            "noiseFigure_dB": 2.0,
            "implLoss_dB": 2.0,
            "frontEndBandwidth_Hz": 2046000.0,
            "lnaSaturationPower_dBW": -40.0,
            "enableCRPA": False,
            "crpaNumElements": 4,
            "crpaNullDepth_dB": -35.0,
            "enablePulseBlanking": False,
            "enableNarrowbandExcision": False,
        },
        "defaultTracking": {
            "aidingMode": "UNAIDED",
            "usePilotChannel": False,
            "pllOrder": 3,
            "pllBandwidth_Hz": 15.0,
            "pllIntegrationTime_s": 0.01,
            "enableFLLBackup": True,
            "fllBandwidth_Hz": 2.0,
            "fllIntegrationTime_s": 0.005,
            "useCoherentDLL": True,
            "dllBandwidth_Hz": 0.1,
            "dllIntegrationTime_s": 0.02,
            "correlatorSpacing_chips": 1.0,
            "hdop": 1.2,
            "vdop": 2.0,
        },
        "defaultOptions": {
            "randomSeed": 42,
            "reportDegradedAccuracy": True,
            "zeroVelocityOnOpenCarrier": True,
        },
    }


def _resolve_enum_idx(val: Any, mapping: dict[str, int], default: int = 0) -> int:
    if isinstance(val, int):
        return val
    key = str(val or "").strip().upper()
    return mapping.get(key, default)


class JammingBridgeClient:
    def __init__(self, studio_dir: Path) -> None:
        self.studio_dir = studio_dir
        self.exe_path = studio_dir / "jamming_bridge.exe"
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

    def _send_payload(self, payload_txt: str) -> bytes:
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
                try:
                    proc.kill()
                except Exception:
                    pass
                self._proc = None
                if attempt == 1:
                    break
        return b'{"ok":false,"error":"jamming_bridge_unavailable"}'

    def configure_raw_json(self, req: dict[str, Any]) -> bytes:
        rx = req.get("receiver") or req
        trk = req.get("tracking") or req
        opts = req.get("options") or req

        sig_idx = _resolve_enum_idx(rx.get("signalType", "GPS_L1_CA"), _SIG_TO_IDX, 0)
        gain_sv = float(rx.get("gainTowardSV_dBic", 1.5))
        ant_temp = float(rx.get("antennaNoiseTemp_K", 100.0))
        nf_db = float(rx.get("noiseFigure_dB", 2.0))
        impl_loss = float(rx.get("implLoss_dB", 2.0))
        fe_bw = float(rx.get("frontEndBandwidth_Hz", 2046000.0))
        lna_sat = float(rx.get("lnaSaturationPower_dBW", -40.0))
        en_crpa = 1 if rx.get("enableCRPA", False) else 0
        crpa_elems = int(rx.get("crpaNumElements", 4))
        crpa_null = float(rx.get("crpaNullDepth_dB", -35.0))
        en_pb = 1 if rx.get("enablePulseBlanking", False) else 0
        en_nb = 1 if rx.get("enableNarrowbandExcision", False) else 0

        aid_idx = _resolve_enum_idx(trk.get("aidingMode", "UNAIDED"), _AID_TO_IDX, 0)
        use_pilot = 1 if trk.get("usePilotChannel", False) else 0
        pll_order = int(trk.get("pllOrder", 3))
        pll_bw = float(trk.get("pllBandwidth_Hz", 15.0))
        pll_int = float(trk.get("pllIntegrationTime_s", 0.01))
        en_fll = 1 if trk.get("enableFLLBackup", True) else 0
        fll_bw = float(trk.get("fllBandwidth_Hz", 2.0))
        fll_int = float(trk.get("fllIntegrationTime_s", 0.005))
        use_coh_dll = 1 if trk.get("useCoherentDLL", True) else 0
        dll_bw = float(trk.get("dllBandwidth_Hz", 0.1))
        dll_int = float(trk.get("dllIntegrationTime_s", 0.02))
        corr_sp = float(trk.get("correlatorSpacing_chips", 1.0))
        hdop = float(trk.get("hdop", 1.2))
        vdop = float(trk.get("vdop", 2.0))

        seed = int(opts.get("randomSeed", 42))
        rep_deg = 1 if opts.get("reportDegradedAccuracy", True) else 0
        zero_vel = 1 if opts.get("zeroVelocityOnOpenCarrier", True) else 0

        line = (
            f"CONFIGURE {sig_idx} {gain_sv:.4f} {ant_temp:.2f} {nf_db:.3f} {impl_loss:.3f} "
            f"{fe_bw:.1f} {lna_sat:.3f} {en_crpa} {crpa_elems} {crpa_null:.3f} {en_pb} {en_nb} "
            f"{aid_idx} {use_pilot} {pll_order} {pll_bw:.4f} {pll_int:.6f} "
            f"{en_fll} {fll_bw:.4f} {fll_int:.6f} {use_coh_dll} {dll_bw:.4f} {dll_int:.6f} "
            f"{corr_sp:.4f} {hdop:.4f} {vdop:.4f} {seed} {rep_deg} {zero_vel}\n"
        )
        return self._send_payload(line)

    def set_jammers_raw_json(self, req: dict[str, Any]) -> bytes:
        jammers = req.get("jammers")
        if not isinstance(jammers, list):
            jammers = []

        lines = [f"SET_JAMMERS {len(jammers)}"]
        for i, j in enumerate(jammers):
            enabled = 1 if j.get("isEnabled", True) else 0
            start_s = float(j.get("startTime_s", 0.0))
            end_s = float(j.get("endTime_s", 3600.0))

            if "latDeg" in j:
                lat_rad = math.radians(float(j.get("latDeg", 0.0)))
            else:
                lat_rad = float(j.get("latRad", j.get("L_j", 0.0)))
            if "lonDeg" in j:
                lon_rad = math.radians(float(j.get("lonDeg", 0.0)))
            else:
                lon_rad = float(j.get("lonRad", j.get("lambda_j", 0.0)))
            alt_m = float(j.get("altMsl", j.get("h_j", 0.0)))

            freq_mhz = float(j.get("freq_MHz", j.get("freqMHz", 1575.42)))
            tx_power_w = float(j.get("transmitPower_W", j.get("txPowerW", 1.0)))
            tx_gain = float(j.get("antennaGain_dBic", j.get("txGainDbi", 0.0)))
            base_h = float(j.get("baseHeightAGL_m", j.get("baseHeightM", 2.0)))

            prop_idx = _resolve_enum_idx(j.get("propModel", "FREE_SPACE"), _PROP_TO_IDX, 0)
            veg_depth = float(j.get("vegetationDepth_m", 0.0))
            veg_in_leaf = 1 if j.get("isVegetationInLeaf", True) else 0
            roof_loss = float(j.get("roofLoss_dB", 0.0))
            num_floors = int(j.get("numFloorsPenetrated", 0))
            floor_loss = float(j.get("floorLoss_dB", 0.0))
            ext_wall_loss = float(j.get("exteriorWallLoss_dB", 0.0))
            num_int_walls = int(j.get("numInteriorWalls", 0))
            int_wall_loss = float(j.get("interiorWallLoss_dB", 0.0))

            wave_idx = _resolve_enum_idx(j.get("waveform", "WIDEBAND_BLWN_NULL"), _WAVE_TO_IDX, 2)
            pol_idx = _resolve_enum_idx(j.get("polarization", "RHCP"), _POL_TO_IDX, 0)
            custom_bw = float(j.get("customBandwidth_Hz", 2046000.0))
            pulse_duty = float(j.get("pulseDutyCycle", 0.5))

            jid = str(j.get("id") or f"Jammer_{i + 1}").replace("\n", " ").replace("\r", " ").strip()
            lines.append(
                f"JAMMER {enabled} {start_s:.3f} {end_s:.3f} "
                f"{lat_rad:.10f} {lon_rad:.10f} {alt_m:.3f} "
                f"{freq_mhz:.4f} {tx_power_w:.6f} {tx_gain:.3f} {base_h:.3f} "
                f"{prop_idx} {veg_depth:.3f} {veg_in_leaf} "
                f"{roof_loss:.3f} {num_floors} {floor_loss:.3f} "
                f"{ext_wall_loss:.3f} {num_int_walls} {int_wall_loss:.3f} "
                f"{wave_idx} {pol_idx} {custom_bw:.1f} {pulse_duty:.4f} {jid}"
            )

        return self._send_payload("\n".join(lines) + "\n")

    def threat_radius_raw_json(self, req: dict[str, Any]) -> bytes:
        nom_h = float(req.get("nominalMobileHeightAGL_m", 50.0))
        nom_el = float(req.get("nominalJammerElev_deg", 5.0))
        target_cn0 = float(req.get("targetCN0Thresh_dBHz", -1.0))
        return self._send_payload(f"THREAT_RADIUS {nom_h:.3f} {nom_el:.3f} {target_cn0:.3f}\n")

    def step_raw_json(self, req: dict[str, Any]) -> bytes:
        veh = req.get("vehicle") or req
        gps = req.get("gps") or req

        mission_t = float(veh.get("missionTime_s", veh.get("t", 0.0)))
        if "latDeg" in veh:
            lat_rad = math.radians(float(veh.get("latDeg", 0.0)))
        else:
            lat_rad = float(veh.get("latRad", veh.get("lat_rad", 0.0)))
        if "lonDeg" in veh:
            lon_rad = math.radians(float(veh.get("lonDeg", 0.0)))
        else:
            lon_rad = float(veh.get("lonRad", veh.get("lon_rad", 0.0)))
        alt_m = float(veh.get("altMsl", veh.get("alt_m", 0.0)))
        height_agl = float(veh.get("heightAGL_m", veh.get("altAgl", 0.0)))
        roll_rad = math.radians(float(veh.get("rollDeg", 0.0)))
        pitch_rad = math.radians(float(veh.get("pitchDeg", 0.0)))
        yaw_rad = math.radians(float(veh.get("yawDeg", 0.0)))
        los_accel = float(veh.get("losAccel_m_s2", 0.0))
        los_jerk = float(veh.get("losJerk_m_s3", 0.0))

        ts_us = float(gps.get("timestamp_us", mission_t * 1e6))
        vn = float(gps.get("vn", gps.get("vN", 0.0)))
        ve = float(gps.get("ve", gps.get("vE", 0.0)))
        vd = float(gps.get("vd", gps.get("vD", 0.0)))
        eph = float(gps.get("eph", 2.0))
        epv = float(gps.get("epv", 4.0))
        s_var = float(gps.get("s_variance", 0.2))
        fix_type = int(gps.get("fix_type", gps.get("fixType", 3)))
        vel_valid = 1 if gps.get("vel_ned_valid", True) else 0
        sats_used = int(gps.get("satellites_used", gps.get("satsUsed", 12)))

        line = (
            f"STEP {mission_t:.4f} {lat_rad:.10f} {lon_rad:.10f} {alt_m:.3f} {height_agl:.3f} "
            f"{roll_rad:.6f} {pitch_rad:.6f} {yaw_rad:.6f} {los_accel:.4f} {los_jerk:.4f} "
            f"{ts_us:.1f} {vn:.4f} {ve:.4f} {vd:.4f} {eph:.3f} {epv:.3f} {s_var:.3f} "
            f"{fix_type} {vel_valid} {sats_used}\n"
        )
        return self._send_payload(line)

    def configure(self, req: dict[str, Any]) -> dict[str, Any]:
        return json.loads(self.configure_raw_json(req).decode("utf-8"))

    def set_jammers(self, req: dict[str, Any]) -> dict[str, Any]:
        return json.loads(self.set_jammers_raw_json(req).decode("utf-8"))

    def threat_radius(self, req: dict[str, Any]) -> dict[str, Any]:
        return json.loads(self.threat_radius_raw_json(req).decode("utf-8"))

    def step(self, req: dict[str, Any]) -> dict[str, Any]:
        return json.loads(self.step_raw_json(req).decode("utf-8"))
