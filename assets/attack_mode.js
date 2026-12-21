/*
 * Attack Mode Controller for Anti Jam-Spoof Studio
 * - 3-Tab Inspector UI (Emitter, RF Signal, Telemetry)
 * - 3D / 2D map switcher inside Attack mode
 * - Hybrid 2-Tier 3D LOS Ray-Marching (canopy Eq. 9.54 + building Eq. 9.57-9.58)
 * - Threat Radius circle (/api/jamming/threat-radius) & Live Mission Playback (JammingEngine::step)
 * - Kaplan Fig. 5.3 Multi-Model Propagation Loss vs. Distance chart & live comparison table
 */
(() => {
  "use strict";

  const SRC_ROUTE = "attack-route-src";
  const SRC_HORIZON = "attack-horizon-src";
  const SRC_THREAT = "attack-threat-src";
  const SRC_LOS = "attack-los-src";
  const SRC_JAMMER = "attack-jammer-src";
  const SRC_DRONE_2D = "attack-drone-2d-src";

  const LYR_HORIZON_FILL = "attack-horizon-fill";
  const LYR_HORIZON_LINE = "attack-horizon-line";
  const LYR_THREAT_FILL = "attack-threat-fill";
  const LYR_THREAT_LINE = "attack-threat-line";
  const LYR_ROUTE_CASING = "attack-route-casing";
  const LYR_ROUTE_LINE = "attack-route-line";
  const LYR_ROUTE_PTS = "attack-route-pts";
  const LYR_LOS_LINE = "attack-los-line";
  const LYR_JAMMER_HALO = "attack-jammer-halo";
  const LYR_JAMMER_PT = "attack-jammer-pt";
  const LYR_DRONE_2D = "attack-drone-2d-pt";

  const R_EFF_43 = (4.0 / 3.0) * 6378137.0;
  const C_LIGHT = 299792458.0;
  const DEG_RAD = Math.PI / 180;

  const JAMMER_PRESETS = {
    edm4s: {
      id: "edm4s",
      txPower_W: 10,
      antennaGain_dBic: 8,
      beamwidth_deg: 35,
      polarization: "LINEAR",
      waveform: "WIDEBAND_BLWN_NULL",
      modelType: "edm4s",
      modelUrl: "assets/models/jammers/edm4s.glb",
    },
    dronegun: {
      id: "dronegun",
      txPower_W: 15,
      antennaGain_dBic: 10,
      beamwidth_deg: 30,
      polarization: "RHCP",
      waveform: "MATCHED_SPECTRUM",
      modelType: "dronegun",
      modelUrl: "assets/models/jammers/dronegun.glb",
    },
    helical_turret: {
      id: "helical_turret",
      txPower_W: 25,
      antennaGain_dBic: 15,
      beamwidth_deg: 20,
      polarization: "RHCP",
      waveform: "NARROWBAND_CW",
      modelType: "helical_turret",
      modelUrl: "assets/models/jammers/helical_turret.glb",
    },
    pocket_omni: {
      id: "pocket_omni",
      txPower_W: 1,
      antennaGain_dBic: 0,
      beamwidth_deg: 360,
      polarization: "LINEAR",
      waveform: "NARROWBAND_CW",
      modelType: "pocket_omni",
      modelUrl: "assets/models/jammers/pocket_omni.glb",
    },
    handheld_gun: {
      id: "handheld_gun",
      txPower_W: 10,
      antennaGain_dBic: 10,
      beamwidth_deg: 35,
      polarization: "RHCP",
      waveform: "WIDEBAND_BLWN_NULL",
      modelType: "edm4s",
      modelUrl: "assets/models/jammers/edm4s.glb",
    },
    long_range_helical: {
      id: "long_range_helical",
      txPower_W: 20,
      antennaGain_dBic: 15,
      beamwidth_deg: 20,
      polarization: "RHCP",
      waveform: "NARROWBAND_CW",
      modelType: "helical_turret",
      modelUrl: "assets/models/jammers/helical_turret.glb",
    },
  };

  const state = {
    map: null,
    active: false,
    dim: "3d",
    activeTab: "emitter",
    missionId: "",
    lastMeta: null,
    pollTimer: 0,
    hideBarTimer: 0,
    evalDebounceTimer: 0,
    placingJammer: false,
    jammer: null,
    targetWp: null,
    liveDronePose: null,
    losResult: null,
    cppResult: null,
    threatRadiusM: 0,
    lastLosTarget: null,
    lastLosTs: 0,
    lastStepTs: 0,
    stepInFlight: false,
    losInFlight: false,
    missionTreesRaw: [],
    jammerTreesRaw: [],
    treesGeo: { type: "FeatureCollection", features: [] },
    presetId: "edm4s",
    applyingPreset: false,
    aim: {
      azDeg: 0,
      elDeg: 10,
      enabled: false,
      deltaThetaDeg: 0,
      offBoresightLossDb: 0,
      inBeam: true,
    },
    keysDown: new Set(),
    aimRaf: 0,
    lastAimTs: 0,
    lastAimPushTs: 0,
  };

  function getSavedMission() {
    const mp = window.__missionPlanner ? window.__missionPlanner.getState() : null;
    const wps = mp && Array.isArray(mp.waypoints) ? mp.waypoints : [];
    const home = mp && mp.home ? mp.home : null;
    return { wps, home };
  }

  function makeCircleRing(lon, lat, radiusM, sides = 72) {
    const M_PER_DEG = 111320.0;
    const cosLat = Math.max(1e-6, Math.cos((lat * Math.PI) / 180));
    const dLat = radiusM / M_PER_DEG;
    const dLon = radiusM / (M_PER_DEG * cosLat);
    const ring = [];
    for (let i = 0; i < sides; i++) {
      const a = (Math.PI * 2 * i) / sides;
      ring.push([lon + dLon * Math.cos(a), lat + dLat * Math.sin(a)]);
    }
    ring.push(ring[0]);
    return ring;
  }

  function distMeters2D(lat1, lon1, lat2, lon2) {
    const cosLat = Math.max(1e-6, Math.cos((((lat1 + lat2) * 0.5) * Math.PI) / 180));
    const dx = (lon2 - lon1) * 111320.0 * cosLat;
    const dy = (lat2 - lat1) * 111320.0;
    return Math.hypot(dx, dy);
  }

  function buildRouteGeoJson(wps) {
    if (!wps || wps.length === 0) return { type: "FeatureCollection", features: [] };
    const features = [];
    if (wps.length >= 2) {
      features.push({
        type: "Feature",
        properties: { kind: "line" },
        geometry: { type: "LineString", coordinates: wps.map((w) => [w.lon, w.lat]) },
      });
    }
    for (let i = 0; i < wps.length; i++) {
      features.push({
        type: "Feature",
        properties: { seq: i + 1, kind: "wp" },
        geometry: { type: "Point", coordinates: [wps[i].lon, wps[i].lat] },
      });
    }
    return { type: "FeatureCollection", features };
  }

  function buildHorizonGeoJson(wps, horizonM) {
    if (!wps || wps.length === 0 || !Number.isFinite(horizonM) || horizonM <= 0) {
      return { type: "FeatureCollection", features: [] };
    }
    let sumLon = 0;
    let sumLat = 0;
    for (const w of wps) {
      sumLon += w.lon;
      sumLat += w.lat;
    }
    const ring = makeCircleRing(sumLon / wps.length, sumLat / wps.length, horizonM, 80);
    return {
      type: "FeatureCollection",
      features: [{ type: "Feature", properties: { radiusM: horizonM }, geometry: { type: "Polygon", coordinates: [ring] } }],
    };
  }

  function buildThreatGeoJson() {
    if (!state.jammer || !Number.isFinite(state.threatRadiusM) || state.threatRadiusM <= 0) {
      return { type: "FeatureCollection", features: [] };
    }
    const rVis = Math.min(state.threatRadiusM, 120000);
    const ring = makeCircleRing(state.jammer.lon, state.jammer.lat, rVis, 72);
    return {
      type: "FeatureCollection",
      features: [{ type: "Feature", properties: { radiusM: state.threatRadiusM }, geometry: { type: "Polygon", coordinates: [ring] } }],
    };
  }

  function readJammerControls() {
    const num = (id, def) => {
      const el = document.getElementById(id);
      const v = el ? Number(el.value) : NaN;
      return Number.isFinite(v) ? v : def;
    };
    const str = (id, def) => {
      const el = document.getElementById(id);
      return el ? String(el.value || def) : def;
    };
    const swOn = (id, def) => {
      const el = document.getElementById(id);
      return el ? el.classList.contains("on") : def;
    };
    return {
      propModel: str("attack-prop-model", "3D_LOS"),
      transmitPower_W: Math.max(0.01, num("attack-tx-power", 10.0)),
      antennaGain_dBic: num("attack-ant-gain", 6.0),
      baseHeightAGL_m: Math.max(0.5, num("attack-jammer-height", 2.0)),
      isVegetationInLeaf: swOn("attack-in-leaf", true),
      waveform: str("attack-waveform", "WIDEBAND_BLWN_NULL"),
      polarization: str("attack-polarization", "RHCP"),
      freq_MHz: Math.max(100, num("attack-freq-mhz", 1575.42)),
      beamwidth_deg: Math.max(5, Math.min(360, num("attack-beamwidth", 35))),
    };
  }

  function computeHorizonM(hBaseM, wps) {
    let maxAlt = 50.0;
    if (Array.isArray(wps)) {
      for (const w of wps) {
        const a = Number(w && w.alt);
        if (Number.isFinite(a) && a > maxAlt) maxAlt = a;
      }
    }
    const hb = Math.max(0.5, Number(hBaseM) || 2.0);
    return Math.sqrt(2.0 * R_EFF_43 * hb) + Math.sqrt(2.0 * R_EFF_43 * maxAlt);
  }

  function findClosestWaypoint(jLat, jLon, wps) {
    if (!Array.isArray(wps) || wps.length === 0) return null;
    let best = null;
    let bestD = Infinity;
    for (const w of wps) {
      if (w.lat == null || w.lon == null) continue;
      const d = distMeters2D(jLat, jLon, w.lat, w.lon);
      if (d < bestD) {
        bestD = d;
        best = w;
      }
    }
    return best;
  }

  function getActiveTarget() {
    if (state.liveDronePose && Number.isFinite(state.liveDronePose.lat) && Number.isFinite(state.liveDronePose.lon)) {
      return {
        lat: state.liveDronePose.lat,
        lon: state.liveDronePose.lon,
        alt: Math.max(0.5, Number(state.liveDronePose.altAgl || 50.0)),
      };
    }
    if (state.targetWp && state.targetWp.lat != null && state.targetWp.lon != null) {
      return {
        lat: state.targetWp.lat,
        lon: state.targetWp.lon,
        alt: Math.max(1.0, Number(state.targetWp.alt || 50.0)),
      };
    }
    return null;
  }

  function buildJammerGeoJson() {
    if (!state.jammer) return { type: "FeatureCollection", features: [] };
    return {
      type: "FeatureCollection",
      features: [{ type: "Feature", properties: { kind: "jammer" }, geometry: { type: "Point", coordinates: [state.jammer.lon, state.jammer.lat] } }],
    };
  }

  function buildLosGeoJson() {
    const tgt = getActiveTarget();
    if (!state.jammer || !tgt) return { type: "FeatureCollection", features: [] };
    return {
      type: "FeatureCollection",
      features: [
        {
          type: "Feature",
          properties: { kind: "los" },
          geometry: { type: "LineString", coordinates: [[state.jammer.lon, state.jammer.lat], [tgt.lon, tgt.lat]] },
        },
      ],
    };
  }

  function buildDrone2DGeoJson() {
    if (state.dim !== "2d") return { type: "FeatureCollection", features: [] };
    const tgt = getActiveTarget();
    if (!tgt) return { type: "FeatureCollection", features: [] };
    return {
      type: "FeatureCollection",
      features: [{ type: "Feature", properties: { kind: "drone" }, geometry: { type: "Point", coordinates: [tgt.lon, tgt.lat] } }],
    };
  }

  function ensureAttackMapLayers(map) {
    if (!map || !state.active) return;
    const { wps } = getSavedMission();
    const ctrl = readJammerControls();
    const horizonM = state.jammer
      ? computeHorizonM(ctrl.baseHeightAGL_m, wps)
      : state.lastMeta
        ? Number(state.lastMeta.radioHorizon_m || 0)
        : 0;

    if (!map.getSource(SRC_HORIZON)) {
      map.addSource(SRC_HORIZON, { type: "geojson", data: buildHorizonGeoJson(wps, horizonM) });
    } else {
      map.getSource(SRC_HORIZON).setData(buildHorizonGeoJson(wps, horizonM));
    }
    if (!map.getLayer(LYR_HORIZON_FILL)) {
      map.addLayer({ id: LYR_HORIZON_FILL, type: "fill", source: SRC_HORIZON, paint: { "fill-color": "#FF6B2B", "fill-opacity": 0.03 } });
    }
    if (!map.getLayer(LYR_HORIZON_LINE)) {
      map.addLayer({
        id: LYR_HORIZON_LINE,
        type: "line",
        source: SRC_HORIZON,
        paint: { "line-color": "#FF6B2B", "line-width": 1.6, "line-dasharray": [4, 4], "line-opacity": 0.72 },
      });
    }

    if (!map.getSource(SRC_THREAT)) {
      map.addSource(SRC_THREAT, { type: "geojson", data: buildThreatGeoJson() });
    } else {
      map.getSource(SRC_THREAT).setData(buildThreatGeoJson());
    }
    if (!map.getLayer(LYR_THREAT_FILL)) {
      map.addLayer({ id: LYR_THREAT_FILL, type: "fill", source: SRC_THREAT, paint: { "fill-color": "#FF6B2B", "fill-opacity": 0.08 } });
    }
    if (!map.getLayer(LYR_THREAT_LINE)) {
      map.addLayer({
        id: LYR_THREAT_LINE,
        type: "line",
        source: SRC_THREAT,
        paint: { "line-color": "#FF6B2B", "line-width": 1.8, "line-opacity": 0.78 },
      });
    }

    if (!map.getSource(SRC_ROUTE)) {
      map.addSource(SRC_ROUTE, { type: "geojson", data: buildRouteGeoJson(wps) });
    } else {
      map.getSource(SRC_ROUTE).setData(buildRouteGeoJson(wps));
    }

    const is3D = state.dim === "3d";
    const casingWidth = is3D ? 0 : 6;
    const casingOpacity = is3D ? 0 : 1;
    const lineWidth = is3D ? 1.4 : 3.2;
    const lineOpacity = is3D ? 0.55 : 1;
    const ptRadius = is3D ? 2.2 : 4.5;
    const ptOpacity = is3D ? 0.7 : 1;
    const ptStrokeWidth = is3D ? 1.2 : 2;
    const ptStrokeOpacity = is3D ? 0.65 : 1;

    if (!map.getLayer(LYR_ROUTE_CASING)) {
      map.addLayer({
        id: LYR_ROUTE_CASING,
        type: "line",
        source: SRC_ROUTE,
        filter: ["==", ["get", "kind"], "line"],
        layout: { "line-cap": "round", "line-join": "round" },
        paint: { "line-color": "rgba(15, 23, 42, 0.55)", "line-width": casingWidth, "line-opacity": casingOpacity },
      });
    } else {
      map.setPaintProperty(LYR_ROUTE_CASING, "line-width", casingWidth);
      map.setPaintProperty(LYR_ROUTE_CASING, "line-opacity", casingOpacity);
    }
    if (!map.getLayer(LYR_ROUTE_LINE)) {
      map.addLayer({
        id: LYR_ROUTE_LINE,
        type: "line",
        source: SRC_ROUTE,
        filter: ["==", ["get", "kind"], "line"],
        layout: { "line-cap": "round", "line-join": "round" },
        paint: { "line-color": "#FF6B2B", "line-width": lineWidth, "line-opacity": lineOpacity },
      });
    } else {
      map.setPaintProperty(LYR_ROUTE_LINE, "line-width", lineWidth);
      map.setPaintProperty(LYR_ROUTE_LINE, "line-opacity", lineOpacity);
    }
    if (!map.getLayer(LYR_ROUTE_PTS)) {
      map.addLayer({
        id: LYR_ROUTE_PTS,
        type: "circle",
        source: SRC_ROUTE,
        filter: ["==", ["get", "kind"], "wp"],
        paint: {
          "circle-radius": ptRadius,
          "circle-color": "#FFFFFF",
          "circle-opacity": ptOpacity,
          "circle-stroke-color": "#FF6B2B",
          "circle-stroke-width": ptStrokeWidth,
          "circle-stroke-opacity": ptStrokeOpacity,
        },
      });
    } else {
      map.setPaintProperty(LYR_ROUTE_PTS, "circle-radius", ptRadius);
      map.setPaintProperty(LYR_ROUTE_PTS, "circle-opacity", ptOpacity);
      map.setPaintProperty(LYR_ROUTE_PTS, "circle-stroke-width", ptStrokeWidth);
      map.setPaintProperty(LYR_ROUTE_PTS, "circle-stroke-opacity", ptStrokeOpacity);
    }

    if (!map.getSource(SRC_LOS)) {
      map.addSource(SRC_LOS, { type: "geojson", data: buildLosGeoJson() });
    } else {
      map.getSource(SRC_LOS).setData(buildLosGeoJson());
    }
    if (!map.getLayer(LYR_LOS_LINE)) {
      map.addLayer({
        id: LYR_LOS_LINE,
        type: "line",
        source: SRC_LOS,
        paint: { "line-color": "#FF6B2B", "line-width": 2.0, "line-dasharray": [3, 3], "line-opacity": is3D ? 0 : 0.85 },
      });
    } else {
      map.setPaintProperty(LYR_LOS_LINE, "line-opacity", is3D ? 0 : 0.85);
    }

    if (!map.getSource(SRC_JAMMER)) {
      map.addSource(SRC_JAMMER, { type: "geojson", data: buildJammerGeoJson() });
    } else {
      map.getSource(SRC_JAMMER).setData(buildJammerGeoJson());
    }
    if (!map.getLayer(LYR_JAMMER_HALO)) {
      map.addLayer({ id: LYR_JAMMER_HALO, type: "circle", source: SRC_JAMMER, paint: { "circle-radius": 14, "circle-color": "#FF6B2B", "circle-opacity": is3D ? 0 : 0.24 } });
    } else {
      map.setPaintProperty(LYR_JAMMER_HALO, "circle-opacity", is3D ? 0 : 0.24);
    }
    if (!map.getLayer(LYR_JAMMER_PT)) {
      map.addLayer({
        id: LYR_JAMMER_PT,
        type: "circle",
        source: SRC_JAMMER,
        paint: { "circle-radius": 6.5, "circle-color": "#FF6B2B", "circle-stroke-color": "#FFFFFF", "circle-stroke-width": 2.2, "circle-opacity": is3D ? 0 : 1, "circle-stroke-opacity": is3D ? 0 : 1 },
      });
    } else {
      map.setPaintProperty(LYR_JAMMER_PT, "circle-opacity", is3D ? 0 : 1);
      map.setPaintProperty(LYR_JAMMER_PT, "circle-stroke-opacity", is3D ? 0 : 1);
    }

    syncJammer3D();

    if (!map.getSource(SRC_DRONE_2D)) {
      map.addSource(SRC_DRONE_2D, { type: "geojson", data: buildDrone2DGeoJson() });
    } else {
      map.getSource(SRC_DRONE_2D).setData(buildDrone2DGeoJson());
    }
    if (!map.getLayer(LYR_DRONE_2D)) {
      map.addLayer({
        id: LYR_DRONE_2D,
        type: "circle",
        source: SRC_DRONE_2D,
        paint: { "circle-radius": 5.5, "circle-color": "#38BDF8", "circle-stroke-color": "#FFFFFF", "circle-stroke-width": 2.0 },
      });
    }
  }

  function applyLockBoundsAndFocus(map, meta, fitRoute) {
    if (!map || !state.active) return;
    if (meta && Array.isArray(meta.lockBounds) && meta.lockBounds.length === 4) {
      const [w, s, e, n] = meta.lockBounds;
      if (typeof map.setMaxBounds === "function") map.setMaxBounds([[w, s], [e, n]]);
    }
    if (fitRoute) {
      const { wps } = getSavedMission();
      if (wps.length > 0) {
        let mw = wps[0].lon, me = wps[0].lon, ms = wps[0].lat, mn = wps[0].lat;
        for (const p of wps) {
          if (p.lon < mw) mw = p.lon;
          if (p.lon > me) me = p.lon;
          if (p.lat < ms) ms = p.lat;
          if (p.lat > mn) mn = p.lat;
        }
        if (wps.length === 1 || (Math.abs(me - mw) < 1e-5 && Math.abs(mn - ms) < 1e-5)) {
          map.flyTo({
            center: [mw, ms],
            zoom: state.dim === "3d" ? 18.2 : 17.2,
            pitch: state.dim === "3d" ? 58 : 0,
            bearing: state.dim === "3d" ? -20 : 0,
            duration: 920,
          });
        } else {
          const pad = state.dim === "3d"
            ? { top: 70, bottom: 95, left: 40, right: 350 }
            : { top: 65, bottom: 65, left: 55, right: 355 };
          const cam = typeof map.cameraForBounds === "function"
            ? map.cameraForBounds([[mw, ms], [me, mn]], { padding: pad, maxZoom: state.dim === "3d" ? 17.8 : 17.0 })
            : null;
          if (cam && Number.isFinite(cam.zoom)) {
            const targetZ = Math.min(state.dim === "3d" ? 18.8 : 18.0, cam.zoom + (state.dim === "3d" ? 1.0 : 0.7));
            map.flyTo({
              center: cam.center,
              zoom: targetZ,
              pitch: state.dim === "3d" ? 58 : 0,
              bearing: state.dim === "3d" ? -18 : 0,
              duration: 920,
            });
          } else {
            map.fitBounds([[mw, ms], [me, mn]], {
              padding: pad,
              pitch: state.dim === "3d" ? 58 : 0,
              bearing: state.dim === "3d" ? -18 : 0,
              maxZoom: state.dim === "3d" ? 18.8 : 18.0,
              duration: 920,
            });
          }
        }
      }
    }
  }

  // =========================================================================
  // 1:1 Port of JammingPropagation.cpp (FSPL, Hata, Erceg) for Multi-Model UI
  // =========================================================================
  function fsplDb(dM, freqMHz) {
    const lambda = C_LIGHT / (Math.max(1.0, freqMHz) * 1e6);
    const safeD = Math.max(1.0, dM);
    return 20.0 * Math.log10((4.0 * Math.PI * safeD) / lambda);
  }

  function hataLossDb(dKm, freqMHz, hBaseM, hMobileM, modelId) {
    const f = Math.max(150.0, freqMHz);
    const hb = Math.max(1.0, hBaseM);
    const hm = Math.max(1.0, Math.min(hMobileM, 10.0));
    const d = Math.max(0.001, dKm);
    const logF = Math.log10(f);
    const logHb = Math.log10(hb);
    const logD = Math.log10(d);

    let aHm = 0.0;
    if (modelId === "HATA_URBAN_LARGE_CITY" && f >= 400.0) {
      const lt = Math.log10(11.75 * hm);
      aHm = 3.2 * lt * lt - 4.97;
    } else {
      aHm = (1.1 * logF - 0.7) * hm + 0.8 - 1.56 * logF;
    }

    let lpN =
      f >= 1500.0
        ? 46.3 + 33.9 * logF - 13.82 * logHb - aHm + (44.9 - 6.55 * logHb) * logD
        : 69.55 + 26.16 * logF - 13.82 * logHb - aHm + (44.9 - 6.55 * logHb) * logD;

    let out = lpN;
    if (modelId === "HATA_SUBURBAN") {
      const lf28 = Math.log10(f / 28.0);
      out = lpN - 2.0 * lf28 * lf28 - 5.4;
    } else if (modelId === "HATA_OPEN_AREA") {
      out = lpN - 4.78 * logF * logF + 18.33 * logF - 40.94;
    }
    return Math.max(out, fsplDb(d * 1000.0, f));
  }

  function ercegLossDb(dM, freqMHz, hBaseM, modelId) {
    const d0 = 100.0;
    const safeD = Math.max(1.0, dM);
    if (safeD <= d0) return fsplDb(safeD, freqMHz);
    const ht = Math.max(10.0, Math.min(hBaseM, 80.0));
    let a = 4.6, b = 0.0075, c = 12.6, muS = 10.6;
    if (modelId === "ERCEG_HILLY_LIGHT_TREE") {
      a = 4.0; b = 0.0065; c = 17.1; muS = 9.6;
    } else if (modelId === "ERCEG_FLAT_LIGHT_TREE") {
      a = 3.6; b = 0.0050; c = 20.0; muS = 8.2;
    }
    const A = fsplDb(d0, freqMHz);
    const muGamma = a - b * ht + c / ht;
    const lErc = A + 10.0 * muGamma * Math.log10(safeD / d0) + muS;
    return Math.max(lErc, fsplDb(safeD, freqMHz));
  }

  function computeAllModelLosses(distM, freqMHz, hBaseM, hMobileM, losBlockageDb) {
    const dKm = distM * 1e-3;
    const fspl = fsplDb(distM, freqMHz);
    return [
      { id: "3D_LOS", label: "Free Space & Blockage", loss: fspl + Math.max(0, losBlockageDb) },
      { id: "FREE_SPACE", label: "Free Space (FSPL)", loss: fspl },
      { id: "HATA_URBAN_SMALL_MED_CITY", label: "Hata Urban (S/M)", loss: hataLossDb(dKm, freqMHz, hBaseM, hMobileM, "HATA_URBAN_SMALL_MED_CITY") },
      { id: "HATA_URBAN_LARGE_CITY", label: "Hata Urban (Large)", loss: hataLossDb(dKm, freqMHz, hBaseM, hMobileM, "HATA_URBAN_LARGE_CITY") },
      { id: "HATA_SUBURBAN", label: "Hata Suburban", loss: hataLossDb(dKm, freqMHz, hBaseM, hMobileM, "HATA_SUBURBAN") },
      { id: "HATA_OPEN_AREA", label: "Hata Open Area", loss: hataLossDb(dKm, freqMHz, hBaseM, hMobileM, "HATA_OPEN_AREA") },
      { id: "ERCEG_HILLY_MOD_HEAVY_TREE", label: "Erceg A (Hilly/Heavy)", loss: ercegLossDb(distM, freqMHz, hBaseM, "ERCEG_HILLY_MOD_HEAVY_TREE") },
      { id: "ERCEG_HILLY_LIGHT_TREE", label: "Erceg B (Hilly/Light)", loss: ercegLossDb(distM, freqMHz, hBaseM, "ERCEG_HILLY_LIGHT_TREE") },
      { id: "ERCEG_FLAT_LIGHT_TREE", label: "Erceg C (Flat/Light)", loss: ercegLossDb(distM, freqMHz, hBaseM, "ERCEG_FLAT_LIGHT_TREE") },
    ];
  }

  function renderPropagationChart() {
    const canvas = document.getElementById("attack-prop-chart");
    if (!canvas) return;
    const rect = canvas.getBoundingClientRect();
    if (rect.width < 20 || rect.height < 20) return;

    const dpr = Math.min(2, window.devicePixelRatio || 1);
    const w = Math.round(rect.width * dpr);
    const h = Math.round(rect.height * dpr);
    if (canvas.width !== w || canvas.height !== h) {
      canvas.width = w;
      canvas.height = h;
    }
    const ctx = canvas.getContext("2d");
    if (!ctx) return;

    const isDark = document.body && document.body.classList.contains("theme-dark");
    const ctrl = readJammerControls();
    const tgt = getActiveTarget();
    const hMobile = tgt ? tgt.alt : 50.0;

    const cpp = state.cppResult;
    const prop = cpp && Array.isArray(cpp.propagations) && cpp.propagations.length > 0 ? cpp.propagations[0] : null;
    const curDist = prop
      ? Number(prop.slantRange_m || 500)
      : state.losResult
        ? Number(state.losResult.slantRange_m || 500)
        : 500;
    const curBlock = prop ? Number(prop.blockageLoss_dB || 0) : 0;

    const dMin = 50;
    const horizCap = state.losResult ? Number(state.losResult.radioHorizon_m || 25000) : 25000;
    const dMax = Math.max(1500, Math.min(Math.max(5000, horizCap), Math.max(curDist * 1.55, 3500)));

    const N = 48;
    const logMin = Math.log10(dMin);
    const logMax = Math.log10(dMax);
    const dists = [];
    for (let i = 0; i <= N; i++) {
      dists.push(Math.pow(10, logMin + (i / N) * (logMax - logMin)));
    }

    const curves = [
      { id: "HATA", color: isDark ? "#F8FAFC" : "#0F172A", width: 2.0, dash: [], fn: (d) => hataLossDb(d * 1e-3, ctrl.freq_MHz, ctrl.baseHeightAGL_m, hMobile, "HATA_URBAN_SMALL_MED_CITY") },
      { id: "ERCEG_A", color: isDark ? "#CBD5E1" : "#334155", width: 1.5, dash: [6, 4], fn: (d) => ercegLossDb(d, ctrl.freq_MHz, ctrl.baseHeightAGL_m, "ERCEG_HILLY_MOD_HEAVY_TREE") },
      { id: "ERCEG_B", color: isDark ? "#94A3B8" : "#475569", width: 1.5, dash: [8, 3, 2, 3], fn: (d) => ercegLossDb(d, ctrl.freq_MHz, ctrl.baseHeightAGL_m, "ERCEG_HILLY_LIGHT_TREE") },
      { id: "ERCEG_C", color: "#64748B", width: 1.5, dash: [2, 4], fn: (d) => ercegLossDb(d, ctrl.freq_MHz, ctrl.baseHeightAGL_m, "ERCEG_FLAT_LIGHT_TREE") },
      { id: "FSPL", color: isDark ? "#475569" : "#94A3B8", width: 1.2, dash: [], fn: (d) => fsplDb(d, ctrl.freq_MHz) },
    ];

    let yMin = Infinity;
    let yMax = -Infinity;
    const seriesPts = curves.map((c) => {
      const vals = dists.map((d) => {
        const y = c.fn(d);
        if (y < yMin) yMin = y;
        if (y > yMax) yMax = y;
        return y;
      });
      return { ...c, vals };
    });

    let curTotalLossY = fsplDb(Math.max(dMin, curDist), ctrl.freq_MHz) + Math.max(0, curBlock);
    if (prop) {
      curTotalLossY = Number(prop.pathLoss_dB || 0) + Number(prop.blockageLoss_dB || 0);
    } else {
      const allModels = computeAllModelLosses(Math.max(dMin, curDist), ctrl.freq_MHz, ctrl.baseHeightAGL_m, hMobile, curBlock);
      const found = allModels.find((m) => m.id === ctrl.propModel);
      if (found) curTotalLossY = found.loss;
    }
    if (curTotalLossY > yMax) yMax = curTotalLossY;
    if (curTotalLossY < yMin) yMin = curTotalLossY;

    yMin = Math.floor((yMin - 5) / 10) * 10;
    yMax = Math.ceil((yMax + 8) / 10) * 10;
    if (yMax <= yMin + 10) yMax = yMin + 20;

    ctx.save();
    ctx.scale(dpr, dpr);
    const cw = rect.width;
    const ch = rect.height;
    ctx.clearRect(0, 0, cw, ch);

    const padL = 34;
    const padR = 10;
    const padT = 10;
    const padB = 22;
    const pw = cw - padL - padR;
    const ph = ch - padT - padB;

    const xOf = (d) => {
      const clamped = Math.max(dMin, Math.min(dMax, d));
      return padL + ((Math.log10(clamped) - logMin) / (logMax - logMin)) * pw;
    };
    const yOf = (db) => padT + ((yMax - db) / (yMax - yMin)) * ph;

    // Grid & Y labels
    ctx.font = "600 9px 'Plus Jakarta Sans', sans-serif";
    ctx.strokeStyle = isDark ? "rgba(255,255,255,0.08)" : "rgba(15,23,42,0.08)";
    ctx.fillStyle = isDark ? "rgba(235,230,220,0.58)" : "#64748B";
    ctx.lineWidth = 1;
    const ySteps = 4;
    for (let i = 0; i <= ySteps; i++) {
      const val = yMin + ((yMax - yMin) * i) / ySteps;
      const py = yOf(val);
      ctx.beginPath();
      ctx.moveTo(padL, py);
      ctx.lineTo(cw - padR, py);
      ctx.stroke();
      ctx.textAlign = "right";
      ctx.textBaseline = "middle";
      ctx.fillText(`${Math.round(val)}`, padL - 4, py);
    }

    // X ticks (log)
    const xTicks = [50, 200, 1000, 5000, 20000].filter((v) => v >= dMin && v <= dMax);
    for (const xt of xTicks) {
      const px = xOf(xt);
      ctx.beginPath();
      ctx.moveTo(px, padT);
      ctx.lineTo(px, padT + ph);
      ctx.stroke();
      ctx.textAlign = "center";
      ctx.textBaseline = "top";
      ctx.fillText(xt >= 1000 ? `${xt / 1000}km` : `${xt}m`, px, padT + ph + 5);
    }

    // Monochrome theoretical curves
    for (const s of seriesPts) {
      ctx.save();
      ctx.strokeStyle = s.color;
      ctx.lineWidth = s.width;
      if (s.dash.length) ctx.setLineDash(s.dash);
      ctx.beginPath();
      for (let i = 0; i < dists.length; i++) {
        const px = xOf(dists[i]);
        const py = yOf(s.vals[i]);
        if (i === 0) ctx.moveTo(px, py);
        else ctx.lineTo(px, py);
      }
      ctx.stroke();
      ctx.restore();
    }

    // Live vertical Safety Orange cursor & Total Link Loss marker dot
    if (state.jammer && Number.isFinite(curDist) && curDist > 0) {
      const cx = xOf(curDist);
      const cy = yOf(curTotalLossY);

      ctx.save();
      ctx.strokeStyle = "rgba(255, 107, 43, 0.78)";
      ctx.lineWidth = 1.4;
      ctx.setLineDash([3, 3]);
      ctx.beginPath();
      ctx.moveTo(cx, padT);
      ctx.lineTo(cx, padT + ph);
      ctx.stroke();
      ctx.restore();

      ctx.save();
      ctx.shadowColor = "rgba(255, 107, 43, 0.85)";
      ctx.shadowBlur = 8;
      ctx.fillStyle = "#FF6B2B";
      ctx.beginPath();
      ctx.arc(cx, cy, 4.2, 0, Math.PI * 2);
      ctx.fill();
      ctx.strokeStyle = "#FFFFFF";
      ctx.lineWidth = 1.4;
      ctx.stroke();
      ctx.restore();
    }
    ctx.restore();
  }

  function updateComparisonTable(distM, freqMHz, hBaseM, hMobileM, losBlockageDb, eirpDbw, activeModel) {
    const tbody = document.getElementById("attack-prop-tbody");
    if (!tbody) return;
    if (!state.jammer || !Number.isFinite(distM) || distM <= 0) {
      tbody.innerHTML = '<tr><td colspan="3" style="opacity:0.6;text-align:center;">Place jammer to evaluate</td></tr>';
      return;
    }
    const rows = computeAllModelLosses(distM, freqMHz, hBaseM, hMobileM, losBlockageDb);
    tbody.innerHTML = rows
      .map((r) => {
        const jr = eirpDbw - r.loss;
        const cls = r.id === activeModel ? ' class="active-model"' : "";
        return `<tr${cls}><td>${r.label}</td><td>${r.loss.toFixed(1)}</td><td>${jr.toFixed(1)}</td></tr>`;
      })
      .join("");
  }

  function updateSyncBarUI(visible, pct, stageText, isError = false) {
    const bar = document.getElementById("attack-sync-bar");
    const fill = document.getElementById("attack-sync-fill");
    const pctEl = document.getElementById("attack-sync-pct");
    const stageEl = document.getElementById("attack-sync-stage");
    if (!bar) return;
    if (state.hideBarTimer) {
      clearTimeout(state.hideBarTimer);
      state.hideBarTimer = 0;
    }
    const clamped = Math.max(0, Math.min(100, Math.round(Number(pct) || 0)));
    if (fill) fill.style.width = `${clamped}%`;
    if (pctEl) pctEl.textContent = `${clamped}%`;
    if (stageEl) stageEl.textContent = stageText || "Synchronizing 3D environment...";
    bar.classList.toggle("error", Boolean(isError));
    bar.classList.toggle("visible", Boolean(visible));
    if (document.body) {
      document.body.classList.toggle("env-sync-active", Boolean(visible));
    }
  }

  function updateCardUI(meta) {
    const { wps } = getSavedMission();
    const routeEl = document.getElementById("attack-route-stat");
    const horizEl = document.getElementById("attack-horizon-val");
    const treesEl = document.getElementById("attack-tree-count");
    const statusEl = document.getElementById("attack-env-badge");

    if (routeEl) routeEl.textContent = wps.length > 0 ? `${wps.length} Waypoints` : "No saved mission";
    if (horizEl) {
      const hm = state.jammer
        ? computeHorizonM(readJammerControls().baseHeightAGL_m, wps)
        : meta && Number(meta.radioHorizon_m);
      horizEl.textContent = Number.isFinite(hm) && hm > 0 ? `${(hm / 1000).toFixed(1)} km` : "—";
    }
    if (treesEl) {
      const mergedCount =
        state.missionTreesRaw.length > 0 || state.jammerTreesRaw.length > 0
          ? state.missionTreesRaw.length + state.jammerTreesRaw.length
          : meta && Number.isFinite(Number(meta.treeCount))
            ? Number(meta.treeCount)
            : 0;
      treesEl.textContent = mergedCount.toLocaleString();
    }
    if (statusEl) {
      const st = meta ? meta.state : wps.length === 0 ? "idle" : "syncing";
      statusEl.textContent =
        st === "ready" ? "100% Ready" : st === "syncing" ? `${meta?.progress || 0}% Syncing` : st === "idle" ? "No Route" : "Pending";
    }
  }

  function updateJammerReadoutUI() {
    const setTxt = (id, txt) => {
      const el = document.getElementById(id);
      if (el) el.textContent = txt;
    };
    const setLockPill = (id, label, on) => {
      const el = document.getElementById(id);
      if (!el) return;
      el.classList.remove("on", "off");
      if (on === null) {
        el.innerHTML = `<span>${label}</span><strong>—</strong>`;
      } else {
        el.classList.add(on ? "on" : "off");
        el.innerHTML = `<span>${label}</span><strong>${on ? "LOCK" : "LOST"}</strong>`;
      }
    };

    const ctrl = readJammerControls();
    const tgt = getActiveTarget();

    if (!state.jammer) {
      setTxt("attack-jammer-pos", "Not placed");
      setTxt("attack-slant-range", "—");
      setTxt("attack-tel-range", "—");
      setTxt("attack-los-status", "—");
      setTxt("attack-prop-horizon", "—");
      setTxt("attack-veg-depth", "—");
      setTxt("attack-bldg-hits", "—");
      setTxt("attack-prop-path-loss", "—");
      setTxt("attack-prop-block-loss", "—");
      setTxt("attack-prop-jr", "—");
      setTxt("attack-threat-radius", "—");
      setTxt("attack-eirp-val", "—");
      setTxt("attack-loss-val", "—");
      setTxt("attack-jr-val", "—");
      setTxt("attack-js-val", "—");
      setTxt("attack-cn0-val", "—");
      const ov = document.getElementById("attack-lock-overall");
      if (ov) {
        ov.textContent = "IDLE";
        ov.className = "atk-lock-overall";
      }
      setLockPill("attack-lock-pll", "PLL", null);
      setLockPill("attack-lock-fll", "FLL", null);
      setLockPill("attack-lock-dll", "DLL", null);
      updateComparisonTable(0, ctrl.freq_MHz, ctrl.baseHeightAGL_m, 50, 0, 0, ctrl.propModel);
      renderPropagationChart();
      return;
    }

    setTxt("attack-jammer-pos", `${state.jammer.lat.toFixed(5)}, ${state.jammer.lon.toFixed(5)}`);
    setTxt(
      "attack-threat-radius",
      state.threatRadiusM > 0
        ? state.threatRadiusM >= 1000
          ? `${(state.threatRadiusM / 1000).toFixed(2)} km`
          : `${state.threatRadiusM.toFixed(0)} m`
        : "—"
    );

    const los = state.losResult;
    if (los) {
      const sr = Number(los.slantRange_m || 0);
      const srTxt = sr >= 1000 ? `${(sr / 1000).toFixed(2)} km` : `${sr.toFixed(0)} m`;
      setTxt("attack-slant-range", srTxt);
      setTxt("attack-tel-range", srTxt);
      setTxt("attack-los-status", los.isBeyondHorizon ? "Beyond Horizon (+40 dB)" : "Within Horizon");
      setTxt("attack-prop-horizon", los.isBeyondHorizon ? "Beyond Horizon (+40 dB)" : "Within Horizon");
      setTxt("attack-veg-depth", `${Number(los.vegetationDepth_m || 0).toFixed(1)} m (${los.canopyHits || 0} hits)`);
      const bh = Number(los.buildingsHit || 0);
      const bd = Number(los.buildingDepth_m || 0);
      setTxt("attack-bldg-hits", bh > 0 ? `${bh} bldg (${bd.toFixed(1)} m)` : "0 (Clear)");
    }

    const cpp = state.cppResult;
    const prop = cpp && Array.isArray(cpp.propagations) && cpp.propagations.length > 0 ? cpp.propagations[0] : null;
    const corr = cpp && cpp.correlator ? cpp.correlator : null;
    const trk = cpp && cpp.tracking ? cpp.tracking : null;

    let slantM = los ? Number(los.slantRange_m || 0) : 0;
    let eirpDbw = 10 * Math.log10(Math.max(1e-6, ctrl.transmitPower_W)) + ctrl.antennaGain_dBic;
    let blockDb = 0;

    if (prop) {
      slantM = Number(prop.slantRange_m || slantM);
      eirpDbw = Number(prop.eirp_dBW ?? eirpDbw);
      blockDb = Number(prop.blockageLoss_dB || 0);
      const srTxt = slantM >= 1000 ? `${(slantM / 1000).toFixed(2)} km` : `${slantM.toFixed(0)} m`;
      setTxt("attack-slant-range", srTxt);
      setTxt("attack-tel-range", srTxt);
      setTxt("attack-los-status", prop.isBeyondHorizon ? "Beyond Horizon (+40 dB)" : "Within Horizon");
      setTxt("attack-prop-horizon", prop.isBeyondHorizon ? "Beyond Horizon (+40 dB)" : "Within Horizon");
      setTxt("attack-eirp-val", `${eirpDbw.toFixed(1)} dBW`);
      setTxt("attack-loss-val", `${Number(prop.pathLoss_dB || 0).toFixed(1)} / ${blockDb.toFixed(1)} dB`);
      setTxt("attack-jr-val", `${Number(prop.incidentPower_Jr_dBW || -999).toFixed(1)} dBW`);
      setTxt("attack-prop-path-loss", `${Number(prop.pathLoss_dB || 0).toFixed(1)} dB`);
      setTxt("attack-prop-block-loss", `${blockDb.toFixed(1)} dB`);
      setTxt("attack-prop-jr", `${Number(prop.incidentPower_Jr_dBW || -999).toFixed(1)} dBW`);
    }

    if (corr) {
      setTxt("attack-js-val", `${Number(corr.total_JS_dB || 0).toFixed(1)} dB`);
      setTxt("attack-cn0-val", `${Number(corr.effective_CN0_dBHz || 0).toFixed(1)} dB-Hz`);
    }

    if (trk) {
      const ov = document.getElementById("attack-lock-overall");
      const ls = String(trk.lockState || "UNKNOWN");
      if (ov) {
        ov.textContent = ls;
        ov.className = "atk-lock-overall " + (trk.isPLLLocked ? "locked" : trk.isFLLLocked || trk.isDLLLocked ? "degraded" : "lost");
      }
      setLockPill("attack-lock-pll", "PLL", Boolean(trk.isPLLLocked));
      setLockPill("attack-lock-fll", "FLL", Boolean(trk.isFLLLocked));
      setLockPill("attack-lock-dll", "DLL", Boolean(trk.isDLLLocked));
    }

    const losBlock = ctrl.propModel === "3D_LOS" ? blockDb : 0;
    updateComparisonTable(slantM, ctrl.freq_MHz, ctrl.baseHeightAGL_m, tgt ? tgt.alt : 50.0, losBlock, eirpDbw, ctrl.propModel);
    renderPropagationChart();
  }

  function rebuildMergedTreesGeo() {
    const seen = new Set();
    const merged = [];
    for (const item of state.missionTreesRaw) {
      if (!Array.isArray(item) || item.length < 3) continue;
      const k = `${Math.round(item[0] * 33333)}|${Math.round(item[1] * 33333)}`;
      if (seen.has(k)) continue;
      seen.add(k);
      merged.push(item);
    }
    for (const item of state.jammerTreesRaw) {
      if (!Array.isArray(item) || item.length < 3) continue;
      const k = `${Math.round(item[0] * 33333)}|${Math.round(item[1] * 33333)}`;
      if (seen.has(k)) continue;
      seen.add(k);
      merged.push(item);
    }
    if (typeof window.__buildTreesGeoJsonFromCompact === "function") {
      state.treesGeo = window.__buildTreesGeoJsonFromCompact(merged);
    } else {
      state.treesGeo = { type: "FeatureCollection", features: [] };
    }
    window.__attackTreesGeoJson = state.treesGeo;
    pushTreesToMap(state.map);
    const treesEl = document.getElementById("attack-tree-count");
    if (treesEl) treesEl.textContent = merged.length.toLocaleString();
  }

  function setPlacingMode(flag) {
    state.placingJammer = Boolean(flag);
    const btn = document.getElementById("attack-place-jammer-btn");
    if (btn) {
      btn.classList.toggle("active", state.placingJammer);
      btn.textContent = state.placingJammer ? "Click Map to Place..." : "Place Jammer";
    }
    if (state.map && typeof state.map.getCanvas === "function") {
      state.map.getCanvas().style.cursor = state.placingJammer ? "crosshair" : "";
    }
  }

  function buildJammerPayload(ctrl, vegDepth, bldg) {
    const cppPropModel = ctrl.propModel === "3D_LOS" ? "FREE_SPACE" : ctrl.propModel;
    const applyBlockage = ctrl.propModel === "3D_LOS";
    const effGain = Number(ctrl.antennaGain_dBic || 0) - Number(state.aim.offBoresightLossDb || 0);
    return {
      jammers: [
        {
          id: "Jammer_1",
          isEnabled: true,
          startTime_s: 0.0,
          endTime_s: 36000.0,
          latDeg: state.jammer.lat,
          lonDeg: state.jammer.lon,
          altMsl: ctrl.baseHeightAGL_m,
          baseHeightAGL_m: ctrl.baseHeightAGL_m,
          freq_MHz: ctrl.freq_MHz,
          transmitPower_W: ctrl.transmitPower_W,
          antennaGain_dBic: effGain,
          waveform: ctrl.waveform,
          polarization: ctrl.polarization,
          propModel: cppPropModel,
          vegetationDepth_m: applyBlockage ? vegDepth : 0.0,
          isVegetationInLeaf: ctrl.isVegetationInLeaf,
          roofLoss_dB: applyBlockage ? bldg.roofLoss_dB : 0.0,
          numFloorsPenetrated: applyBlockage ? bldg.numFloorsPenetrated : 0,
          floorLoss_dB: applyBlockage ? bldg.floorLoss_dB : 0.0,
          exteriorWallLoss_dB: applyBlockage ? bldg.exteriorWallLoss_dB : 0.0,
          numInteriorWalls: applyBlockage ? bldg.numInteriorWalls : 0,
          interiorWallLoss_dB: applyBlockage ? bldg.interiorWallLoss_dB : 0.0,
        },
      ],
    };
  }

  function extractBldgBlockage(_ctrl) {
    const los = state.losResult;
    return {
      roofLoss_dB: los ? Number(los.roofLoss_dB || 0) : 0,
      numFloorsPenetrated: los ? Number(los.numFloorsPenetrated || 0) : 0,
      floorLoss_dB: los ? Number(los.floorLoss_dB || 0) : 0,
      exteriorWallLoss_dB: los ? Number(los.exteriorWallLoss_dB || 0) : 0,
      numInteriorWalls: los ? Number(los.numInteriorWalls || 0) : 0,
      interiorWallLoss_dB: los ? Number(los.interiorWallLoss_dB || 0) : 0,
    };
  }

  async function pushJammersAndThreat(ctrl) {
    const vegDepth = state.losResult ? Number(state.losResult.vegetationDepth_m || 0) : 0;
    const bldg = extractBldgBlockage(ctrl);
    await fetch("/api/jamming/jammers", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify(buildJammerPayload(ctrl, vegDepth, bldg)),
    });
    const trResp = await fetch("/api/jamming/threat-radius", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ nominalMobileHeightAGL_m: 50.0, nominalJammerElev_deg: 5.0 }),
    });
    if (trResp.ok) {
      const tr = await trResp.json();
      if (tr && Array.isArray(tr.radii) && tr.radii.length > 0) {
        state.threatRadiusM = Number(tr.radii[0].threatRadius_m || 0);
      }
    }
  }

  function setLinkBudgetSpinner(active) {
    const sp = document.getElementById("attack-link-budget-spinner");
    if (sp) sp.classList.toggle("active", Boolean(active));
  }

  async function evaluatePlacedJammer() {
    if (!state.active || !state.jammer) return;
    const { wps } = getSavedMission();
    const ctrl = readJammerControls();
    Object.assign(state.jammer, ctrl);

    state.targetWp = findClosestWaypoint(state.jammer.lat, state.jammer.lon, wps);
    ensureAttackMapLayers(state.map);
    updateCardUI(state.lastMeta);
    updateJammerReadoutUI();

    const mid = state.missionId || "ad_hoc";
    setLinkBudgetSpinner(true);
    updateSyncBarUI(true, 18, "Syncing 3D trees around Jammer...");

    try {
      const jtResp = await fetch("/api/attack/env/jammer-trees", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ missionId: mid, lat: state.jammer.lat, lon: state.jammer.lon, radiusM: 450 }),
      });
      if (jtResp.ok) {
        const jt = await jtResp.json();
        state.jammerTreesRaw = Array.isArray(jt.trees) ? jt.trees : [];
        rebuildMergedTreesGeo();
      }

      const tgt = getActiveTarget();
      if (!tgt) {
        await pushJammersAndThreat(ctrl);
        ensureAttackMapLayers(state.map);
        updateJammerReadoutUI();
        updateSyncBarUI(true, 100, "Jammer placed (no target waypoint)");
        state.hideBarTimer = setTimeout(() => updateSyncBarUI(false, 100, ""), 650);
        return;
      }

      updateSyncBarUI(true, 55, "Profiling 3D LOS canopy & buildings...");
      const losResp = await fetch("/api/attack/env/los-profile", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({
          missionId: mid,
          jammer: { lat: state.jammer.lat, lon: state.jammer.lon, baseHeightAGL_m: ctrl.baseHeightAGL_m },
          target: { lat: tgt.lat, lon: tgt.lon, altAGL_m: tgt.alt },
        }),
      });
      if (losResp.ok) {
        state.losResult = await losResp.json();
        state.lastLosTarget = { lat: tgt.lat, lon: tgt.lon, alt: tgt.alt };
        state.lastLosTs = performance.now();
      }

      updateSyncBarUI(true, 85, "Computing C++ JammingPropagation...");
      await pushJammersAndThreat(ctrl);

      const stepResp = await fetch("/api/jamming/step", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({
          vehicle: {
            missionTime_s: state.liveDronePose ? state.liveDronePose.elapsed : 1.0,
            latDeg: tgt.lat,
            lonDeg: tgt.lon,
            altMsl: tgt.alt,
            heightAGL_m: tgt.alt,
          },
        }),
      });
      if (stepResp.ok) state.cppResult = await stepResp.json();

      ensureAttackMapLayers(state.map);
      updateJammerReadoutUI();
      updateSyncBarUI(true, 100, "Jammer RF link ready (100%)");
      state.hideBarTimer = setTimeout(() => updateSyncBarUI(false, 100, ""), 700);
    } catch (err) {
      updateSyncBarUI(true, 100, `Jammer eval error: ${err.message || err}`, true);
    } finally {
      setLinkBudgetSpinner(false);
    }
  }

  async function onLiveDronePose(pose) {
    state.liveDronePose = pose;
    if (!state.active) return;

    if (state.map) {
      const losSrc = state.map.getSource(SRC_LOS);
      if (losSrc && typeof losSrc.setData === "function") losSrc.setData(buildLosGeoJson());
      const d2Src = state.map.getSource(SRC_DRONE_2D);
      if (d2Src && typeof d2Src.setData === "function") d2Src.setData(buildDrone2DGeoJson());
    }

    if (!state.jammer) return;
    syncJammer3D();
    const now = performance.now();
    const ctrl = readJammerControls();
    const mid = state.missionId || "ad_hoc";

    // Re-profile 3D LOS silently if drone moved >= 35 m since last profile
    const movedSinceLos = state.lastLosTarget
      ? distMeters2D(state.lastLosTarget.lat, state.lastLosTarget.lon, pose.lat, pose.lon)
      : Infinity;
    if (!state.losInFlight && movedSinceLos >= 35 && now - state.lastLosTs >= 1200) {
      state.losInFlight = true;
      state.lastLosTs = now;
      fetch("/api/attack/env/los-profile", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({
          missionId: mid,
          jammer: { lat: state.jammer.lat, lon: state.jammer.lon, baseHeightAGL_m: ctrl.baseHeightAGL_m },
          target: { lat: pose.lat, lon: pose.lon, altAGL_m: Math.max(0.5, pose.altAgl) },
        }),
      })
        .then((r) => (r.ok ? r.json() : null))
        .then(async (los) => {
          if (!los || !state.active || !state.jammer) return;
          state.losResult = los;
          state.lastLosTarget = { lat: pose.lat, lon: pose.lon, alt: pose.altAgl };
          const vegDepth = Number(los.vegetationDepth_m || 0);
          const bldg = extractBldgBlockage(ctrl);
          await fetch("/api/jamming/jammers", {
            method: "POST",
            headers: { "Content-Type": "application/json" },
            body: JSON.stringify(buildJammerPayload(ctrl, vegDepth, bldg)),
          });
        })
        .catch(() => {})
        .finally(() => {
          state.losInFlight = false;
        });
    }

    if (state.stepInFlight || now - state.lastStepTs < 180) return;
    state.stepInFlight = true;
    state.lastStepTs = now;
    try {
      if (ctrl.beamwidth_deg < 359) {
        const vegDepth = state.losResult ? Number(state.losResult.vegetationDepth_m || 0) : 0;
        const bldg = extractBldgBlockage(ctrl);
        await fetch("/api/jamming/jammers", {
          method: "POST",
          headers: { "Content-Type": "application/json" },
          body: JSON.stringify(buildJammerPayload(ctrl, vegDepth, bldg)),
        });
      }
      const resp = await fetch("/api/jamming/step", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({
          vehicle: {
            missionTime_s: Number(pose.elapsed || 0),
            latDeg: pose.lat,
            lonDeg: pose.lon,
            altMsl: Math.max(0.5, Number(pose.altAgl || 50.0)),
            heightAGL_m: Math.max(0.5, Number(pose.altAgl || 50.0)),
            rollDeg: Number(pose.roll || 0),
            pitchDeg: Number(pose.pitch || 0),
            yawDeg: Number(pose.yaw || 0),
          },
          gps: {
            vn: Number(pose.speed || 0) * Math.cos((Number(pose.yaw || 0) * Math.PI) / 180),
            ve: Number(pose.speed || 0) * Math.sin((Number(pose.yaw || 0) * Math.PI) / 180),
            vd: 0.0,
          },
        }),
      });
      if (resp.ok) {
        state.cppResult = await resp.json();
        updateJammerReadoutUI();
      }
    } catch (_) {
    } finally {
      state.stepInFlight = false;
    }
  }

  function computeOffBoresight(jammer, target, aim, beamwidthDeg) {
    if (!jammer || !target) return { deltaThetaDeg: 0, lossDb: 0, inBeam: true };
    if (beamwidthDeg >= 359) return { deltaThetaDeg: 0, lossDb: 0, inBeam: true };

    const cosLat = Math.max(0.1, Math.cos(jammer.lat * DEG_RAD));
    const dE = (target.lon - jammer.lon) * DEG_RAD * 6378137.0 * cosLat;
    const dN = (target.lat - jammer.lat) * DEG_RAD * 6378137.0;
    const dU = Number(target.alt || 50) - Number(jammer.baseHeightAGL_m || 2);
    const len = Math.hypot(dE, dN, dU);
    if (len < 0.1) return { deltaThetaDeg: 0, lossDb: 0, inBeam: true };

    const uE = dE / len;
    const uN = dN / len;
    const uU = dU / len;

    const azR = (Number(aim.azDeg) || 0) * DEG_RAD;
    const elR = (Number(aim.elDeg) || 0) * DEG_RAD;
    const bE = Math.cos(elR) * Math.sin(azR);
    const bN = Math.cos(elR) * Math.cos(azR);
    const bU = Math.sin(elR);

    const dot = Math.max(-1, Math.min(1, uE * bE + uN * bN + uU * bU));
    const deltaThetaDeg = Math.acos(dot) / DEG_RAD;
    const halfBW = Math.max(1, Number(beamwidthDeg || 35) * 0.5);
    const inBeam = deltaThetaDeg <= halfBW;

    let lossDb = 0;
    if (inBeam) {
      lossDb = 3.0 * Math.pow(deltaThetaDeg / halfBW, 2);
    } else {
      lossDb = Math.min(
        20.0,
        3.0 + 17.0 * (1.0 - Math.exp(-((deltaThetaDeg - halfBW) / Math.max(8, halfBW)) * 1.4))
      );
    }
    return { deltaThetaDeg, lossDb, inBeam };
  }

  function autoPointAimAtTarget() {
    const tgt = getActiveTarget();
    if (!state.jammer || !tgt) return;
    const ctrl = readJammerControls();
    const cosLat = Math.max(0.1, Math.cos(state.jammer.lat * DEG_RAD));
    const dE = (tgt.lon - state.jammer.lon) * DEG_RAD * 6378137.0 * cosLat;
    const dN = (tgt.lat - state.jammer.lat) * DEG_RAD * 6378137.0;
    const dU = Number(tgt.alt || 50) - Number(ctrl.baseHeightAGL_m || 2);
    const horiz = Math.hypot(dE, dN);
    let az = (Math.atan2(dE, dN) / DEG_RAD + 360) % 360;
    let el = horiz > 0.1 ? Math.atan2(dU, horiz) / DEG_RAD : 10;
    el = Math.max(-15, Math.min(85, el));
    state.aim.azDeg = az;
    state.aim.elDeg = el;
  }

  function updateAimHudUI() {
    const azEl = document.getElementById("atk-aim-az");
    const elEl = document.getElementById("atk-aim-el");
    const dtEl = document.getElementById("atk-aim-dtheta");
    const stEl = document.getElementById("atk-aim-status");
    if (azEl) azEl.textContent = `${Math.round(state.aim.azDeg)}°`;
    if (elEl) elEl.textContent = `${Math.round(state.aim.elDeg)}°`;
    if (dtEl) dtEl.textContent = `${state.aim.deltaThetaDeg.toFixed(1)}°`;
    if (stEl) {
      stEl.classList.toggle("in-beam", Boolean(state.aim.inBeam));
      stEl.classList.toggle("off-beam", !state.aim.inBeam);
      stEl.textContent = state.aim.inBeam
        ? (state.aim.enabled ? "IN BEAM · LIVE" : "IN BEAM")
        : "OFF BEAM";
    }
  }

  function syncJammer3D() {
    if (!window.__jammer3d) return;
    const active3D = Boolean(state.active && state.dim === "3d" && state.jammer);
    if (state.active && state.dim === "3d" && state.map) {
      window.__jammer3d.attach(state.map);
    }
    window.__jammer3d.setVisible(active3D);
    if (!state.jammer) {
      window.__jammer3d.update({ hasJammer: false });
      return;
    }
    const ctrl = readJammerControls();
    const tgt = getActiveTarget();
    const preset = JAMMER_PRESETS[state.presetId] || JAMMER_PRESETS.edm4s;
    const ob = computeOffBoresight({ ...state.jammer, baseHeightAGL_m: ctrl.baseHeightAGL_m }, tgt, state.aim, ctrl.beamwidth_deg);
    state.aim.deltaThetaDeg = ob.deltaThetaDeg;
    state.aim.offBoresightLossDb = ob.lossDb;
    state.aim.inBeam = ob.inBeam;
    updateAimHudUI();

    window.__jammer3d.update({
      hasJammer: true,
      lon: state.jammer.lon,
      lat: state.jammer.lat,
      heightAGL_m: ctrl.baseHeightAGL_m,
      azimuthDeg: state.aim.azDeg,
      elevationDeg: state.aim.elDeg,
      beamwidthDeg: ctrl.beamwidth_deg,
      modelType: preset.modelType || "edm4s",
      modelUrl: preset.modelUrl || "",
      target: tgt ? { lon: tgt.lon, lat: tgt.lat, alt: tgt.alt } : null,
      inBeam: ob.inBeam,
    });
  }

  function applyJammerPreset(presetId, opts = {}) {
    state.presetId = presetId || "custom";
    const preset = JAMMER_PRESETS[state.presetId];
    state.applyingPreset = true;
    try {
      const selPreset = document.getElementById("attack-jammer-preset");
      if (selPreset && selPreset.value !== state.presetId) {
        selPreset.value = state.presetId;
        selPreset.dispatchEvent(new Event("change", { bubbles: true }));
      }
      if (preset) {
        const setVal = (id, val) => {
          const el = document.getElementById(id);
          if (!el) return;
          el.value = String(val);
          if (el.tagName === "SELECT") el.dispatchEvent(new Event("change", { bubbles: true }));
        };
        setVal("attack-tx-power", preset.txPower_W);
        setVal("attack-ant-gain", preset.antennaGain_dBic);
        setVal("attack-beamwidth", preset.beamwidth_deg);
        setVal("attack-polarization", preset.polarization);
        setVal("attack-waveform", preset.waveform);
      }
    } finally {
      state.applyingPreset = false;
    }

    document.querySelectorAll(".atk-cat-card[data-jammer-preset]").forEach((card) => {
      card.classList.toggle("active", card.getAttribute("data-jammer-preset") === state.presetId);
    });
    const customBtn = document.getElementById("attack-cat-custom-btn");
    if (customBtn) customBtn.classList.toggle("active", state.presetId === "custom");

    syncJammer3D();
    if (!opts.skipEval && state.active && state.jammer) {
      if (state.evalDebounceTimer) clearTimeout(state.evalDebounceTimer);
      state.evalDebounceTimer = setTimeout(() => evaluatePlacedJammer(), 180);
    }
  }

  function setCatalogCollapsed(collapsed) {
    const panel = document.getElementById("attack-catalog-panel");
    const reopen = document.getElementById("attack-catalog-reopen");
    if (panel) panel.classList.toggle("collapsed", Boolean(collapsed));
    if (reopen) reopen.classList.toggle("visible", Boolean(collapsed));
  }

  function bindKeyboardAiming() {
    const ARROW_KEYS = ["ArrowLeft", "ArrowRight", "ArrowUp", "ArrowDown"];
    const syncKeyLights = () => {
      document.querySelectorAll(".atk-aim-key[data-aim-key]").forEach((el) => {
        el.classList.toggle("pressed", state.keysDown.has(el.getAttribute("data-aim-key")));
      });
    };

    const tickAim = (ts) => {
      if (!state.active || !state.jammer || !state.aim.enabled || state.keysDown.size === 0) {
        state.aimRaf = 0;
        state.lastAimTs = 0;
        return;
      }
      const dt = state.lastAimTs ? Math.min(0.05, (ts - state.lastAimTs) / 1000) : 0.016;
      state.lastAimTs = ts;

      const azSpeed = 48.0; // deg/s
      const elSpeed = 32.0; // deg/s
      if (state.keysDown.has("ArrowLeft")) state.aim.azDeg = (state.aim.azDeg - azSpeed * dt + 360) % 360;
      if (state.keysDown.has("ArrowRight")) state.aim.azDeg = (state.aim.azDeg + azSpeed * dt) % 360;
      if (state.keysDown.has("ArrowUp")) state.aim.elDeg = Math.min(85, state.aim.elDeg + elSpeed * dt);
      if (state.keysDown.has("ArrowDown")) state.aim.elDeg = Math.max(-15, state.aim.elDeg - elSpeed * dt);

      syncJammer3D();

      if (ts - state.lastAimPushTs >= 180 && !state.stepInFlight) {
        state.lastAimPushTs = ts;
        const ctrl = readJammerControls();
        const tgt = getActiveTarget();
        if (tgt) {
          state.stepInFlight = true;
          pushJammersAndThreat(ctrl)
            .then(() =>
              fetch("/api/jamming/step", {
                method: "POST",
                headers: { "Content-Type": "application/json" },
                body: JSON.stringify({
                  vehicle: {
                    missionTime_s: state.liveDronePose ? state.liveDronePose.elapsed : 1.0,
                    latDeg: tgt.lat,
                    lonDeg: tgt.lon,
                    altMsl: tgt.alt,
                    heightAGL_m: tgt.alt,
                  },
                }),
              })
            )
            .then((r) => (r && r.ok ? r.json() : null))
            .then((res) => {
              if (res) {
                state.cppResult = res;
                updateJammerReadoutUI();
              }
            })
            .catch(() => {})
            .finally(() => {
              state.stepInFlight = false;
            });
        }
      }

      state.aimRaf = requestAnimationFrame(tickAim);
    };

    window.addEventListener("keydown", (e) => {
      if (!state.active || !state.jammer || !state.aim.enabled) return;
      if (!ARROW_KEYS.includes(e.key)) return;
      const tag = e.target && e.target.tagName ? e.target.tagName.toUpperCase() : "";
      if (tag === "INPUT" || tag === "SELECT" || tag === "TEXTAREA") return;
      e.preventDefault();
      e.stopPropagation();
      if (!state.keysDown.has(e.key)) {
        state.keysDown.add(e.key);
        syncKeyLights();
      }
      if (!state.aimRaf) {
        state.lastAimTs = 0;
        state.aimRaf = requestAnimationFrame(tickAim);
      }
    }, true);

    window.addEventListener("keyup", (e) => {
      if (!ARROW_KEYS.includes(e.key)) return;
      if (state.keysDown.delete(e.key)) syncKeyLights();
    });
    window.addEventListener("blur", () => {
      state.keysDown.clear();
      syncKeyLights();
    });
  }

  function clearJammer() {
    setPlacingMode(false);
    document.body.classList.remove("attack-jammer-placed");
    state.jammer = null;
    state.targetWp = null;
    state.losResult = null;
    state.cppResult = null;
    state.threatRadiusM = 0;
    state.lastLosTarget = null;
    state.jammerTreesRaw = [];
    state.keysDown.clear();
    rebuildMergedTreesGeo();
    ensureAttackMapLayers(state.map);
    updateCardUI(state.lastMeta);
    updateJammerReadoutUI();
  }

  function pushTreesToMap(map) {
    if (!map || !state.active || state.dim !== "3d") return;
    const src = map.getSource("real-trees");
    if (src && typeof src.setData === "function") src.setData(state.treesGeo);
  }

  function loadSyncedTrees(missionId) {
    return (async () => {
      try {
        const resp = await fetch(`/api/attack/env/trees?missionId=${encodeURIComponent(missionId)}`);
        if (!resp.ok) return;
        const payload = await resp.json();
        state.missionTreesRaw = payload && Array.isArray(payload.trees) ? payload.trees : [];
        rebuildMergedTreesGeo();
        window.__missionSyncedTreesGeoJson = state.treesGeo;
        window.__missionSyncedMissionId = missionId;
        if (state.lastMeta && Array.isArray(state.lastMeta.syncBounds)) {
          window.__missionSyncedBounds = state.lastMeta.syncBounds;
        }
        if (window.__activeViewMode === "3d" && typeof window.__refreshRealTrees === "function") {
          window.__refreshRealTrees(0);
        }
      } catch (_) {}
    })();
  }

  function stopPolling() {
    if (state.pollTimer) {
      clearInterval(state.pollTimer);
      state.pollTimer = 0;
    }
  }

  async function triggerSync(force = false, opts = {}) {
    const showBar = opts.showBar !== false;
    stopPolling();
    const { wps, home } = getSavedMission();
    if (!wps || wps.length === 0) {
      state.missionId = "empty";
      state.lastMeta = null;
      state.missionTreesRaw = [];
      state.jammerTreesRaw = [];
      state.treesGeo = { type: "FeatureCollection", features: [] };
      window.__attackTreesGeoJson = state.treesGeo;
      window.__missionSyncedTreesGeoJson = null;
      window.__missionSyncedBounds = null;
      window.__missionSyncedMissionId = "";
      if (state.active && state.map && typeof state.map.setMaxBounds === "function") {
        state.map.setMaxBounds(null);
      }
      ensureAttackMapLayers(state.map);
      pushTreesToMap(state.map);
      updateCardUI(null);
      updateSyncBarUI(false, 0, "No saved mission route");
      return;
    }

    if (showBar) updateSyncBarUI(true, 4, "Downloading mission trees & environment...");
    try {
      const resp = await fetch("/api/attack/env/sync", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ waypoints: wps, home, force }),
      });
      if (!resp.ok) throw new Error(`HTTP ${resp.status}`);
      const meta = await resp.json();
      state.missionId = meta.missionId || "";
      state.lastMeta = meta;
      if (Array.isArray(meta.syncBounds)) window.__missionSyncedBounds = meta.syncBounds;
      updateCardUI(meta);
      if (state.active) {
        ensureAttackMapLayers(state.map);
        applyLockBoundsAndFocus(state.map, meta, false);
      }

      if (meta.state === "ready" && meta.progress >= 100) {
        if (showBar) {
          updateSyncBarUI(true, 100, "Environment ready (100%)");
          state.hideBarTimer = setTimeout(() => updateSyncBarUI(false, 100, "Environment ready (100%)"), 750);
        }
        await loadSyncedTrees(state.missionId);
        return;
      }

      if (showBar) updateSyncBarUI(true, meta.progress || 5, meta.stage || "Syncing environment...");
      state.pollTimer = setInterval(async () => {
        try {
          const stResp = await fetch(`/api/attack/env/status?missionId=${encodeURIComponent(state.missionId)}`);
          if (!stResp.ok) return;
          const st = await stResp.json();
          state.lastMeta = st;
          updateCardUI(st);
          if (showBar) updateSyncBarUI(true, st.progress || 0, st.stage || "Syncing environment...", st.state === "error");
          if (st.state === "ready" && st.progress >= 100) {
            stopPolling();
            await loadSyncedTrees(state.missionId);
            if (showBar) state.hideBarTimer = setTimeout(() => updateSyncBarUI(false, 100, "Environment ready (100%)"), 800);
          } else if (st.state === "error") {
            stopPolling();
          }
        } catch (_) {}
      }, 350);
    } catch (err) {
      if (showBar) updateSyncBarUI(true, 100, `Sync error: ${err.message || err}`, true);
    }
  }

  function setActiveTab(tab) {
    const next = tab === "rf" ? "rf" : tab === "telemetry" ? "telemetry" : "emitter";
    state.activeTab = next;
    document.querySelectorAll("[data-attack-tab]").forEach((btn) => {
      btn.classList.toggle("active", btn.getAttribute("data-attack-tab") === next);
    });
    ["emitter", "rf", "telemetry"].forEach((t) => {
      const pane = document.getElementById(`atk-pane-${t}`);
      if (pane) pane.classList.toggle("active", t === next);
    });
    if (next === "telemetry") {
      requestAnimationFrame(() => updateJammerReadoutUI());
    }
  }

  function setDimension(dim) {
    const next = dim === "2d" ? "2d" : "3d";
    state.dim = next;
    document.querySelectorAll("[data-attack-dim]").forEach((btn) => {
      btn.classList.toggle("active", btn.getAttribute("data-attack-dim") === next);
    });
    if (state.active && typeof window.__studioSwitchAttackStyle === "function") {
      window.__studioSwitchAttackStyle(next);
    }
  }

  function bindAttackSidebarResize() {
    const sb = document.getElementById("attack-sidebar");
    if (!sb) return;
    const STORAGE_KEY = "studio.attackSidebarSize";
    const EDGE = 8;

    try {
      const saved = JSON.parse(localStorage.getItem(STORAGE_KEY) || "null");
      if (saved && Number.isFinite(saved.w) && Number.isFinite(saved.h)) {
        const w = Math.max(280, Math.min(640, saved.w));
        const h = Math.max(260, Math.min((window.innerHeight || 800) - 94, saved.h));
        sb.style.width = `${w}px`;
        sb.style.height = `${h}px`;
      }
    } catch (_) {}

    const detectEdge = (e) => {
      const r = sb.getBoundingClientRect();
      const x = e.clientX;
      const y = e.clientY;
      if (x < r.left - 4 || x > r.right + 4 || y < r.top - 4 || y > r.bottom + 4) return "";
      const left = x - r.left <= EDGE;
      const top = y - r.top <= EDGE;
      const bottom = r.bottom - y <= EDGE;
      if (left && bottom) return "sw";
      if (left && top) return "nw";
      if (left) return "w";
      if (bottom) return "s";
      if (top) return "n";
      return "";
    };

    const cursorFor = (edge) => {
      if (edge === "w") return "ew-resize";
      if (edge === "n" || edge === "s") return "ns-resize";
      if (edge === "nw") return "nwse-resize";
      if (edge === "sw") return "nesw-resize";
      return "";
    };

    let drag = null;
    sb.addEventListener("pointermove", (e) => {
      if (drag) return;
      sb.style.cursor = cursorFor(detectEdge(e));
    });
    sb.addEventListener("pointerleave", () => {
      if (!drag) sb.style.cursor = "";
    });
    sb.addEventListener("pointerdown", (e) => {
      if (e.button !== 0) return;
      const edge = detectEdge(e);
      if (!edge) return;
      e.preventDefault();
      e.stopPropagation();
      const r = sb.getBoundingClientRect();
      drag = { edge, sx: e.clientX, sy: e.clientY, sw: r.width, sh: r.height };
      document.body.style.userSelect = "none";
      document.body.style.cursor = cursorFor(edge);
      if (sb.setPointerCapture) {
        try { sb.setPointerCapture(e.pointerId); } catch (_) {}
      }
    });
    window.addEventListener("pointermove", (e) => {
      if (!drag) return;
      const dx = e.clientX - drag.sx;
      const dy = e.clientY - drag.sy;
      const maxH = Math.max(300, (window.innerHeight || 800) - 94);
      let nw = drag.sw;
      let nh = drag.sh;
      if (drag.edge.includes("w")) nw = Math.max(280, Math.min(640, drag.sw - dx));
      if (drag.edge.includes("s")) nh = Math.max(260, Math.min(maxH, drag.sh + dy));
      if (drag.edge.includes("n")) nh = Math.max(260, Math.min(maxH, drag.sh - dy));
      sb.style.width = `${Math.round(nw)}px`;
      sb.style.height = `${Math.round(nh)}px`;
      if (state.activeTab === "telemetry") renderPropagationChart();
    });
    window.addEventListener("pointerup", () => {
      if (!drag) return;
      drag = null;
      document.body.style.userSelect = "";
      document.body.style.cursor = "";
      sb.style.cursor = "";
      const r = sb.getBoundingClientRect();
      try {
        localStorage.setItem(STORAGE_KEY, JSON.stringify({ w: Math.round(r.width), h: Math.round(r.height) }));
      } catch (_) {}
      if (state.activeTab === "telemetry") renderPropagationChart();
    });
  }

  function bindAttackCardsDrag() {
    const sb = document.getElementById("attack-sidebar");
    if (!sb) return;
    const cards = Array.from(sb.querySelectorAll(".atk-card[data-atk-card]"));
    if (!cards.length) return;

    let topFloatZ = 9996;
    let dockDropZone = document.getElementById("atk-dock-dropzone");
    if (!dockDropZone) {
      dockDropZone = document.createElement("div");
      dockDropZone.id = "atk-dock-dropzone";
      dockDropZone.innerHTML = "<span>Drop to Dock into Panel</span>";
      document.body.appendChild(dockDropZone);
    }

    function flipAnimate(siblings, mutateDom) {
      const firstRects = new Map();
      siblings.forEach((el) => firstRects.set(el, el.getBoundingClientRect()));
      mutateDom();
      siblings.forEach((el) => {
        const first = firstRects.get(el);
        if (!first) return;
        const last = el.getBoundingClientRect();
        const dy = first.top - last.top;
        const dx = first.left - last.left;
        if (Math.abs(dy) < 0.5 && Math.abs(dx) < 0.5) return;
        el.style.transition = "none";
        el.style.transform = `translate3d(${dx}px, ${dy}px, 0)`;
        el.getBoundingClientRect();
        el.style.transition = "transform 0.46s var(--ios-spring)";
        el.style.transform = "translate3d(0, 0, 0)";
        const clear = () => {
          el.style.transition = "";
          el.style.transform = "";
          el.removeEventListener("transitionend", clear);
        };
        el.addEventListener("transitionend", clear);
      });
    }

    function isInDockDropZone(clientX, clientY) {
      if (clientY < 64) return false;
      const sideRc = sb.getBoundingClientRect();
      if (sideRc && sideRc.width > 40) {
        return (
          clientX >= sideRc.left - 16 &&
          clientX <= sideRc.right + 16 &&
          clientY >= sideRc.top - 12 &&
          clientY <= sideRc.bottom + 12
        );
      }
      return clientX >= window.innerWidth - 360;
    }

    function setDockDropVisible(show) {
      if (show) {
        const rc = sb.getBoundingClientRect();
        if (rc && rc.width > 40) {
          dockDropZone.style.top = `${Math.round(rc.top)}px`;
          dockDropZone.style.left = `${Math.round(rc.left)}px`;
          dockDropZone.style.right = "auto";
          dockDropZone.style.width = `${Math.round(rc.width)}px`;
          dockDropZone.style.height = `${Math.round(rc.height)}px`;
        }
      }
      dockDropZone.classList.toggle("visible", !!show);
    }

    function clampDetachedCard(card, left, top) {
      const w = card.offsetWidth || 320;
      const maxL = Math.max(8, window.innerWidth - w - 8);
      const maxT = Math.max(66, window.innerHeight - 56);
      card.style.left = `${Math.max(8, Math.min(maxL, left))}px`;
      card.style.top = `${Math.max(66, Math.min(maxT, top))}px`;
    }

    cards.forEach((card) => {
      const homePane = card.parentElement;
      if (!homePane) return;
      const getDockedSiblings = () =>
        Array.from(homePane.querySelectorAll(":scope > .atk-card[data-atk-card]")).filter((c) => c !== card);

      card.addEventListener("pointerdown", () => {
        if (card.classList.contains("is-detached")) {
          topFloatZ += 1;
          card.style.zIndex = String(topFloatZ);
        }
      });

      function detectCardResizeEdge(clientX, clientY) {
        if (!card.classList.contains("is-detached")) return "";
        const rc = card.getBoundingClientRect();
        const pad = 9;
        const sbPad = card.scrollHeight > card.clientHeight + 2 ? 6 : 0;
        const onL = clientX - rc.left <= pad;
        const onR = rc.right - clientX > sbPad && rc.right - clientX <= sbPad + pad;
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
      }

      function cursorForEdge(edge) {
        if (edge === "l" || edge === "r") return "ew-resize";
        if (edge === "t" || edge === "b") return "ns-resize";
        if (edge === "tl" || edge === "br") return "nwse-resize";
        if (edge === "tr" || edge === "bl") return "nesw-resize";
        return "";
      }

      let rActive = false, rEdge = "", rPid = null, rX = 0, rY = 0, rL = 0, rT = 0, rW = 0, rH = 0;
      let rRaf = 0, rLastClientX = 0, rLastClientY = 0;

      const applyCardResize = () => {
        rRaf = 0;
        if (!rActive) return;
        const dx = rLastClientX - rX;
        const dy = rLastClientY - rY;
        const minW = 260, maxW = Math.round(window.innerWidth * 0.94);
        const minH = 140, maxH = Math.round(window.innerHeight - 88);

        let nl = rL, nt = rT, nw = rW, nh = rH;
        if (rEdge.includes("r")) {
          nw = Math.max(minW, Math.min(maxW, rW + dx));
        }
        if (rEdge.includes("l")) {
          const rawW = rW - dx;
          nw = Math.max(minW, Math.min(maxW, rawW));
          nl = Math.max(8, rL + (rW - nw));
        }
        if (rEdge.includes("b")) {
          nh = Math.max(minH, Math.min(maxH, rH + dy));
        }
        if (rEdge.includes("t")) {
          const rawH = rH - dy;
          nh = Math.max(minH, Math.min(maxH, rawH));
          const rawT = rT + (rH - nh);
          if (rawT < 66) {
            nh = Math.max(minH, rH + (rT - 66));
            nt = 66;
          } else {
            nt = rawT;
          }
        }

        if (rEdge.includes("l")) card.style.left = `${Math.round(nl)}px`;
        if (rEdge.includes("t")) card.style.top = `${Math.round(nt)}px`;
        if (rEdge.includes("l") || rEdge.includes("r")) card.style.width = `${Math.round(nw)}px`;
        if (rEdge.includes("t") || rEdge.includes("b")) card.style.height = `${Math.round(nh)}px`;
        if (card.classList.contains("atk-chart-card")) {
          renderPropagationChart();
        }
      };

      const onWinResizeMove = (e) => {
        if (!rActive || (rPid !== null && e.pointerId !== rPid)) return;
        rLastClientX = e.clientX;
        rLastClientY = e.clientY;
        if (!rRaf) rRaf = requestAnimationFrame(applyCardResize);
      };

      const onWinResizeEnd = (e) => {
        if (!rActive || (e && e.pointerId !== undefined && rPid !== null && e.pointerId !== rPid)) return;
        rActive = false;
        rEdge = "";
        rPid = null;
        if (rRaf) {
          cancelAnimationFrame(rRaf);
          rRaf = 0;
        }
        document.body.classList.remove("atk-card-interacting");
        window.removeEventListener("pointermove", onWinResizeMove);
        window.removeEventListener("pointerup", onWinResizeEnd);
        window.removeEventListener("pointercancel", onWinResizeEnd);
        window.removeEventListener("blur", onWinResizeEnd);
      };

      card.addEventListener("pointermove", (e) => {
        if (rActive || !card.classList.contains("is-detached")) {
          if (!rActive && card.style.cursor) card.style.cursor = "";
          return;
        }
        const edge = detectCardResizeEdge(e.clientX, e.clientY);
        card.style.cursor = cursorForEdge(edge);
      });

      card.addEventListener("pointerleave", () => {
        if (!rActive) card.style.cursor = "";
      });

      card.addEventListener("pointerdown", (e) => {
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
        document.body.classList.add("atk-card-interacting");
        window.addEventListener("pointermove", onWinResizeMove);
        window.addEventListener("pointerup", onWinResizeEnd);
        window.addEventListener("pointercancel", onWinResizeEnd);
        window.addEventListener("blur", onWinResizeEnd);
      });

      const head = card.querySelector(".atk-card-head");
      if (!head) return;
      let started = false, dragPid = null, startX = 0, startY = 0, offX = 0, offY = 0;
      let origRect = null, placeholder = null, wasDetached = false;
      let dragRaf = 0, lastDragX = 0, lastDragY = 0;

      function ensurePlaceholder(refRect, dropY) {
        if (!placeholder) {
          placeholder = document.createElement("div");
          placeholder.className = "atk-card-placeholder";
          placeholder.style.height = `${Math.min(240, Math.max(84, (refRect && refRect.height) || 140))}px`;
          const siblings = getDockedSiblings();
          let inserted = false;
          if (typeof dropY === "number") {
            for (const sib of siblings) {
              const r = sib.getBoundingClientRect();
              if (dropY < r.top + r.height * 0.5) {
                flipAnimate(siblings, () => homePane.insertBefore(placeholder, sib));
                inserted = true;
                break;
              }
            }
          }
          if (!inserted) {
            flipAnimate(siblings, () => homePane.appendChild(placeholder));
          }
        }
      }

      function removePlaceholder() {
        if (!placeholder) return;
        const ph = placeholder;
        placeholder = null;
        const siblings = getDockedSiblings();
        flipAnimate(siblings, () => {
          if (ph.parentNode) ph.remove();
        });
      }

      function startDrag(clientX, clientY) {
        if (card.__settleTimer) {
          clearTimeout(card.__settleTimer);
          card.__settleTimer = 0;
          card.classList.remove("atk-settling");
        }
        started = true;
        wasDetached = card.classList.contains("is-detached");
        origRect = card.getBoundingClientRect();
        offX = Math.min(startX - origRect.left, Math.max(40, origRect.width * 0.6));
        offY = startY - origRect.top;

        if (!wasDetached) {
          placeholder = document.createElement("div");
          placeholder.className = "atk-card-placeholder";
          placeholder.style.height = `${origRect.height}px`;
          homePane.insertBefore(placeholder, card);
          card.style.width = `${origRect.width}px`;
          card.style.boxSizing = "border-box";
          card.style.left = `${origRect.left}px`;
          card.style.top = `${origRect.top}px`;
          document.body.appendChild(card);
        } else {
          card.style.boxSizing = "border-box";
        }
        card.classList.add("atk-floating");
        topFloatZ += 1;
        card.style.zIndex = String(Math.max(10050, topFloatZ));
        moveDrag(clientX, clientY);
      }

      function moveDrag(clientX, clientY) {
        const curLeft = clientX - offX;
        const curTop = clientY - offY;
        card.style.left = `${curLeft}px`;
        card.style.top = `${Math.max(66, Math.min(window.innerHeight - 56, curTop))}px`;

        const inZone = isInDockDropZone(clientX, clientY);
        const paneActive = homePane.classList.contains("active");
        const siblings = getDockedSiblings();

        if (inZone) {
          if (paneActive && siblings.length > 0) {
            setDockDropVisible(false);
            ensurePlaceholder(origRect, clientY);
            const dragMidY = curTop + (card.offsetHeight || origRect.height) * 0.5;
            for (const sib of siblings) {
              const r = sib.getBoundingClientRect();
              const sibMidY = r.top + r.height * 0.5;
              const phIdx = Array.from(homePane.children).indexOf(placeholder);
              const sibIdx = Array.from(homePane.children).indexOf(sib);
              if (dragMidY < sibMidY && phIdx > sibIdx) {
                flipAnimate(siblings, () => homePane.insertBefore(placeholder, sib));
                break;
              } else if (dragMidY > sibMidY && phIdx < sibIdx) {
                flipAnimate(siblings, () => homePane.insertBefore(placeholder, sib.nextSibling));
                break;
              }
            }
          } else {
            removePlaceholder();
            setDockDropVisible(true);
          }
        } else {
          setDockDropVisible(false);
          removePlaceholder();
          if (!card.classList.contains("is-detached")) {
            card.classList.add("is-detached");
            if (card.classList.contains("atk-chart-card")) {
              const wideW = Math.min(460, Math.max(340, window.innerWidth - 160));
              const tallH = Math.min(310, window.innerHeight - 120);
              card.style.width = `${wideW}px`;
              card.style.height = `${tallH}px`;
              requestAnimationFrame(() => renderPropagationChart());
            }
          }
        }
      }

      const applyDragFrame = () => {
        dragRaf = 0;
        if (dragPid === null) return;
        if (!started) {
          if (Math.hypot(lastDragX - startX, lastDragY - startY) < 4) return;
          startDrag(lastDragX, lastDragY);
        } else {
          moveDrag(lastDragX, lastDragY);
        }
      };

      const onWinMove = (e) => {
        if (dragPid === null || e.pointerId !== dragPid) return;
        lastDragX = e.clientX;
        lastDragY = e.clientY;
        if (!dragRaf) dragRaf = requestAnimationFrame(applyDragFrame);
      };

      const onWinEnd = (e) => {
        if (dragPid === null || (e && e.pointerId !== undefined && e.pointerId !== dragPid)) return;
        dragPid = null;
        if (dragRaf) {
          cancelAnimationFrame(dragRaf);
          dragRaf = 0;
        }
        document.body.classList.remove("atk-card-interacting");
        window.removeEventListener("pointermove", onWinMove);
        window.removeEventListener("pointerup", onWinEnd);
        window.removeEventListener("pointercancel", onWinEnd);
        window.removeEventListener("blur", onWinEnd);
        setDockDropVisible(false);
        if (!started) return;
        started = false;

        const endX = e && typeof e.clientX === "number" ? e.clientX : lastDragX;
        const endY = e && typeof e.clientY === "number" ? e.clientY : lastDragY;
        const inZone = isInDockDropZone(endX, endY);
        if (inZone) {
          const sbRect = sb.getBoundingClientRect();
          const targetRect = placeholder
            ? placeholder.getBoundingClientRect()
            : (dockDropZone ? dockDropZone.getBoundingClientRect() : origRect);
          const targetW = placeholder
            ? targetRect.width
            : Math.max(240, (sbRect.width || 340) - 28);
          card.classList.add("atk-settling");
          card.style.left = `${placeholder ? targetRect.left : (sbRect.left + 14)}px`;
          card.style.top = `${placeholder ? targetRect.top : (sbRect.top + 96)}px`;
          card.style.width = `${targetW}px`;
          card.__settleTimer = setTimeout(() => {
            card.__settleTimer = 0;
            card.classList.remove("atk-floating", "atk-settling", "is-detached");
            card.style.width = "";
            card.style.height = "";
            card.style.left = "";
            card.style.top = "";
            card.style.boxSizing = "";
            card.style.zIndex = "";
            if (placeholder && placeholder.parentNode === homePane) {
              homePane.insertBefore(card, placeholder);
              placeholder.remove();
            } else {
              homePane.appendChild(card);
            }
            placeholder = null;
            if (card.classList.contains("atk-chart-card") && homePane.classList.contains("active")) {
              requestAnimationFrame(() => renderPropagationChart());
            }
          }, 470);
        } else {
          removePlaceholder();
          card.classList.add("is-detached", "atk-settling");
          if (card.classList.contains("atk-chart-card") && !card.style.height) {
            const wideW = Math.min(460, Math.max(340, window.innerWidth - 160));
            const tallH = Math.min(310, window.innerHeight - 120);
            card.style.width = `${wideW}px`;
            card.style.height = `${tallH}px`;
          }
          clampDetachedCard(card, parseFloat(card.style.left) || (endX - offX), parseFloat(card.style.top) || (endY - offY));
          card.__settleTimer = setTimeout(() => {
            card.__settleTimer = 0;
            card.classList.remove("atk-floating", "atk-settling");
            card.style.zIndex = String(topFloatZ);
            if (card.classList.contains("atk-chart-card")) {
              requestAnimationFrame(() => renderPropagationChart());
            }
          }, 470);
        }
      };

      head.addEventListener("pointerdown", (e) => {
        if (e.button !== 0) return;
        if (e.target && e.target.closest("button, input, select")) return;
        if (card.classList.contains("is-detached") && detectCardResizeEdge(e.clientX, e.clientY)) return;
        e.preventDefault();
        started = false;
        dragPid = e.pointerId;
        startX = lastDragX = e.clientX;
        startY = lastDragY = e.clientY;
        document.body.classList.add("atk-card-interacting");
        window.addEventListener("pointermove", onWinMove);
        window.addEventListener("pointerup", onWinEnd);
        window.addEventListener("pointercancel", onWinEnd);
        window.addEventListener("blur", onWinEnd);
      });
    });
  }

  function enhanceAttackSelects() {
    const selects = Array.from(document.querySelectorAll("#attack-sidebar select.atk-select"));
    if (!selects.length) return;

    let openEntry = null;

    function closeOpenMenu() {
      if (!openEntry) return;
      openEntry.trigger.classList.remove("open");
      openEntry.trigger.setAttribute("aria-expanded", "false");
      openEntry.menu.classList.remove("open");
      openEntry = null;
    }

    function positionMenu(trigger, menu) {
      const MENU_MAX_H = 152;
      const rc = trigger.getBoundingClientRect();
      const menuH = Math.min(MENU_MAX_H, menu.scrollHeight || MENU_MAX_H);
      const spaceBelow = window.innerHeight - rc.bottom - 12;
      const spaceAbove = rc.top - 72;
      const openUp = spaceBelow < 96 && spaceAbove > spaceBelow;
      menu.classList.toggle("open-up", openUp);
      menu.style.width = `${Math.round(rc.width)}px`;
      menu.style.left = `${Math.round(rc.left)}px`;
      if (openUp) {
        const h = Math.max(96, Math.min(MENU_MAX_H, spaceAbove - 6));
        menu.style.maxHeight = `${h}px`;
        menu.style.top = `${Math.round(Math.max(72, rc.top - Math.min(menuH, h) - 6))}px`;
      } else {
        menu.style.maxHeight = `${Math.max(96, Math.min(MENU_MAX_H, spaceBelow))}px`;
        menu.style.top = `${Math.round(rc.bottom + 6)}px`;
      }
    }

    selects.forEach((sel) => {
      if (sel.dataset.atkEnhanced === "1") return;
      sel.dataset.atkEnhanced = "1";
      sel.classList.add("atk-select-native-hidden");

      const trigger = document.createElement("button");
      trigger.type = "button";
      trigger.className = "atk-select-trigger";
      trigger.setAttribute("aria-haspopup", "listbox");
      trigger.setAttribute("aria-expanded", "false");

      const labelSpan = document.createElement("span");
      labelSpan.className = "atk-select-label";

      const chev = document.createElementNS("http://www.w3.org/2000/svg", "svg");
      chev.setAttribute("class", "atk-select-chev");
      chev.setAttribute("viewBox", "0 0 16 16");
      chev.setAttribute("fill", "none");
      chev.innerHTML = '<path d="M4 6l4 4 4-4" stroke="currentColor" stroke-width="1.8" stroke-linecap="round" stroke-linejoin="round"/>';

      trigger.appendChild(labelSpan);
      trigger.appendChild(chev);
      sel.parentNode.insertBefore(trigger, sel.nextSibling);

      const menu = document.createElement("div");
      menu.className = "atk-select-menu";
      menu.setAttribute("role", "listbox");
      document.body.appendChild(menu);

      function syncFromSelect() {
        const opts = Array.from(sel.options);
        const curOpt = opts[sel.selectedIndex] || opts[0];
        labelSpan.textContent = curOpt ? curOpt.textContent : "";
        menu.innerHTML = "";
        opts.forEach((opt, idx) => {
          const item = document.createElement("button");
          item.type = "button";
          item.className = "atk-select-option" + (idx === sel.selectedIndex ? " is-selected" : "");
          item.setAttribute("role", "option");
          item.setAttribute("aria-selected", idx === sel.selectedIndex ? "true" : "false");

          const txt = document.createElement("span");
          txt.textContent = opt.textContent;
          const chk = document.createElementNS("http://www.w3.org/2000/svg", "svg");
          chk.setAttribute("class", "atk-select-check");
          chk.setAttribute("viewBox", "0 0 16 16");
          chk.setAttribute("fill", "none");
          chk.innerHTML = '<path d="M3.5 8.5l3 3 6-6.5" stroke="currentColor" stroke-width="1.9" stroke-linecap="round" stroke-linejoin="round"/>';

          item.appendChild(txt);
          item.appendChild(chk);
          item.addEventListener("click", (e) => {
            e.stopPropagation();
            if (sel.selectedIndex !== idx) {
              sel.selectedIndex = idx;
              sel.dispatchEvent(new Event("change", { bubbles: true }));
            } else {
              syncFromSelect();
            }
            closeOpenMenu();
          });
          menu.appendChild(item);
        });
      }

      syncFromSelect();
      sel.addEventListener("change", syncFromSelect);

      trigger.addEventListener("click", (e) => {
        e.stopPropagation();
        const isSame = openEntry && openEntry.sel === sel;
        closeOpenMenu();
        if (isSame) return;
        syncFromSelect();
        positionMenu(trigger, menu);
        trigger.classList.add("open");
        trigger.setAttribute("aria-expanded", "true");
        menu.classList.add("open");
        openEntry = { sel, trigger, menu };
      });
    });

    document.addEventListener("pointerdown", (e) => {
      if (!openEntry) return;
      if (openEntry.trigger.contains(e.target) || openEntry.menu.contains(e.target)) return;
      closeOpenMenu();
    });
    document.addEventListener("keydown", (e) => {
      if (e.key === "Escape" && openEntry) closeOpenMenu();
    });
    window.addEventListener("resize", closeOpenMenu);
    const atkScroll = document.querySelector("#attack-sidebar .atk-scroll");
    if (atkScroll) atkScroll.addEventListener("scroll", closeOpenMenu, { passive: true });
  }

  window.__attackMode = {
    init(map) {
      state.map = map;
      bindAttackSidebarResize();
      bindAttackCardsDrag();
      enhanceAttackSelects();
      bindKeyboardAiming();

      document.querySelectorAll(".atk-cat-card[data-jammer-preset]").forEach((card) => {
        card.addEventListener("click", () => {
          const pid = card.getAttribute("data-jammer-preset");
          if (pid) applyJammerPreset(pid);
        });
      });
      const customCatBtn = document.getElementById("attack-cat-custom-btn");
      if (customCatBtn) {
        customCatBtn.addEventListener("click", () => applyJammerPreset("custom", { skipEval: true }));
      }
      const catCollapseBtn = document.getElementById("attack-catalog-collapse");
      if (catCollapseBtn) catCollapseBtn.addEventListener("click", () => setCatalogCollapsed(true));
      const catReopenBtn = document.getElementById("attack-catalog-reopen");
      if (catReopenBtn) catReopenBtn.addEventListener("click", () => setCatalogCollapsed(false));

      const presetSelect = document.getElementById("attack-jammer-preset");
      if (presetSelect) {
        presetSelect.addEventListener("change", () => {
          if (state.applyingPreset) return;
          applyJammerPreset(presetSelect.value || "custom");
        });
      }

      const liveAimBtn = document.getElementById("attack-live-aim-toggle");
      if (liveAimBtn) {
        liveAimBtn.addEventListener("click", () => {
          state.aim.enabled = !state.aim.enabled;
          liveAimBtn.classList.toggle("on", state.aim.enabled);
          liveAimBtn.setAttribute("aria-checked", state.aim.enabled ? "true" : "false");
          updateAimHudUI();
        });
      }

      applyJammerPreset("edm4s", { skipEval: true });
      document.querySelectorAll("[data-attack-tab]").forEach((btn) => {
        btn.addEventListener("click", () => setActiveTab(btn.getAttribute("data-attack-tab") || "emitter"));
      });
      document.querySelectorAll("[data-attack-dim]").forEach((btn) => {
        btn.addEventListener("click", () => setDimension(btn.getAttribute("data-attack-dim") || "3d"));
      });
      const resyncBtn = document.getElementById("attack-resync-btn");
      if (resyncBtn) resyncBtn.addEventListener("click", () => triggerSync(true));

      const placeBtn = document.getElementById("attack-place-jammer-btn");
      if (placeBtn) placeBtn.addEventListener("click", () => setPlacingMode(!state.placingJammer));

      const clearBtn = document.getElementById("attack-clear-jammer-btn");
      if (clearBtn) clearBtn.addEventListener("click", () => clearJammer());

      const inLeafBtn = document.getElementById("attack-in-leaf");
      if (inLeafBtn) {
        inLeafBtn.addEventListener("click", () => {
          const next = !inLeafBtn.classList.contains("on");
          inLeafBtn.classList.toggle("on", next);
          inLeafBtn.setAttribute("aria-checked", next ? "true" : "false");
          if (!state.active || !state.jammer) return;
          if (state.evalDebounceTimer) clearTimeout(state.evalDebounceTimer);
          state.evalDebounceTimer = setTimeout(() => evaluatePlacedJammer(), 280);
        });
      }

      [
        "attack-prop-model",
        "attack-waveform",
        "attack-polarization",
        "attack-freq-mhz",
        "attack-beamwidth",
        "attack-tx-power",
        "attack-ant-gain",
        "attack-jammer-height",
      ].forEach((id) => {
        const el = document.getElementById(id);
        if (!el) return;
        const evt = el.tagName === "INPUT" && el.type === "number" ? "input" : "change";
        el.addEventListener(evt, () => {
          if (state.applyingPreset) return;
          if (["attack-tx-power", "attack-ant-gain", "attack-beamwidth", "attack-polarization", "attack-waveform"].includes(id)) {
            if (state.presetId !== "custom") {
              applyJammerPreset("custom", { skipEval: true });
            }
          }
          syncJammer3D();
          if (!state.active || !state.jammer) return;
          if (state.evalDebounceTimer) clearTimeout(state.evalDebounceTimer);
          state.evalDebounceTimer = setTimeout(() => evaluatePlacedJammer(), 280);
        });
      });

      if (map && typeof map.on === "function") {
        map.on("click", (e) => {
          if (!state.active || !state.placingJammer || !e || !e.lngLat) return;
          const ctrl = readJammerControls();
          state.jammer = { lat: Number(e.lngLat.lat), lon: Number(e.lngLat.lng), ...ctrl };
          document.body.classList.add("attack-jammer-placed");
          autoPointAimAtTarget();
          setPlacingMode(false);
          evaluatePlacedJammer();
        });
      }

      window.addEventListener("studio:drone-pose", (e) => {
        if (e && e.detail) onLiveDronePose(e.detail);
      });
    },

    setActive(isActive, fromMode = "") {
      state.active = Boolean(isActive);
      if (!state.active) {
        setPlacingMode(false);
        state.keysDown.clear();
        if (window.__jammer3d) window.__jammer3d.setVisible(false);
        if (state.map && typeof state.map.setMaxBounds === "function") state.map.setMaxBounds(null);
        return;
      }
      document.querySelectorAll("[data-attack-dim]").forEach((btn) => {
        btn.classList.toggle("active", btn.getAttribute("data-attack-dim") === state.dim);
      });
      if (typeof window.__studioSwitchAttackStyle === "function") {
        window.__studioSwitchAttackStyle(state.dim, fromMode);
      }
      updateJammerReadoutUI();
      triggerSync(false, { showBar: true });
    },

    syncMissionEnvironment(force = false, opts = {}) {
      return triggerSync(force, opts);
    },

    setDimension,
    setActiveTab,
    triggerSync,

    onStyleLoaded(map, shouldFocus = false) {
      state.map = map;
      if (!state.active) return;
      ensureAttackMapLayers(map);
      if (state.dim === "3d") pushTreesToMap(map);
      applyLockBoundsAndFocus(map, state.lastMeta, Boolean(shouldFocus));
    },

    getState() {
      return {
        active: state.active,
        dim: state.dim,
        activeTab: state.activeTab,
        missionId: state.missionId,
        threatRadiusM: state.threatRadiusM,
        jammer: state.jammer,
        lastMeta: state.lastMeta,
      };
    },
  };
})();
