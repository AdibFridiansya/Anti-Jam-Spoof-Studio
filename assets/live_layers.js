/*
 * Live Wind Particles (Open-Meteo GFS) + Real-Time GNSS Satellites & Orbit Tracks (CelesTrak + SGP4)
 * Strictly GNSS ONLY (GPS, GLONASS, Galileo, BeiDou) — VRAM-safe Canvas 2D + lightweight MapLibre GeoJSON.
 */
(() => {
  const CONSTELLATION_COLORS = {
    GPS: "#22d3ee",
    GLONASS: "#34d399",
    Galileo: "#a78bfa",
    BeiDou: "#fbbf24",
  };

  const state = {
    map: null,
    isDark: true,
    isMissionMode: false,
    windEnabled: false,
    gnssEnabled: false,
    constellationFilter: "ALL", // ALL | GPS | GLONASS | Galileo | BeiDou
    trackMode: "arc",           // arc (±60m) | full (12h) | off
    footprintsEnabled: false,   // Toggleable satellite radiation coverage zones (outer elev>=mask + inner high-gain core)
    elevationMaskDeg: 10.0,
    droneLinks: {
      enabled: false,
      opacity: 0.78,
      droneLat: -7.2575,
      droneLon: 112.7521,
      selectedNorad: null,
      activeChannels: [],
    },
    selectedNorad: null,
    satRecords: [],             // { name, shortName, noradId, constellation, satrec }
    satMeta: null,
    windGrid: null,
    pointWind: null,
    lastTrackBuildMs: 0,
    lastWindFetchKey: "",
    windFetchTimer: null,
  };

  // --- DOM refs (injected by app.py) ---
  let windCanvas = null;
  let windCtx = null;
  let windW = 1, windH = 1, windDpr = 1;
  let windRafId = 0;
  let windLastFrame = 0;
  let windPausedForMove = false;
  let windResumeTimer = null;

  // =========================================================================
  // 1) LIVE WIND PARTICLE SYSTEM (Open-Meteo Global Vector Grid, Canvas 2D)
  // =========================================================================
  const WIND_PARTICLE_COUNT = 300;
  // Float64Array wajib agar presisi koordinat tetap akurat hingga zoom kota z=20 (Float32 membeku di z>=16!)
  const pLon = new Float64Array(WIND_PARTICLE_COUNT);
  const pLat = new Float64Array(WIND_PARTICLE_COUNT);
  const pAge = new Float32Array(WIND_PARTICLE_COUNT);
  const pMaxAge = new Float32Array(WIND_PARTICLE_COUNT);
  const pPrevX = new Float32Array(WIND_PARTICLE_COUNT);
  const pPrevY = new Float32Array(WIND_PARTICLE_COUNT);
  const pHasPrev = new Uint8Array(WIND_PARTICLE_COUNT);

  function sampleWindUV(lon, lat) {
    const g = state.windGrid;
    if (!g || !g.lats || !g.lons || !g.u) return null;

    const lats = g.lats; // [-60, -40, ..., 60]
    const lons = g.lons; // [-180, -160, ..., 160]
    const nLat = lats.length;
    const nLon = lons.length;

    const latClamped = Math.max(lats[0], Math.min(lats[nLat - 1], lat));
    let lonNorm = ((lon + 180) % 360 + 360) % 360 - 180; // [-180, 180)

    const latStep = lats[1] - lats[0];
    const lonStep = lons[1] - lons[0];

    const fRow = (latClamped - lats[0]) / latStep;
    const r0 = Math.min(nLat - 2, Math.max(0, Math.floor(fRow)));
    const r1 = r0 + 1;
    const ty = fRow - r0;

    const fCol = (lonNorm - lons[0]) / lonStep;
    const c0 = ((Math.floor(fCol) % nLon) + nLon) % nLon;
    const c1 = (c0 + 1) % nLon;
    const tx = fCol - Math.floor(fCol);

    const i00 = r0 * nLon + c0;
    const i10 = r0 * nLon + c1;
    const i01 = r1 * nLon + c0;
    const i11 = r1 * nLon + c1;

    const u0 = g.u[i00] * (1 - tx) + g.u[i10] * tx;
    const u1 = g.u[i01] * (1 - tx) + g.u[i11] * tx;
    const v0 = g.v[i00] * (1 - tx) + g.v[i10] * tx;
    const v1 = g.v[i01] * (1 - tx) + g.v[i11] * tx;

    const u = u0 * (1 - ty) + u1 * ty;
    const v = v0 * (1 - ty) + v1 * ty;
    const speed = Math.hypot(u, v);
    return { u, v, speed };
  }

  function isOnFrontHemisphere(lonDeg, latDeg, camCenter) {
    const DEG = Math.PI / 180;
    const lat1 = latDeg * DEG, lon1 = lonDeg * DEG;
    const lat2 = camCenter.lat * DEG, lon2 = camCenter.lng * DEG;
    const dot =
      Math.sin(lat1) * Math.sin(lat2) +
      Math.cos(lat1) * Math.cos(lat2) * Math.cos(lon1 - lon2);
    return dot > 0.14;
  }

  function respawnParticle(i, map) {
    const zoom = map.getZoom();
    if (zoom < 4.5) {
      // Spawn merata di hemisfer depan Bola Bumi yang menghadap kamera
      const c = map.getCenter();
      for (let tries = 0; tries < 8; tries++) {
        const dLon = (Math.random() - 0.5) * 160;
        const dLat = (Math.random() - 0.5) * 130;
        let lon = c.lng + dLon;
        lon = ((lon + 180) % 360 + 360) % 360 - 180;
        const lat = Math.max(-72, Math.min(72, c.lat + dLat));
        if (isOnFrontHemisphere(lon, lat, c)) {
          pLon[i] = lon;
          pLat[i] = lat;
          break;
        }
      }
    } else {
      // Spawn langsung dalam ruang layar (screen-space unproject) di bawah garis horizon agar aman di pitch tinggi (FPV/Chase 3D)
      const pitch = typeof map.getPitch === "function" ? map.getPitch() : 0;
      const minY = pitch > 55 ? windH * 0.34 : 0;
      const rx = Math.random() * windW;
      const ry = minY + Math.random() * Math.max(10, windH - minY);
      let ll = null;
      try {
        ll = map.unproject([rx, ry]);
      } catch (_e) {
        ll = null;
      }
      if (ll && Number.isFinite(ll.lng) && Number.isFinite(ll.lat) && Math.abs(ll.lat) <= 78) {
        pLon[i] = ll.lng;
        pLat[i] = ll.lat;
      } else {
        const b = map.getBounds();
        pLon[i] = b.getWest() + Math.random() * (b.getEast() - b.getWest());
        pLat[i] = Math.max(-75, b.getSouth()) + Math.random() * (Math.min(75, b.getNorth()) - Math.max(-75, b.getSouth()));
      }
    }
    pAge[i] = 0;
    pMaxAge[i] = 65 + Math.random() * 85;
    pHasPrev[i] = 0;
  }

  function clearWindCanvas() {
    if (!windCtx) return;
    windCtx.clearRect(0, 0, windW, windH);
    pHasPrev.fill(0);
  }

  function resizeWindCanvas() {
    if (!windCanvas || !windCtx) return;
    windDpr = Math.min(window.devicePixelRatio || 1, 1.25);
    const tr = state.map && state.map.transform;
    windW = Math.max(1, Math.round((tr && tr.width) || windCanvas.clientWidth || window.innerWidth));
    windH = Math.max(1, Math.round((tr && tr.height) || windCanvas.clientHeight || window.innerHeight));
    windCanvas.width = Math.floor(windW * windDpr);
    windCanvas.height = Math.floor(windH * windDpr);
    windCtx.setTransform(windDpr, 0, 0, windDpr, 0, 0);
    clearWindCanvas();
  }

  function stepWindAnimation(ts) {
    windRafId = requestAnimationFrame(stepWindAnimation);
    if (
      document.hidden ||
      state.isMissionMode ||
      !state.windEnabled ||
      !state.map ||
      !state.windGrid ||
      !windCtx ||
      windPausedForMove ||
      (window.__drone3dActiveFlight && state.map.getZoom() >= 12)
    ) {
      return;
    }
    // Batasi 30 FPS agar hemat CPU/GPU di laptop VRAM 500 MB
    if (ts - windLastFrame < 33) return;
    windLastFrame = ts;

    const map = state.map;
    // Pastikan backing buffer kanvas angin selalu 1:1 dengan viewport peta (anti-geser saat panel buka/resize!)
    const tr = map.transform;
    const liveW = Math.max(1, Math.round((tr && tr.width) || (windCanvas && windCanvas.clientWidth) || window.innerWidth));
    const liveH = Math.max(1, Math.round((tr && tr.height) || (windCanvas && windCanvas.clientHeight) || window.innerHeight));
    if (liveW !== windW || liveH !== windH) {
      resizeWindCanvas();
    }
    const zoom = map.getZoom();
    const camCenter = map.getCenter();
    const globeMode = zoom < 5.5;

    // Fade jejak angin perlahan (ekor halus & tenang seperti FireMap.live)
    windCtx.save();
    windCtx.globalCompositeOperation = "destination-out";
    windCtx.fillStyle = "rgba(0, 0, 0, 0.085)";
    windCtx.fillRect(0, 0, windW, windH);
    windCtx.restore();

    // Kecepatan visual tenang & konsisten di semua level zoom (dari Globe z=2 sampai jalan kota z=20)
    const degScale = (zoom >= 11 ? 0.14 : 0.085) / Math.pow(2, zoom);

    windCtx.lineCap = "round";
    windCtx.lineWidth = zoom < 5 ? 1.25 : zoom >= 14 ? 1.75 : 1.5;

    // Pada zoom kota (z>=10), gunakan data angin lokal pointWind jika tersedia agar arah & kecepatannya akurat lokal
    let localU = null, localV = null, localSpd = 0;
    if (zoom >= 10 && state.pointWind && Number.isFinite(state.pointWind.speed_ms) && Number.isFinite(state.pointWind.dir_deg)) {
      localSpd = state.pointWind.speed_ms;
      // Konvensi meteorologi: dir_deg = arah DARI mana angin bertiup -> aliran MENUJU dir_deg + 180
      const flowRad = ((state.pointWind.dir_deg + 180) * Math.PI) / 180;
      localU = localSpd * Math.sin(flowRad);
      localV = localSpd * Math.cos(flowRad);
    }

    for (let i = 0; i < WIND_PARTICLE_COUNT; i++) {
      pAge[i] += 1;
      if (pAge[i] > pMaxAge[i]) {
        respawnParticle(i, map);
        continue;
      }

      const lon = pLon[i];
      const lat = pLat[i];

      if (globeMode && !isOnFrontHemisphere(lon, lat, camCenter)) {
        respawnParticle(i, map);
        continue;
      }

      let vec;
      if (localU !== null) {
        vec = { u: localU, v: localV, speed: localSpd };
      } else {
        vec = sampleWindUV(lon, lat);
      }
      if (!vec || vec.speed < 0.02) {
        respawnParticle(i, map);
        continue;
      }

      const pt = map.project([lon, lat]);
      const sx = pt.x;
      const sy = pt.y;

      if (sx < -20 || sx > windW + 20 || sy < -20 || sy > windH + 20 || Number.isNaN(sx) || Number.isNaN(sy)) {
        respawnParticle(i, map);
        continue;
      }

      if (pHasPrev[i]) {
        const dx = sx - pPrevX[i];
        const dy = sy - pPrevY[i];
        const distSq = dx * dx + dy * dy;
        // Cegah garis melompat lintas antimeridian / tepi bola, tetap gambar angin pelan (1 m/s) dengan halus
        if (distSq > 0.004 && distSq < 3600) {
          const lifeFade = Math.sin((pAge[i] / pMaxAge[i]) * Math.PI);
          const spdNorm = Math.min(1, vec.speed / 14);
          const alpha = (0.34 + 0.52 * spdNorm) * lifeFade;
          if (state.isDark) {
            windCtx.strokeStyle =
              vec.speed > 10
                ? `rgba(125, 211, 252, ${alpha.toFixed(2)})`
                : `rgba(226, 238, 248, ${alpha.toFixed(2)})`;
          } else {
            windCtx.strokeStyle =
              vec.speed > 10
                ? `rgba(2, 132, 199, ${alpha.toFixed(2)})`
                : `rgba(30, 58, 95, ${(alpha * 0.85).toFixed(2)})`;
          }
          windCtx.beginPath();
          windCtx.moveTo(pPrevX[i], pPrevY[i]);
          windCtx.lineTo(sx, sy);
          windCtx.stroke();
        }
      }

      pPrevX[i] = sx;
      pPrevY[i] = sy;
      pHasPrev[i] = 1;

      // Pastikan angin pelan (~1 m/s) tetap tampak mengalir halus pada arah aslinya
      const visBoost = vec.speed < 3.0 ? 3.0 / Math.max(vec.speed, 0.2) : 1.0;
      const cosLat = Math.max(0.25, Math.cos((lat * Math.PI) / 180));
      let nextLon = lon + (vec.u * visBoost * degScale) / cosLat;
      let nextLat = lat + vec.v * visBoost * degScale;
      if (nextLon > 180) nextLon -= 360;
      if (nextLon < -180) nextLon += 360;
      if (nextLat > 78 || nextLat < -78) {
        respawnParticle(i, map);
      } else {
        pLon[i] = nextLon;
        pLat[i] = nextLat;
      }
    }
  }

  async function loadWindGrid() {
    try {
      const resp = await fetch("./api/wind/grid");
      if (!resp.ok) return;
      state.windGrid = await resp.json();
      if (state.map) {
        for (let i = 0; i < WIND_PARTICLE_COUNT; i++) {
          respawnParticle(i, state.map);
          pAge[i] = Math.random() * pMaxAge[i];
        }
      }
    } catch (err) {
      console.error("Gagal memuat wind grid:", err);
    }
  }

  function setWindLoading(loading) {
    const sp = document.getElementById("wind-loading-spinner");
    if (sp) sp.classList.toggle("active", Boolean(loading));
  }

  function schedulePointWindFetch(map) {
    if (!map) return;
    if (state.windFetchTimer) clearTimeout(state.windFetchTimer);
    state.windFetchTimer = setTimeout(async () => {
      const c = map.getCenter();
      const key = `${c.lat.toFixed(2)},${c.lng.toFixed(2)}`;
      if (key === state.lastWindFetchKey) return;
      state.lastWindFetchKey = key;
      setWindLoading(true);
      try {
        const resp = await fetch(`./api/wind/point?lat=${c.lat.toFixed(4)}&lon=${c.lng.toFixed(4)}`);
        if (!resp.ok) return;
        state.pointWind = await resp.json();
        updateLiveTelemetryPill();
      } catch (_) {
      } finally {
        setWindLoading(false);
      }
    }, 650);
  }

  // =========================================================================
  // 2) LIVE GNSS SATELLITES & ORBIT TRACKS (SGP4 via local satellite.min.js)
  // =========================================================================
  // FireMap.live-style realistic satellite icon: warm champagne-gold bus, glowing cyan core lens,
  // dark-navy solar panel wings with crisp cell grids, & front silver antenna tip (rotates along orbit heading!)
  function createSatelliteIconImage(colorHex) {
    const size = 64;
    const c = document.createElement("canvas");
    c.width = size;
    c.height = size;
    const ctx = c.getContext("2d");
    const cx = size / 2;
    const cy = size / 2;

    // Soft ambient space glow
    const glow = ctx.createRadialGradient(cx, cy, 4, cx, cy, 26);
    glow.addColorStop(0, "rgba(226, 212, 175, 0.34)");
    glow.addColorStop(0.55, "rgba(56, 189, 248, 0.14)");
    glow.addColorStop(1, "rgba(0, 0, 0, 0)");
    ctx.fillStyle = glow;
    ctx.beginPath();
    ctx.arc(cx, cy, 26, 0, Math.PI * 2);
    ctx.fill();

    ctx.save();
    ctx.translate(cx, cy);

    const drawRoundedRect = (x, y, w, h, r) => {
      ctx.beginPath();
      ctx.moveTo(x + r, y);
      ctx.lineTo(x + w - r, y);
      ctx.quadraticCurveTo(x + w, y, x + w, y + r);
      ctx.lineTo(x + w, y + h - r);
      ctx.quadraticCurveTo(x + w, y + h, x + w - r, y + h);
      ctx.lineTo(x + r, y + h);
      ctx.quadraticCurveTo(x, y + h, x, y + h - r);
      ctx.lineTo(x, y + r);
      ctx.quadraticCurveTo(x, y, x + r, y);
      ctx.closePath();
    };

    // Connecting struts between bus and solar panels
    ctx.fillStyle = "#94a3b8";
    ctx.fillRect(-10, -1.5, 20, 3);

    // Front silver antenna / sensor mast pointing forward (top = -Y = heading)
    ctx.strokeStyle = "#cbd5e1";
    ctx.lineWidth = 2.0;
    ctx.beginPath();
    ctx.moveTo(0, -10.5);
    ctx.lineTo(0, -17.5);
    ctx.stroke();
    ctx.fillStyle = "#f8fafc";
    ctx.beginPath();
    ctx.arc(0, -18.5, 2.2, 0, Math.PI * 2);
    ctx.fill();

    // Left & Right Solar Panel Wings (deep navy-blue cells with metallic frame)
    const panelSpecs = [
      { x: -24, y: -9, w: 14.5, h: 18 },
      { x: 9.5, y: -9, w: 14.5, h: 18 }
    ];
    for (const p of panelSpecs) {
      const pg = ctx.createLinearGradient(p.x, p.y, p.x, p.y + p.h);
      pg.addColorStop(0, "#2a57a3");
      pg.addColorStop(0.5, "#1e4082");
      pg.addColorStop(1, "#162d5e");
      drawRoundedRect(p.x, p.y, p.w, p.h, 2.5);
      ctx.fillStyle = pg;
      ctx.fill();
      ctx.strokeStyle = "#0f172a";
      ctx.lineWidth = 1.6;
      ctx.stroke();

      // Subtle solar cell grid lines
      ctx.strokeStyle = "rgba(147, 197, 253, 0.34)";
      ctx.lineWidth = 0.85;
      ctx.beginPath();
      for (let gx = 1; gx <= 2; gx++) {
        const xx = p.x + (p.w * gx) / 3;
        ctx.moveTo(xx, p.y + 1.2);
        ctx.lineTo(xx, p.y + p.h - 1.2);
      }
      for (let gy = 1; gy <= 3; gy++) {
        const yy = p.y + (p.h * gy) / 4;
        ctx.moveTo(p.x + 1.2, yy);
        ctx.lineTo(p.x + p.w - 1.2, yy);
      }
      ctx.stroke();
    }

    // Central Champagne-Gold Foil Satellite Bus (exact FireMap.live aesthetic)
    const busG = ctx.createLinearGradient(-7.5, -11, 7.5, 11);
    busG.addColorStop(0, "#e5d1a3");
    busG.addColorStop(0.5, "#cdb27a");
    busG.addColorStop(1, "#a68a52");
    drawRoundedRect(-7.5, -11, 15, 22, 2.2);
    ctx.fillStyle = busG;
    ctx.fill();
    ctx.strokeStyle = "#3f321b";
    ctx.lineWidth = 1.4;
    ctx.stroke();

    // Central glowing cyan/teal optical core bezel
    ctx.beginPath();
    ctx.arc(0, 0, 5.2, 0, Math.PI * 2);
    ctx.fillStyle = "#1e293b";
    ctx.fill();

    const coreG = ctx.createRadialGradient(-0.8, -0.8, 0.5, 0, 0, 4.0);
    coreG.addColorStop(0, "#a7f3d0");
    coreG.addColorStop(0.55, colorHex || "#2dd4bf");
    coreG.addColorStop(1, "#0f766e");
    ctx.beginPath();
    ctx.arc(0, 0, 3.8, 0, Math.PI * 2);
    ctx.fillStyle = coreG;
    ctx.fill();

    ctx.restore();
    return ctx.getImageData(0, 0, size, size);
  }

  function makeShortSatLabel(name, constellation) {
    const prnMatch = name.match(/\((PRN\s*\d+|C\d+|E\d+|R\d+|\d+)\)/i);
    if (prnMatch) {
      const code = prnMatch[1].replace(/\s+/g, "");
      if (constellation === "GPS") return code.toUpperCase();
      if (constellation === "BeiDou") return `BDS-${code}`;
      if (constellation === "GLONASS") return `GLO-${code}`;
    }
    if (constellation === "Galileo") {
      const m = name.match(/GSAT(\d+)/i);
      if (m) return `GAL-${m[1]}`;
    }
    return name.slice(0, 12);
  }

  const OMEGA_EARTH_RAD_S = 7.2921159e-5;

  function propagateSatPoint(satrec, date, gmstOpt) {
    const pv = satellite.propagate(satrec, date);
    if (!pv || !pv.position || !pv.velocity) return null;
    const gmst = Number.isFinite(gmstOpt) ? gmstOpt : satellite.gstime(date);
    const ecf = satellite.eciToEcf(pv.position, gmst);
    if (!ecf || !Number.isFinite(ecf.x) || !Number.isFinite(ecf.y) || !Number.isFinite(ecf.z)) {
      return null;
    }
    const gd = satellite.eciToGeodetic(pv.position, gmst);
    const lon = satellite.degreesLong(gd.longitude);
    const lat = satellite.degreesLat(gd.latitude);
    const altKm = gd.height;
    if (!Number.isFinite(lon) || !Number.isFinite(lat) || !Number.isFinite(altKm)) {
      return null;
    }
    const velKmS = Math.hypot(pv.velocity.x, pv.velocity.y, pv.velocity.z);

    // Exact analytical orbital ground-track heading from ECI velocity (zero 2nd SGP4 propagation!)
    const cg = Math.cos(gmst), sg = Math.sin(gmst);
    const vxRot = cg * pv.velocity.x + sg * pv.velocity.y;
    const vyRot = -sg * pv.velocity.x + cg * pv.velocity.y;
    const veX = vxRot + OMEGA_EARTH_RAD_S * ecf.y;
    const veY = vyRot - OMEGA_EARTH_RAD_S * ecf.x;
    const veZ = pv.velocity.z;
    const sLat = Math.sin(gd.latitude), cLat = Math.cos(gd.latitude);
    const sLon = Math.sin(gd.longitude), cLon = Math.cos(gd.longitude);
    const vE = -sLon * veX + cLon * veY;
    const vN = -sLat * cLon * veX - sLat * sLon * veY + cLat * veZ;
    const headingDeg = ((Math.atan2(vE, vN) * 180) / Math.PI + 360) % 360;

    return { lon, lat, altKm, velKmS, headingDeg, eciPos: pv.position, ecf, gmst };
  }

  function computeLookAngles(eciPos, gmst, obsLatDeg, obsLonDeg) {
    const obsGd = {
      longitude: satellite.degreesToRadians(obsLonDeg),
      latitude: satellite.degreesToRadians(obsLatDeg),
      height: 0.02,
    };
    const ecf = satellite.eciToEcf(eciPos, gmst);
    const look = satellite.ecfToLookAngles(obsGd, ecf);
    return {
      azDeg: (look.azimuth * 180) / Math.PI,
      elDeg: (look.elevation * 180) / Math.PI,
      rangeKm: look.rangeSat,
    };
  }

  function splitAntimeridian(coords) {
    if (coords.length < 2) return [];
    const segments = [];
    let current = [coords[0]];
    for (let i = 1; i < coords.length; i++) {
      const prev = coords[i - 1];
      const curr = coords[i];
      if (Math.abs(curr[0] - prev[0]) > 180) {
        if (current.length >= 2) segments.push(current);
        current = [curr];
      } else {
        current.push(curr);
      }
    }
    if (current.length >= 2) segments.push(current);
    return segments;
  }

  function buildTrackSpanSegments(satrec, nowMs, startMin, endMin, stepMin) {
    const pts = [];
    for (let m = startMin; m <= endMin + 1e-6; m += stepMin) {
      const clamped = Math.min(endMin, m);
      const d = new Date(nowMs + clamped * 60000);
      const res = propagateSatPoint(satrec, d);
      if (res) pts.push([res.lon, res.lat]);
    }
    return splitAntimeridian(pts);
  }

  // Geodesic filled radiation footprint polygon on Earth surface where satellite elevation >= maskDeg
  // Unwraps longitudes smoothly across +-180 so MapLibre Globe renders seamless filled coverage cones!
  function buildFootprintRing(subLatDeg, subLonDeg, altKm, elevDeg) {
    const R_E_KM = 6378.137;
    const DEG = Math.PI / 180;
    const RAD = 180 / Math.PI;
    const maskRad = Math.max(0, Number(elevDeg) || 10.0) * DEG;
    const rSat = Math.max(R_E_KM + 100, R_E_KM + (Number(altKm) || 20200));
    const cosArg = Math.max(-1, Math.min(1, (R_E_KM / rSat) * Math.cos(maskRad)));
    const psi = Math.max(0.02, Math.acos(cosArg) - maskRad);

    const lat1 = subLatDeg * DEG;
    const lon1 = subLonDeg * DEG;
    const sinLat1 = Math.sin(lat1);
    const cosLat1 = Math.cos(lat1);
    const sinPsi = Math.sin(psi);
    const cosPsi = Math.cos(psi);

    const ring = [];
    const N = 72;
    let prevLon = null;
    for (let k = 0; k <= N; k++) {
      const brg = (k / N) * Math.PI * 2;
      const sinLat2 = Math.max(-1, Math.min(1, sinLat1 * cosPsi + cosLat1 * sinPsi * Math.cos(brg)));
      const lat2 = Math.asin(sinLat2);
      const lon2 =
        lon1 + Math.atan2(Math.sin(brg) * sinPsi * cosLat1, cosPsi - sinLat1 * sinLat2);
      let lonDeg = lon2 * RAD;
      lonDeg = ((((lonDeg + 180) % 360) + 360) % 360) - 180;
      if (prevLon !== null) {
        while (lonDeg - prevLon > 180) lonDeg -= 360;
        while (lonDeg - prevLon < -180) lonDeg += 360;
      }
      prevLon = lonDeg;
      ring.push([lonDeg, Math.max(-85, Math.min(85, lat2 * RAD))]);
    }
    // Close ring cleanly
    if (ring.length > 2) ring[ring.length - 1] = [ring[0][0], ring[0][1]];
    return ring;
  }

  // Animated geodesic great-circle sine-wave path directly from Drone (progress=0) -> Satellite icon (progress=1)
  // Uses zoom-normalized uniform amplitude (~6.5 px) & uniform wavelength (~38 px) so near & far satellites match 1:1!
  function buildGeodesicWaveSegments(lat1Deg, lon1Deg, lat2Deg, lon2Deg, zoom, phaseRad) {
    const DEG = Math.PI / 180;
    const RAD = 180 / Math.PI;
    const f1 = lat1Deg * DEG, l1 = lon1Deg * DEG;
    const f2 = lat2Deg * DEG, l2 = lon2Deg * DEG;
    const x1 = Math.cos(f1) * Math.cos(l1), y1 = Math.cos(f1) * Math.sin(l1), z1 = Math.sin(f1);
    const x2 = Math.cos(f2) * Math.cos(l2), y2 = Math.cos(f2) * Math.sin(l2), z2 = Math.sin(f2);
    const dot = Math.max(-1, Math.min(1, x1 * x2 + y1 * y2 + z1 * z2));
    const omega = Math.acos(dot);
    if (!Number.isFinite(omega) || omega < 1e-4) return [];

    // Orthogonal axis perpendicular to the great-circle plane for smooth traveling sine ripple
    let nx = y1 * z2 - z1 * y2;
    let ny = z1 * x2 - x1 * z2;
    let nz = x1 * y2 - y1 * x2;
    const nLen = Math.hypot(nx, ny, nz) || 1;
    nx /= nLen; ny /= nLen; nz /= nLen;

    const sinO = Math.sin(omega);
    const arcDeg = omega * RAD;
    const degPerPx = 360.0 / (512.0 * Math.pow(2, Math.max(1.5, Number(zoom) || 4.0)));
    // Identical screen-space amplitude (~6.5 px) & wavelength (~38 px) for every satellite!
    const ampDeg = Math.min(arcDeg * 0.14, Math.min(0.42, Math.max(0.0015, degPerPx * 6.5)));
    const waveLenDeg = Math.max(0.012, degPerPx * 38.0);
    const cycles = Math.max(1.5, Math.min(24.0, arcDeg / waveLenDeg));
    const N = Math.max(36, Math.min(120, Math.ceil(cycles * 9)));
    const ampRad = ampDeg * DEG;
    const ph = phaseRad || 0;

    const pts = [];
    for (let k = 0; k <= N; k++) {
      const t = k / N; // 0 = Drone, 1 = Satellite
      const a = Math.sin((1 - t) * omega) / sinO;
      const b = Math.sin(t * omega) / sinO;
      let px = a * x1 + b * x2;
      let py = a * y1 + b * y2;
      let pz = a * z1 + b * z2;
      // Uniform constant amplitude along the entire wave (only 4% endpoint taper at drone & satellite)
      const env = Math.min(1.0, t / 0.04) * Math.min(1.0, (1.0 - t) / 0.04);
      const wOff = Math.sin(t * cycles * Math.PI * 2 + ph) * ampRad * env;
      px += nx * wOff;
      py += ny * wOff;
      pz += nz * wOff;
      const pLen = Math.hypot(px, py, pz) || 1;
      px /= pLen; py /= pLen; pz /= pLen;
      const lat = Math.asin(Math.max(-1, Math.min(1, pz))) * RAD;
      const lon = Math.atan2(py, px) * RAD;
      pts.push([lon, Math.max(-85, Math.min(85, lat))]);
    }
    return splitAntimeridian(pts);
  }

  let lastSatPosCache = new Map();
  let droneWaveRafId = 0;
  let droneWaveLastMs = 0;

  function updateDroneSignalLinksLayer(map, satPosMap, phaseRad) {
    if (!map) return;
    if (satPosMap && satPosMap.size > 0) lastSatPosCache = satPosMap;
    const src = map.getSource("gnss-drone-links");
    if (!src) return;
    const dl = state.droneLinks;
    if (state.isMissionMode || !dl.enabled || !dl.activeChannels.length) {
      src.setData({ type: "FeatureCollection", features: [] });
      return;
    }

    const posSource = satPosMap && satPosMap.size > 0 ? satPosMap : lastSatPosCache;
    if (!posSource || posSource.size === 0) return;

    const features = [];
    const ph = Number.isFinite(phaseRad) ? phaseRad : performance.now() * 0.0055;
    let selConst = null;
    if (dl.selectedNorad) {
      const sc = dl.activeChannels.find((c) => c.noradId === dl.selectedNorad);
      if (sc) selConst = sc.const;
    }

    const curZoom = typeof map.getZoom === "function" ? map.getZoom() : 4.0;
    for (let i = 0; i < dl.activeChannels.length; i++) {
      const ch = dl.activeChannels[i];
      const sp = posSource.get(ch.noradId);
      if (!sp) continue;
      const isSel = dl.selectedNorad === ch.noradId;
      const isDim = Boolean(selConst && ch.const !== selConst);
      const segs = buildGeodesicWaveSegments(
        dl.droneLat,
        dl.droneLon,
        sp.lat,
        sp.lon,
        curZoom,
        ph + i * 0.65
      );
      for (let sIdx = 0; sIdx < segs.length; sIdx++) {
        // Emit individual LineStrings so MapLibre lineMetrics:true + line-gradient works cleanly!
        features.push({
          type: "Feature",
          properties: {
            noradId: ch.noradId,
            constellation: ch.const,
            selected: isSel,
            dimmed: isDim,
          },
          geometry: {
            type: "LineString",
            coordinates: segs[sIdx],
          },
        });
      }
    }
    src.setData({ type: "FeatureCollection", features });
  }

  function stepDroneWaveAnimation(ts) {
    droneWaveRafId = requestAnimationFrame(stepDroneWaveAnimation);
    const map = state.map;
    if (
      document.hidden ||
      !map ||
      state.isMissionMode ||
      !state.gnssEnabled ||
      !state.droneLinks.enabled ||
      !state.droneLinks.activeChannels.length ||
      lastSatPosCache.size === 0 ||
      map.getZoom() >= 10.6
    ) {
      return;
    }
    // ~16 FPS smooth traveling white sine wave on Globe/Regional view (55%+ less GeoJSON worker churn!)
    if (ts - droneWaveLastMs < 62) return;
    droneWaveLastMs = ts;
    updateDroneSignalLinksLayer(map, lastSatPosCache, ts * 0.0055);
  }

  function syncDroneLinksOpacity(_map) {}

  let lastEcefSnap = null;
  let lastEcefSnapMs = 0;

  function getSatelliteEcefSnapshot() {
    if (!state.satRecords.length || typeof satellite === "undefined") {
      return { timestampMs: Date.now(), constellationFilter: state.constellationFilter, satellites: [] };
    }
    const nowPerf = performance.now();
    if (lastEcefSnap && nowPerf - lastEcefSnapMs < 550 && lastEcefSnap.constellationFilter === state.constellationFilter) {
      return lastEcefSnap;
    }
    const now = new Date();
    const gmst = satellite.gstime(now);
    const out = [];
    for (let i = 0; i < state.satRecords.length; i++) {
      const s = state.satRecords[i];
      const pv = satellite.propagate(s.satrec, now);
      if (!pv || !pv.position) continue;
      const ecf = satellite.eciToEcf(pv.position, gmst);
      if (!ecf || !Number.isFinite(ecf.x) || !Number.isFinite(ecf.y) || !Number.isFinite(ecf.z)) continue;
      const gd = satellite.eciToGeodetic(pv.position, gmst);
      out.push({
        noradId: s.noradId,
        name: s.name,
        shortName: s.shortName,
        constellation: s.constellation,
        lat: satellite.degreesLat(gd.latitude),
        lon: satellite.degreesLong(gd.longitude),
        altKm: gd.height,
        ecef: [ecf.x * 1000.0, ecf.y * 1000.0, ecf.z * 1000.0],
      });
    }
    lastEcefSnap = {
      timestampMs: now.getTime(),
      constellationFilter: state.constellationFilter,
      satellites: out,
    };
    lastEcefSnapMs = nowPerf;
    return lastEcefSnap;
  }

  function getFilteredSatRecords() {
    if (state.constellationFilter === "ALL") return state.satRecords;
    return state.satRecords.filter((s) => s.constellation === state.constellationFilter);
  }

  let _satCustomImg = null;
  let _satCustomImgPromise = null;
  function ensureCustomSatImage() {
    if (_satCustomImg) return Promise.resolve(_satCustomImg);
    if (_satCustomImgPromise) return _satCustomImgPromise;
    _satCustomImgPromise = new Promise((resolve) => {
      const img = new Image();
      img.onload = () => {
        _satCustomImg = img;
        resolve(img);
      };
      img.onerror = () => resolve(null);
      img.src = "./assets/satellite_icon.png?v=2";
    });
    return _satCustomImgPromise;
  }
  ensureCustomSatImage();

  function attachGnssLayersToMap(map) {
    if (!map) return;

    // 1) Daftarkan icon satelit GNSS custom (satellite_icon.png transparan dengan lampu oranye bercahaya)
    for (const [constName, colorHex] of Object.entries(CONSTELLATION_COLORS)) {
      const iconId = `sat-icon-${constName}`;
      if (!map.hasImage(iconId)) {
        map.addImage(iconId, _satCustomImg || createSatelliteIconImage(colorHex), { pixelRatio: 2 });
      }
    }
    if (!_satCustomImg) {
      ensureCustomSatImage().then((img) => {
        if (!img || !state.map) return;
        for (const constName of Object.keys(CONSTELLATION_COLORS)) {
          const iconId = `sat-icon-${constName}`;
          if (state.map.hasImage(iconId)) {
            state.map.removeImage(iconId);
          }
          state.map.addImage(iconId, img, { pixelRatio: 2 });
        }
        state.map.triggerRepaint();
      });
    }

    // 1B) Source & layers pola radiasi / jangkauan pancaran satelit (filled 2-contour radiation zones!)
    if (!map.getSource("gnss-footprints")) {
      map.addSource("gnss-footprints", {
        type: "geojson",
        data: { type: "FeatureCollection", features: [] },
      });
    }
    if (!map.getLayer("gnss-footprints-fill")) {
      map.addLayer({
        id: "gnss-footprints-fill",
        type: "fill",
        source: "gnss-footprints",
        filter: ["==", ["get", "zone"], "outer"],
        paint: {
          "fill-color": ["get", "color"],
          "fill-opacity": [
            "case",
            ["==", ["get", "selected"], true],
            state.isDark ? 0.22 : 0.26,
            state.isDark ? 0.11 : 0.14
          ],
        },
      });
    }
    if (!map.getLayer("gnss-footprints-core-fill")) {
      map.addLayer({
        id: "gnss-footprints-core-fill",
        type: "fill",
        source: "gnss-footprints",
        filter: ["==", ["get", "zone"], "core"],
        paint: {
          "fill-color": ["get", "color"],
          "fill-opacity": [
            "case",
            ["==", ["get", "selected"], true],
            state.isDark ? 0.24 : 0.28,
            state.isDark ? 0.13 : 0.16
          ],
        },
      });
    }
    if (!map.getLayer("gnss-footprints-line")) {
      map.addLayer({
        id: "gnss-footprints-line",
        type: "line",
        source: "gnss-footprints",
        filter: ["all", ["==", ["get", "zone"], "outer"], ["!=", ["get", "selected"], true]],
        layout: {
          "line-cap": "round",
          "line-join": "round",
        },
        paint: {
          "line-color": ["get", "color"],
          "line-width": 1.6,
          "line-opacity": state.isDark ? 0.58 : 0.68,
        },
      });
    }
    if (!map.getLayer("gnss-footprints-selected")) {
      map.addLayer({
        id: "gnss-footprints-selected",
        type: "line",
        source: "gnss-footprints",
        filter: ["==", ["get", "selected"], true],
        layout: {
          "line-cap": "round",
          "line-join": "round",
        },
        paint: {
          "line-color": ["get", "color"],
          "line-width": 2.6,
          "line-opacity": 0.95,
        },
      });
    }

    // 1C) Animated White-Gradient Drone -> Satellite signal waves on Regional & Globe zoom (lineMetrics:true!)
    if (!map.getSource("gnss-drone-links")) {
      map.addSource("gnss-drone-links", {
        type: "geojson",
        lineMetrics: true,
        data: { type: "FeatureCollection", features: [] },
      });
    }
    if (!map.getLayer("gnss-drone-links-line")) {
      map.addLayer({
        id: "gnss-drone-links-line",
        type: "line",
        source: "gnss-drone-links",
        filter: ["!=", ["get", "selected"], true],
        layout: {
          "line-cap": "round",
          "line-join": "round",
        },
        paint: {
          "line-width": ["case", ["==", ["get", "dimmed"], true], 0.85, 1.45],
          "line-gradient": [
            "interpolate", ["linear"], ["line-progress"],
            0.0, "rgba(255, 255, 255, 0.02)",
            0.20, "rgba(255, 255, 255, 0.24)",
            0.55, "rgba(255, 255, 255, 0.65)",
            0.88, "rgba(255, 255, 255, 0.92)",
            1.0, "rgba(255, 255, 255, 1.0)"
          ],
          "line-opacity": [
            "interpolate", ["linear"], ["zoom"],
            2, 0.88,
            8.4, 0.82,
            10.4, 0.0
          ],
        },
      });
    }
    if (!map.getLayer("gnss-drone-links-selected")) {
      map.addLayer({
        id: "gnss-drone-links-selected",
        type: "line",
        source: "gnss-drone-links",
        filter: ["==", ["get", "selected"], true],
        layout: {
          "line-cap": "round",
          "line-join": "round",
        },
        paint: {
          "line-width": 2.4,
          "line-gradient": [
            "interpolate", ["linear"], ["line-progress"],
            0.0, "rgba(255, 255, 255, 0.08)",
            0.22, "rgba(255, 255, 255, 0.45)",
            0.60, "rgba(255, 255, 255, 0.88)",
            1.0, "rgba(255, 255, 255, 1.0)"
          ],
          "line-opacity": [
            "interpolate", ["linear"], ["zoom"],
            2, 1.0,
            8.5, 0.96,
            10.5, 0.0
          ],
        },
      });
    }

    // 2) Source lintasan orbit GNSS — ultra-tipis gaya FireMap.live: solid (depan/future) & titik-titik (sudah dilewati/past)!
    if (!map.getSource("gnss-tracks")) {
      map.addSource("gnss-tracks", {
        type: "geojson",
        data: { type: "FeatureCollection", features: [] },
      });
    }
    if (!map.getLayer("gnss-tracks-future")) {
      map.addLayer({
        id: "gnss-tracks-future",
        type: "line",
        source: "gnss-tracks",
        filter: ["all", ["!=", ["get", "selected"], true], ["==", ["get", "phase"], "future"]],
        layout: {
          "line-cap": "round",
          "line-join": "round",
        },
        paint: {
          "line-color": ["get", "color"],
          "line-width": 0.72,
          "line-opacity": state.isDark ? 0.42 : 0.52,
        },
      });
    }
    if (!map.getLayer("gnss-tracks-past")) {
      map.addLayer({
        id: "gnss-tracks-past",
        type: "line",
        source: "gnss-tracks",
        filter: ["all", ["!=", ["get", "selected"], true], ["==", ["get", "phase"], "past"]],
        layout: {
          "line-cap": "round",
          "line-join": "round",
        },
        paint: {
          "line-color": ["get", "color"],
          "line-width": 0.72,
          "line-dasharray": [1.4, 2.6],
          "line-opacity": state.isDark ? 0.34 : 0.44,
        },
      });
    }
    if (!map.getLayer("gnss-track-selected")) {
      map.addLayer({
        id: "gnss-track-selected",
        type: "line",
        source: "gnss-tracks",
        filter: ["==", ["get", "selected"], true],
        layout: {
          "line-cap": "round",
          "line-join": "round",
        },
        paint: {
          "line-color": ["get", "color"],
          "line-width": 1.45,
          "line-opacity": 0.90,
        },
      });
    }

    // 3) Source titik satelit GNSS real-time
    if (!map.getSource("gnss-sats")) {
      map.addSource("gnss-sats", {
        type: "geojson",
        data: { type: "FeatureCollection", features: [] },
      });
    }
    if (!map.getLayer("gnss-sat-selected-ring")) {
      map.addLayer({
        id: "gnss-sat-selected-ring",
        type: "circle",
        source: "gnss-sats",
        filter: ["==", ["get", "selected"], true],
        paint: {
          "circle-radius": 16,
          "circle-color": "rgba(34, 211, 238, 0.14)",
          "circle-stroke-color": ["get", "color"],
          "circle-stroke-width": 1.6,
        },
      });
    }
    if (!map.getLayer("gnss-sats-symbol")) {
      map.addLayer({
        id: "gnss-sats-symbol",
        type: "symbol",
        source: "gnss-sats",
        layout: {
          "icon-image": ["concat", "sat-icon-", ["get", "constellation"]],
          "icon-size": ["case", ["==", ["get", "selected"], true], 0.72, 0.48],
          "icon-rotate": 0,
          "icon-rotation-alignment": "viewport",
          "icon-allow-overlap": true,
          "icon-ignore-placement": true,
          "text-field": ["get", "shortName"],
          "text-font": ["Noto Sans Bold"],
          "text-size": 10.5,
          "text-offset": [0, 1.35],
          "text-anchor": "top",
          "text-optional": true,
        },
        paint: {
          "text-color": "#FFFFFF",
          "text-halo-color": "rgba(9, 14, 22, 0.92)",
          "text-halo-width": 1.5,
          "text-halo-blur": 0.35,
        },
      });
    }

    syncGnssVisibility(map);
    updateGnssPositions(true);
  }

  function syncGnssVisibility(map) {
    if (!map) return;
    const vis = !state.isMissionMode && state.gnssEnabled ? "visible" : "none";
    for (const id of [
      "gnss-tracks-future",
      "gnss-tracks-past",
      "gnss-track-selected",
      "gnss-sat-selected-ring",
      "gnss-sats-symbol",
    ]) {
      if (map.getLayer(id)) {
        map.setLayoutProperty(id, "visibility", vis);
      }
    }
    const fpVis = !state.isMissionMode && state.gnssEnabled && state.footprintsEnabled ? "visible" : "none";
    for (const id of [
      "gnss-footprints-fill",
      "gnss-footprints-core-fill",
      "gnss-footprints-line",
      "gnss-footprints-selected",
    ]) {
      if (map.getLayer(id)) {
        map.setLayoutProperty(id, "visibility", fpVis);
      }
    }
    const dlVis = !state.isMissionMode && state.gnssEnabled && state.droneLinks.enabled ? "visible" : "none";
    for (const id of ["gnss-drone-links-line", "gnss-drone-links-selected"]) {
      if (map.getLayer(id)) {
        map.setLayoutProperty(id, "visibility", dlVis);
      }
    }
  }

  function updateGnssPositions(forceRebuildTracks = false) {
    const map = state.map;
    if (!map || state.isMissionMode || !state.satRecords.length) return;

    const satSrc = map.getSource("gnss-sats");
    const trkSrc = map.getSource("gnss-tracks");
    if (!satSrc || !trkSrc) return;

    if (!state.gnssEnabled) {
      updateLiveTelemetryPill();
      return;
    }

    const now = new Date();
    const nowMs = now.getTime();
    const filtered = getFilteredSatRecords();
    const camCenter = map.getCenter();

    const satFeatures = [];
    const satPosMap = new Map();
    const gmstNow = satellite.gstime(now);
    let selectedDetail = null;

    for (let i = 0; i < filtered.length; i++) {
      const s = filtered[i];
      const pos = propagateSatPoint(s.satrec, now, gmstNow);
      if (!pos) continue;
      satPosMap.set(s.noradId, pos);

      const isSelected = state.selectedNorad === s.noradId;
      const color = CONSTELLATION_COLORS[s.constellation] || "#22d3ee";
      const headingDeg = pos.headingDeg || 0;

      satFeatures.push({
        type: "Feature",
        properties: {
          noradId: s.noradId,
          name: s.name,
          shortName: s.shortName,
          constellation: s.constellation,
          color,
          selected: isSelected,
          headingDeg,
          lat: pos.lat,
          lon: pos.lon,
          altKm: pos.altKm,
          velKmS: pos.velKmS,
        },
        geometry: {
          type: "Point",
          coordinates: [pos.lon, pos.lat],
        },
      });

      if (isSelected) {
        const look = computeLookAngles(pos.eciPos, pos.gmst, camCenter.lat, camCenter.lng);
        selectedDetail = {
          ...s,
          color,
          ...pos,
          ...look,
          utcStr: now.toISOString().slice(11, 19) + " UTC",
        };
      }
    }

    satSrc.setData({ type: "FeatureCollection", features: satFeatures });
    updateDroneSignalLinksLayer(map, satPosMap);

    // Bangun pola radiasi / jangkauan pancaran satelit (filled 2-contour radiation zones: outer elev>=mask + inner core elev>=30°)
    const fpSrc = map.getSource("gnss-footprints");
    if (fpSrc) {
      if (state.footprintsEnabled) {
        const fpFeatures = [];
        let refLat = camCenter.lat;
        let refLon = camCenter.lng;
        const d3State = window.__drone3d && window.__drone3d.getState ? window.__drone3d.getState() : null;
        if (d3State && d3State.pose && Number.isFinite(d3State.pose.lat) && d3State.timelineLength > 1) {
          refLat = d3State.pose.lat;
          refLon = d3State.pose.lon;
        }
        const maskDeg = state.elevationMaskDeg;
        const coreElevDeg = Math.max(30, maskDeg + 18);

        // Kumpulkan satelit kandidat dengan elevasi di atas mask pada posisi drone
        const visList = [];
        for (let i = 0; i < filtered.length; i++) {
          const s = filtered[i];
          const isSel = state.selectedNorad === s.noradId;
          const pos = satPosMap.get(s.noradId);
          if (!pos) continue;
          const lk = computeLookAngles(pos.eciPos, pos.gmst, refLat, refLon);
          if (!isSel && lk.elDeg < maskDeg) continue;
          visList.push({ s, pos, elDeg: lk.elDeg, isSel });
        }
        visList.sort((a, b) => (b.isSel ? 1 : 0) - (a.isSel ? 1 : 0) || b.elDeg - a.elDeg);

        // Agar visual Globe bersih seperti peta pola radiasi (tidak saling tumpuk 18 lapis):
        // - Jika 1 satelit dipilih -> tampilkan pola radiasi penuh 2 kontur satelit tersebut
        // - Jika mode ALL tanpa pilihan -> tampilkan 1 satelit terkuat per konstelasi (4 zona warna berbeda!)
        // - Jika filter 1 konstelasi -> tampilkan hingga 3 satelit terkuat konstelasi tersebut
        const chosen = [];
        if (state.selectedNorad) {
          const selItem = visList.find((x) => x.isSel);
          if (selItem) chosen.push(selItem);
        } else if (state.constellationFilter === "ALL") {
          const seenConst = new Set();
          for (const item of visList) {
            if (seenConst.has(item.s.constellation)) continue;
            seenConst.add(item.s.constellation);
            chosen.push(item);
          }
        } else {
          for (const item of visList) {
            if (chosen.length >= 3) break;
            chosen.push(item);
          }
        }

        for (const item of chosen) {
          const col = CONSTELLATION_COLORS[item.s.constellation] || "#22d3ee";
          const outerRing = buildFootprintRing(item.pos.lat, item.pos.lon, item.pos.altKm, maskDeg);
          const coreRing = buildFootprintRing(item.pos.lat, item.pos.lon, item.pos.altKm, coreElevDeg);
          if (outerRing.length >= 4) {
            fpFeatures.push({
              type: "Feature",
              properties: {
                noradId: item.s.noradId,
                name: item.s.shortName,
                constellation: item.s.constellation,
                color: col,
                zone: "outer",
                selected: item.isSel,
              },
              geometry: { type: "Polygon", coordinates: [outerRing] },
            });
          }
          if (coreRing.length >= 4) {
            fpFeatures.push({
              type: "Feature",
              properties: {
                noradId: item.s.noradId,
                name: item.s.shortName,
                constellation: item.s.constellation,
                color: col,
                zone: "core",
                selected: item.isSel,
              },
              geometry: { type: "Polygon", coordinates: [coreRing] },
            });
          }
        }
        fpSrc.setData({ type: "FeatureCollection", features: fpFeatures });
      } else {
        fpSrc.setData({ type: "FeatureCollection", features: [] });
      }
    }

    // Bangun ulang lintasan orbit saat diminta atau tiap 30 detik (ringan & akurat)
    if (forceRebuildTracks || nowMs - state.lastTrackBuildMs > 30000) {
      state.lastTrackBuildMs = nowMs;
      const trackFeatures = [];

      if (state.trackMode !== "off") {
        const halfSpan = state.trackMode === "full" ? 360 : 55; // ±55 min busur / ±6 jam penuh
        const stepMin = state.trackMode === "full" ? 6 : 2.5;
        for (let i = 0; i < filtered.length; i++) {
          const s = filtered[i];
          if (s.noradId === state.selectedNorad) continue;
          const col = CONSTELLATION_COLORS[s.constellation] || "#22d3ee";
          // Past (already traveled): thin dotted line!
          const pastSegs = buildTrackSpanSegments(s.satrec, nowMs, -halfSpan, 0, stepMin);
          if (pastSegs.length) {
            trackFeatures.push({
              type: "Feature",
              properties: {
                noradId: s.noradId,
                constellation: s.constellation,
                color: col,
                phase: "past",
                selected: false,
              },
              geometry: { type: "MultiLineString", coordinates: pastSegs },
            });
          }
          // Future (upcoming path): thin solid line!
          const futureSegs = buildTrackSpanSegments(s.satrec, nowMs, 0, halfSpan, stepMin);
          if (futureSegs.length) {
            trackFeatures.push({
              type: "Feature",
              properties: {
                noradId: s.noradId,
                constellation: s.constellation,
                color: col,
                phase: "future",
                selected: false,
              },
              geometry: { type: "MultiLineString", coordinates: futureSegs },
            });
          }
        }
      }

      // Satelit yang dipilih selalu menampilkan lintasan penuh 12 jam (±360 menit)
      if (state.selectedNorad) {
        const sel = state.satRecords.find((s) => s.noradId === state.selectedNorad);
        if (sel) {
          const segs = buildTrackSpanSegments(sel.satrec, nowMs, -360, 360, 6);
          if (segs.length) {
            trackFeatures.push({
              type: "Feature",
              properties: {
                noradId: sel.noradId,
                constellation: sel.constellation,
                color: CONSTELLATION_COLORS[sel.constellation] || "#22d3ee",
                phase: "future",
                selected: true,
              },
              geometry: {
                type: "MultiLineString",
                coordinates: segs,
              },
            });
          }
        }
      }

      trkSrc.setData({ type: "FeatureCollection", features: trackFeatures });
    }

    renderSelectedSatelliteCard(selectedDetail);
    updateLiveTelemetryPill();
  }

  async function loadGnssTles() {
    if (typeof satellite === "undefined") {
      console.error("satellite.js belum termuat!");
      return;
    }
    try {
      const resp = await fetch("./api/gnss");
      if (!resp.ok) return;
      const payload = await resp.json();
      state.satMeta = payload;

      const records = [];
      for (const s of payload.satellites || []) {
        try {
          const satrec = satellite.twoline2satrec(s.line1, s.line2);
          records.push({
            name: s.name,
            shortName: makeShortSatLabel(s.name, s.constellation),
            noradId: s.noradId,
            constellation: s.constellation,
            satrec,
          });
        } catch (_) {}
      }
      state.satRecords = records;
      updateGnssPositions(true);
    } catch (err) {
      console.error("Gagal memuat TLE GNSS:", err);
    }
  }

  // =========================================================================
  // 3) UI UPDATES (Top-Right Live Telemetry Pill & Bottom-Right Selected Sat)
  // =========================================================================
  function getWindSnapshot() {
    if (state.pointWind) return state.pointWind;
    if (state.windGrid && state.map) {
      const c = state.map.getCenter();
      const uv = sampleWindUV(c.lng, c.lat);
      if (uv) {
        const dirDeg = ((Math.atan2(-uv.u, -uv.v) * 180) / Math.PI + 360) % 360;
        const dirs = ["N", "NE", "E", "SE", "S", "SW", "W", "NW"];
        return {
          speedMs: uv.speed,
          speedKmh: uv.speed * 3.6,
          gustMs: uv.speed,
          dirDeg,
          cardinal: dirs[Math.floor(((dirDeg + 22.5) % 360) / 45) % 8],
          source: "grid",
        };
      }
    }
    return null;
  }

  function updateLiveTelemetryPill() {
    const nowUtc = new Date().toISOString().slice(11, 19);
    const activeCount = state.gnssEnabled ? getFilteredSatRecords().length : 0;
    const w = getWindSnapshot();

    window.dispatchEvent(
      new CustomEvent("studio:telemetry", {
        detail: {
          wind: w,
          gnssActiveCount: activeCount,
          gnssTotal: state.satRecords.length,
          gnssCounts: state.satMeta ? state.satMeta.counts : null,
          constellation: state.constellationFilter,
          trackMode: state.trackMode,
          windEnabled: state.windEnabled,
          gnssEnabled: state.gnssEnabled,
          utc: nowUtc,
        },
      })
    );

    const el = document.getElementById("live-telemetry-pill");
    if (!el) return;

    let windHtml = `<span style="color:#94a3b8">Wind: loading...</span>`;
    if (w) {
      const rot = (w.dirDeg + 180) % 360;
      windHtml =
        `<span style="display:inline-flex;align-items:center;gap:5px">` +
        `<span style="display:inline-block;transform:rotate(${rot.toFixed(0)}deg);color:#38bdf8;font-weight:700">↑</span>` +
        `<strong style="color:#f8fafc">${w.speedMs.toFixed(1)} m/s</strong>` +
        `<span style="color:#94a3b8">(${w.speedKmh.toFixed(1)} km/h · ${w.dirDeg.toFixed(0)}° ${w.cardinal} · Gust ${w.gustMs.toFixed(1)})</span>` +
        `</span>`;
    }

    const gnssColor =
      state.constellationFilter === "ALL"
        ? "#22d3ee"
        : CONSTELLATION_COLORS[state.constellationFilter] || "#22d3ee";

    el.innerHTML =
      `<div style="display:flex;align-items:center;gap:10px;flex-wrap:wrap">` +
      `<span><span style="color:#38bdf8;font-weight:700">WIND</span> ${windHtml}</span>` +
      `<span style="color:#334155">|</span>` +
      `<span><span style="color:${gnssColor};font-weight:700">GNSS</span> ` +
      `<strong style="color:#f8fafc">${activeCount}</strong> ` +
      `<span style="color:#94a3b8">(${state.constellationFilter}) · ${nowUtc} UTC</span></span>` +
      `</div>`;
  }

  function renderSelectedSatelliteCard(detail) {
    const card = document.getElementById("sat-detail-card");
    if (!card) return;
    if (!detail) {
      card.style.display = "none";
      return;
    }
    const visibleBadge =
      detail.elDeg >= 10
        ? `<span class="shc-st-ok">VISIBLE (El ≥ 10°)</span>`
        : detail.elDeg >= 0
        ? `<span class="shc-st-warn">LOW HORIZON</span>`
        : `<span class="shc-st-nlos">BELOW HORIZON</span>`;

    card.style.display = "block";
    card.innerHTML =
      `<div class="shc-head">` +
      `  <span class="shc-name">${detail.name}</span>` +
      `  <button id="sat-card-close" class="sdc-close" type="button" aria-label="Close">×</button>` +
      `</div>` +
      `<div class="shc-grid">` +
      `  <span class="shc-k">Constellation</span><span>${detail.constellation} (NORAD ${detail.noradId})</span>` +
      `  <span class="shc-k">Sub-Sat WGS84</span><span>${detail.lat.toFixed(4)}°, ${detail.lon.toFixed(4)}°</span>` +
      `  <span class="shc-k">Altitude</span><span>${detail.altKm.toFixed(1)} km · ${detail.velKmS.toFixed(2)} km/s</span>` +
      `  <span class="shc-k">From Map Center</span><span>Az ${detail.azDeg.toFixed(1)}° · El ${detail.elDeg.toFixed(1)}° (${detail.rangeKm.toFixed(0)} km)</span>` +
      `  <span class="shc-k">Status</span><span>${visibleBadge} · ${detail.utcStr}</span>` +
      `</div>`;

    const closeBtn = document.getElementById("sat-card-close");
    if (closeBtn) {
      closeBtn.onclick = () => {
        state.selectedNorad = null;
        renderSelectedSatelliteCard(null);
        updateGnssPositions(true);
      };
    }
  }

  function wireControls() {
    const btnWind = document.getElementById("btn-wind");
    const btnGnss = document.getElementById("btn-gnss");
    const btnTrack = document.getElementById("btn-track");
    const filterBar = document.getElementById("gnss-filter-bar");

    if (btnWind) {
      btnWind.addEventListener("click", () => {
        state.windEnabled = !state.windEnabled;
        btnWind.classList.toggle("active", state.windEnabled);
        if (!state.windEnabled) clearWindCanvas();
      });
    }

    if (btnGnss) {
      btnGnss.addEventListener("click", () => {
        state.gnssEnabled = !state.gnssEnabled;
        btnGnss.classList.toggle("active", state.gnssEnabled);
        if (filterBar) filterBar.style.display = state.gnssEnabled ? "flex" : "none";
        if (!state.gnssEnabled) {
          state.selectedNorad = null;
          renderSelectedSatelliteCard(null);
        }
        syncGnssVisibility(state.map);
        updateGnssPositions(true);
      });
    }

    if (btnTrack) {
      const order = ["arc", "full", "off"];
      const labels = { arc: "Lintasan: Busur", full: "Lintasan: Penuh", off: "Lintasan: Off" };
      btnTrack.addEventListener("click", () => {
        const nextIdx = (order.indexOf(state.trackMode) + 1) % order.length;
        state.trackMode = order[nextIdx];
        btnTrack.textContent = labels[state.trackMode];
        btnTrack.classList.toggle("active", state.trackMode !== "off");
        updateGnssPositions(true);
      });
    }

    document.querySelectorAll("[data-constellation]").forEach((btn) => {
      btn.addEventListener("click", () => {
        const val = btn.getAttribute("data-constellation") || "ALL";
        state.constellationFilter = val;
        document.querySelectorAll("[data-constellation]").forEach((b) => {
          b.classList.toggle("active", b.getAttribute("data-constellation") === val);
        });
        updateGnssPositions(true);
      });
    });
  }

  // Ultra-fast (< 1 ms) selection update: updates ONLY the selected satellite card & 12h track
  // without synchronously re-propagating all 126 satellites' orbit tracks on click!
  function applyFastSelectedSatelliteUpdate() {
    const map = state.map;
    if (!state.selectedNorad) {
      renderSelectedSatelliteCard(null);
      if (map && state.footprintsEnabled) updateGnssPositions(false);
      return;
    }
    const sel = state.satRecords.find((s) => s.noradId === state.selectedNorad);
    if (!sel) {
      renderSelectedSatelliteCard(null);
      return;
    }
    const now = new Date();
    const pos = lastSatPosCache.get(sel.noradId) || propagateSatPoint(sel.satrec, now);
    if (pos && map) {
      const camCenter = map.getCenter();
      const look = computeLookAngles(pos.eciPos, pos.gmst, camCenter.lat, camCenter.lng);
      renderSelectedSatelliteCard({
        ...sel,
        color: CONSTELLATION_COLORS[sel.constellation] || "#22d3ee",
        ...pos,
        ...look,
        utcStr: now.toISOString().slice(11, 19) + " UTC",
      });
    }
    // Defer lightweight track highlight refresh to next idle tick so click response is 0ms!
    if (map && state.footprintsEnabled) {
      setTimeout(() => updateGnssPositions(false), 16);
    }
  }

  // =========================================================================
  // 4) PUBLIC INIT & STYLE-SWITCH HOOK
  // =========================================================================
  window.__liveLayers = {
    init(map) {
      state.map = map;
      windCanvas = document.getElementById("wind-canvas");
      windCtx = windCanvas ? windCanvas.getContext("2d") : null;
      resizeWindCanvas();
      window.addEventListener("resize", resizeWindCanvas);
      map.on("resize", resizeWindCanvas);

      wireControls();

      // Pause & bersihkan garis angin sesaat saat drag/zoom agar tidak smear
      // (Hindari churn 60Hz saat kamera drone 3D aktif mengikuti penerbangan)
      let windClearedForFlight = false;
      map.on("movestart", () => {
        if (state.isMissionMode) return;
        if (window.__drone3dActiveFlight) {
          if (!windClearedForFlight) {
            windPausedForMove = true;
            clearWindCanvas();
            windClearedForFlight = true;
          }
          return;
        }
        windClearedForFlight = false;
        windPausedForMove = true;
        clearWindCanvas();
        if (windResumeTimer) clearTimeout(windResumeTimer);
      });
      map.on("moveend", () => {
        if (state.isMissionMode || window.__drone3dActiveFlight) return;
        windClearedForFlight = false;
        if (windResumeTimer) clearTimeout(windResumeTimer);
        windResumeTimer = setTimeout(() => {
          windPausedForMove = false;
          for (let i = 0; i < WIND_PARTICLE_COUNT; i++) {
            respawnParticle(i, map);
          }
        }, 120);
        schedulePointWindFetch(map);
      });

      // Klik satelit GNSS untuk melihat telemetri + sorot lintasan orbit penuh 12 jam (0-latency!)
      map.on("click", "gnss-sats-symbol", (e) => {
        const f = e.features && e.features[0];
        if (!f) return;
        const nid = f.properties.noradId;
        state.selectedNorad = nid;
        applyFastSelectedSatelliteUpdate();
        if (window.__drone3d && typeof window.__drone3d.selectSatellite === "function") {
          window.__drone3d.selectSatellite(nid);
        }
      });
      map.on("mouseenter", "gnss-sats-symbol", (e) => {
        map.getCanvas().style.cursor = "pointer";
        const f = e.features && e.features[0];
        if (!f) return;
        const p = f.properties || {};
        const rect = map.getCanvas().getBoundingClientRect();
        window.dispatchEvent(
          new CustomEvent("studio:gnss-hover", {
            detail: {
              noradId: p.noradId,
              channel: {
                noradId: p.noradId,
                name: p.name || p.shortName,
                const: p.constellation,
                band: "GNSS Live",
                elev: Number.isFinite(Number(p.elDeg)) ? Number(p.elDeg) : null,
                azim: Number.isFinite(Number(p.azDeg)) ? Number(p.azDeg) : null,
                lat: Number(p.lat),
                lon: Number(p.lon),
                altKm: Number(p.altKm),
                velKmS: Number(p.velKmS),
                vis: "LOCKED_HEALTHY",
                used: true,
              },
              peers: [],
              solution: null,
              screenX: rect.left + (e.point ? e.point.x : 0),
              screenY: rect.top + (e.point ? e.point.y : 0),
            },
          })
        );
      });
      map.on("mouseleave", "gnss-sats-symbol", () => {
        map.getCanvas().style.cursor = "";
        window.dispatchEvent(new CustomEvent("studio:gnss-hover", { detail: { noradId: null } }));
      });

      // Muat data live GNSS & Wind paralel
      loadGnssTles();
      loadWindGrid();
      schedulePointWindFetch(map);

      // Update posisi satelit GNSS live setiap 1 detik (nonaktif di mode Mission, saat tab tersembunyi, & saat zoom kota >=11.5)
      let wasCityZoom = false;
      setInterval(() => {
        if (document.hidden || state.isMissionMode || !state.gnssEnabled) return;
        const curZ = state.map ? state.map.getZoom() : 4;
        if (curZ >= 11.5) {
          wasCityZoom = true;
          return;
        }
        const forceAfterCity = wasCityZoom;
        wasCityZoom = false;
        updateGnssPositions(forceAfterCity);
      }, 1000);

      // Jalankan animasi partikel angin 30 FPS ringan + animasi gelombang putih Drone->Satelit di Globe
      windRafId = requestAnimationFrame(stepWindAnimation);
      droneWaveRafId = requestAnimationFrame(stepDroneWaveAnimation);
    },

    setMissionMode(isMission) {
      state.isMissionMode = !!isMission;
      if (state.isMissionMode) {
        clearWindCanvas();
        state.selectedNorad = null;
        renderSelectedSatelliteCard(null);
        syncGnssVisibility(state.map);
      } else {
        requestAnimationFrame(() => resizeWindCanvas());
      }
    },

    onStyleLoaded(map, isDark, isMissionMode) {
      state.map = map;
      state.isDark = isDark;
      state.isMissionMode = !!isMissionMode;
      clearWindCanvas();
      if (state.isMissionMode) {
        // Di mode Mission 2D, fitur Satelit GNSS & Arah Angin dihapus agar peta perencanaan 100% bersih
        state.selectedNorad = null;
        renderSelectedSatelliteCard(null);
        return;
      }
      requestAnimationFrame(() => resizeWindCanvas());
      attachGnssLayersToMap(map);
    },

    setWindEnabled(enabled) {
      state.windEnabled = !!enabled;
      if (!state.windEnabled) clearWindCanvas();
      updateLiveTelemetryPill();
    },

    setGnssEnabled(enabled) {
      state.gnssEnabled = !!enabled;
      if (!state.gnssEnabled) {
        state.selectedNorad = null;
        renderSelectedSatelliteCard(null);
      }
      syncGnssVisibility(state.map);
      updateGnssPositions(true);
    },

    setConstellation(val) {
      state.constellationFilter = val || "ALL";
      updateGnssPositions(true);
    },

    setTrackMode(mode) {
      if (mode === "arc" || mode === "full" || mode === "off") {
        state.trackMode = mode;
        updateGnssPositions(true);
      }
    },

    setFootprintsEnabled(enabled) {
      state.footprintsEnabled = !!enabled;
      syncGnssVisibility(state.map);
      updateGnssPositions(false);
    },

    setElevationMaskDeg(deg) {
      const v = Number(deg);
      if (Number.isFinite(v) && v >= 0 && v <= 45) {
        state.elevationMaskDeg = v;
        if (state.footprintsEnabled) updateGnssPositions(false);
      }
    },

    selectSatellite(noradId) {
      state.selectedNorad = noradId || null;
      applyFastSelectedSatelliteUpdate();
    },

    setDroneSignalLinks(info) {
      if (!info) return;
      state.droneLinks.enabled = !!info.enabled;
      if (Number.isFinite(Number(info.opacity))) {
        state.droneLinks.opacity = Math.max(0, Math.min(1, Number(info.opacity)));
      }
      if (Number.isFinite(Number(info.droneLat))) state.droneLinks.droneLat = Number(info.droneLat);
      if (Number.isFinite(Number(info.droneLon))) state.droneLinks.droneLon = Number(info.droneLon);
      state.droneLinks.selectedNorad = info.selectedNorad || null;
      state.droneLinks.activeChannels = Array.isArray(info.activeChannels) ? info.activeChannels : [];
      syncGnssVisibility(state.map);
      if (state.map && lastSatPosCache.size > 0) {
        updateDroneSignalLinksLayer(state.map, lastSatPosCache);
      }
    },

    setSignalOpacity(alpha) {
      const v = Number(alpha);
      if (Number.isFinite(v)) {
        state.droneLinks.opacity = Math.max(0, Math.min(1, v));
        syncDroneLinksOpacity(state.map);
      }
    },

    resizeWind: resizeWindCanvas,

    getSatelliteEcefSnapshot,

    getWindSnapshot,

    getStatus() {
      return {
        windGridLoaded: !!state.windGrid,
        windPoints: state.windGrid ? state.windGrid.u.length : 0,
        pointWind: getWindSnapshot(),
        gnssTotal: state.satRecords.length,
        gnssCounts: state.satMeta ? state.satMeta.counts : null,
        constellation: state.constellationFilter,
        trackMode: state.trackMode,
        footprintsEnabled: state.footprintsEnabled,
        elevationMaskDeg: state.elevationMaskDeg,
        windEnabled: state.windEnabled,
        gnssEnabled: state.gnssEnabled,
        isMissionMode: state.isMissionMode,
      };
    },
  };
})();
