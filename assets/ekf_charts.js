/**
 * Anti Jam-Spoof Studio — Panel EKF & GNSS Telemetry Sub-Charts
 * 1) Event-driven live coupling directly to GNSSConstellation (studio:gnss-solution)
 *    with ZERO hardcoded GNSS frequency (accepts whatever rate/fixType the GNSS module emits).
 * 2) Also supports offline PX4 CSV dataset replay (/api/ekf/dataset).
 * 3) Reference Light-Mode aesthetic: warm frosted sandstone plot canvas,
 *    glowing Orange EKF (#F16A36 + stippled bokeh fill), crisp White GNSS (#FFFFFF),
 *    floating callout badge, hairline crosshair, and bottom ruler ticks with active pill.
 */
(function () {
  "use strict";

  const MAX_LIVE_PTS = 320;
  const C_EKF = "#F16A36";
  const C_EKF_GLOW = "rgba(255, 134, 72, 0.52)";
  const C_GNSS = "#FFFFFF";
  const C_GNSS_SHADOW = "rgba(80, 56, 38, 0.34)";
  const C_RULER = "rgba(92, 74, 58, 0.28)";
  const C_LABEL = "#6E5F52";
  const C_INK = "#1C1917";

  const CHART_KINDS = ["map", "vN", "vE", "vD", "height"];
  const UNIT_MAP = { vN: "m/s", vE: "m/s", vD: "m/s", height: "m", map: "m" };
  const TITLE_MAP = {
    map: "Trajectory Map",
    vN: "Velocity vN",
    vE: "Velocity vE",
    vD: "Velocity vD",
    height: "Height (Alt)"
  };

  function makeEmptyBuffer() {
    return {
      ok: true,
      ekf: { t: [], lat: [], lon: [], height: [], vN: [], vE: [], vD: [] },
      gnss: { t: [], lat: [], lon: [], height: [], vN: [], vE: [], vD: [], eph: [], epv: [], fixType: [] },
      stats: {
        duration_s: 0,
        gnssUpdates: 0,
        noFixSteps: 0,
        meanEph_m: 0,
        meanEpv_m: 0,
        lastFix: "WAITING",
        engine: "C++ ExtendedKF (Live GNSS)"
      }
    };
  }

  // Deterministic pseudo-random stippled bokeh particles (stable across redraws, zero flicker!)
  const BOKEH_SEEDS = [];
  for (let i = 0; i < 190; i++) {
    const a = Math.sin(i * 127.1 + 311.7) * 43758.5453;
    const b = Math.sin(i * 269.5 + 183.3) * 43758.5453;
    const c = Math.sin(i * 419.2 + 371.9) * 43758.5453;
    BOKEH_SEEDS.push({
      u: a - Math.floor(a),
      v: b - Math.floor(b),
      r: 0.7 + (c - Math.floor(c)) * 1.45,
      op: 0.16 + ((a + b) - Math.floor(a + b)) * 0.56
    });
  }

  const state = {
    initialized: false,
    showEkf: false,
    showGnss: false,
    subEkf: { map: true, vN: true, vE: true, vD: true, height: true },
    subGnss: { map: true, vN: true, vE: true, vD: true, height: true },
    source: "live", // "live" | "dataset"
    overlay: true,
    loading: false,
    error: "",
    liveBuf: makeEmptyBuffer(),
    liveInitialized: false,
    liveStepInFlight: false,
    liveLastT: null,
    liveWallLastMs: 0,
    liveEphSum: 0,
    liveEpvSum: 0,
    dataDataset: null,
    hoverTime: null,
    hoverCanvas: null,
    rafId: 0,
    chartMetas: []
  };

  function el(id) {
    return document.getElementById(id);
  }

  function getActiveData() {
    return state.source === "dataset" ? state.dataDataset : state.liveBuf;
  }

  function fmt(v, digits) {
    if (typeof v !== "number" || !Number.isFinite(v)) return "—";
    return v.toFixed(digits);
  }

  function fmtClock(sec) {
    const s = Math.max(0, Number(sec) || 0);
    const mm = Math.floor(s / 60);
    const ss = Math.floor(s - mm * 60);
    return `${String(mm).padStart(2, "0")}:${String(ss).padStart(2, "0")}`;
  }

  function interpSeriesAt(tArr, vArr, t) {
    if (!tArr || !vArr || tArr.length === 0) return null;
    if (t <= tArr[0]) return vArr[0];
    const last = tArr.length - 1;
    if (t >= tArr[last]) return vArr[last];
    let lo = 0;
    let hi = last;
    while (lo + 1 < hi) {
      const mid = (lo + hi) >> 1;
      if (tArr[mid] <= t) lo = mid;
      else hi = mid;
    }
    const span = tArr[hi] - tArr[lo];
    const f = span > 1e-6 ? (t - tArr[lo]) / span : 0;
    return vArr[lo] + (vArr[hi] - vArr[lo]) * f;
  }

  function niceRange(minV, maxV) {
    if (!Number.isFinite(minV) || !Number.isFinite(maxV)) return [-1, 1];
    if (Math.abs(maxV - minV) < 1e-4) {
      const d = Math.max(0.5, Math.abs(minV) * 0.12);
      return [minV - d, maxV + d];
    }
    const span = maxV - minV;
    return [minV - span * 0.18, maxV + span * 0.24];
  }

  function buildLocalEN(series, refLat, refLon) {
    if (!series || !series.lat || !series.lon || series.lat.length === 0) {
      return { e: [], n: [] };
    }
    const cosL = Math.max(Math.abs(Math.cos((refLat * Math.PI) / 180)), 1e-6);
    const mLat = 111132.92;
    const mLon = 111319.49 * cosL;
    const e = new Array(series.lat.length);
    const n = new Array(series.lat.length);
    for (let i = 0; i < series.lat.length; i++) {
      e[i] = (series.lon[i] - refLon) * mLon;
      n[i] = (series.lat[i] - refLat) * mLat;
    }
    return { e, n };
  }

  function setupHiDpiCanvas(canvas) {
    const rect = canvas.getBoundingClientRect();
    const w = Math.max(80, Math.round(rect.width));
    const h = Math.max(70, Math.round(rect.height));
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    const bw = Math.round(w * dpr);
    const bh = Math.round(h * dpr);
    if (canvas.width !== bw || canvas.height !== bh) {
      canvas.width = bw;
      canvas.height = bh;
    }
    const ctx = canvas.getContext("2d");
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, w, h);
    return { ctx, w, h };
  }

  function roundRectPath(ctx, x, y, w, h, r) {
    const rad = Math.min(r, w * 0.5, h * 0.5);
    ctx.beginPath();
    ctx.moveTo(x + rad, y);
    ctx.arcTo(x + w, y, x + w, y + h, rad);
    ctx.arcTo(x + w, y + h, x, y + h, rad);
    ctx.arcTo(x, y + h, x, y, rad);
    ctx.arcTo(x, y, x + w, y, rad);
    ctx.closePath();
  }

  function isDarkTheme() {
    return (
      document.body.classList.contains("theme-dark") &&
      !document.body.classList.contains("mission-active")
    );
  }

  // Light Mode: warm frosted sandstone/amber backdrop (unchanged).
  // Dark Mode: Falco smoked charcoal-olive glass with warm amber glow & 1px white rim.
  function paintReferenceBackdrop(ctx, w, h) {
    const dark = isDarkTheme();
    roundRectPath(ctx, 0, 0, w, h, 14);
    const bg = ctx.createLinearGradient(0, 0, 0, h);
    if (dark) {
      bg.addColorStop(0, "rgba(26, 28, 25, 0.72)");
      bg.addColorStop(0.58, "rgba(20, 22, 19, 0.78)");
      bg.addColorStop(1, "rgba(15, 17, 15, 0.84)");
    } else {
      bg.addColorStop(0, "rgba(222, 206, 190, 0.88)");
      bg.addColorStop(0.55, "rgba(208, 189, 170, 0.86)");
      bg.addColorStop(1, "rgba(196, 175, 155, 0.90)");
    }
    ctx.fillStyle = bg;
    ctx.fill();

    // Soft warm spotlight near upper-center (echoing reference glow)
    ctx.save();
    roundRectPath(ctx, 0, 0, w, h, 14);
    ctx.clip();
    const glow = ctx.createRadialGradient(w * 0.56, h * 0.34, 8, w * 0.56, h * 0.34, w * 0.55);
    if (dark) {
      glow.addColorStop(0, "rgba(241, 106, 54, 0.14)");
      glow.addColorStop(1, "rgba(241, 106, 54, 0)");
    } else {
      glow.addColorStop(0, "rgba(255, 224, 198, 0.42)");
      glow.addColorStop(1, "rgba(255, 224, 198, 0)");
    }
    ctx.fillStyle = glow;
    ctx.fillRect(0, 0, w, h);
    ctx.restore();

    roundRectPath(ctx, 0.5, 0.5, w - 1, h - 1, 14);
    ctx.strokeStyle = dark ? "rgba(255, 255, 255, 0.11)" : "rgba(255, 255, 255, 0.62)";
    ctx.lineWidth = 1;
    ctx.stroke();
  }

  function drawCalloutPill(ctx, anchorX, anchorY, plotL, plotR, plotT, eyebrow, mainText, badgeText) {
    const dark = isDarkTheme();
    ctx.save();
    ctx.font = '700 12px "Plus Jakarta Sans", sans-serif';
    const mainW = ctx.measureText(mainText).width;
    ctx.font = '600 9px "Plus Jakarta Sans", sans-serif';
    const eyeW = ctx.measureText(eyebrow).width;
    const badgeW = badgeText ? ctx.measureText(badgeText).width + 8 : 0;
    const boxW = Math.max(eyeW, mainW + badgeW + (badgeText ? 6 : 0)) + 16;
    const boxH = 34;

    let bx = anchorX - boxW - 10;
    if (bx < plotL + 2) bx = Math.min(plotR - boxW - 2, anchorX + 10);
    let by = anchorY - boxH - 8;
    if (by < plotT + 2) by = Math.min(anchorY + 10, plotT + 46);

    roundRectPath(ctx, bx, by, boxW, boxH, 9);
    ctx.fillStyle = dark ? "rgba(16, 18, 16, 0.94)" : "rgba(255, 252, 248, 0.92)";
    ctx.shadowColor = dark ? "rgba(0, 0, 0, 0.45)" : "rgba(42, 28, 18, 0.16)";
    ctx.shadowBlur = dark ? 14 : 10;
    ctx.shadowOffsetY = 3;
    ctx.fill();
    ctx.shadowColor = "transparent";
    ctx.strokeStyle = dark ? "rgba(255, 255, 255, 0.14)" : "rgba(255, 255, 255, 0.96)";
    ctx.lineWidth = 1;
    ctx.stroke();

    ctx.textAlign = "left";
    ctx.textBaseline = "top";
    ctx.font = '600 8.5px "Plus Jakarta Sans", sans-serif';
    ctx.fillStyle = dark ? "rgba(235, 230, 220, 0.58)" : "#8C7B6B";
    ctx.fillText(eyebrow, bx + 8, by + 5);

    ctx.font = '700 11.5px "Plus Jakarta Sans", sans-serif';
    ctx.fillStyle = dark ? "#F8F7F4" : C_INK;
    ctx.fillText(mainText, bx + 8, by + 16);

    if (badgeText) {
      ctx.font = '700 8.5px "Plus Jakarta Sans", sans-serif';
      ctx.fillStyle = dark ? "#FF8A50" : C_EKF;
      ctx.fillText(badgeText, bx + 8 + mainW + 6, by + 18.5);
    }
    ctx.restore();
  }

  function drawEmptyCanvas(canvas, msg) {
    const dark = isDarkTheme();
    const { ctx, w, h } = setupHiDpiCanvas(canvas);
    paintReferenceBackdrop(ctx, w, h);
    ctx.fillStyle = dark ? "rgba(235, 230, 220, 0.58)" : "rgba(56, 44, 34, 0.72)";
    ctx.font = '600 10.5px "Plus Jakarta Sans", sans-serif';
    ctx.textAlign = "center";
    ctx.textBaseline = "middle";
    ctx.fillText(msg, w * 0.5, h * 0.5);
    return null;
  }

  function drawTimeSeries(canvas, data, field, primaryGroup, overlay) {
    const ekf = data.ekf || {};
    const gnss = data.gnss || {};
    const eT = ekf.t || [];
    const eV = ekf[field] || [];
    const gT = gnss.t || [];
    const gV = gnss[field] || [];

    const showE = primaryGroup === "ekf" || overlay;
    const showG = primaryGroup === "gnss" || overlay;
    const hasAny = (showE && eT.length >= 1) || (showG && gT.length >= 1);
    if (!hasAny) {
      return drawEmptyCanvas(
        canvas,
        state.source === "live" ? "Waiting for GNSSConstellation epoch…" : "No CSV samples"
      );
    }

    const dark = isDarkTheme();
    const { ctx, w, h } = setupHiDpiCanvas(canvas);
    paintReferenceBackdrop(ctx, w, h);

    let tMin = Infinity, tMax = -Infinity;
    const scanT = (arr) => {
      if (!arr || arr.length === 0) return;
      if (arr[0] < tMin) tMin = arr[0];
      if (arr[arr.length - 1] > tMax) tMax = arr[arr.length - 1];
    };
    if (showE) scanT(eT);
    if (showG) scanT(gT);
    if (!Number.isFinite(tMin) || tMax <= tMin) {
      tMin = Number.isFinite(tMin) ? tMin : 0;
      tMax = tMin + 1;
    }

    let minV = Infinity, maxV = -Infinity;
    const scanV = (arr) => {
      for (let i = 0; i < arr.length; i++) {
        const v = arr[i];
        if (!Number.isFinite(v)) continue;
        if (v < minV) minV = v;
        if (v > maxV) maxV = v;
      }
    };
    if (showE) scanV(eV);
    if (showG) scanV(gV);
    const [yMin, yMax] = niceRange(minV, maxV);

    const padL = 38, padR = 12, padT = 16, padB = 26;
    const plotW = Math.max(10, w - padL - padR);
    const plotH = Math.max(10, h - padT - padB);
    const toX = (t) => padL + ((t - tMin) / (tMax - tMin)) * plotW;
    const toY = (v) => padT + ((yMax - v) / (yMax - yMin)) * plotH;

    // Subtle Y-axis labels on left
    ctx.fillStyle = dark ? "rgba(235, 230, 220, 0.54)" : "rgba(68, 54, 42, 0.72)";
    ctx.font = '600 9.2px "Plus Jakarta Sans", sans-serif';
    ctx.textAlign = "right";
    ctx.textBaseline = "middle";
    for (let i = 0; i <= 3; i++) {
      const gy = padT + (plotH * i) / 3;
      const val = yMax - ((yMax - yMin) * i) / 3;
      ctx.fillText(val.toFixed(Math.abs(yMax - yMin) < 4 ? 1 : 0), padL - 6, gy);
    }

    // Subtle zero hairline for velocities
    if (field !== "height" && yMin < 0 && yMax > 0) {
      const zy = toY(0);
      ctx.save();
      ctx.strokeStyle = dark ? "rgba(255, 255, 255, 0.14)" : "rgba(255, 255, 255, 0.28)";
      ctx.setLineDash([3, 3]);
      ctx.beginPath();
      ctx.moveTo(padL, zy);
      ctx.lineTo(padL + plotW, zy);
      ctx.stroke();
      ctx.restore();
    }

    // Clip plot area
    ctx.save();
    ctx.beginPath();
    ctx.rect(padL - 2, padT - 6, plotW + 4, plotH + 10);
    ctx.clip();

    // 1) Orange EKF stippled bokeh gradient fill under curve (reference style!)
    if (showE && eT.length >= 2) {
      const areaGrad = ctx.createLinearGradient(0, padT, 0, padT + plotH);
      areaGrad.addColorStop(0, "rgba(241, 106, 54, 0.30)");
      areaGrad.addColorStop(0.55, "rgba(241, 106, 54, 0.12)");
      areaGrad.addColorStop(1, "rgba(241, 106, 54, 0.01)");

      ctx.beginPath();
      ctx.moveTo(toX(eT[0]), padT + plotH);
      for (let i = 0; i < eT.length; i++) ctx.lineTo(toX(eT[i]), toY(eV[i]));
      ctx.lineTo(toX(eT[eT.length - 1]), padT + plotH);
      ctx.closePath();
      ctx.fillStyle = areaGrad;
      ctx.fill();

      // Stippled bokeh particles clipped beneath the EKF curve!
      ctx.save();
      ctx.clip();
      for (let i = 0; i < BOKEH_SEEDS.length; i++) {
        const s = BOKEH_SEEDS[i];
        const px = padL + s.u * plotW;
        const tAt = tMin + s.u * (tMax - tMin);
        const vAt = interpSeriesAt(eT, eV, tAt);
        if (vAt === null) continue;
        const topY = toY(vAt);
        const py = topY + Math.pow(s.v, 1.35) * Math.max(0, padT + plotH - topY);
        const nearCurve = 1 - Math.min(1, (py - topY) / Math.max(18, plotH * 0.65));
        ctx.fillStyle = `rgba(255, ${Math.round(145 + nearCurve * 95)}, ${Math.round(80 + nearCurve * 120)}, ${(s.op * (0.28 + 0.72 * nearCurve)).toFixed(3)})`;
        ctx.beginPath();
        ctx.arc(px, py, s.r, 0, Math.PI * 2);
        ctx.fill();
      }
      ctx.restore();
    }

    // 2) Crisp WHITE GNSS line (with gentle shadow for light-mode contrast!)
    if (showG && gT.length >= 2) {
      ctx.save();
      ctx.strokeStyle = C_GNSS;
      ctx.lineWidth = primaryGroup === "gnss" ? 2.0 : 1.45;
      ctx.lineJoin = "round";
      ctx.lineCap = "round";
      ctx.shadowColor = C_GNSS_SHADOW;
      ctx.shadowBlur = 4;
      ctx.shadowOffsetY = 1;
      ctx.beginPath();
      for (let i = 0; i < gT.length; i++) {
        const x = toX(gT[i]);
        const y = toY(gV[i]);
        if (i === 0) ctx.moveTo(x, y);
        else ctx.lineTo(x, y);
      }
      ctx.stroke();
      ctx.restore();
    } else if (showG && gT.length === 1) {
      ctx.fillStyle = C_GNSS;
      ctx.beginPath();
      ctx.arc(toX(gT[0]), toY(gV[0]), 2.6, 0, Math.PI * 2);
      ctx.fill();
    }

    // 3) Glowing ORANGE EKF curve (reference luminous stroke!)
    if (showE && eT.length >= 2) {
      ctx.save();
      ctx.lineJoin = "round";
      ctx.lineCap = "round";
      // Soft outer halo glow
      ctx.strokeStyle = C_EKF_GLOW;
      ctx.lineWidth = primaryGroup === "ekf" ? 5.2 : 3.6;
      ctx.beginPath();
      for (let i = 0; i < eT.length; i++) {
        const x = toX(eT[i]);
        const y = toY(eV[i]);
        if (i === 0) ctx.moveTo(x, y);
        else ctx.lineTo(x, y);
      }
      ctx.stroke();

      // Crisp inner orange line
      ctx.strokeStyle = C_EKF;
      ctx.lineWidth = primaryGroup === "ekf" ? 2.2 : 1.55;
      ctx.stroke();

      // Luminous warm highlight thread on top
      ctx.strokeStyle = "rgba(255, 224, 196, 0.72)";
      ctx.lineWidth = 0.75;
      ctx.stroke();
      ctx.restore();
    }

    ctx.restore();

    // Active focus point (hover cursor OR latest sample)
    const primaryT = primaryGroup === "ekf" ? eT : gT;
    const primaryV = primaryGroup === "ekf" ? eV : gV;
    let focusT = state.hoverTime;
    if (focusT === null || focusT < tMin || focusT > tMax) {
      focusT = primaryT.length > 0 ? primaryT[primaryT.length - 1] : tMax;
    }
    const fx = toX(focusT);
    const fValPrimary = interpSeriesAt(primaryT, primaryV, focusT);
    const fValE = interpSeriesAt(eT, eV, focusT);
    const fValG = interpSeriesAt(gT, gV, focusT);

    // Bottom ruler ticks + active time pill (reference style!)
    const rulerY = padT + plotH + 2;
    ctx.strokeStyle = dark ? "rgba(255, 255, 255, 0.14)" : C_RULER;
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(padL, rulerY);
    ctx.lineTo(padL + plotW, rulerY);
    const nTicks = 12;
    for (let i = 0; i <= nTicks; i++) {
      const tx = padL + (plotW * i) / nTicks;
      const major = i % 3 === 0;
      ctx.moveTo(tx, rulerY);
      ctx.lineTo(tx, rulerY + (major ? 5.5 : 3));
    }
    ctx.stroke();

    // Time labels along bottom
    ctx.font = '600 8.8px "Plus Jakarta Sans", sans-serif';
    ctx.textAlign = "center";
    ctx.textBaseline = "top";
    for (let i = 0; i <= 4; i++) {
      const tx = padL + (plotW * i) / 4;
      const tv = tMin + ((tMax - tMin) * i) / 4;
      const distActive = Math.abs(tx - fx);
      if (distActive < 22) continue;
      ctx.fillStyle = dark ? "rgba(235, 230, 220, 0.54)" : "rgba(68, 54, 42, 0.72)";
      ctx.fillText(fmtClock(tv), tx, rulerY + 8);
    }

    // Active hairline + white-core glowing halo dot
    if (fValPrimary !== null) {
      const fy = toY(fValPrimary);
      ctx.save();
      ctx.strokeStyle = "rgba(255, 255, 255, 0.65)";
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.moveTo(fx, padT - 2);
      ctx.lineTo(fx, rulerY);
      ctx.stroke();

      // Glowing halo dot
      const haloColor = primaryGroup === "ekf" ? "rgba(241, 106, 54, 0.55)" : "rgba(255, 255, 255, 0.62)";
      ctx.fillStyle = haloColor;
      ctx.beginPath();
      ctx.arc(fx, fy, 7.5, 0, Math.PI * 2);
      ctx.fill();

      ctx.fillStyle = primaryGroup === "ekf" ? "#FFFFFF" : C_EKF;
      ctx.beginPath();
      ctx.arc(fx, fy, 3.2, 0, Math.PI * 2);
      ctx.fill();
      ctx.restore();

      // Active time pill on ruler
      const tTxt = fmtClock(focusT);
      ctx.font = '700 8.8px "Plus Jakarta Sans", sans-serif';
      const tw = ctx.measureText(tTxt).width + 10;
      const pxPill = Math.max(padL, Math.min(padL + plotW - tw, fx - tw * 0.5));
      roundRectPath(ctx, pxPill, rulerY + 5, tw, 14, 5);
      ctx.fillStyle = dark ? "rgba(255, 255, 255, 0.13)" : "rgba(255, 253, 250, 0.90)";
      ctx.fill();
      ctx.fillStyle = dark ? "#F8F7F4" : C_INK;
      ctx.textAlign = "center";
      ctx.textBaseline = "middle";
      ctx.fillText(tTxt, pxPill + tw * 0.5, rulerY + 12.2);

      // Show floating callout badge when hovering this card OR always softly on primary
      if (state.hoverTime !== null && state.hoverCanvas === canvas) {
        let badge = "";
        if (fValE !== null && fValG !== null) {
          const d = fValE - fValG;
          badge = `${d >= 0 ? "+" : ""}${d.toFixed(2)}Δ`;
        }
        const labelEye = `${primaryGroup.toUpperCase()} · ${fmtClock(focusT)}`;
        const valMain = `${fmt(fValPrimary, 2)} ${UNIT_MAP[field] || ""}`;
        drawCalloutPill(ctx, fx, fy, padL, padL + plotW, padT, labelEye, valMain, badge);
      }
    }

    return { type: "series", canvas, padL, padT, plotW, plotH, tMin, tMax };
  }

  function drawMap(canvas, data, primaryGroup, overlay) {
    const ekf = data.ekf || {};
    const gnss = data.gnss || {};
    const refSeries = (ekf.lat && ekf.lat.length > 0) ? ekf : gnss;
    if (!refSeries.lat || refSeries.lat.length === 0) {
      return drawEmptyCanvas(
        canvas,
        state.source === "live" ? "Waiting for GNSSConstellation epoch…" : "No map points"
      );
    }

    const dark = isDarkTheme();
    const { ctx, w, h } = setupHiDpiCanvas(canvas);
    paintReferenceBackdrop(ctx, w, h);

    const refLat = refSeries.lat[0];
    const refLon = refSeries.lon[0];
    const enEkf = buildLocalEN(ekf, refLat, refLon);
    const enGnss = buildLocalEN(gnss, refLat, refLon);

    const showE = primaryGroup === "ekf" || overlay;
    const showG = primaryGroup === "gnss" || overlay;

    let minE = Infinity, maxE = -Infinity, minN = Infinity, maxN = -Infinity;
    const expand = (en) => {
      for (let i = 0; i < en.e.length; i++) {
        if (en.e[i] < minE) minE = en.e[i];
        if (en.e[i] > maxE) maxE = en.e[i];
        if (en.n[i] < minN) minN = en.n[i];
        if (en.n[i] > maxN) maxN = en.n[i];
      }
    };
    if (showE) expand(enEkf);
    if (showG) expand(enGnss);

    const padL = 36, padR = 12, padT = 18, padB = 22;
    const plotW = Math.max(10, w - padL - padR);
    const plotH = Math.max(10, h - padT - padB);
    const spanE = Math.max(4, maxE - minE);
    const spanN = Math.max(4, maxN - minN);
    const scale = Math.min(plotW / (spanE * 1.28), plotH / (spanN * 1.28));
    const midE = (minE + maxE) * 0.5;
    const midN = (minN + maxN) * 0.5;
    const toX = (ev) => padL + plotW * 0.5 + (ev - midE) * scale;
    const toY = (nv) => padT + plotH * 0.5 - (nv - midN) * scale;

    // Subtle cross grid
    ctx.strokeStyle = dark ? "rgba(255, 255, 255, 0.10)" : "rgba(255, 255, 255, 0.24)";
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(padL + plotW * 0.5, padT);
    ctx.lineTo(padL + plotW * 0.5, padT + plotH);
    ctx.moveTo(padL, padT + plotH * 0.5);
    ctx.lineTo(padL + plotW, padT + plotH * 0.5);
    ctx.stroke();

    // Origin + N indicator
    ctx.fillStyle = dark ? "rgba(235, 230, 220, 0.60)" : "rgba(68, 54, 42, 0.78)";
    ctx.font = '600 9px "Plus Jakarta Sans", sans-serif';
    ctx.textAlign = "left";
    ctx.textBaseline = "top";
    ctx.fillText(`${refLat.toFixed(5)}°, ${refLon.toFixed(5)}°`, padL - 26, 5);
    ctx.textAlign = "right";
    ctx.font = '700 9.5px "Plus Jakarta Sans", sans-serif';
    ctx.fillText("N ↑", w - 10, 5);

    ctx.save();
    ctx.beginPath();
    ctx.rect(padL - 4, padT, plotW + 8, plotH);
    ctx.clip();

    // Crisp WHITE GNSS trajectory & points
    if (showG && enGnss.e.length > 0) {
      ctx.save();
      ctx.strokeStyle = C_GNSS;
      ctx.lineWidth = primaryGroup === "gnss" ? 1.8 : 1.3;
      ctx.shadowColor = C_GNSS_SHADOW;
      ctx.shadowBlur = 4;
      ctx.beginPath();
      for (let i = 0; i < enGnss.e.length; i++) {
        const x = toX(enGnss.e[i]);
        const y = toY(enGnss.n[i]);
        if (i === 0) ctx.moveTo(x, y);
        else ctx.lineTo(x, y);
      }
      ctx.stroke();
      ctx.shadowColor = "transparent";
      ctx.fillStyle = "rgba(255, 255, 255, 0.88)";
      const step = enGnss.e.length > 100 ? Math.ceil(enGnss.e.length / 100) : 1;
      for (let i = 0; i < enGnss.e.length; i += step) {
        ctx.beginPath();
        ctx.arc(toX(enGnss.e[i]), toY(enGnss.n[i]), 1.6, 0, Math.PI * 2);
        ctx.fill();
      }
      ctx.restore();
    }

    // Glowing ORANGE EKF trajectory
    if (showE && enEkf.e.length > 0) {
      ctx.save();
      ctx.lineJoin = "round";
      ctx.lineCap = "round";
      ctx.strokeStyle = C_EKF_GLOW;
      ctx.lineWidth = primaryGroup === "ekf" ? 5.0 : 3.2;
      ctx.beginPath();
      for (let i = 0; i < enEkf.e.length; i++) {
        const x = toX(enEkf.e[i]);
        const y = toY(enEkf.n[i]);
        if (i === 0) ctx.moveTo(x, y);
        else ctx.lineTo(x, y);
      }
      ctx.stroke();
      ctx.strokeStyle = C_EKF;
      ctx.lineWidth = primaryGroup === "ekf" ? 2.2 : 1.5;
      ctx.stroke();
      ctx.restore();
    }

    // Active dot (hover or latest)
    const mainEn = primaryGroup === "ekf" ? enEkf : enGnss;
    const tArr = (primaryGroup === "ekf" ? ekf.t : gnss.t) || [];
    if (mainEn.e.length > 0) {
      const targetT = state.hoverTime !== null ? state.hoverTime : tArr[tArr.length - 1];
      const pe = interpSeriesAt(tArr, mainEn.e, targetT);
      const pn = interpSeriesAt(tArr, mainEn.n, targetT);
      if (pe !== null && pn !== null) {
        const px = toX(pe);
        const py = toY(pn);
        ctx.fillStyle = "rgba(241, 106, 54, 0.45)";
        ctx.beginPath();
        ctx.arc(px, py, 7, 0, Math.PI * 2);
        ctx.fill();
        ctx.fillStyle = "#FFFFFF";
        ctx.beginPath();
        ctx.arc(px, py, 3, 0, Math.PI * 2);
        ctx.fill();
      }
    }
    ctx.restore();

    // Scale label bottom-left
    ctx.fillStyle = dark ? "rgba(235, 230, 220, 0.54)" : "rgba(68, 54, 42, 0.72)";
    ctx.font = '600 8.8px "Plus Jakarta Sans", sans-serif';
    ctx.textAlign = "left";
    ctx.textBaseline = "bottom";
    ctx.fillText(`ΔE ${spanE.toFixed(0)}m × ΔN ${spanN.toFixed(0)}m`, padL - 26, h - 5);

    return { type: "map", canvas, mainEn, tArr, toX, toY };
  }

  function updateCardSummaries() {
    const data = getActiveData();
    const s = (data && data.stats) || {};
    const statusText = state.source === "dataset"
      ? `PX4 CSV · ${s.gnssUpdates || 0} fixes`
      : `${s.lastFix || "WAIT"} · ${s.gnssUpdates || 0} upd`;

    ["ekf-card-status", "gnss-card-status"].forEach((id) => {
      const node = el(id);
      if (node) node.textContent = statusText;
    });

    const ekfMeta = el("ekf-card-meta");
    if (ekfMeta) {
      ekfMeta.textContent = state.source === "dataset"
        ? `RMSE ${fmt(s.rmseHoriz_m, 2)} m · Alt ${fmt(s.rmseAlt_m, 2)} m · ${fmt(s.duration_s, 0)} s`
        : `Live C++ ESKF · EPH ±${fmt(s.meanEph_m, 1)} m · No-Fix ${s.noFixSteps || 0}`;
    }
    const gnssMeta = el("gnss-card-meta");
    if (gnssMeta) {
      gnssMeta.textContent = state.source === "dataset"
        ? `Raw CSV · EPH ±${fmt(s.meanEph_m, 2)} m · EPV ±${fmt(s.meanEpv_m, 2)} m`
        : `Event-driven GNSSConstellation · ${s.gnssUpdates || 0} fixes`;
    }
  }

  function renderAll() {
    if (!state.showEkf && !state.showGnss) return;
    const data = getActiveData();
    state.chartMetas = [];

    const drawGroup = (grp, subMap) => {
      for (const kind of CHART_KINDS) {
        const slot = el(`ekf-slot-${grp}-${kind}`);
        const visible = Boolean(subMap[kind]);
        if (slot) slot.style.display = visible ? "" : "none";
        if (!visible) continue;
        const cv = slot ? slot.querySelector("canvas") : null;
        if (!cv) continue;
        if (!data || !data.ok) {
          drawEmptyCanvas(cv, state.loading ? "Running C++ ExtendedKF…" : (state.error || "Waiting for data…"));
          continue;
        }
        const meta = kind === "map"
          ? drawMap(cv, data, grp, state.overlay)
          : drawTimeSeries(cv, data, kind, grp, state.overlay);
        if (meta) state.chartMetas.push(meta);
      }
    };

    if (state.showEkf) drawGroup("ekf", state.subEkf);
    if (state.showGnss) drawGroup("gnss", state.subGnss);
    updateCardSummaries();
  }

  function scheduleRedraw() {
    if (state.rafId) return;
    state.rafId = requestAnimationFrame(() => {
      state.rafId = 0;
      renderAll();
    });
  }

  function pushLiveSample(ekfPt, gnssPt, fixLabel) {
    const buf = state.liveBuf;
    buf.ekf.t.push(ekfPt.t);
    buf.ekf.lat.push(ekfPt.lat);
    buf.ekf.lon.push(ekfPt.lon);
    buf.ekf.height.push(ekfPt.height);
    buf.ekf.vN.push(ekfPt.vN);
    buf.ekf.vE.push(ekfPt.vE);
    buf.ekf.vD.push(ekfPt.vD);
    if (buf.ekf.t.length > MAX_LIVE_PTS) {
      for (const k of ["t", "lat", "lon", "height", "vN", "vE", "vD"]) buf.ekf[k].shift();
    }

    if (gnssPt) {
      buf.gnss.t.push(gnssPt.t);
      buf.gnss.lat.push(gnssPt.lat);
      buf.gnss.lon.push(gnssPt.lon);
      buf.gnss.height.push(gnssPt.height);
      buf.gnss.vN.push(gnssPt.vN);
      buf.gnss.vE.push(gnssPt.vE);
      buf.gnss.vD.push(gnssPt.vD);
      buf.gnss.eph.push(gnssPt.eph);
      buf.gnss.epv.push(gnssPt.epv);
      buf.gnss.fixType.push(gnssPt.fixType);
      buf.stats.gnssUpdates++;
      state.liveEphSum += gnssPt.eph;
      state.liveEpvSum += gnssPt.epv;
      buf.stats.meanEph_m = state.liveEphSum / buf.stats.gnssUpdates;
      buf.stats.meanEpv_m = state.liveEpvSum / buf.stats.gnssUpdates;
      if (buf.gnss.t.length > MAX_LIVE_PTS) {
        for (const k of ["t", "lat", "lon", "height", "vN", "vE", "vD", "eph", "epv", "fixType"]) {
          buf.gnss[k].shift();
        }
      }
    } else {
      buf.stats.noFixSteps++;
    }
    buf.stats.lastFix = fixLabel;
    if (buf.ekf.t.length >= 2) {
      buf.stats.duration_s = buf.ekf.t[buf.ekf.t.length - 1] - buf.ekf.t[0];
    }
  }

  async function resetLive(kin) {
    state.liveBuf = makeEmptyBuffer();
    state.liveInitialized = false;
    state.liveLastT = null;
    state.liveWallLastMs = 0;
    state.liveEphSum = 0;
    state.liveEpvSum = 0;
    state.hoverTime = null;
    if (kin) {
      try {
        await fetch("/api/ekf/live/reset", {
          method: "POST",
          headers: { "Content-Type": "application/json" },
          body: JSON.stringify(kin)
        });
        state.liveInitialized = true;
        state.liveLastT = kin.t;
        state.liveWallLastMs = performance.now();
      } catch (_e) {}
    }
    scheduleRedraw();
  }

  async function onGnssSolution(ev) {
    const sol = ev && ev.detail;
    if (!sol || !sol.ok) return;
    if (!state.showEkf && !state.showGnss) return;
    if (state.source !== "live") return;
    if (state.liveStepInFlight) return;

    const kin = sol.kinematics || null;
    if (!kin) return;

    const rawFix = sol.fixType;
    let fixNum = 0;
    if (typeof rawFix === "number" && Number.isFinite(rawFix)) {
      fixNum = Math.round(rawFix);
    } else {
      const sFix = String(rawFix || "");
      const parsed = parseInt(sFix, 10);
      if (Number.isFinite(parsed)) fixNum = parsed;
      else if (sFix.includes("3D")) fixNum = 3;
      else if (sFix.includes("2D")) fixNum = 2;
    }
    const fixStr = fixNum >= 3 ? "3D FIX" : fixNum === 2 ? "2D FIX" : "NO FIX";
    const eph = Number.isFinite(sol.ephTotal) && sol.ephTotal > 0 ? Number(sol.ephTotal) : 2.5;
    const epv = Number.isFinite(sol.epvTotal) && sol.epvTotal > 0 ? Number(sol.epvTotal) : 5.0;

    state.liveStepInFlight = true;
    try {
      const nowMs = performance.now();
      if (!state.liveInitialized) {
        await fetch("/api/ekf/live/reset", {
          method: "POST",
          headers: { "Content-Type": "application/json" },
          body: JSON.stringify({
            t: kin.t,
            latDeg: kin.latDeg,
            lonDeg: kin.lonDeg,
            altMsl: kin.altMsl,
            vN: kin.vN,
            vE: kin.vE,
            vD: kin.vD,
            rollDeg: kin.rollDeg,
            pitchDeg: kin.pitchDeg,
            yawDeg: kin.yawDeg,
            eph,
            epv
          })
        });
        state.liveInitialized = true;
        state.liveLastT = kin.t;
        state.liveWallLastMs = nowMs;
      }

      const rawDtT = kin.t - (state.liveLastT !== null ? state.liveLastT : kin.t);
      const wallDt = state.liveWallLastMs > 0 ? (nowMs - state.liveWallLastMs) * 0.001 : 0.65;
      const dt = (kin.hasMission && kin.status === "running" && rawDtT > 0.01)
        ? Math.min(5.0, rawDtT)
        : Math.max(0.05, Math.min(2.5, wallDt));

      state.liveLastT = kin.t;
      state.liveWallLastMs = nowMs;

      const resp = await fetch("/api/ekf/live/step", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({
          dt,
          t: kin.t,
          latDeg: kin.latDeg,
          lonDeg: kin.lonDeg,
          altMsl: kin.altMsl,
          vN: kin.vN,
          vE: kin.vE,
          vD: kin.vD,
          rollDeg: kin.rollDeg,
          pitchDeg: kin.pitchDeg,
          yawDeg: kin.yawDeg,
          hasGnss: true,
          fixType: fixNum,
          eph,
          epv
        })
      });
      const json = await resp.json();
      if (json && json.ok && json.ekf) {
        pushLiveSample(json.ekf, json.gnss || null, fixStr);
        scheduleRedraw();
      }
    } catch (_e) {
      // Keep UI smooth on transient failure
    } finally {
      state.liveStepInFlight = false;
    }
  }

  async function loadDataset(force) {
    if (state.dataDataset && !force) {
      scheduleRedraw();
      return;
    }
    state.loading = true;
    state.error = "";
    scheduleRedraw();
    try {
      const r = await fetch("/api/ekf/dataset");
      const json = await r.json();
      if (!json || !json.ok) {
        state.error = (json && json.error) || "Failed to load PX4 CSV";
      } else {
        state.dataDataset = json;
      }
    } catch (err) {
      state.error = `CSV error: ${err.message}`;
    } finally {
      state.loading = false;
      scheduleRedraw();
    }
  }

  function syncToolbarButtons() {
    document.querySelectorAll("[data-ekf-src-pill]").forEach((btn) => {
      btn.classList.toggle("active", btn.getAttribute("data-ekf-src-pill") === state.source);
    });
    document.querySelectorAll("[data-ekf-overlay-toggle]").forEach((btn) => {
      btn.classList.toggle("active", state.overlay);
    });
  }

  function setSource(src) {
    if (src !== "live" && src !== "dataset") return;
    state.source = src;
    state.hoverTime = null;
    syncToolbarButtons();
    if (src === "dataset") {
      loadDataset(false);
    } else {
      scheduleRedraw();
      if (window.__drone3d && typeof window.__drone3d.triggerGnssEval === "function") {
        window.__drone3d.triggerGnssEval();
      }
    }
  }

  function bindEvents() {
    window.addEventListener("studio:gnss-solution", onGnssSolution);
    window.addEventListener("studio:ekf-reset", () => {
      if (state.source === "live") resetLive(null);
    });

    document.querySelectorAll("[data-ekf-src-pill]").forEach((btn) => {
      btn.addEventListener("click", (e) => {
        e.stopPropagation();
        setSource(btn.getAttribute("data-ekf-src-pill"));
      });
    });
    document.querySelectorAll("[data-ekf-overlay-toggle]").forEach((btn) => {
      btn.addEventListener("click", (e) => {
        e.stopPropagation();
        state.overlay = !state.overlay;
        syncToolbarButtons();
        scheduleRedraw();
      });
    });
    document.querySelectorAll("[data-ekf-reset-btn]").forEach((btn) => {
      btn.addEventListener("click", (e) => {
        e.stopPropagation();
        if (state.source === "dataset") loadDataset(true);
        else {
          resetLive(null);
          if (window.__drone3d && typeof window.__drone3d.triggerGnssEval === "function") {
            window.__drone3d.triggerGnssEval();
          }
        }
      });
    });

    document.querySelectorAll(".ekf-sub-canvas").forEach((cv) => {
      cv.addEventListener("pointermove", (e) => {
        const meta = state.chartMetas.find((m) => m.canvas === cv);
        if (!meta) return;
        const rect = cv.getBoundingClientRect();
        const mx = e.clientX - rect.left;
        const my = e.clientY - rect.top;
        if (meta.type === "series") {
          if (mx < meta.padL || mx > meta.padL + meta.plotW) return;
          const frac = (mx - meta.padL) / meta.plotW;
          state.hoverTime = meta.tMin + frac * (meta.tMax - meta.tMin);
          state.hoverCanvas = cv;
          scheduleRedraw();
        } else if (meta.type === "map" && meta.mainEn && meta.tArr.length > 0) {
          let best = -1, bestD2 = 22 * 22;
          for (let i = 0; i < meta.mainEn.e.length; i++) {
            const dx = meta.toX(meta.mainEn.e[i]) - mx;
            const dy = meta.toY(meta.mainEn.n[i]) - my;
            const d2 = dx * dx + dy * dy;
            if (d2 < bestD2) { bestD2 = d2; best = i; }
          }
          if (best >= 0) {
            state.hoverTime = meta.tArr[best];
            state.hoverCanvas = cv;
            scheduleRedraw();
          }
        }
      });
      cv.addEventListener("pointerleave", () => {
        state.hoverTime = null;
        state.hoverCanvas = null;
        scheduleRedraw();
      });
    });

    window.addEventListener("resize", () => {
      if (state.showEkf || state.showGnss) scheduleRedraw();
    });
  }

  function init() {
    if (state.initialized) return;
    state.initialized = true;
    bindEvents();
    syncToolbarButtons();
  }

  function syncState(panelState, subState) {
    init();
    state.showEkf = Boolean(panelState && panelState.ekf);
    state.showGnss = Boolean(panelState && panelState.gnssGraph);
    if (subState && subState.ekf) state.subEkf = Object.assign({}, state.subEkf, subState.ekf);
    if (subState && subState.gnss) state.subGnss = Object.assign({}, state.subGnss, subState.gnss);
    syncToolbarButtons();

    if (state.showEkf || state.showGnss) {
      if (state.source === "dataset" && !state.dataDataset) {
        loadDataset(false);
      } else {
        renderAll();
        if (state.source === "live" && window.__drone3d && typeof window.__drone3d.triggerGnssEval === "function") {
          window.__drone3d.triggerGnssEval();
        }
      }
    }
  }

  function getState() {
    const data = getActiveData();
    return {
      initialized: state.initialized,
      showEkf: state.showEkf,
      showGnss: state.showGnss,
      subEkf: Object.assign({}, state.subEkf),
      subGnss: Object.assign({}, state.subGnss),
      source: state.source,
      overlay: state.overlay,
      ekfPoints: data && data.ekf && data.ekf.t ? data.ekf.t.length : 0,
      gnssPoints: data && data.gnss && data.gnss.t ? data.gnss.t.length : 0,
      renderedChartCount: state.chartMetas.length,
      stats: data && data.stats ? data.stats : null
    };
  }

  window.__ekfCharts = {
    init,
    syncState,
    setSource,
    resetLive: () => resetLive(null),
    redraw: scheduleRedraw,
    getState,
    CHART_KINDS,
    TITLE_MAP
  };
})();
