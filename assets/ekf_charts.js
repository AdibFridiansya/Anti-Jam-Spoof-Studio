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
  const C_EKF = "#FF6B2B";
  const C_EKF_GLOW = "rgba(255, 107, 43, 0.48)";
  const C_GNSS = "#FFFFFF";
  const C_GNSS_SHADOW = "rgba(15, 23, 42, 0.32)";
  const C_RULER = "rgba(100, 116, 139, 0.24)";
  const C_LABEL = "#64748B";
  const C_INK = "#1F2937";

  const CHART_KINDS = ["map", "vN", "vE", "vD", "height"];
  const UNIT_MAP = { vN: "m/s", vE: "m/s", vD: "m/s", height: "m", map: "m" };
  const TITLE_MAP = {
    map: "Trajectory Map",
    vN: "Velocity North",
    vE: "Velocity East",
    vD: "Velocity Down",
    height: "Height (Altitude)"
  };
  const Y_AXIS_LABEL = {
    vN: "Velocity North (m/s)",
    vE: "Velocity East (m/s)",
    vD: "Velocity Down (m/s)",
    height: "Altitude (m)"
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
    canvasViews: new WeakMap(),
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
    const dpr = Math.min(window.devicePixelRatio || 1, 1.5);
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

  // Dark Mode: smoked obsidian iOS Liquid Glass.
  // Light Mode: luminous frosted platinum glass (crisp contrast for both #FF6B2B EKF & #FFFFFF GNSS).
  function paintReferenceBackdrop(ctx, w, h) {
    const dark = isDarkTheme();
    roundRectPath(ctx, 0, 0, w, h, 14);
    const bg = ctx.createLinearGradient(0, 0, 0, h);
    if (dark) {
      bg.addColorStop(0, "rgba(18, 22, 28, 0.72)");
      bg.addColorStop(0.58, "rgba(14, 17, 23, 0.78)");
      bg.addColorStop(1, "rgba(11, 14, 19, 0.86)");
    } else {
      bg.addColorStop(0, "rgba(241, 245, 249, 0.84)");
      bg.addColorStop(0.58, "rgba(232, 238, 246, 0.78)");
      bg.addColorStop(1, "rgba(222, 230, 240, 0.84)");
    }
    ctx.fillStyle = bg;
    ctx.fill();

    // Soft Safety Orange radial spotlight near upper-center
    ctx.save();
    roundRectPath(ctx, 0, 0, w, h, 14);
    ctx.clip();
    const glow = ctx.createRadialGradient(w * 0.56, h * 0.34, 8, w * 0.56, h * 0.34, w * 0.55);
    if (dark) {
      glow.addColorStop(0, "rgba(255, 107, 43, 0.14)");
      glow.addColorStop(1, "rgba(255, 107, 43, 0)");
    } else {
      glow.addColorStop(0, "rgba(255, 107, 43, 0.10)");
      glow.addColorStop(1, "rgba(255, 107, 43, 0)");
    }
    ctx.fillStyle = glow;
    ctx.fillRect(0, 0, w, h);
    ctx.restore();

    roundRectPath(ctx, 0.5, 0.5, w - 1, h - 1, 14);
    ctx.strokeStyle = dark ? "rgba(255, 255, 255, 0.12)" : "rgba(255, 255, 255, 0.92)";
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
    const [baseYMin, baseYMax] = niceRange(minV, maxV);
    const baseTMin = tMin;
    const baseTMax = tMax;
    let yMin = baseYMin;
    let yMax = baseYMax;

    const view = state.canvasViews.get(canvas);
    if (view && view.active && view.type === "series") {
      tMin = view.tMin;
      tMax = view.tMax;
      yMin = view.yMin;
      yMax = view.yMax;
    }

    const padL = 42, padR = 14, padT = 22, padB = 34;
    const plotW = Math.max(10, w - padL - padR);
    const plotH = Math.max(10, h - padT - padB);
    const toX = (t) => padL + ((t - tMin) / (tMax - tMin)) * plotW;
    const toY = (v) => padT + ((yMax - v) / (yMax - yMin)) * plotH;

    // Clear Y-axis title at top-left
    ctx.fillStyle = dark ? "rgba(235, 230, 220, 0.72)" : "rgba(44, 36, 30, 0.80)";
    ctx.font = '700 9px "Plus Jakarta Sans", sans-serif';
    ctx.textAlign = "left";
    ctx.textBaseline = "top";
    ctx.fillText(`↑ ${Y_AXIS_LABEL[field] || field}`, padL - 2, 5);

    // Subtle Y-axis labels on left
    ctx.fillStyle = dark ? "rgba(235, 230, 220, 0.56)" : "rgba(68, 54, 42, 0.74)";
    ctx.font = '600 9px "Plus Jakarta Sans", sans-serif';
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
    }

    // 2) GNSS line (crisp white in Dark Mode, slate matching x/y axis in Light Mode)
    const gnssColor = dark ? C_GNSS : C_LABEL;
    const gnssShadow = dark ? C_GNSS_SHADOW : "rgba(15, 23, 42, 0.14)";
    if (showG && gT.length >= 2) {
      ctx.save();
      ctx.strokeStyle = gnssColor;
      ctx.lineWidth = primaryGroup === "gnss" ? 2.0 : 1.45;
      ctx.lineJoin = "round";
      ctx.lineCap = "round";
      ctx.shadowColor = gnssShadow;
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
      ctx.fillStyle = gnssColor;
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

    // Active focus point (hover cursor on THIS canvas OR latest sample)
    const primaryT = primaryGroup === "ekf" ? eT : gT;
    const primaryV = primaryGroup === "ekf" ? eV : gV;
    let focusT = (state.hoverCanvas === canvas) ? state.hoverTime : null;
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
      ctx.fillStyle = dark ? "rgba(235, 230, 220, 0.56)" : "rgba(68, 54, 42, 0.74)";
      ctx.fillText(fmtClock(tv), tx, rulerY + 6);
    }

    // Clear X-axis title at bottom-right
    ctx.fillStyle = dark ? "rgba(235, 230, 220, 0.68)" : "rgba(44, 36, 30, 0.78)";
    ctx.font = '700 8.8px "Plus Jakarta Sans", sans-serif';
    ctx.textAlign = "right";
    ctx.textBaseline = "bottom";
    ctx.fillText("Time (mm:ss) →", padL + plotW, h - 4);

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

    return { type: "series", canvas, padL, padT, plotW, plotH, tMin, tMax, yMin, yMax, baseTMin, baseTMax, baseYMin, baseYMax };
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

    const padL = 48, padR = 14, padT = 24, padB = 34;
    const plotW = Math.max(10, w - padL - padR);
    const plotH = Math.max(10, h - padT - padB);
    const spanE = Math.max(4, maxE - minE);
    const spanN = Math.max(4, maxN - minN);
    const baseScale = Math.min(plotW / (spanE * 1.28), plotH / (spanN * 1.28));
    const baseMidE = (minE + maxE) * 0.5;
    const baseMidN = (minN + maxN) * 0.5;
    let scale = baseScale;
    let midE = baseMidE;
    let midN = baseMidN;
    const mapView = state.canvasViews.get(canvas);
    if (mapView && mapView.active && mapView.type === "map") {
      scale = mapView.scale;
      midE = mapView.midE;
      midN = mapView.midN;
    }
    const toX = (ev) => padL + plotW * 0.5 + (ev - midE) * scale;
    const toY = (nv) => padT + plotH * 0.5 - (nv - midN) * scale;

    // Subtle cross grid + clear L-shaped X/Y axes
    ctx.strokeStyle = dark ? "rgba(255, 255, 255, 0.10)" : "rgba(255, 255, 255, 0.24)";
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(padL + plotW * 0.5, padT);
    ctx.lineTo(padL + plotW * 0.5, padT + plotH);
    ctx.moveTo(padL, padT + plotH * 0.5);
    ctx.lineTo(padL + plotW, padT + plotH * 0.5);
    ctx.stroke();

    ctx.strokeStyle = dark ? "rgba(255, 255, 255, 0.22)" : "rgba(100, 116, 139, 0.34)";
    ctx.beginPath();
    ctx.moveTo(padL, padT);
    ctx.lineTo(padL, padT + plotH);
    ctx.lineTo(padL + plotW, padT + plotH);
    ctx.stroke();

    // Y-axis title (North) & Real-time Drone Lat/Lon (or hovered epoch)
    const activeSeries = (primaryGroup === "ekf" && ekf.lat && ekf.lat.length > 0)
      ? ekf
      : ((gnss.lat && gnss.lat.length > 0) ? gnss : refSeries);
    const activeT = activeSeries.t || [];
    const lastIdx = activeSeries.lat.length - 1;
    let curLat = activeSeries.lat[lastIdx];
    let curLon = activeSeries.lon[lastIdx];
    if (state.hoverTime !== null && state.hoverCanvas === canvas && activeT.length > 0) {
      const hLat = interpSeriesAt(activeT, activeSeries.lat, state.hoverTime);
      const hLon = interpSeriesAt(activeT, activeSeries.lon, state.hoverTime);
      if (hLat !== null && hLon !== null) {
        curLat = hLat;
        curLon = hLon;
      }
    }

    ctx.fillStyle = dark ? "rgba(235, 230, 220, 0.78)" : "rgba(44, 36, 30, 0.84)";
    ctx.font = '700 9px "Plus Jakarta Sans", sans-serif';
    ctx.textAlign = "left";
    ctx.textBaseline = "top";
    ctx.fillText("↑ North (m)", 10, 6);

    ctx.fillStyle = dark ? "rgba(235, 230, 220, 0.74)" : "rgba(44, 36, 30, 0.80)";
    ctx.font = '600 8.8px "Plus Jakarta Sans", sans-serif';
    ctx.textAlign = "right";
    ctx.fillText(`${curLat.toFixed(5)}°, ${curLon.toFixed(5)}°`, padL + plotW, 6);

    // Y-axis (North) numeric ticks in meters
    const halfSpanN = (plotH * 0.5) / scale;
    const halfSpanE = (plotW * 0.5) / scale;
    ctx.fillStyle = dark ? "rgba(235, 230, 220, 0.56)" : "rgba(68, 54, 42, 0.74)";
    ctx.font = '600 8.8px "Plus Jakarta Sans", sans-serif';
    ctx.textAlign = "right";
    ctx.textBaseline = "middle";
    for (const frac of [-0.75, 0, 0.75]) {
      const nv = midN + halfSpanN * frac;
      const py = toY(nv);
      const label = Math.abs(nv) < 0.05 ? "0" : nv.toFixed(Math.abs(halfSpanN) < 15 ? 1 : 0);
      ctx.fillText(label, padL - 5, py);
    }

    // X-axis (East) numeric ticks in meters
    ctx.textAlign = "center";
    ctx.textBaseline = "top";
    for (const frac of [-0.7, 0, 0.7]) {
      const ev = midE + halfSpanE * frac;
      const px = toX(ev);
      const label = Math.abs(ev) < 0.05 ? "0" : ev.toFixed(Math.abs(halfSpanE) < 15 ? 1 : 0);
      ctx.fillText(label, px, padT + plotH + 4);
    }

    // X-axis title (East) at bottom-right
    ctx.fillStyle = dark ? "rgba(235, 230, 220, 0.78)" : "rgba(44, 36, 30, 0.84)";
    ctx.font = '700 9px "Plus Jakarta Sans", sans-serif';
    ctx.textAlign = "right";
    ctx.textBaseline = "bottom";
    ctx.fillText("East (m) →", padL + plotW, h - 4);

    ctx.save();
    ctx.beginPath();
    ctx.rect(padL - 4, padT, plotW + 8, plotH);
    ctx.clip();

    // GNSS trajectory & points (white in Dark Mode, slate matching x/y axis in Light Mode)
    const gnssMapColor = dark ? C_GNSS : C_LABEL;
    const gnssMapPtColor = dark ? "rgba(255, 255, 255, 0.88)" : "rgba(100, 116, 139, 0.88)";
    const gnssMapShadow = dark ? C_GNSS_SHADOW : "rgba(15, 23, 42, 0.14)";
    if (showG && enGnss.e.length > 0) {
      ctx.save();
      ctx.strokeStyle = gnssMapColor;
      ctx.lineWidth = primaryGroup === "gnss" ? 1.8 : 1.3;
      ctx.shadowColor = gnssMapShadow;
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
      ctx.fillStyle = gnssMapPtColor;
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
      const targetT = (state.hoverTime !== null && state.hoverCanvas === canvas) ? state.hoverTime : tArr[tArr.length - 1];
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

    return { type: "map", canvas, mainEn, tArr, toX, toY, padL, padT, plotW, plotH, midE, midN, scale, baseMidE, baseMidN, baseScale };
  }

  function updateCardSummaries() {
    // Status badges & Live C++ subtitle removed per UI design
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
      let panState = null;

      cv.addEventListener("wheel", (e) => {
        e.preventDefault();
        e.stopPropagation();
        const meta = state.chartMetas.find((m) => m.canvas === cv);
        if (!meta) return;
        const rect = cv.getBoundingClientRect();
        const mx = e.clientX - rect.left;
        const my = e.clientY - rect.top;
        const factor = Math.exp(-e.deltaY * 0.0014);

        if (meta.type === "series") {
          const baseTSpan = Math.max(1e-3, meta.baseTMax - meta.baseTMin);
          const baseYSpan = Math.max(1e-6, meta.baseYMax - meta.baseYMin);
          const curTSpan = Math.max(1e-6, meta.tMax - meta.tMin);
          const curYSpan = Math.max(1e-6, meta.yMax - meta.yMin);
          const newTSpan = Math.max(baseTSpan / 40, Math.min(baseTSpan, curTSpan / factor));
          const newYSpan = Math.max(baseYSpan / 40, Math.min(baseYSpan, curYSpan / factor));

          if (newTSpan >= baseTSpan * 0.995 && newYSpan >= baseYSpan * 0.995) {
            state.canvasViews.delete(cv);
            scheduleRedraw();
            return;
          }
          const fx = Math.max(0, Math.min(1, (mx - meta.padL) / Math.max(1, meta.plotW)));
          const fy = Math.max(0, Math.min(1, (my - meta.padT) / Math.max(1, meta.plotH)));
          const tAnchor = meta.tMin + fx * curTSpan;
          const yAnchor = meta.yMax - fy * curYSpan;
          const newTMin = tAnchor - fx * newTSpan;
          const newYMax = yAnchor + fy * newYSpan;
          state.canvasViews.set(cv, {
            active: true,
            type: "series",
            tMin: newTMin,
            tMax: newTMin + newTSpan,
            yMin: newYMax - newYSpan,
            yMax: newYMax,
          });
          scheduleRedraw();
        } else if (meta.type === "map") {
          const minS = meta.baseScale * 0.25;
          const maxS = meta.baseScale * 40;
          const newScale = Math.max(minS, Math.min(maxS, meta.scale * factor));
          const cx = meta.padL + meta.plotW * 0.5;
          const cy = meta.padT + meta.plotH * 0.5;
          const eAnchor = meta.midE + (mx - cx) / meta.scale;
          const nAnchor = meta.midN - (my - cy) / meta.scale;
          state.canvasViews.set(cv, {
            active: true,
            type: "map",
            scale: newScale,
            midE: eAnchor - (mx - cx) / newScale,
            midN: nAnchor + (my - cy) / newScale,
          });
          scheduleRedraw();
        }
      }, { passive: false });

      const onPanMove = (e) => {
        if (!panState || e.pointerId !== panState.pid) return;
        const dx = e.clientX - panState.lastX;
        const dy = e.clientY - panState.lastY;
        panState.lastX = e.clientX;
        panState.lastY = e.clientY;
        if (dx === 0 && dy === 0) return;
        panState.moved = true;
        const meta = state.chartMetas.find((m) => m.canvas === cv);
        if (!meta) return;

        if (meta.type === "series") {
          const curTSpan = Math.max(1e-6, meta.tMax - meta.tMin);
          const curYSpan = Math.max(1e-6, meta.yMax - meta.yMin);
          const dt = -(dx / Math.max(1, meta.plotW)) * curTSpan;
          const dyVal = (dy / Math.max(1, meta.plotH)) * curYSpan;
          state.canvasViews.set(cv, {
            active: true,
            type: "series",
            tMin: meta.tMin + dt,
            tMax: meta.tMax + dt,
            yMin: meta.yMin + dyVal,
            yMax: meta.yMax + dyVal,
          });
          scheduleRedraw();
        } else if (meta.type === "map") {
          state.canvasViews.set(cv, {
            active: true,
            type: "map",
            scale: meta.scale,
            midE: meta.midE - dx / meta.scale,
            midN: meta.midN + dy / meta.scale,
          });
          scheduleRedraw();
        }
      };

      const onPanEnd = (e) => {
        if (!panState || (e && e.pointerId !== undefined && e.pointerId !== panState.pid)) return;
        panState = null;
        cv.style.cursor = "grab";
        window.removeEventListener("pointermove", onPanMove);
        window.removeEventListener("pointerup", onPanEnd);
        window.removeEventListener("pointercancel", onPanEnd);
        window.removeEventListener("blur", onPanEnd);
      };

      cv.addEventListener("pointerdown", (e) => {
        if (e.button !== 0) return;
        e.preventDefault();
        e.stopPropagation();
        panState = { pid: e.pointerId, lastX: e.clientX, lastY: e.clientY, moved: false };
        cv.style.cursor = "grabbing";
        window.addEventListener("pointermove", onPanMove);
        window.addEventListener("pointerup", onPanEnd);
        window.addEventListener("pointercancel", onPanEnd);
        window.addEventListener("blur", onPanEnd);
      });

      cv.addEventListener("dblclick", (e) => {
        e.stopPropagation();
        state.canvasViews.delete(cv);
        scheduleRedraw();
      });

      cv.addEventListener("pointermove", (e) => {
        if (!panState) cv.style.cursor = "grab";
        if (panState && panState.moved) return;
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
        if (!panState) cv.style.cursor = "";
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
