/**
 * Anti Jam-Spoof Studio — EKF & GNSS Telemetry Graph Suite
 * Renders two distinct graph groups (EKF and GNSS), each with:
 *   1. Trajectory Map (Lat/Lon · Local East-North meters)
 *   2. Velocity vN (North, m/s)
 *   3. Velocity vE (East, m/s)
 *   4. Velocity vD (Down, m/s)
 *   5. Height (Altitude, m)
 *
 * Data is computed directly by the user's C++ ExtendedKF (studio/ekf_bridge.exe).
 * Zero external charting libraries — lightweight HiDPI Canvas 2D for 500 MB iGPU.
 */
(function () {
  "use strict";

  const C_EKF = "#F16A36";
  const C_EKF_FILL = "rgba(241, 106, 54, 0.14)";
  const C_GNSS = "#0284C7";
  const C_GNSS_DOT = "rgba(2, 132, 199, 0.72)";
  const C_GNSS_FILL = "rgba(2, 132, 199, 0.10)";
  const C_GRID = "rgba(120, 113, 108, 0.16)";
  const C_AXIS = "rgba(120, 113, 108, 0.42)";
  const C_TEXT = "#78716C";
  const C_INK = "#1C1917";
  const C_PLAYHEAD = "#D94C18";
  const C_HOVER = "rgba(28, 25, 23, 0.45)";
  const C_ZERO = "rgba(28, 25, 23, 0.22)";

  const state = {
    initialized: false,
    showEkf: false,
    showGnss: false,
    source: "mission", // "mission" | "dataset"
    overlayCompare: true,
    loading: false,
    error: "",
    dataMission: null,
    dataDataset: null,
    missionSig: "",
    hoverTime: null,
    maximized: false,
    rafId: 0,
    playheadTimer: 0,
    lastElapsed: -1,
    charts: [] // metadata for hit-testing & redraw
  };

  function el(id) {
    return document.getElementById(id);
  }

  function getActiveData() {
    return state.source === "dataset" ? state.dataDataset : state.dataMission;
  }

  function hasMissionTimeline() {
    if (!window.__drone3d || typeof window.__drone3d.getTimelineSnapshot !== "function") {
      return false;
    }
    const snap = window.__drone3d.getTimelineSnapshot();
    return Boolean(snap && Array.isArray(snap.poses) && snap.poses.length >= 2);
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

  function fmt(v, digits) {
    if (typeof v !== "number" || !Number.isFinite(v)) return "—";
    return v.toFixed(digits);
  }

  function fmtTime(sec) {
    const s = Math.max(0, Number(sec) || 0);
    const mm = Math.floor(s / 60);
    const ss = s - mm * 60;
    return `${String(mm).padStart(2, "0")}:${ss.toFixed(1).padStart(4, "0")}`;
  }

  function niceRange(minV, maxV, padFrac) {
    if (!Number.isFinite(minV) || !Number.isFinite(maxV)) return [-1, 1];
    if (Math.abs(maxV - minV) < 1e-4) {
      const d = Math.max(0.5, Math.abs(minV) * 0.1);
      return [minV - d, maxV + d];
    }
    const span = maxV - minV;
    const pad = span * (padFrac != null ? padFrac : 0.12);
    return [minV - pad, maxV + pad];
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
    const w = Math.max(60, Math.round(rect.width));
    const h = Math.max(60, Math.round(rect.height));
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

  function drawMapCanvas(canvas, data, primaryGroup, overlay) {
    const { ctx, w, h } = setupHiDpiCanvas(canvas);
    const ekf = data.ekf || {};
    const gnss = data.gnss || {};
    const refSeries = (ekf.lat && ekf.lat.length > 0) ? ekf : gnss;
    if (!refSeries.lat || refSeries.lat.length === 0) {
      drawEmptyMessage(ctx, w, h, "No trajectory points");
      return null;
    }

    const refLat = refSeries.lat[0];
    const refLon = refSeries.lon[0];
    const enEkf = buildLocalEN(ekf, refLat, refLon);
    const enGnss = buildLocalEN(gnss, refLat, refLon);

    const showE = primaryGroup === "ekf" || overlay;
    const showG = primaryGroup === "gnss" || overlay;

    let minE = Infinity, maxE = -Infinity, minN = Infinity, maxN = -Infinity;
    const expandBounds = (en) => {
      for (let i = 0; i < en.e.length; i++) {
        if (en.e[i] < minE) minE = en.e[i];
        if (en.e[i] > maxE) maxE = en.e[i];
        if (en.n[i] < minN) minN = en.n[i];
        if (en.n[i] > maxN) maxN = en.n[i];
      }
    };
    if (showE) expandBounds(enEkf);
    if (showG) expandBounds(enGnss);
    if (!Number.isFinite(minE)) {
      drawEmptyMessage(ctx, w, h, "No trajectory points");
      return null;
    }

    const padL = 44, padR = 16, padT = 18, padB = 26;
    const plotW = Math.max(10, w - padL - padR);
    const plotH = Math.max(10, h - padT - padB);
    const spanE = Math.max(2, maxE - minE);
    const spanN = Math.max(2, maxN - minN);
    const padFrac = 0.12;
    const rawW = spanE * (1 + padFrac * 2);
    const rawH = spanN * (1 + padFrac * 2);
    const scale = Math.min(plotW / rawW, plotH / rawH);
    const midE = (minE + maxE) * 0.5;
    const midN = (minN + maxN) * 0.5;

    const toX = (ev) => padL + plotW * 0.5 + (ev - midE) * scale;
    const toY = (nv) => padT + plotH * 0.5 - (nv - midN) * scale;

    // Subtle warm plot background grid
    ctx.strokeStyle = C_GRID;
    ctx.lineWidth = 1;
    ctx.beginPath();
    for (let i = 0; i <= 4; i++) {
      const gx = padL + (plotW * i) / 4;
      const gy = padT + (plotH * i) / 4;
      ctx.moveTo(gx, padT);
      ctx.lineTo(gx, padT + plotH);
      ctx.moveTo(padL, gy);
      ctx.lineTo(padL + plotW, gy);
    }
    ctx.stroke();

    // Axis border
    ctx.strokeStyle = C_AXIS;
    ctx.lineWidth = 1;
    ctx.strokeRect(padL, padT, plotW, plotH);

    // Axis tick labels (East / North meters relative to origin)
    ctx.fillStyle = C_TEXT;
    ctx.font = '10px "Plus Jakarta Sans", sans-serif';
    ctx.textAlign = "center";
    ctx.textBaseline = "top";
    for (let i = 0; i <= 4; i += 2) {
      const px = padL + (plotW * i) / 4;
      const ev = midE + (px - (padL + plotW * 0.5)) / scale;
      ctx.fillText(`${ev.toFixed(0)}m`, px, padT + plotH + 6);
    }
    ctx.textAlign = "right";
    ctx.textBaseline = "middle";
    for (let i = 0; i <= 4; i += 2) {
      const py = padT + (plotH * i) / 4;
      const nv = midN - (py - (padT + plotH * 0.5)) / scale;
      ctx.fillText(`${nv.toFixed(0)}m`, padL - 6, py);
    }

    // Subtle N compass arrow at top-right inside map
    ctx.fillStyle = C_INK;
    ctx.font = '700 10px "Plus Jakarta Sans", sans-serif';
    ctx.textAlign = "center";
    ctx.textBaseline = "top";
    ctx.fillText("N ↑", padL + plotW - 14, padT + 6);

    // Origin Lat/Lon subtitle at top-left
    ctx.fillStyle = C_TEXT;
    ctx.font = '500 9.5px "Plus Jakarta Sans", sans-serif';
    ctx.textAlign = "left";
    ctx.textBaseline = "top";
    ctx.fillText(`Origin ${refLat.toFixed(5)}°, ${refLon.toFixed(5)}°`, padL + 6, padT + 5);

    // Clip paths to plot area
    ctx.save();
    ctx.beginPath();
    ctx.rect(padL, padT, plotW, plotH);
    ctx.clip();

    // Draw GNSS raw path & dots first (so EKF sits crisply on top in overlay)
    if (showG && enGnss.e.length > 0) {
      ctx.strokeStyle = primaryGroup === "gnss" ? C_GNSS : "rgba(2, 132, 199, 0.48)";
      ctx.lineWidth = primaryGroup === "gnss" ? 1.8 : 1.15;
      ctx.beginPath();
      for (let i = 0; i < enGnss.e.length; i++) {
        const x = toX(enGnss.e[i]);
        const y = toY(enGnss.n[i]);
        if (i === 0) ctx.moveTo(x, y);
        else ctx.lineTo(x, y);
      }
      ctx.stroke();

      ctx.fillStyle = C_GNSS_DOT;
      const step = enGnss.e.length > 180 ? Math.ceil(enGnss.e.length / 180) : 1;
      for (let i = 0; i < enGnss.e.length; i += step) {
        ctx.beginPath();
        ctx.arc(toX(enGnss.e[i]), toY(enGnss.n[i]), primaryGroup === "gnss" ? 2.1 : 1.6, 0, Math.PI * 2);
        ctx.fill();
      }
    }

    // Draw EKF smoothed path
    if (showE && enEkf.e.length > 0) {
      ctx.strokeStyle = primaryGroup === "ekf" ? C_EKF : "rgba(241, 106, 54, 0.65)";
      ctx.lineWidth = primaryGroup === "ekf" ? 2.2 : 1.5;
      ctx.lineJoin = "round";
      ctx.lineCap = "round";
      ctx.beginPath();
      for (let i = 0; i < enEkf.e.length; i++) {
        const x = toX(enEkf.e[i]);
        const y = toY(enEkf.n[i]);
        if (i === 0) ctx.moveTo(x, y);
        else ctx.lineTo(x, y);
      }
      ctx.stroke();
    }

    // Start (green ring) & End (dark square) markers on primary series
    const mainEn = primaryGroup === "ekf" ? enEkf : enGnss;
    if (mainEn.e.length > 0) {
      const sx = toX(mainEn.e[0]);
      const sy = toY(mainEn.n[0]);
      ctx.fillStyle = "#16A34A";
      ctx.beginPath();
      ctx.arc(sx, sy, 4, 0, Math.PI * 2);
      ctx.fill();
      ctx.strokeStyle = "#FFFFFF";
      ctx.lineWidth = 1.5;
      ctx.stroke();

      const lx = toX(mainEn.e[mainEn.e.length - 1]);
      const ly = toY(mainEn.n[mainEn.n.length - 1]);
      ctx.fillStyle = C_INK;
      ctx.fillRect(lx - 3.5, ly - 3.5, 7, 7);
    }

    // Playhead marker (in Active Mission mode)
    const playT = getPlayheadTime();
    if (playT !== null) {
      const pe = primaryGroup === "ekf"
        ? interpSeriesAt(ekf.t, enEkf.e, playT)
        : interpSeriesAt(gnss.t, enGnss.e, playT);
      const pn = primaryGroup === "ekf"
        ? interpSeriesAt(ekf.t, enEkf.n, playT)
        : interpSeriesAt(gnss.t, enGnss.n, playT);
      if (pe !== null && pn !== null) {
        const px = toX(pe);
        const py = toY(pn);
        ctx.fillStyle = primaryGroup === "ekf" ? C_EKF : C_GNSS;
        ctx.beginPath();
        ctx.arc(px, py, 5.5, 0, Math.PI * 2);
        ctx.fill();
        ctx.strokeStyle = "#FFFFFF";
        ctx.lineWidth = 2;
        ctx.stroke();
      }
    }

    // Hover marker
    if (state.hoverTime !== null) {
      if (showG) {
        const ge = interpSeriesAt(gnss.t, enGnss.e, state.hoverTime);
        const gn = interpSeriesAt(gnss.t, enGnss.n, state.hoverTime);
        if (ge !== null && gn !== null) {
          ctx.fillStyle = C_GNSS;
          ctx.beginPath();
          ctx.arc(toX(ge), toY(gn), 4.2, 0, Math.PI * 2);
          ctx.fill();
          ctx.strokeStyle = "#FFF";
          ctx.lineWidth = 1.5;
          ctx.stroke();
        }
      }
      if (showE) {
        const ee = interpSeriesAt(ekf.t, enEkf.e, state.hoverTime);
        const en = interpSeriesAt(ekf.t, enEkf.n, state.hoverTime);
        if (ee !== null && en !== null) {
          ctx.fillStyle = C_EKF;
          ctx.beginPath();
          ctx.arc(toX(ee), toY(en), 4.6, 0, Math.PI * 2);
          ctx.fill();
          ctx.strokeStyle = "#FFF";
          ctx.lineWidth = 1.5;
          ctx.stroke();
        }
      }
    }

    ctx.restore();

    return { type: "map", padL, padT, plotW, plotH, toX, toY, mainEn, tArr: (primaryGroup === "ekf" ? ekf.t : gnss.t) || [] };
  }

  function drawTimeSeriesCanvas(canvas, data, field, primaryGroup, overlay) {
    const { ctx, w, h } = setupHiDpiCanvas(canvas);
    const ekf = data.ekf || {};
    const gnss = data.gnss || {};
    const showE = primaryGroup === "ekf" || overlay;
    const showG = primaryGroup === "gnss" || overlay;

    const eT = ekf.t || [];
    const eV = ekf[field] || [];
    const gT = gnss.t || [];
    const gV = gnss[field] || [];

    let tMax = 1;
    if (eT.length > 0) tMax = Math.max(tMax, eT[eT.length - 1]);
    if (gT.length > 0) tMax = Math.max(tMax, gT[gT.length - 1]);

    let minV = Infinity, maxV = -Infinity;
    const scan = (arr) => {
      for (let i = 0; i < arr.length; i++) {
        const v = arr[i];
        if (!Number.isFinite(v)) continue;
        if (v < minV) minV = v;
        if (v > maxV) maxV = v;
      }
    };
    if (showE) scan(eV);
    if (showG) scan(gV);
    if (!Number.isFinite(minV)) {
      drawEmptyMessage(ctx, w, h, "No samples");
      return null;
    }

    const [yMin, yMax] = niceRange(minV, maxV, 0.14);
    const padL = 46, padR = 12, padT = 12, padB = 22;
    const plotW = Math.max(10, w - padL - padR);
    const plotH = Math.max(10, h - padT - padB);

    const toX = (t) => padL + (t / tMax) * plotW;
    const toY = (v) => padT + ((yMax - v) / (yMax - yMin)) * plotH;

    // Grid
    ctx.strokeStyle = C_GRID;
    ctx.lineWidth = 1;
    ctx.beginPath();
    for (let i = 0; i <= 3; i++) {
      const gy = padT + (plotH * i) / 3;
      ctx.moveTo(padL, gy);
      ctx.lineTo(padL + plotW, gy);
    }
    for (let i = 0; i <= 4; i++) {
      const gx = padL + (plotW * i) / 4;
      ctx.moveTo(gx, padT);
      ctx.lineTo(gx, padT + plotH);
    }
    ctx.stroke();

    // Zero baseline for velocity plots
    if (field !== "height" && yMin < 0 && yMax > 0) {
      const zy = toY(0);
      ctx.save();
      ctx.strokeStyle = C_ZERO;
      ctx.setLineDash([4, 3]);
      ctx.beginPath();
      ctx.moveTo(padL, zy);
      ctx.lineTo(padL + plotW, zy);
      ctx.stroke();
      ctx.restore();
    }

    ctx.strokeStyle = C_AXIS;
    ctx.lineWidth = 1;
    ctx.strokeRect(padL, padT, plotW, plotH);

    // Y labels
    ctx.fillStyle = C_TEXT;
    ctx.font = '10px "Plus Jakarta Sans", sans-serif';
    ctx.textAlign = "right";
    ctx.textBaseline = "middle";
    for (let i = 0; i <= 3; i++) {
      const gy = padT + (plotH * i) / 3;
      const val = yMax - ((yMax - yMin) * i) / 3;
      ctx.fillText(val.toFixed(Math.abs(yMax - yMin) < 4 ? 2 : 1), padL - 6, gy);
    }

    // X time labels
    ctx.textAlign = "center";
    ctx.textBaseline = "top";
    for (let i = 0; i <= 4; i++) {
      const gx = padL + (plotW * i) / 4;
      const tv = (tMax * i) / 4;
      ctx.fillText(`${tv.toFixed(0)}s`, gx, padT + plotH + 5);
    }

    ctx.save();
    ctx.beginPath();
    ctx.rect(padL, padT, plotW, plotH);
    ctx.clip();

    const drawLine = (tArr, vArr, stroke, fill, width, drawDots) => {
      if (!tArr || tArr.length < 2) return;
      if (fill) {
        ctx.fillStyle = fill;
        ctx.beginPath();
        ctx.moveTo(toX(tArr[0]), padT + plotH);
        for (let i = 0; i < tArr.length; i++) ctx.lineTo(toX(tArr[i]), toY(vArr[i]));
        ctx.lineTo(toX(tArr[tArr.length - 1]), padT + plotH);
        ctx.closePath();
        ctx.fill();
      }
      ctx.strokeStyle = stroke;
      ctx.lineWidth = width;
      ctx.lineJoin = "round";
      ctx.beginPath();
      for (let i = 0; i < tArr.length; i++) {
        const x = toX(tArr[i]);
        const y = toY(vArr[i]);
        if (i === 0) ctx.moveTo(x, y);
        else ctx.lineTo(x, y);
      }
      ctx.stroke();

      if (drawDots) {
        ctx.fillStyle = stroke;
        const step = tArr.length > 120 ? Math.ceil(tArr.length / 120) : 1;
        for (let i = 0; i < tArr.length; i += step) {
          ctx.beginPath();
          ctx.arc(toX(tArr[i]), toY(vArr[i]), 1.6, 0, Math.PI * 2);
          ctx.fill();
        }
      }
    };

    if (showG) {
      drawLine(
        gT,
        gV,
        primaryGroup === "gnss" ? C_GNSS : "rgba(2, 132, 199, 0.50)",
        primaryGroup === "gnss" ? C_GNSS_FILL : null,
        primaryGroup === "gnss" ? 1.6 : 1.05,
        primaryGroup === "gnss"
      );
    }
    if (showE) {
      drawLine(
        eT,
        eV,
        primaryGroup === "ekf" ? C_EKF : "rgba(241, 106, 54, 0.65)",
        primaryGroup === "ekf" ? C_EKF_FILL : null,
        primaryGroup === "ekf" ? 2.0 : 1.25,
        false
      );
    }

    // Playhead vertical line (Active Mission sync)
    const playT = getPlayheadTime();
    if (playT !== null && playT >= 0 && playT <= tMax) {
      const px = toX(playT);
      ctx.strokeStyle = C_PLAYHEAD;
      ctx.lineWidth = 1.5;
      ctx.beginPath();
      ctx.moveTo(px, padT);
      ctx.lineTo(px, padT + plotH);
      ctx.stroke();
    }

    // Synchronized hover crosshair + dot
    if (state.hoverTime !== null && state.hoverTime >= 0 && state.hoverTime <= tMax) {
      const hx = toX(state.hoverTime);
      ctx.save();
      ctx.strokeStyle = C_HOVER;
      ctx.setLineDash([3, 3]);
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.moveTo(hx, padT);
      ctx.lineTo(hx, padT + plotH);
      ctx.stroke();
      ctx.restore();

      if (showG) {
        const gv = interpSeriesAt(gT, gV, state.hoverTime);
        if (gv !== null) {
          ctx.fillStyle = C_GNSS;
          ctx.beginPath();
          ctx.arc(hx, toY(gv), 3.2, 0, Math.PI * 2);
          ctx.fill();
        }
      }
      if (showE) {
        const ev = interpSeriesAt(eT, eV, state.hoverTime);
        if (ev !== null) {
          ctx.fillStyle = C_EKF;
          ctx.beginPath();
          ctx.arc(hx, toY(ev), 3.6, 0, Math.PI * 2);
          ctx.fill();
          ctx.strokeStyle = "#FFFFFF";
          ctx.lineWidth = 1.2;
          ctx.stroke();
        }
      }
    }

    ctx.restore();

    return { type: "series", padL, padT, plotW, plotH, tMax };
  }

  function drawEmptyMessage(ctx, w, h, msg) {
    ctx.fillStyle = C_TEXT;
    ctx.font = '500 11px "Plus Jakarta Sans", sans-serif';
    ctx.textAlign = "center";
    ctx.textBaseline = "middle";
    ctx.fillText(msg, w * 0.5, h * 0.5);
  }

  function getPlayheadTime() {
    if (state.source !== "mission") return null;
    if (!window.__drone3d || typeof window.__drone3d.getState !== "function") return null;
    const st = window.__drone3d.getState();
    if (!st || !st.totalDuration) return null;
    return Number(st.elapsed) || 0;
  }

  function updateReadoutBar() {
    const bar = el("ekf-hover-readout");
    if (!bar) return;
    const data = getActiveData();
    if (!data || !data.ok) {
      bar.textContent = state.error || "Hover any chart to inspect exact values";
      return;
    }
    const ekf = data.ekf || {};
    const gnss = data.gnss || {};
    let t = state.hoverTime;
    if (t === null) {
      const p = getPlayheadTime();
      t = p !== null ? p : (ekf.t && ekf.t.length ? ekf.t[ekf.t.length - 1] : 0);
    }
    const prefix = state.hoverTime !== null ? "Cursor" : (state.source === "mission" ? "Playhead" : "End");
    const eH = interpSeriesAt(ekf.t, ekf.height, t);
    const eVn = interpSeriesAt(ekf.t, ekf.vN, t);
    const eVe = interpSeriesAt(ekf.t, ekf.vE, t);
    const eVd = interpSeriesAt(ekf.t, ekf.vD, t);
    const gH = interpSeriesAt(gnss.t, gnss.height, t);
    const gVn = interpSeriesAt(gnss.t, gnss.vN, t);
    const gVe = interpSeriesAt(gnss.t, gnss.vE, t);
    const gVd = interpSeriesAt(gnss.t, gnss.vD, t);

    const parts = [`<b>${prefix} ${fmtTime(t)}</b>`];
    if (state.showEkf) {
      parts.push(`<span class="ekf-tag">EKF</span> vN ${fmt(eVn, 2)} · vE ${fmt(eVe, 2)} · vD ${fmt(eVd, 2)} m/s · H ${fmt(eH, 2)} m`);
    }
    if (state.showGnss) {
      parts.push(`<span class="gnss-tag">GNSS</span> vN ${fmt(gVn, 2)} · vE ${fmt(gVe, 2)} · vD ${fmt(gVd, 2)} m/s · H ${fmt(gH, 2)} m`);
    }
    bar.innerHTML = parts.join(" &nbsp;|&nbsp; ");
  }

  function updateStatsStrip() {
    const strip = el("ekf-stats-strip");
    if (!strip) return;
    const data = getActiveData();
    if (!data || !data.ok || !data.stats) {
      strip.innerHTML = state.loading
        ? '<span class="ekf-kpi">Computing C++ ExtendedKF…</span>'
        : `<span class="ekf-kpi">${state.error || "Ready"}</span>`;
      return;
    }
    const s = data.stats;
    strip.innerHTML = [
      `<span class="ekf-kpi"><em>Engine</em>${s.engine || "C++ ExtendedKF"}</span>`,
      `<span class="ekf-kpi"><em>Duration</em>${fmt(s.duration_s, 1)} s</span>`,
      `<span class="ekf-kpi"><em>IMU / GNSS</em>${s.imuSamples} / ${s.gnssUpdates}</span>`,
      `<span class="ekf-kpi"><em>RMSE Horiz</em>${fmt(s.rmseHoriz_m, 2)} m</span>`,
      `<span class="ekf-kpi"><em>RMSE Alt</em>${fmt(s.rmseAlt_m, 2)} m</span>`,
      `<span class="ekf-kpi"><em>EPH / EPV</em>±${fmt(s.meanEph_m, 2)} / ±${fmt(s.meanEpv_m, 2)} m</span>`
    ].join("");
  }

  function renderAllCharts() {
    const win = el("ekf-graph-window");
    if (!win || !win.classList.contains("visible")) return;

    const ekfSec = el("ekf-group-section");
    const gnssSec = el("gnss-group-section");
    if (ekfSec) ekfSec.classList.toggle("active", state.showEkf);
    if (gnssSec) gnssSec.classList.toggle("active", state.showGnss);

    const statusBadge = el("ekf-source-label");
    const data = getActiveData();
    if (statusBadge) {
      statusBadge.textContent = state.loading
        ? "Running C++ EKF…"
        : (data && data.stats && data.stats.sourceLabel)
        ? data.stats.sourceLabel
        : (state.source === "dataset" ? "PX4 Flight CSV" : "Active 3D Mission");
    }

    updateStatsStrip();

    state.charts = [];
    if (!data || !data.ok) {
      const msg = state.loading ? "Running C++ ExtendedKF…" : (state.error || "No data loaded");
      document.querySelectorAll("#ekf-graph-window canvas[data-chart-group]").forEach((cv) => {
        const { ctx, w, h } = setupHiDpiCanvas(cv);
        drawEmptyMessage(ctx, w, h, msg);
      });
      updateReadoutBar();
      return;
    }

    const overlay = state.overlayCompare;
    const canvases = document.querySelectorAll("#ekf-graph-window canvas[data-chart-group]");
    canvases.forEach((cv) => {
      const grp = cv.getAttribute("data-chart-group");
      const kind = cv.getAttribute("data-chart-kind");
      if (grp === "ekf" && !state.showEkf) return;
      if (grp === "gnss" && !state.showGnss) return;

      const meta = kind === "map"
        ? drawMapCanvas(cv, data, grp, overlay)
        : drawTimeSeriesCanvas(cv, data, kind, grp, overlay);
      if (meta) {
        meta.canvas = cv;
        state.charts.push(meta);
      }
    });

    updateReadoutBar();
  }

  function scheduleRedraw() {
    if (state.rafId) return;
    state.rafId = requestAnimationFrame(() => {
      state.rafId = 0;
      renderAllCharts();
    });
  }

  async function loadDataset(force) {
    if (state.dataDataset && !force) {
      renderAllCharts();
      return;
    }
    state.loading = true;
    state.error = "";
    renderAllCharts();
    try {
      const resp = await fetch("/api/ekf/dataset");
      const json = await resp.json();
      if (!json || !json.ok) {
        state.error = (json && json.error) || "Failed to run C++ EKF on PX4 dataset";
      } else {
        state.dataDataset = json;
      }
    } catch (err) {
      state.error = `Dataset error: ${err.message}`;
    } finally {
      state.loading = false;
      renderAllCharts();
    }
  }

  async function loadMission(force) {
    if (!hasMissionTimeline()) {
      // Automatically switch to PX4 Dataset when no 3D mission is loaded yet
      state.source = "dataset";
      syncToolbarUi();
      await loadDataset(false);
      return;
    }
    const snap = window.__drone3d.getTimelineSnapshot();
    const gnss = typeof window.__drone3d.getGnssSolution === "function"
      ? window.__drone3d.getGnssSolution()
      : null;
    const eph = (gnss && Number.isFinite(gnss.ephTotal) && gnss.ephTotal > 0.3) ? Number(gnss.ephTotal) : 2.2;
    const epv = (gnss && Number.isFinite(gnss.epvTotal) && gnss.epvTotal > 0.6) ? Number(gnss.epvTotal) : 4.5;
    const first = snap.poses[0];
    const last = snap.poses[snap.poses.length - 1];
    const sig = `${snap.poses.length}:${first.lat.toFixed(5)}:${first.lon.toFixed(5)}:${last.t.toFixed(1)}:${eph.toFixed(1)}:${epv.toFixed(1)}`;
    if (!force && state.dataMission && state.missionSig === sig) {
      renderAllCharts();
      return;
    }

    state.loading = true;
    state.error = "";
    renderAllCharts();
    try {
      const resp = await fetch("/api/ekf/mission", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({
          poses: snap.poses,
          eph,
          epv,
          velSigma: 0.25
        })
      });
      const json = await resp.json();
      if (!json || !json.ok) {
        state.error = (json && json.error) || "Failed to run C++ EKF on active mission";
      } else {
        state.dataMission = json;
        state.missionSig = sig;
      }
    } catch (err) {
      state.error = `Mission EKF error: ${err.message}`;
    } finally {
      state.loading = false;
      renderAllCharts();
    }
  }

  async function ensureActiveSourceLoaded(force) {
    if (state.source === "dataset") {
      await loadDataset(force);
    } else {
      await loadMission(force);
    }
  }

  function syncToolbarUi() {
    document.querySelectorAll("[data-ekf-source]").forEach((btn) => {
      btn.classList.toggle("active", btn.getAttribute("data-ekf-source") === state.source);
    });
    const ovBtn = el("ekf-overlay-btn");
    if (ovBtn) ovBtn.classList.toggle("active", state.overlayCompare);
    const titleEl = el("ekf-win-title-text");
    if (titleEl) {
      if (state.showEkf && state.showGnss) titleEl.textContent = "EKF & GNSS Telemetry Graphs";
      else if (state.showEkf) titleEl.textContent = "EKF Telemetry Graphs";
      else if (state.showGnss) titleEl.textContent = "GNSS Telemetry Graphs";
      else titleEl.textContent = "EKF & GNSS Graphs";
    }
    const win = el("ekf-graph-window");
    if (win) {
      win.classList.toggle("single-group", (state.showEkf ? 1 : 0) + (state.showGnss ? 1 : 0) === 1);
      win.classList.toggle("maximized", state.maximized);
    }
  }

  function bindCanvasInteractions() {
    document.querySelectorAll("#ekf-graph-window canvas[data-chart-group]").forEach((cv) => {
      cv.addEventListener("pointermove", (e) => {
        const meta = state.charts.find((m) => m.canvas === cv);
        if (!meta) return;
        const rect = cv.getBoundingClientRect();
        const mx = e.clientX - rect.left;
        const my = e.clientY - rect.top;
        if (meta.type === "series") {
          if (mx < meta.padL || mx > meta.padL + meta.plotW || my < meta.padT || my > meta.padT + meta.plotH) {
            if (state.hoverTime !== null) {
              state.hoverTime = null;
              scheduleRedraw();
            }
            return;
          }
          const frac = (mx - meta.padL) / meta.plotW;
          state.hoverTime = Math.max(0, Math.min(meta.tMax, frac * meta.tMax));
          scheduleRedraw();
        } else if (meta.type === "map" && meta.mainEn && meta.tArr.length > 0) {
          let bestIdx = -1;
          let bestD2 = 24 * 24;
          for (let i = 0; i < meta.mainEn.e.length; i++) {
            const dx = meta.toX(meta.mainEn.e[i]) - mx;
            const dy = meta.toY(meta.mainEn.n[i]) - my;
            const d2 = dx * dx + dy * dy;
            if (d2 < bestD2) {
              bestD2 = d2;
              bestIdx = i;
            }
          }
          if (bestIdx >= 0 && bestIdx < meta.tArr.length) {
            state.hoverTime = meta.tArr[bestIdx];
            scheduleRedraw();
          }
        }
      });

      cv.addEventListener("pointerleave", () => {
        if (state.hoverTime !== null) {
          state.hoverTime = null;
          scheduleRedraw();
        }
      });

      cv.addEventListener("click", (e) => {
        if (state.source !== "mission") return;
        if (!window.__drone3d || typeof window.__drone3d.seekTo !== "function") return;
        const meta = state.charts.find((m) => m.canvas === cv);
        if (!meta || meta.type !== "series") return;
        const rect = cv.getBoundingClientRect();
        const mx = e.clientX - rect.left;
        if (mx < meta.padL || mx > meta.padL + meta.plotW) return;
        const t = ((mx - meta.padL) / meta.plotW) * meta.tMax;
        window.__drone3d.seekTo(t);
        scheduleRedraw();
      });
    });
  }

  function bindWindowDragAndResize() {
    const win = el("ekf-graph-window");
    const dragBar = el("ekf-win-drag");
    const resizer = el("ekf-win-resizer");
    if (!win) return;

    if (dragBar) {
      let dragging = false, sx = 0, sy = 0, origL = 0, origT = 0;
      dragBar.addEventListener("pointerdown", (e) => {
        if (e.button !== 0 || state.maximized) return;
        if (e.target && e.target.closest && e.target.closest("button")) return;
        e.preventDefault();
        const r = win.getBoundingClientRect();
        win.style.left = `${r.left}px`;
        win.style.top = `${r.top}px`;
        win.style.transform = "none";
        dragging = true;
        sx = e.clientX;
        sy = e.clientY;
        origL = r.left;
        origT = r.top;
        dragBar.setPointerCapture(e.pointerId);
      });
      dragBar.addEventListener("pointermove", (e) => {
        if (!dragging) return;
        const nx = Math.max(8, Math.min(window.innerWidth - 180, origL + (e.clientX - sx)));
        const ny = Math.max(8, Math.min(window.innerHeight - 80, origT + (e.clientY - sy)));
        win.style.left = `${nx}px`;
        win.style.top = `${ny}px`;
      });
      const stopDrag = () => { dragging = false; };
      dragBar.addEventListener("pointerup", stopDrag);
      dragBar.addEventListener("pointercancel", stopDrag);
    }

    if (resizer) {
      let resizing = false, sx = 0, sy = 0, origW = 0, origH = 0;
      resizer.addEventListener("pointerdown", (e) => {
        if (e.button !== 0 || state.maximized) return;
        e.preventDefault();
        const r = win.getBoundingClientRect();
        win.style.left = `${r.left}px`;
        win.style.top = `${r.top}px`;
        win.style.transform = "none";
        resizing = true;
        sx = e.clientX;
        sy = e.clientY;
        origW = r.width;
        origH = r.height;
        resizer.setPointerCapture(e.pointerId);
      });
      resizer.addEventListener("pointermove", (e) => {
        if (!resizing) return;
        const nw = Math.max(520, Math.min(window.innerWidth - 20, origW + (e.clientX - sx)));
        const nh = Math.max(360, Math.min(window.innerHeight - 24, origH + (e.clientY - sy)));
        win.style.width = `${nw}px`;
        win.style.height = `${nh}px`;
        scheduleRedraw();
      });
      const stopResize = () => { resizing = false; scheduleRedraw(); };
      resizer.addEventListener("pointerup", stopResize);
      resizer.addEventListener("pointercancel", stopResize);
    }

    window.addEventListener("resize", () => {
      if (win.classList.contains("visible")) scheduleRedraw();
    });
  }

  function startPlayheadLoop() {
    if (state.playheadTimer) return;
    state.playheadTimer = window.setInterval(() => {
      if (!state.showEkf && !state.showGnss) return;
      if (state.source !== "mission") return;
      if (document.hidden) return;
      const t = getPlayheadTime();
      if (t !== null && Math.abs(t - state.lastElapsed) > 0.08) {
        state.lastElapsed = t;
        scheduleRedraw();
      }
    }, 120);
  }

  function init() {
    if (state.initialized) return;
    const win = el("ekf-graph-window");
    if (!win) return;
    state.initialized = true;

    document.querySelectorAll("[data-ekf-source]").forEach((btn) => {
      btn.addEventListener("click", () => {
        const src = btn.getAttribute("data-ekf-source");
        if (src !== "mission" && src !== "dataset") return;
        state.source = src;
        state.hoverTime = null;
        syncToolbarUi();
        ensureActiveSourceLoaded(false);
      });
    });

    const ovBtn = el("ekf-overlay-btn");
    if (ovBtn) {
      ovBtn.addEventListener("click", () => {
        state.overlayCompare = !state.overlayCompare;
        syncToolbarUi();
        scheduleRedraw();
      });
    }

    const refBtn = el("ekf-refresh-btn");
    if (refBtn) {
      refBtn.addEventListener("click", () => {
        ensureActiveSourceLoaded(true);
      });
    }

    const maxBtn = el("ekf-win-max");
    if (maxBtn) {
      maxBtn.addEventListener("click", () => {
        state.maximized = !state.maximized;
        if (state.maximized) {
          win.style.left = "";
          win.style.top = "";
          win.style.width = "";
          win.style.height = "";
          win.style.transform = "";
        }
        syncToolbarUi();
        scheduleRedraw();
      });
    }

    const closeBtn = el("ekf-win-close");
    if (closeBtn) {
      closeBtn.addEventListener("click", () => {
        if (typeof window.__closeEkfGraphs === "function") {
          window.__closeEkfGraphs();
        } else {
          syncVisibility(false, false);
        }
      });
    }

    bindCanvasInteractions();
    bindWindowDragAndResize();
    startPlayheadLoop();
    syncToolbarUi();
  }

  function syncVisibility(showEkf, showGnss) {
    init();
    const wasOpen = state.showEkf || state.showGnss;
    state.showEkf = Boolean(showEkf);
    state.showGnss = Boolean(showGnss);
    const isOpen = state.showEkf || state.showGnss;

    const win = el("ekf-graph-window");
    if (win) {
      win.classList.toggle("visible", isOpen);
      win.setAttribute("aria-hidden", isOpen ? "false" : "true");
    }
    syncToolbarUi();

    if (isOpen) {
      // On fresh open, pick Active Mission if available, otherwise PX4 Dataset
      if (!wasOpen) {
        if (hasMissionTimeline()) state.source = "mission";
        else state.source = "dataset";
        syncToolbarUi();
      }
      requestAnimationFrame(() => {
        ensureActiveSourceLoaded(false);
      });
    }
  }

  function refresh() {
    ensureActiveSourceLoaded(true);
  }

  function getState() {
    const data = getActiveData();
    return {
      initialized: state.initialized,
      visible: state.showEkf || state.showGnss,
      showEkf: state.showEkf,
      showGnss: state.showGnss,
      source: state.source,
      overlayCompare: state.overlayCompare,
      loading: state.loading,
      error: state.error,
      hasData: Boolean(data && data.ok),
      stats: data && data.stats ? data.stats : null,
      ekfPoints: data && data.ekf && data.ekf.t ? data.ekf.t.length : 0,
      gnssPoints: data && data.gnss && data.gnss.t ? data.gnss.t.length : 0,
      renderedChartCount: state.charts.length
    };
  }

  window.__ekfCharts = {
    init,
    syncVisibility,
    refresh,
    getState
  };
})();
