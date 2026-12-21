(() => {
  "use strict";

  const COMMANDS = [
    "WAYPOINT",
    "TAKEOFF",
    "LOITER_TURNS",
    "LOITER_TIME",
    "DELAY",
    "RETURN_TO_LAUNCH",
    "LAND",
    "CONDITION_YAW"
  ];

  const NON_POS_CMDS = new Set(["DELAY", "RETURN_TO_LAUNCH", "CONDITION_YAW"]);
  const NO_ALT_CMDS = new Set(["DELAY", "CONDITION_YAW"]);

  const SRC_ROUTE = "mp-route-src";
  const SRC_RTL = "mp-rtl-src";
  const SRC_CIRCLES = "mp-circles-src";
  const SRC_WP_RINGS = "mp-wprings-src";
  const SRC_ARROWS = "mp-arrows-src";

  const LYR_CIRCLES_FILL = "mp-circles-fill";
  const LYR_CIRCLES_LINE = "mp-circles-line";
  const LYR_WP_RINGS = "mp-wprings-line";
  const LYR_ROUTE_GLOW = "mp-route-glow";
  const LYR_ROUTE_CASING = "mp-route-casing";
  const LYR_ROUTE_LINE = "mp-route-line";
  const LYR_RTL_LINE = "mp-rtl-line";
  const LYR_ARROWS = "mp-arrows-layer";

  const state = {
    map: null,
    isMissionMode: false,
    setHomeMode: false,
    activeDrawCmd: "WAYPOINT",
    selectedIdx: -1,
    hasSavedFor3D: false,
    source: "manual",
    rawTrack: [],
    home: null, // { lat, lon, alt }
    params: {
      defaultAlt: 100,
      cruiseSpeed: 15,
      wpRadius: 30,
      loiterRadius: 45,
      frame: "Relative"
    },
    waypoints: [],
    markers: []
  };

  let toastTimer = null;

  function showToast(msg) {
    const el = document.getElementById("mp-status-toast");
    if (!el) return;
    el.textContent = msg;
    el.classList.add("show");
    if (toastTimer) clearTimeout(toastTimer);
    toastTimer = setTimeout(() => el.classList.remove("show"), 3600);
  }

  function haversineMeters(lat1, lon1, lat2, lon2) {
    const R = 6371008.8;
    const toRad = Math.PI / 180;
    const dLat = (lat2 - lat1) * toRad;
    const dLon = (lon2 - lon1) * toRad;
    const a =
      Math.sin(dLat / 2) * Math.sin(dLat / 2) +
      Math.cos(lat1 * toRad) * Math.cos(lat2 * toRad) * Math.sin(dLon / 2) * Math.sin(dLon / 2);
    return 2 * R * Math.atan2(Math.sqrt(a), Math.sqrt(1 - a));
  }

  function bearingDeg(lat1, lon1, lat2, lon2) {
    const toRad = Math.PI / 180;
    const f1 = lat1 * toRad;
    const f2 = lat2 * toRad;
    const dl = (lon2 - lon1) * toRad;
    const y = Math.sin(dl) * Math.cos(f2);
    const x = Math.cos(f1) * Math.sin(f2) - Math.sin(f1) * Math.cos(f2) * Math.cos(dl);
    return ((Math.atan2(y, x) * 180) / Math.PI + 360) % 360;
  }

  function makeCircleRing(lon, lat, radiusM, steps = 40) {
    const r = Math.max(2, Number(radiusM) || 0);
    const dLat = r / 111132.92;
    const dLon = r / (111319.49 * Math.max(0.1, Math.cos((lat * Math.PI) / 180)));
    const coords = [];
    for (let i = 0; i <= steps; i++) {
      const a = (i / steps) * Math.PI * 2;
      coords.push([lon + Math.cos(a) * dLon, lat + Math.sin(a) * dLat]);
    }
    return coords;
  }

  function formatDuration(totalSec) {
    const s = Math.max(0, Math.round(totalSec));
    const h = Math.floor(s / 3600);
    const m = Math.floor((s % 3600) / 60);
    const rem = s % 60;
    if (h > 0) return `${h}h ${String(m).padStart(2, "0")}m`;
    return `${m}m ${String(rem).padStart(2, "0")}s`;
  }

  function formatDist(meters) {
    if (meters >= 1000) return `${(meters / 1000).toFixed(2)} km`;
    return `${Math.round(meters)} m`;
  }

  function paramMeta(cmd) {
    switch (cmd) {
      case "WAYPOINT":
        return { editable: true, unit: "m", step: 5, min: 0, def: state.params.wpRadius, title: "Acceptance Radius (m)" };
      case "TAKEOFF":
        return { editable: true, unit: "°", step: 1, min: 0, def: 15, title: "Climb Pitch (°)" };
      case "LOITER_TURNS":
        return { editable: true, unit: "turns", step: 1, min: 1, def: 2, title: "Number of Turns" };
      case "LOITER_TIME":
        return { editable: true, unit: "sec", step: 5, min: 1, def: 30, title: "Loiter Duration (sec)" };
      case "DELAY":
        return { editable: true, unit: "sec", step: 1, min: 1, def: 10, title: "Delay (sec)" };
      case "CONDITION_YAW":
        return { editable: true, unit: "°", step: 5, min: 0, def: 0, title: "Target Yaw (0-360°)" };
      default:
        return { editable: false, unit: "", step: 1, min: 0, def: 0, title: "" };
    }
  }

  function computeMetrics() {
    let prevPos = state.home ? { lat: state.home.lat, lon: state.home.lon } : null;
    let totalDist = 0;
    let extraSec = 0;
    const rows = [];

    for (let i = 0; i < state.waypoints.length; i++) {
      const wp = state.waypoints[i];
      let dist = 0;
      let az = null;

      if (!NON_POS_CMDS.has(wp.command) && wp.lat != null && wp.lon != null) {
        if (prevPos) {
          dist = haversineMeters(prevPos.lat, prevPos.lon, wp.lat, wp.lon);
          az = bearingDeg(prevPos.lat, prevPos.lon, wp.lat, wp.lon);
          totalDist += dist;
        }
        prevPos = { lat: wp.lat, lon: wp.lon };
      } else if (wp.command === "RETURN_TO_LAUNCH" && prevPos && state.home) {
        dist = haversineMeters(prevPos.lat, prevPos.lon, state.home.lat, state.home.lon);
        az = bearingDeg(prevPos.lat, prevPos.lon, state.home.lat, state.home.lon);
        totalDist += dist;
        prevPos = { lat: state.home.lat, lon: state.home.lon };
      }

      const speed = Math.max(1, Number(state.params.cruiseSpeed) || 15);
      if (wp.command === "DELAY" || wp.command === "LOITER_TIME") {
        extraSec += Math.max(0, Number(wp.param) || 0);
      } else if (wp.command === "LOITER_TURNS") {
        const turns = Math.max(0, Number(wp.param) || 1);
        const circ = 2 * Math.PI * Math.max(5, Number(state.params.loiterRadius) || 45);
        extraSec += (turns * circ) / speed;
      }

      rows.push({ dist, az });
    }

    const speed = Math.max(1, Number(state.params.cruiseSpeed) || 15);
    const totalSec = totalDist / speed + extraSec;
    return { rows, totalDist, totalSec };
  }

  function syncGlobalInputsFromState() {
    const altEl = document.getElementById("mp-default-alt");
    const spdEl = document.getElementById("mp-cruise-speed");
    const wprEl = document.getElementById("mp-wp-radius");
    const ltrEl = document.getElementById("mp-loiter-radius");
    if (altEl) altEl.value = state.params.defaultAlt;
    if (spdEl) spdEl.value = state.params.cruiseSpeed;
    if (wprEl) wprEl.value = state.params.wpRadius;
    if (ltrEl) ltrEl.value = state.params.loiterRadius;
    document.querySelectorAll("[data-mp-frame]").forEach((b) => {
      b.classList.toggle("active", b.getAttribute("data-mp-frame") === state.params.frame);
    });
    const sumFrame = document.getElementById("mp-sum-frame");
    if (sumFrame) sumFrame.textContent = state.params.frame;
  }

  function updateHomeDisplay() {
    const latEl = document.getElementById("mp-home-lat");
    const lonEl = document.getElementById("mp-home-lon");
    const setVal = (el, txt) => {
      if (!el) return;
      if (el.tagName === "INPUT") {
        if (document.activeElement !== el) el.value = txt;
      } else {
        el.textContent = txt || "Not set";
      }
    };
    if (state.home) {
      setVal(latEl, state.home.lat.toFixed(6));
      setVal(lonEl, state.home.lon.toFixed(6));
    } else {
      setVal(latEl, "");
      setVal(lonEl, "");
    }
  }

  function updateSummaryUI(metrics) {
    const wpCount = state.waypoints.length;
    const pill = document.getElementById("mp-side-wp-pill");
    if (pill) pill.textContent = `${wpCount} WP`;

    const hudDist = document.getElementById("mp-hud-dist");
    const hudEta = document.getElementById("mp-hud-eta");
    const hudCount = document.getElementById("mp-hud-count");
    if (hudDist) hudDist.textContent = formatDist(metrics.totalDist);
    if (hudEta) hudEta.textContent = formatDuration(metrics.totalSec);
    if (hudCount) hudCount.textContent = String(wpCount);

    const sumDist = document.getElementById("mp-sum-dist");
    const sumTime = document.getElementById("mp-sum-time");
    if (sumDist) sumDist.textContent = formatDist(metrics.totalDist);
    if (sumTime) sumTime.textContent = formatDuration(metrics.totalSec);
  }

  function renderTable(metrics) {
    const tbody = document.getElementById("mp-route-tbody");
    if (!tbody) return;

    if (state.waypoints.length === 0) {
      tbody.innerHTML =
        '<tr><td colspan="9" class="mp-empty-state">Click the 2D map above to start building a mission route, or click <strong>Upload (.ulg / .waypoints)</strong>.</td></tr>';
      return;
    }

    const html = state.waypoints
      .map((wp, idx) => {
        const m = metrics.rows[idx] || { dist: 0, az: null };
        const isNonPos = NON_POS_CMDS.has(wp.command);
        const isNoAlt = NO_ALT_CMDS.has(wp.command);
        const pm = paramMeta(wp.command);
        const opts = COMMANDS.map(
          (c) => `<option value="${c}"${c === wp.command ? " selected" : ""}>${c}</option>`
        ).join("");

        const latCell = isNonPos
          ? '<span class="mp-cell-muted">—</span>'
          : `<input class="mp-cell-input" data-idx="${idx}" data-field="lat" type="number" step="0.00001" value="${Number(wp.lat).toFixed(6)}">`;
        const lonCell = isNonPos
          ? '<span class="mp-cell-muted">—</span>'
          : `<input class="mp-cell-input" data-idx="${idx}" data-field="lon" type="number" step="0.00001" value="${Number(wp.lon).toFixed(6)}">`;
        const altCell = isNoAlt
          ? '<span class="mp-cell-muted">—</span>'
          : `<input class="mp-cell-input sm" data-idx="${idx}" data-field="alt" type="number" step="5" value="${wp.alt == null ? 0 : wp.alt}">`;

        let paramCell = '<span class="mp-cell-muted">—</span>';
        if (pm.editable) {
          const val = wp.param == null ? pm.def : wp.param;
          paramCell = `<span class="mp-param-wrap" title="${pm.title}"><input class="mp-cell-input sm" data-idx="${idx}" data-field="param" type="number" step="${pm.step}" min="${pm.min}" value="${val}"><span class="mp-param-unit">${pm.unit}</span></span>`;
        }

        const distText = m.dist > 0.5 ? `${Math.round(m.dist)}` : "0";
        const azText = m.az != null ? `${Math.round(m.az)}°` : "—";
        const selClass = idx === state.selectedIdx ? " class=\"selected\"" : "";

        return `
          <tr${selClass} data-row-idx="${idx}">
            <td><span class="mp-seq-badge" data-focus-idx="${idx}" title="Focus on this waypoint">${idx + 1}</span></td>
            <td><select class="mp-cell-select" data-idx="${idx}" data-field="command">${opts}</select></td>
            <td>${latCell}</td>
            <td>${lonCell}</td>
            <td>${altCell}</td>
            <td>${paramCell}</td>
            <td>${distText}</td>
            <td>${azText}</td>
            <td>
              <span class="mp-row-actions">
                <button class="mp-act-btn" type="button" data-act="up" data-idx="${idx}" title="Move up">↑</button>
                <button class="mp-act-btn" type="button" data-act="down" data-idx="${idx}" title="Move down">↓</button>
                <button class="mp-act-btn del" type="button" data-act="del" data-idx="${idx}" title="Delete">✕</button>
              </span>
            </td>
          </tr>`;
      })
      .join("");

    tbody.innerHTML = html;
  }

  function clearMarkers() {
    for (const mk of state.markers) {
      try {
        mk.remove();
      } catch (_e) {}
    }
    state.markers = [];
  }

  function ensureArrowIcon(map) {
    if (map.hasImage && map.hasImage("mp-arrow-icon")) return;
    const sz = 24;
    const c = document.createElement("canvas");
    c.width = sz;
    c.height = sz;
    const ctx = c.getContext("2d");
    ctx.clearRect(0, 0, sz, sz);
    ctx.fillStyle = "#FCF9F4";
    ctx.strokeStyle = "#D44D1B";
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.moveTo(19, 12);
    ctx.lineTo(7, 5);
    ctx.lineTo(10, 12);
    ctx.lineTo(7, 19);
    ctx.closePath();
    ctx.fill();
    ctx.stroke();
    const imgData = ctx.getImageData(0, 0, sz, sz);
    map.addImage("mp-arrow-icon", { width: sz, height: sz, data: imgData.data }, { pixelRatio: 2 });
  }

  function buildGeoJsonBundle() {
    const routeCoords = [];
    const rtlSegments = [];
    const circleFeatures = [];
    const wpRingFeatures = [];
    const arrowFeatures = [];

    if (state.home) {
      routeCoords.push([state.home.lon, state.home.lat]);
    }

    let prev = state.home ? [state.home.lon, state.home.lat] : null;
    for (let i = 0; i < state.waypoints.length; i++) {
      const wp = state.waypoints[i];
      if (!NON_POS_CMDS.has(wp.command) && wp.lat != null && wp.lon != null) {
        const cur = [wp.lon, wp.lat];
        routeCoords.push(cur);
        if (prev) {
          const midLon = (prev[0] + cur[0]) * 0.5;
          const midLat = (prev[1] + cur[1]) * 0.5;
          const az = bearingDeg(prev[1], prev[0], cur[1], cur[0]);
          arrowFeatures.push({
            type: "Feature",
            properties: { rotate: az - 90 },
            geometry: { type: "Point", coordinates: [midLon, midLat] }
          });
        }
        prev = cur;

        if (wp.command === "LOITER_TURNS" || wp.command === "LOITER_TIME") {
          const r = Math.max(5, Number(state.params.loiterRadius) || 45);
          circleFeatures.push({
            type: "Feature",
            properties: { seq: i + 1 },
            geometry: { type: "Polygon", coordinates: [makeCircleRing(wp.lon, wp.lat, r)] }
          });
        } else if (wp.command === "WAYPOINT") {
          const wr = Math.max(2, Number(wp.param) || Number(state.params.wpRadius) || 30);
          wpRingFeatures.push({
            type: "Feature",
            properties: { seq: i + 1 },
            geometry: { type: "LineString", coordinates: makeCircleRing(wp.lon, wp.lat, wr, 28) }
          });
        }
      } else if (wp.command === "RETURN_TO_LAUNCH" && prev && state.home) {
        const homeCoord = [state.home.lon, state.home.lat];
        rtlSegments.push({
          type: "Feature",
          properties: {},
          geometry: { type: "LineString", coordinates: [prev, homeCoord] }
        });
        prev = homeCoord;
      }
    }

    return {
      route: {
        type: "FeatureCollection",
        features:
          routeCoords.length >= 2
            ? [{ type: "Feature", properties: {}, geometry: { type: "LineString", coordinates: routeCoords } }]
            : []
      },
      rtl: { type: "FeatureCollection", features: rtlSegments },
      circles: { type: "FeatureCollection", features: circleFeatures },
      wpRings: { type: "FeatureCollection", features: wpRingFeatures },
      arrows: { type: "FeatureCollection", features: arrowFeatures }
    };
  }

  function ensureMapLayers(map) {
    if (!map) return;
    ensureArrowIcon(map);
    const bundle = buildGeoJsonBundle();

    const addOrUpdate = (srcId, data) => {
      const existing = map.getSource(srcId);
      if (existing) {
        existing.setData(data);
      } else {
        map.addSource(srcId, { type: "geojson", data });
      }
    };

    addOrUpdate(SRC_CIRCLES, bundle.circles);
    addOrUpdate(SRC_WP_RINGS, bundle.wpRings);
    addOrUpdate(SRC_ROUTE, bundle.route);
    addOrUpdate(SRC_RTL, bundle.rtl);
    addOrUpdate(SRC_ARROWS, bundle.arrows);

    if (!map.getLayer(LYR_CIRCLES_FILL)) {
      map.addLayer({
        id: LYR_CIRCLES_FILL,
        type: "fill",
        source: SRC_CIRCLES,
        paint: { "fill-color": "#E85D2A", "fill-opacity": 0.16 }
      });
    }
    if (!map.getLayer(LYR_CIRCLES_LINE)) {
      map.addLayer({
        id: LYR_CIRCLES_LINE,
        type: "line",
        source: SRC_CIRCLES,
        paint: { "line-color": "#F16A36", "line-width": 2, "line-dasharray": [3, 2] }
      });
    }
    if (!map.getLayer(LYR_WP_RINGS)) {
      map.addLayer({
        id: LYR_WP_RINGS,
        type: "line",
        source: SRC_WP_RINGS,
        paint: { "line-color": "#FCF9F4", "line-width": 1.2, "line-opacity": 0.65, "line-dasharray": [2, 2] }
      });
    }
    if (!map.getLayer(LYR_ROUTE_GLOW)) {
      map.addLayer({
        id: LYR_ROUTE_GLOW,
        type: "line",
        source: SRC_ROUTE,
        layout: { "line-cap": "round", "line-join": "round" },
        paint: { "line-color": "#F16A36", "line-width": 9, "line-opacity": 0.24, "line-blur": 3 }
      });
    }
    if (!map.getLayer(LYR_ROUTE_CASING)) {
      map.addLayer({
        id: LYR_ROUTE_CASING,
        type: "line",
        source: SRC_ROUTE,
        layout: { "line-cap": "round", "line-join": "round" },
        paint: { "line-color": "#FCF9F4", "line-width": 5, "line-opacity": 0.92 }
      });
    }
    if (!map.getLayer(LYR_ROUTE_LINE)) {
      map.addLayer({
        id: LYR_ROUTE_LINE,
        type: "line",
        source: SRC_ROUTE,
        layout: { "line-cap": "round", "line-join": "round" },
        paint: { "line-color": "#E85D2A", "line-width": 3 }
      });
    }
    if (!map.getLayer(LYR_RTL_LINE)) {
      map.addLayer({
        id: LYR_RTL_LINE,
        type: "line",
        source: SRC_RTL,
        layout: { "line-cap": "round", "line-join": "round" },
        paint: { "line-color": "#F59E0B", "line-width": 2.6, "line-dasharray": [4, 3] }
      });
    }
    if (!map.getLayer(LYR_ARROWS)) {
      map.addLayer({
        id: LYR_ARROWS,
        type: "symbol",
        source: SRC_ARROWS,
        layout: {
          "icon-image": "mp-arrow-icon",
          "icon-size": 0.85,
          "icon-rotate": ["get", "rotate"],
          "icon-rotation-alignment": "map",
          "icon-allow-overlap": true,
          "icon-ignore-placement": true
        }
      });
    }
  }

  function remove2DMapLayers(map) {
    if (!map) return;
    const ids = [
      LYR_ARROWS,
      LYR_RTL_LINE,
      LYR_ROUTE_LINE,
      LYR_ROUTE_CASING,
      LYR_ROUTE_GLOW,
      LYR_WP_RINGS,
      LYR_CIRCLES_LINE,
      LYR_CIRCLES_FILL
    ];
    for (const id of ids) {
      try {
        if (map.getLayer(id)) map.removeLayer(id);
      } catch (_e) {}
    }
  }

  function renderMarkers(map) {
    clearMarkers();
    if (!map || typeof maplibregl === "undefined") return;
    // In 3D Home mode, drone_3d.js renders the true elevated 3D route & 3D waypoint beacons
    // with WebGL depth-testing so flat 2D pins/lines never cut through 3D buildings!
    if (!state.isMissionMode) return;

    if (state.home) {
      const el = document.createElement("div");
      el.className = "mp-marker";
      el.innerHTML = '<div class="mp-pin home">H</div><div class="mp-pin-tag">HOME</div>';
      el.addEventListener("click", (e) => e.stopPropagation());
      const mk = new maplibregl.Marker({ element: el, draggable: state.isMissionMode, anchor: "center" })
        .setLngLat([state.home.lon, state.home.lat])
        .addTo(map);
      if (state.isMissionMode) {
        mk.on("drag", () => {
          const ll = mk.getLngLat();
          state.home.lat = Number(ll.lat.toFixed(7));
          state.home.lon = Number(ll.lng.toFixed(7));
          updateHomeDisplay();
          syncMapGeoJsonOnly();
        });
        mk.on("dragend", () => syncAll(false));
      }
      state.markers.push(mk);
    }

    state.waypoints.forEach((wp, idx) => {
      if (NON_POS_CMDS.has(wp.command) || wp.lat == null || wp.lon == null) return;
      const el = document.createElement("div");
      el.className = "mp-marker";
      let cls = "mp-pin";
      let tag = `${wp.alt != null ? Math.round(wp.alt) + "m" : ""}`;
      if (wp.command === "TAKEOFF") {
        cls += " takeoff";
        tag = `TO · ${Math.round(wp.alt || 0)}m`;
      } else if (wp.command === "LAND") {
        cls += " land";
        tag = "LAND";
      } else if (wp.command === "LOITER_TURNS") {
        cls += " loiter";
        tag = `LTR ${wp.param || 2}x`;
      } else if (wp.command === "LOITER_TIME") {
        cls += " loiter";
        tag = `LTM ${wp.param || 30}s`;
      }
      el.innerHTML = `<div class="${cls}">${idx + 1}</div>${tag ? `<div class="mp-pin-tag">${tag}</div>` : ""}`;
      el.addEventListener("click", (e) => {
        e.stopPropagation();
        state.selectedIdx = idx;
        syncAll(false);
      });

      const mk = new maplibregl.Marker({ element: el, draggable: state.isMissionMode, anchor: "center" })
        .setLngLat([wp.lon, wp.lat])
        .addTo(map);
      if (state.isMissionMode) {
        mk.on("drag", () => {
          const ll = mk.getLngLat();
          wp.lat = Number(ll.lat.toFixed(7));
          wp.lon = Number(ll.lng.toFixed(7));
          syncMapGeoJsonOnly();
        });
        mk.on("dragend", () => {
          state.selectedIdx = idx;
          syncAll(false);
        });
      }
      state.markers.push(mk);
    });
  }

  function syncMapGeoJsonOnly() {
    const map = state.map;
    if (!map) return;
    if (!state.isMissionMode) {
      remove2DMapLayers(map);
      return;
    }
    if (!map.getSource(SRC_ROUTE)) {
      ensureMapLayers(map);
      return;
    }
    const bundle = buildGeoJsonBundle();
    map.getSource(SRC_CIRCLES)?.setData(bundle.circles);
    map.getSource(SRC_WP_RINGS)?.setData(bundle.wpRings);
    map.getSource(SRC_ROUTE)?.setData(bundle.route);
    map.getSource(SRC_RTL)?.setData(bundle.rtl);
    map.getSource(SRC_ARROWS)?.setData(bundle.arrows);
  }

  let _envSyncTimer = 0;
  function scheduleEnvSync(showBar = true, delayMs = 0) {
    if (_envSyncTimer) {
      clearTimeout(_envSyncTimer);
      _envSyncTimer = 0;
    }
    const run = () => {
      if (window.__attackMode && typeof window.__attackMode.syncMissionEnvironment === "function") {
        window.__attackMode.syncMissionEnvironment(false, { showBar });
      }
    };
    if (delayMs > 0) {
      _envSyncTimer = setTimeout(run, delayMs);
    } else {
      run();
    }
  }

  function syncAll(rebuildMarkers = true) {
    const metrics = computeMetrics();
    updateHomeDisplay();
    updateSummaryUI(metrics);
    renderTable(metrics);

    const map = state.map;
    if (!map) return;
    if (state.isMissionMode) {
      try {
        ensureMapLayers(map);
      } catch (_e) {}
      if (rebuildMarkers) renderMarkers(map);
    } else {
      remove2DMapLayers(map);
      clearMarkers();
    }
    if (state.isMissionMode && state.waypoints.length >= 2) {
      scheduleEnvSync(false, 1800);
    }
  }

  function addWaypointAt(lat, lon, cmdOverride) {
    const cmd = cmdOverride || state.activeDrawCmd || "WAYPOINT";
    const pm = paramMeta(cmd);
    const isNonPos = NON_POS_CMDS.has(cmd);
    const isNoAlt = NO_ALT_CMDS.has(cmd);

    // Manual edit switches mission from raw ULog replay to live kinematic planner
    state.source = "manual";
    state.rawTrack = [];

    if (!state.home && lat != null && lon != null) {
      state.home = { lat: Number(lat.toFixed(7)), lon: Number(lon.toFixed(7)), alt: 0 };
    }

    state.waypoints.push({
      command: cmd,
      lat: isNonPos ? null : Number(lat.toFixed(7)),
      lon: isNonPos ? null : Number(lon.toFixed(7)),
      alt: isNoAlt ? null : cmd === "LAND" ? 0 : Number(state.params.defaultAlt) || 100,
      param: pm.def
    });
    state.selectedIdx = state.waypoints.length - 1;
    syncAll(true);
  }

  function getMissionBounds() {
    const pts = [];
    if (state.home) pts.push([state.home.lon, state.home.lat]);
    for (const wp of state.waypoints) {
      if (!NON_POS_CMDS.has(wp.command) && wp.lat != null && wp.lon != null) {
        pts.push([wp.lon, wp.lat]);
      }
    }
    if (pts.length === 0) return null;
    let minLon = pts[0][0], maxLon = pts[0][0], minLat = pts[0][1], maxLat = pts[0][1];
    for (const [lo, la] of pts) {
      if (lo < minLon) minLon = lo;
      if (lo > maxLon) maxLon = lo;
      if (la < minLat) minLat = la;
      if (la > maxLat) maxLat = la;
    }
    return { pts, minLon, maxLon, minLat, maxLat };
  }

  function fitMapToMission(map, is3D) {
    const b = getMissionBounds();
    if (!b || !map) return;
    if (b.pts.length === 1 || (Math.abs(b.maxLon - b.minLon) < 1e-5 && Math.abs(b.maxLat - b.minLat) < 1e-5)) {
      map.flyTo({
        center: b.pts[0],
        zoom: is3D ? 15.2 : 15,
        pitch: is3D ? 58 : 0,
        bearing: is3D ? -20 : 0,
        duration: 900
      });
      return;
    }
    const pad = is3D ? { top: 110, bottom: 90, left: 120, right: 120 } : { top: 65, bottom: 55, left: 95, right: 65 };
    const targetMaxZoom = is3D ? 16.5 : 17;
    const targetPitch = is3D ? 56 : 0;
    const targetBearing = is3D ? -18 : 0;
    if (is3D && map.getPitch() > 1) {
      // Compute the exact same un-tilted fitBounds zoom as Mission -> Home (pitch 0)
      // so Attack -> Home never zooms out due to MapLibre's pitched cameraForBounds.
      const cEl = typeof map.getContainer === "function" ? map.getContainer() : null;
      const vw = Math.max(200, (cEl ? cEl.clientWidth : window.innerWidth) - pad.left - pad.right);
      const vh = Math.max(200, (cEl ? cEl.clientHeight : window.innerHeight) - pad.top - pad.bottom);
      const toMerc = (lon, lat) => {
        const s = Math.max(-0.9999, Math.min(0.9999, Math.sin((lat * Math.PI) / 180)));
        return [
          (lon + 180) / 360,
          0.5 - Math.log((1 + s) / (1 - s)) / (4 * Math.PI)
        ];
      };
      const corners = [
        toMerc(b.minLon, b.minLat),
        toMerc(b.maxLon, b.minLat),
        toMerc(b.maxLon, b.maxLat),
        toMerc(b.minLon, b.maxLat)
      ];
      const rad = (-targetBearing * Math.PI) / 180;
      const cosR = Math.cos(rad);
      const sinR = Math.sin(rad);
      let rxMin = Infinity, rxMax = -Infinity, ryMin = Infinity, ryMax = -Infinity;
      for (const [mx, my] of corners) {
        const rx = mx * cosR - my * sinR;
        const ry = mx * sinR + my * cosR;
        if (rx < rxMin) rxMin = rx;
        if (rx > rxMax) rxMax = rx;
        if (ry < ryMin) ryMin = ry;
        if (ry > ryMax) ryMax = ry;
      }
      const dx = Math.max(1e-7, rxMax - rxMin);
      const dy = Math.max(1e-7, ryMax - ryMin);
      const scale = Math.min(vw / (dx * 512), vh / (dy * 512));
      const targetZoom = Math.max(2, Math.min(18.8, Math.log2(scale)));
      map.flyTo({
        center: [(b.minLon + b.maxLon) * 0.5, (b.minLat + b.maxLat) * 0.5],
        zoom: targetZoom,
        pitch: targetPitch,
        bearing: targetBearing,
        duration: 950
      });
      return;
    }
    map.fitBounds(
      [
        [b.minLon, b.minLat],
        [b.maxLon, b.maxLat]
      ],
      {
        padding: pad,
        maxZoom: targetMaxZoom,
        pitch: targetPitch,
        bearing: targetBearing,
        duration: 950
      }
    );
  }

  function bindUIEvents() {
    // Global Parameter inputs
    const bindNum = (id, key, minVal) => {
      const el = document.getElementById(id);
      if (!el) return;
      el.addEventListener("input", () => {
        const v = Number(el.value);
        if (Number.isFinite(v) && v >= minVal) {
          state.params[key] = v;
          syncAll(false);
        }
      });
    };
    bindNum("mp-default-alt", "defaultAlt", 0);
    bindNum("mp-cruise-speed", "cruiseSpeed", 1);
    bindNum("mp-wp-radius", "wpRadius", 1);
    bindNum("mp-loiter-radius", "loiterRadius", 5);

    document.querySelectorAll("[data-mp-frame]").forEach((btn) => {
      btn.addEventListener("click", () => {
        const val = btn.getAttribute("data-mp-frame") || "Relative";
        state.params.frame = val;
        syncGlobalInputsFromState();
      });
    });

    // Set Home toggle button + direct editable Home Lat/Lon inputs
    const btnSetHome = document.getElementById("mp-btn-set-home");
    if (btnSetHome) {
      btnSetHome.title = "Klik lalu pilih titik Home (H) di peta 2D";
      btnSetHome.addEventListener("click", () => {
        state.setHomeMode = !state.setHomeMode;
        btnSetHome.classList.toggle("active", state.setHomeMode);
        btnSetHome.textContent = state.setHomeMode ? "Click Map..." : "Set Home";
        const hint = document.getElementById("mp-draw-hint");
        if (hint) {
          hint.innerHTML = state.setHomeMode
            ? "Click anywhere on the 2D map to set <strong>Home (H)</strong>."
            : `Click the 2D map to add <strong>${state.activeDrawCmd}</strong>. Drag pins to reposition.`;
        }
      });
    }
    const homeLatIn = document.getElementById("mp-home-lat");
    const homeLonIn = document.getElementById("mp-home-lon");
    const commitHomeInputs = () => {
      if (!homeLatIn || !homeLonIn) return;
      const la = Number(homeLatIn.value);
      const lo = Number(homeLonIn.value);
      if (!Number.isFinite(la) || !Number.isFinite(lo)) return;
      if (la < -85 || la > 85 || lo < -180 || lo > 180) return;
      state.home = { lat: Number(la.toFixed(7)), lon: Number(lo.toFixed(7)), alt: state.home ? state.home.alt || 0 : 0 };
      syncAll(true);
      if (state.map && typeof state.map.easeTo === "function") {
        state.map.easeTo({ center: [state.home.lon, state.home.lat], duration: 500 });
      }
    };
    if (homeLatIn) homeLatIn.addEventListener("change", commitHomeInputs);
    if (homeLonIn) homeLonIn.addEventListener("change", commitHomeInputs);

    // Command palette buttons
    document.querySelectorAll("[data-draw-cmd]").forEach((btn) => {
      btn.addEventListener("click", () => {
        const cmd = btn.getAttribute("data-draw-cmd") || "WAYPOINT";
        state.activeDrawCmd = cmd;
        state.setHomeMode = false;
        if (btnSetHome) btnSetHome.classList.remove("active");
        document.querySelectorAll("[data-draw-cmd]").forEach((b) => {
          b.classList.toggle("active", b.getAttribute("data-draw-cmd") === cmd);
        });
        const hint = document.getElementById("mp-draw-hint");
        if (hint) {
          if (NON_POS_CMDS.has(cmd)) {
            hint.innerHTML = `<strong>${cmd}</strong> has no coordinates — click <strong>+ Add Row</strong> or click the map to insert.`;
          } else {
            hint.innerHTML = `Click the 2D map to add <strong>${cmd}</strong>. Drag pins to reposition.`;
          }
        }
      });
    });

    // Add Row button (useful for DELAY, RTL, CONDITION_YAW or center WP)
    const btnAddRow = document.getElementById("mp-btn-add-row");
    if (btnAddRow) {
      btnAddRow.addEventListener("click", () => {
        const c = state.map ? state.map.getCenter() : { lat: -7.2575, lng: 112.7521 };
        addWaypointAt(c.lat, c.lng, state.activeDrawCmd);
      });
    }

    // Delegated Table Events (Edit Command / Lat / Lon / Alt / Param / Up / Down / Delete)
    const tbody = document.getElementById("mp-route-tbody");
    if (tbody) {
      tbody.addEventListener("change", (e) => {
        const t = e.target;
        const idx = Number(t.getAttribute("data-idx"));
        const field = t.getAttribute("data-field");
        if (!Number.isInteger(idx) || !state.waypoints[idx] || !field) return;
        const wp = state.waypoints[idx];

        if (field === "command") {
          const nextCmd = t.value;
          wp.command = nextCmd;
          const pm = paramMeta(nextCmd);
          wp.param = pm.def;
          if (NON_POS_CMDS.has(nextCmd)) {
            wp.lat = null;
            wp.lon = null;
            if (NO_ALT_CMDS.has(nextCmd)) wp.alt = null;
          } else {
            if (wp.lat == null || wp.lon == null) {
              const c = state.home || (state.map ? { lat: state.map.getCenter().lat, lon: state.map.getCenter().lng } : { lat: -7.2575, lon: 112.7521 });
              wp.lat = Number(c.lat.toFixed(7));
              wp.lon = Number(c.lon.toFixed(7));
            }
            if (wp.alt == null) wp.alt = nextCmd === "LAND" ? 0 : state.params.defaultAlt;
          }
          syncAll(true);
          return;
        }

        const num = Number(t.value);
        if (!Number.isFinite(num)) return;
        wp[field] = num;
        syncAll(field === "lat" || field === "lon" || field === "alt" || field === "param");
      });

      tbody.addEventListener("click", (e) => {
        const actBtn = e.target.closest("[data-act]");
        if (actBtn) {
          const idx = Number(actBtn.getAttribute("data-idx"));
          const act = actBtn.getAttribute("data-act");
          if (!Number.isInteger(idx) || !state.waypoints[idx]) return;
          if (act === "up" && idx > 0) {
            const tmp = state.waypoints[idx - 1];
            state.waypoints[idx - 1] = state.waypoints[idx];
            state.waypoints[idx] = tmp;
            state.selectedIdx = idx - 1;
            syncAll(true);
          } else if (act === "down" && idx < state.waypoints.length - 1) {
            const tmp = state.waypoints[idx + 1];
            state.waypoints[idx + 1] = state.waypoints[idx];
            state.waypoints[idx] = tmp;
            state.selectedIdx = idx + 1;
            syncAll(true);
          } else if (act === "del") {
            state.waypoints.splice(idx, 1);
            if (state.selectedIdx >= state.waypoints.length) state.selectedIdx = state.waypoints.length - 1;
            syncAll(true);
          }
          return;
        }

        const focusBadge = e.target.closest("[data-focus-idx]");
        if (focusBadge) {
          const idx = Number(focusBadge.getAttribute("data-focus-idx"));
          state.selectedIdx = idx;
          const wp = state.waypoints[idx];
          if (wp && wp.lat != null && wp.lon != null && state.map) {
            state.map.easeTo({ center: [wp.lon, wp.lat], duration: 350 });
          }
          syncAll(false);
        }
      });
    }

    // Upload (.ulg / .waypoints)
    const fileInput = document.getElementById("mp-file-input");
    const btnUpload = document.getElementById("mp-btn-upload");
    if (btnUpload && fileInput) {
      btnUpload.addEventListener("click", () => fileInput.click());
      fileInput.addEventListener("change", async () => {
        const file = fileInput.files && fileInput.files[0];
        fileInput.value = "";
        if (!file) return;
        showToast(`Loading ${file.name}...`);
        try {
          const resp = await fetch(`/api/mission/parse?filename=${encodeURIComponent(file.name)}`, {
            method: "POST",
            body: file
          });
          const data = await resp.json();
          if (!resp.ok || !data.ok) {
            throw new Error(data.error || `HTTP ${resp.status}`);
          }
          const m = data.mission;
          state.source = m.source || "waypoints";
          state.rawTrack = Array.isArray(m.rawTrack) ? m.rawTrack : [];
          state.home = m.home || null;
          state.params = Object.assign({}, state.params, m.params || {});
          state.waypoints = Array.isArray(m.waypoints) ? m.waypoints : [];
          state.selectedIdx = state.waypoints.length ? 0 : -1;
          state.hasSavedFor3D = state.waypoints.length > 0;
          syncGlobalInputsFromState();
          syncAll(true);
          if (window.__drone3d && typeof window.__drone3d.setMission === "function") {
            window.__drone3d.setMission({
              source: state.source,
              rawTrack: state.rawTrack,
              home: state.home,
              params: state.params,
              waypoints: state.waypoints
            });
          }
          fitMapToMission(state.map, false);
          scheduleEnvSync(true, 0);
          showToast(`Loaded ${state.waypoints.length} commands from ${file.name}`);
        } catch (err) {
          showToast(`Upload failed: ${err.message}`);
        }
      });
    }

    // Clear button
    const btnClear = document.getElementById("mp-btn-clear");
    if (btnClear) {
      btnClear.addEventListener("click", () => {
        state.waypoints = [];
        state.home = null;
        state.source = "manual";
        state.rawTrack = [];
        state.selectedIdx = -1;
        state.hasSavedFor3D = false;
        syncAll(true);
        if (window.__drone3d && typeof window.__drone3d.setMission === "function") {
          window.__drone3d.setMission(null);
        }
        scheduleEnvSync(false, 0);
        showToast("Mission route cleared.");
      });
    }

    // Save & Open in 3D Map
    const btnSave3D = document.getElementById("mp-btn-save-3d");
    if (btnSave3D) {
      btnSave3D.addEventListener("click", async () => {
        if (state.waypoints.length === 0) {
          showToast("Add at least 1 waypoint first.");
          return;
        }
        const payload = {
          savedAt: new Date().toISOString(),
          source: state.source,
          rawTrack: state.rawTrack,
          home: state.home,
          params: state.params,
          waypoints: state.waypoints
        };
        try {
          await fetch("/api/mission/save", {
            method: "POST",
            headers: { "Content-Type": "application/json" },
            body: JSON.stringify(payload)
          });
        } catch (_e) {}
        state.hasSavedFor3D = true;
        if (typeof window.__ensureMissionPlaybackVisible === "function") {
          window.__ensureMissionPlaybackVisible();
        }
        scheduleEnvSync(true, 0);
        if (window.__drone3d && typeof window.__drone3d.setMission === "function") {
          window.__drone3d.setMission(payload);
        }
        if (window.__studioApi && typeof window.__studioApi.setViewMode === "function") {
          window.__studioApi.setViewMode("3d", { focusMission: true });
        }
      });
    }
  }

  async function loadSavedMissionOnBoot() {
    try {
      const resp = await fetch("/api/mission/load");
      if (!resp.ok) return;
      const data = await resp.json();
      if (data && data.ok && data.mission && Array.isArray(data.mission.waypoints) && data.mission.waypoints.length > 0) {
        state.source = data.mission.source || "manual";
        state.rawTrack = Array.isArray(data.mission.rawTrack) ? data.mission.rawTrack : [];
        state.home = data.mission.home || null;
        state.params = Object.assign({}, state.params, data.mission.params || {});
        state.waypoints = data.mission.waypoints;
        state.hasSavedFor3D = true;
        syncGlobalInputsFromState();
        syncAll(true);
        if (window.__drone3d && typeof window.__drone3d.setMission === "function") {
          window.__drone3d.setMission({
            source: state.source,
            rawTrack: state.rawTrack,
            home: state.home,
            params: state.params,
            waypoints: state.waypoints
          });
        }
        scheduleEnvSync(false, 0);
      }
    } catch (_e) {}
  }

  function bindResizeHandles() {
    const root = document.documentElement;
    const hSidebar = document.getElementById("mp-resize-sidebar");
    const hTable = document.getElementById("mp-resize-table");
    const DEFAULT_SIDEBAR_W = 312;
    const DEFAULT_TABLE_H = 248;

    let rafResize = 0;
    function scheduleMapResize() {
      if (rafResize) return;
      rafResize = requestAnimationFrame(() => {
        rafResize = 0;
        if (state.map) state.map.resize();
      });
    }

    function applySidebarW(px, persist = false) {
      const maxW = Math.max(240, Math.min(560, window.innerWidth - 360));
      const w = Math.round(Math.max(230, Math.min(maxW, px)));
      root.style.setProperty("--mp-sidebar-w", `${w}px`);
      if (persist) {
        try {
          localStorage.setItem("studio.mpSidebarW", String(w));
        } catch (_e) {}
      }
      scheduleMapResize();
    }

    function applyTableH(px, persist = false) {
      const maxH = Math.max(140, Math.min(500, window.innerHeight - 220));
      const h = Math.round(Math.max(120, Math.min(maxH, px)));
      root.style.setProperty("--mp-table-h", `${h}px`);
      if (persist) {
        try {
          localStorage.setItem("studio.mpTableH", String(h));
        } catch (_e) {}
      }
      scheduleMapResize();
    }

    // Restore saved layout dimensions if present
    try {
      const savedW = Number(localStorage.getItem("studio.mpSidebarW"));
      if (Number.isFinite(savedW) && savedW >= 230) applySidebarW(savedW, false);
      const savedH = Number(localStorage.getItem("studio.mpTableH"));
      if (Number.isFinite(savedH) && savedH >= 120) applyTableH(savedH, false);
    } catch (_e) {}

    if (hSidebar) {
      let dragging = false;
      hSidebar.addEventListener("pointerdown", (e) => {
        if (e.button !== 0) return;
        dragging = true;
        hSidebar.classList.add("active");
        document.body.classList.add("mp-resizing");
        if (hSidebar.setPointerCapture) hSidebar.setPointerCapture(e.pointerId);
        e.preventDefault();
      });
      hSidebar.addEventListener("pointermove", (e) => {
        if (!dragging) return;
        applySidebarW(window.innerWidth - e.clientX, false);
      });
      const stopSidebarDrag = (e) => {
        if (!dragging) return;
        dragging = false;
        hSidebar.classList.remove("active");
        document.body.classList.remove("mp-resizing");
        applySidebarW(window.innerWidth - e.clientX, true);
        if (state.map) state.map.resize();
        window.dispatchEvent(new Event("resize"));
      };
      hSidebar.addEventListener("pointerup", stopSidebarDrag);
      hSidebar.addEventListener("pointercancel", stopSidebarDrag);
      hSidebar.addEventListener("dblclick", () => {
        applySidebarW(DEFAULT_SIDEBAR_W, true);
        if (state.map) state.map.resize();
        window.dispatchEvent(new Event("resize"));
      });
    }

    if (hTable) {
      let dragging = false;
      hTable.addEventListener("pointerdown", (e) => {
        if (e.button !== 0) return;
        dragging = true;
        hTable.classList.add("active");
        document.body.classList.add("mp-resizing");
        if (hTable.setPointerCapture) hTable.setPointerCapture(e.pointerId);
        e.preventDefault();
      });
      hTable.addEventListener("pointermove", (e) => {
        if (!dragging) return;
        applyTableH(window.innerHeight - e.clientY, false);
      });
      const stopTableDrag = (e) => {
        if (!dragging) return;
        dragging = false;
        hTable.classList.remove("active");
        document.body.classList.remove("mp-resizing");
        applyTableH(window.innerHeight - e.clientY, true);
        if (state.map) state.map.resize();
        window.dispatchEvent(new Event("resize"));
      };
      hTable.addEventListener("pointerup", stopTableDrag);
      hTable.addEventListener("pointercancel", stopTableDrag);
      hTable.addEventListener("dblclick", () => {
        applyTableH(DEFAULT_TABLE_H, true);
        if (state.map) state.map.resize();
        window.dispatchEvent(new Event("resize"));
      });
    }

    window.addEventListener("resize", () => {
      const curW = parseFloat(getComputedStyle(root).getPropertyValue("--mp-sidebar-w")) || DEFAULT_SIDEBAR_W;
      const curH = parseFloat(getComputedStyle(root).getPropertyValue("--mp-table-h")) || DEFAULT_TABLE_H;
      applySidebarW(curW, false);
      applyTableH(curH, false);
    });
  }

  function bindPanelControl() {
    const btn = document.getElementById("mp-panel-btn");
    const menu = document.getElementById("mp-panel-menu");
    const badge = document.getElementById("mp-panel-badge");
    const items = Array.from(document.querySelectorAll("[data-mp-panel-toggle]"));
    const cardBaseMap = document.getElementById("mp-card-basemap");
    const cardGlobal = document.getElementById("mp-card-global");
    const cardHome = document.getElementById("mp-card-home");
    const cardCommand = document.getElementById("mp-card-command");

    const panels = { basemap: false, global: false, home: false, command: false, table: false };

    function syncPanelVisibility() {
      const showRight = panels.basemap || panels.global || panels.home || panels.command;
      const showBottom = panels.table;
      document.body.classList.toggle("mp-show-right", showRight);
      document.body.classList.toggle("mp-show-bottom", showBottom);
      if (cardBaseMap) cardBaseMap.style.display = panels.basemap ? "" : "none";
      if (cardGlobal) cardGlobal.style.display = panels.global ? "" : "none";
      if (cardHome) cardHome.style.display = panels.home ? "" : "none";
      if (cardCommand) cardCommand.style.display = panels.command ? "" : "none";

      items.forEach((it) => {
        const key = it.getAttribute("data-mp-panel-toggle");
        const on = !!panels[key];
        it.classList.toggle("checked", on);
        it.setAttribute("aria-checked", String(on));
      });
      const count = Object.values(panels).filter(Boolean).length;
      if (badge) {
        badge.textContent = String(count);
        badge.classList.toggle("has-count", count > 0);
      }
      requestAnimationFrame(() => {
        if (state.map) state.map.resize();
        window.dispatchEvent(new Event("resize"));
      });
    }

    function setMenuOpen(open) {
      if (!menu || !btn) return;
      menu.classList.toggle("visible", open);
      btn.classList.toggle("open", open);
      btn.setAttribute("aria-expanded", String(open));
    }

    if (btn && menu) {
      btn.addEventListener("click", (e) => {
        e.stopPropagation();
        setMenuOpen(!menu.classList.contains("visible"));
      });

      items.forEach((it) => {
        it.addEventListener("click", (e) => {
          e.stopPropagation();
          const key = it.getAttribute("data-mp-panel-toggle");
          if (Object.prototype.hasOwnProperty.call(panels, key)) {
            panels[key] = !panels[key];
            syncPanelVisibility();
          }
        });
      });

      document.addEventListener("click", (e) => {
        if (!menu.classList.contains("visible")) return;
        const wrap = document.getElementById("mp-panel-wrap");
        if (wrap && wrap.contains(e.target)) return;
        setMenuOpen(false);
      });
    }

    // Default: all 4 unchecked -> super-wide full-screen 2D Mission map
    syncPanelVisibility();
  }

  function bindCardReorder() {
    const container = document.getElementById("mp-right-cards");
    if (!container) return;
    const toast = document.getElementById("mp-status-toast");
    const getCards = () =>
      Array.from(container.querySelectorAll(":scope > .mp-card[data-mp-card]"));

    // Restore saved card order inside right sidebar
    try {
      const saved = JSON.parse(localStorage.getItem("studio.mpRightCardOrder") || "[]");
      if (Array.isArray(saved) && saved.length) {
        saved.forEach((key) => {
          const card = container.querySelector(`:scope > .mp-card[data-mp-card="${key}"]`);
          if (card) container.insertBefore(card, toast || null);
        });
      }
    } catch (_e) {}

    function saveOrder() {
      try {
        const order = getCards().map((c) => c.getAttribute("data-mp-card"));
        localStorage.setItem("studio.mpRightCardOrder", JSON.stringify(order));
      } catch (_e) {}
    }

    // Smooth FLIP slide animation for sibling cards when placeholder moves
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
        el.getBoundingClientRect(); // force reflow
        el.style.transition = "transform 0.44s cubic-bezier(0.32, 0.72, 0, 1)";
        el.style.transform = "translate3d(0, 0, 0)";
        const clear = () => {
          el.style.transition = "";
          el.style.transform = "";
          el.removeEventListener("transitionend", clear);
        };
        el.addEventListener("transitionend", clear);
      });
    }

    getCards().forEach((card) => {
      const head = card.querySelector(".mp-card-head");
      if (!head) return;

      head.addEventListener("pointerdown", (e) => {
        if (e.button !== 0 || e.target.closest("button, input, select")) return;
        e.preventDefault();

        const startX = e.clientX;
        const startY = e.clientY;
        const origRect = card.getBoundingClientRect();
        const offsetX = startX - origRect.left;
        const offsetY = startY - origRect.top;
        let started = false;
        let placeholder = null;
        let mpRaf = 0, mpLastX = startX, mpLastY = startY;

        function startDrag(cx, cy) {
          if (card.__mpSettleTimer) {
            clearTimeout(card.__mpSettleTimer);
            card.__mpSettleTimer = 0;
            card.classList.remove("mp-settling");
          }
          started = true;
          document.body.classList.add("mp-resizing");

          placeholder = document.createElement("div");
          placeholder.className = "mp-card-placeholder";
          placeholder.style.height = `${origRect.height}px`;
          container.insertBefore(placeholder, card);

          card.style.width = `${origRect.width}px`;
          card.style.boxSizing = "border-box";
          card.style.left = `${origRect.left}px`;
          card.style.top = `${origRect.top}px`;
          card.classList.add("mp-floating");
          document.body.appendChild(card);

          moveDrag(cx, cy);
        }

        function moveDrag(cx, cy) {
          const curLeft = cx - offsetX;
          const curTop = cy - offsetY;
          card.style.left = `${curLeft}px`;
          card.style.top = `${curTop}px`;

          // Check visible sibling cards in right sidebar for live FLIP swap
          const siblings = getCards().filter((c) => c !== card && c.style.display !== "none");
          const dragMidY = curTop + origRect.height * 0.5;

          for (const sib of siblings) {
            const r = sib.getBoundingClientRect();
            const sibMidY = r.top + r.height * 0.5;
            const phIdx = Array.from(container.children).indexOf(placeholder);
            const sibIdx = Array.from(container.children).indexOf(sib);

            if (dragMidY < sibMidY && phIdx > sibIdx) {
              flipAnimate(siblings, () => container.insertBefore(placeholder, sib));
              break;
            } else if (dragMidY > sibMidY && phIdx < sibIdx) {
              flipAnimate(siblings, () => container.insertBefore(placeholder, sib.nextSibling));
              break;
            }
          }
        }

        function applyMpDragFrame() {
          mpRaf = 0;
          if (!started) {
            if (Math.hypot(mpLastX - startX, mpLastY - startY) < 4) return;
            startDrag(mpLastX, mpLastY);
          } else {
            moveDrag(mpLastX, mpLastY);
          }
        }

        function onPointerMove(ev) {
          mpLastX = ev.clientX;
          mpLastY = ev.clientY;
          if (!mpRaf) mpRaf = requestAnimationFrame(applyMpDragFrame);
        }

        function finishDrag() {
          if (mpRaf) { cancelAnimationFrame(mpRaf); mpRaf = 0; }
          window.removeEventListener("pointermove", onPointerMove);
          window.removeEventListener("pointerup", finishDrag);
          window.removeEventListener("pointercancel", finishDrag);
          window.removeEventListener("blur", finishDrag);
          document.body.classList.remove("mp-resizing");
          if (!started || !placeholder) return;

          // Smoothly fly dragged card into placeholder rect before docking back in DOM
          const targetRect = placeholder.getBoundingClientRect();
          card.classList.add("mp-settling");
          card.style.left = `${targetRect.left}px`;
          card.style.top = `${targetRect.top}px`;

          const finalize = () => {
            card.__mpSettleTimer = 0;
            card.classList.remove("mp-floating", "mp-settling");
            card.style.width = "";
            card.style.left = "";
            card.style.top = "";
            card.style.boxSizing = "";
            if (placeholder && placeholder.parentNode === container) {
              container.insertBefore(card, placeholder);
              placeholder.remove();
            }
            if (toast) container.appendChild(toast);
            saveOrder();
          };

          card.__mpSettleTimer = setTimeout(finalize, 450);
        }

        window.addEventListener("pointermove", onPointerMove);
        window.addEventListener("pointerup", finishDrag);
        window.addEventListener("pointercancel", finishDrag);
        window.addEventListener("blur", finishDrag);
      });
    });
  }

  function bindTableColumnResizers() {
    const table = document.getElementById("mp-route-table");
    const colgroup = document.getElementById("mp-route-colgroup");
    if (!table || !colgroup) return;
    const wrap = table.parentElement;
    const tbody = table.querySelector("tbody");
    if (wrap && tbody) {
      const updateRowMask = () => {
        const s = wrap.scrollTop || 0;
        if (s > 0.5) {
          const m = `linear-gradient(to bottom, transparent ${s}px, #000 ${s + 6}px)`;
          tbody.style.webkitMaskImage = m;
          tbody.style.maskImage = m;
        } else {
          tbody.style.webkitMaskImage = "";
          tbody.style.maskImage = "";
        }
      };
      wrap.addEventListener("scroll", updateRowMask, { passive: true });
      updateRowMask();
    }
    const cols = Array.from(colgroup.querySelectorAll("col"));
    const ths = Array.from(table.querySelectorAll("thead th"));
    const defaultWidths = cols.map((c) => parseFloat(c.style.width) || 90);
    const minWidths = [44, 110, 82, 82, 58, 96, 60, 54, 96];

    // Weight ratios (sum = 1) so table ALWAYS fills 100% full width cleanly at any viewport/sidebar width
    let weights = defaultWidths.map((w) => w / defaultWidths.reduce((a, b) => a + b, 0));

    try {
      const saved = JSON.parse(localStorage.getItem("studio.mpTableColWeights") || "null");
      if (Array.isArray(saved) && saved.length === cols.length && saved.every((n) => Number.isFinite(n) && n > 0.01)) {
        const s = saved.reduce((a, b) => a + b, 0);
        weights = saved.map((n) => n / s);
      }
    } catch (_e) {}

    function applyWeightsToContainer() {
      const avail = wrap && wrap.clientWidth > 200 ? wrap.clientWidth : 940;
      const widths = weights.map((wt, i) => Math.max(minWidths[i] || 48, wt * avail));
      const total = widths.reduce((a, b) => a + b, 0);
      // If total exceeds avail only because of minWidths, keep total; otherwise lock exact sum === avail
      if (total > avail + 0.5) {
        widths.forEach((w, i) => { cols[i].style.width = `${w}px`; });
        table.style.width = `${Math.round(total)}px`;
      } else {
        widths.forEach((w, i) => { cols[i].style.width = `${w}px`; });
        table.style.width = `${avail}px`;
      }
    }

    function saveWeightsFromCurrent() {
      const cur = cols.map((c, i) => parseFloat(c.style.width) || defaultWidths[i]);
      const sum = cur.reduce((a, b) => a + b, 0);
      if (sum > 0) {
        weights = cur.map((w) => w / sum);
        try {
          localStorage.setItem("studio.mpTableColWeights", JSON.stringify(weights));
        } catch (_e) {}
      }
    }

    applyWeightsToContainer();

    // Re-fit smoothly whenever panel visibility or sidebar width changes
    if (wrap && typeof ResizeObserver !== "undefined") {
      const ro = new ResizeObserver(() => {
        if (!document.body.classList.contains("mp-col-resizing")) {
          applyWeightsToContainer();
        }
      });
      ro.observe(wrap);
    }

    ths.forEach((th, idx) => {
      const resizer = th.querySelector(".mp-col-resizer");
      const col = cols[idx];
      const nextCol = cols[idx + 1];
      if (!resizer || !col || !nextCol) return;

      resizer.addEventListener("pointerdown", (e) => {
        if (e.button !== 0) return;
        e.preventDefault();
        e.stopPropagation();

        // Freeze exact rendered pixel width of every column so 0..idx-1 NEVER shift
        const frozen = ths.map((h, i) => {
          const w = h.getBoundingClientRect().width || parseFloat(cols[i].style.width) || defaultWidths[i];
          cols[i].style.width = `${w}px`;
          return w;
        });
        const startX = e.clientX;
        const startW = frozen[idx];
        const startNextW = frozen[idx + 1];
        const pairSum = startW + startNextW;
        const otherSum = frozen.reduce((acc, w, i) => (i === idx || i === idx + 1 ? acc : acc + w), 0);
        const minCur = minWidths[idx] || 44;
        const minNext = minWidths[idx + 1] || 48;

        table.style.width = `${otherSum + pairSum}px`;
        resizer.classList.add("active");
        document.body.classList.add("mp-resizing", "mp-col-resizing");
        if (resizer.setPointerCapture) resizer.setPointerCapture(e.pointerId);

        const onMove = (ev) => {
          const dx = ev.clientX - startX;
          const desiredW = Math.max(minCur, startW + dx);
          const actualDx = desiredW - startW;
          const desiredNextW = startNextW - actualDx;

          if (desiredNextW >= minNext) {
            // Paired resize: total table stays 100% full width & divider stays 1:1 under cursor!
            col.style.width = `${desiredW}px`;
            nextCol.style.width = `${desiredNextW}px`;
            table.style.width = `${otherSum + pairSum}px`;
          } else {
            // Next column hit minWidth: clamp next column and expand table cleanly so cursor stays 1:1
            col.style.width = `${desiredW}px`;
            nextCol.style.width = `${minNext}px`;
            table.style.width = `${otherSum + desiredW + minNext}px`;
          }
        };

        const onUp = () => {
          window.removeEventListener("pointermove", onMove);
          window.removeEventListener("pointerup", onUp);
          window.removeEventListener("pointercancel", onUp);
          resizer.classList.remove("active");
          document.body.classList.remove("mp-resizing", "mp-col-resizing");
          saveWeightsFromCurrent();
        };

        window.addEventListener("pointermove", onMove);
        window.addEventListener("pointerup", onUp);
        window.addEventListener("pointercancel", onUp);
      });

      resizer.addEventListener("dblclick", (e) => {
        e.stopPropagation();
        const defSum = defaultWidths.reduce((a, b) => a + b, 0);
        weights = defaultWidths.map((w) => w / defSum);
        applyWeightsToContainer();
        saveWeightsFromCurrent();
      });
    });
  }

  window.__missionPlanner = {
    init(map) {
      state.map = map;
      bindUIEvents();
      bindResizeHandles();
      bindPanelControl();
      bindCardReorder();
      bindTableColumnResizers();
      syncGlobalInputsFromState();

      map.on("click", (e) => {
        if (!state.isMissionMode || window.__activeViewMode !== "mission") return;
        const { lat, lng } = e.lngLat;
        if (state.setHomeMode) {
          state.home = { lat: Number(lat.toFixed(7)), lon: Number(lng.toFixed(7)), alt: 0 };
          state.setHomeMode = false;
          const btnSetHome = document.getElementById("mp-btn-set-home");
          if (btnSetHome) {
            btnSetHome.classList.remove("active");
            btnSetHome.textContent = "Set Home";
          }
          const hint = document.getElementById("mp-draw-hint");
          if (hint) hint.innerHTML = `Click the 2D map to add <strong>${state.activeDrawCmd}</strong>. Drag pins to reposition.`;
          syncAll(true);
          return;
        }
        addWaypointAt(lat, lng);
      });

      map.on("mousemove", (e) => {
        if (!state.isMissionMode) return;
        const curEl = document.getElementById("mp-hud-cursor");
        if (curEl) curEl.textContent = `${e.lngLat.lat.toFixed(6)}, ${e.lngLat.lng.toFixed(6)}`;
        const homeEl = document.getElementById("mp-hud-home-dist");
        if (homeEl) {
          if (state.home) {
            const d = haversineMeters(state.home.lat, state.home.lon, e.lngLat.lat, e.lngLat.lng);
            const az = bearingDeg(state.home.lat, state.home.lon, e.lngLat.lat, e.lngLat.lng);
            homeEl.textContent = `${formatDist(d)} · AZ ${Math.round(az)}°`;
          } else {
            homeEl.textContent = "-- m · AZ --°";
          }
        }
      });

      loadSavedMissionOnBoot();
    },

    setMode(mode) {
      state.isMissionMode = mode === "mission";
      const map = state.map;
      if (map && map.getCanvas()) {
        map.getCanvas().style.cursor = state.isMissionMode ? "crosshair" : "";
      }
      syncAll(true);
    },

    onStyleLoaded(map, isMissionMode) {
      state.map = map;
      state.isMissionMode = Boolean(isMissionMode) && window.__activeViewMode === "mission";
      if (map && map.getCanvas()) {
        map.getCanvas().style.cursor = state.isMissionMode ? "crosshair" : "";
      }
      if (state.isMissionMode) {
        ensureMapLayers(map);
        renderMarkers(map);
      } else {
        remove2DMapLayers(map);
        clearMarkers();
      }
    },

    flyToMission3D(map) {
      fitMapToMission(map || state.map, true);
    },

    flyToMission2D(map) {
      fitMapToMission(map || state.map, false);
    },

    getMissionCenter() {
      const b = getMissionBounds();
      if (!b || !b.pts || b.pts.length === 0) return null;
      return [(b.minLon + b.maxLon) * 0.5, (b.minLat + b.maxLat) * 0.5];
    },

    syncTo3D() {
      if (state.waypoints.length === 0) {
        state.hasSavedFor3D = false;
        if (window.__drone3d && typeof window.__drone3d.setMission === "function") {
          window.__drone3d.setMission(null);
        }
        return;
      }
      state.hasSavedFor3D = true;
      const payload = {
        savedAt: new Date().toISOString(),
        source: state.source,
        rawTrack: state.rawTrack,
        home: state.home,
        params: state.params,
        waypoints: state.waypoints
      };
      if (window.__drone3d && typeof window.__drone3d.setMission === "function") {
        window.__drone3d.setMission(payload);
      }
    },

    getState() {
      return {
        home: state.home,
        params: state.params,
        waypoints: state.waypoints,
        isMissionMode: state.isMissionMode,
        hasSavedFor3D: state.hasSavedFor3D
      };
    },

    addWaypointAt
  };
})();
