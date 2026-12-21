/*
 * drone_3d.js — High-Detail Procedural 3D Tactical Quadcopter (Freefly Astro-inspired),
 * 3D Elevated Mission Trajectory, Real Kinematic & PX4 ULog Playback Engine,
 * Pilot Chase POV & Live 3D Gimbal FPV Camera for MapLibre GL JS v5 + Three.js.
 */
(() => {
  "use strict";

  const CUSTOM_LAYER_ID = "drone-3d-layer";
  const DEG = Math.PI / 180;
  const G_ACCEL = 9.80665;
  const NON_POS_CMDS = new Set(["DELAY", "RETURN_TO_LAUNCH", "CONDITION_YAW"]);

  const sim = {
    map: null,
    is3DMode: true,
    layerAttached: false,
    mission: null,         // { home, params, waypoints, rawTrack, source }
    terrainAslPts: [],     // cached real DEM elevations along mission
    homeTerrainAsl: 0,
    timeline: [],          // compiled kinematic keyframes: { t, lat, lon, altAgl, altMsl, terrainAsl, speed, roll, pitch, yaw, wpIdx, cmd }
    totalDuration: 0,
    sourceLabel: "KINEMATIC",

    // Live playback state
    status: "idle",        // "idle" | "running" | "stopped"
    elapsed: 0,
    timeScale: 1,
    fpvMode: false,
    fpvTransitioning: false,
    fpvGimbalTiltDeg: -8,  // default -8° forward horizon look in onboard FPV (-4° .. -48°)
    fpvYawOffsetDeg: 0,    // temporary gimbal look-around offset while dragging in FPV
    fovCurrent: 36.87,     // smoothly animates 36.87° (Chase) <-> 60° (Wide-Angle Onboard Drone Cam)
    chaseYawSmooth: null,
    chaseDistM: 6.8,       // persistent user zoom distance along center ray to 1:1 drone (2.4 m .. 260 m)
    chaseDistTargetM: 6.8,
    chaseOrbitYawOffset: 0,    // drone-locked orbit yaw offset while left/right dragging
    chaseOrbitPitchOffset: 0,  // drone-locked orbit pitch offset while left/right dragging
    lastFrameTs: 0,
    lastDomUpdateTs: 0,
    canvasWidth: 1280,
    canvasHeight: 768,
    rafId: 0,
    auxRafId: 0,
    auxLastTs: 0,
    rotorAngle: 0,

    // Pre-flight 3-second initialization sequence (smooth camera fly-in + tile warmup + motor spool-up)
    initPhase: false,
    initElapsed: 0,
    initCamArrived: false,
    initStartCam: null,

    // Interactive drone-locked orbit override (left/right drag orbits AROUND moving drone -> holds angle)
    chaseDragActive: false,
    chaseDragLastX: 0,
    chaseDragLastY: 0,
    returningToChase: false,
    introTransition: false,
    fpvDragActive: false,
    fpvDragLastX: 0,
    fpvDragLastY: 0,
    mapInputBound: false,

    // Pre-allocated scratch matrices to eliminate per-frame GC allocations
    _projMat: null,
    _modelMat: null,
    _mvpMat: null,

    // Current drone pose (WGS-84 + local attitude)
    pose: {
      lat: -7.2575,
      lon: 112.7521,
      altAgl: 0,
      altMsl: 0,
      terrainAsl: 0,
      speed: 0,
      roll: 0,
      pitch: 0,
      yaw: 0,
      wpIdx: 0,
      cmd: "READY"
    },

    // Three.js objects
    renderer: null,
    scene: null,
    camera: null,
    droneRoot: null,
    droneBodyGroup: null,
    gimbalPitchGroup: null,
    propellers: [],
    rotorDiscs: [],
    dropBeamLine: null,
    groundRing: null,
    routeGroup: null,
    poiGroup: null,
    signalGroup: null,
    signalRayPool: [],
    signalLabelTexCache: new Map(), // key -> { tex, aspect }
    signalScreenRays: [],           // [{ noradId, ch, pts: [[sx,sy]...] }] for click-to-inspect
    signalRaysEnabled: false,
    signalOpacity: 0.78,
    selectedGnssNorad: null,
    hoveredGnssNorad: null,
    hoverAnimScales: new Map(),     // noradId -> smooth scale factor [1.0 .. 1.24]
    gnssElevationMaskDeg: 10.0,
    gnssMaxChannels: 16,
    gnssSolution: null,
    gnssRayHits: new Map(),     // noradId -> hitDistM (from 3D building raycast)
    gnssEvalInFlight: false,
    gnssLastEvalMs: 0,
    gnssPrevPose: null,
    gnssPollTimer: null,
    gnssFootprintCache: null,   // { ts, lat, lon, footprints } to avoid 650ms queryRenderedFeatures churn
    canvasRect: null,           // cached canvas bounding rect (zero layout thrash on pointermove)
    idleRepaintTimer: 0,        // 30 FPS throttled repaint timer when paused/idle waves are active
    waypointLabels: [],    // { wpIdx, text, x, y, z, stackIdx, aspect, mesh } — Home 3D play-only proximity labels
    poiLabels: [],         // { text, category, lon, lat, x, y, z, aspect, mesh } — Roof-elevated depth-tested Google-style POI labels
    poiLastRetryTs: 0,
    googlePoiCache: new Map(), // cellKey -> Array<{ name, lat, lon, category }>
    googlePoiLastCell: "",
    googlePoiFetching: false,
    ofmSprite: { json: null, img: null, ready: false, loading: false },
    proxBaseFilters: new Map(), // layerId -> original MapLibre filter expression (for road/POI proximity culling)
    proxBaseMeta: new Map(),    // layerId -> original layout/paint/kind metadata for instant Idle <-> Play switching
    proxUrbanOrder: [],         // ordered urban symbol layer IDs to toggle above/below building-3d-colored
    proxFlightStylingActive: false,
    proxLastLat: null,
    proxLastLon: null,
    proxActive: false
  };

  // =========================================================================
  // 1) GEODESIC & INTERPOLATION HELPERS
  // =========================================================================
  function haversineM(lat1, lon1, lat2, lon2) {
    const R = 6371008.8;
    const dLat = (lat2 - lat1) * DEG;
    const dLon = (lon2 - lon1) * DEG;
    const a =
      Math.sin(dLat / 2) * Math.sin(dLat / 2) +
      Math.cos(lat1 * DEG) * Math.cos(lat2 * DEG) * Math.sin(dLon / 2) * Math.sin(dLon / 2);
    return 2 * R * Math.atan2(Math.sqrt(a), Math.sqrt(1 - a));
  }

  function bearingDeg(lat1, lon1, lat2, lon2) {
    const f1 = lat1 * DEG;
    const f2 = lat2 * DEG;
    const dl = (lon2 - lon1) * DEG;
    const y = Math.sin(dl) * Math.cos(f2);
    const x = Math.cos(f1) * Math.sin(f2) - Math.sin(f1) * Math.cos(f2) * Math.cos(dl);
    return ((Math.atan2(y, x) * 180) / Math.PI + 360) % 360;
  }

  function offsetLatLon(lat, lon, northM, eastM) {
    const dLat = northM / 111132.92;
    const dLon = eastM / (111319.49 * Math.max(0.1, Math.cos(lat * DEG)));
    return { lat: lat + dLat, lon: lon + dLon };
  }

  function lerpAngleDeg(a, b, t) {
    let diff = ((b - a + 540) % 360) - 180;
    return (a + diff * t + 360) % 360;
  }

  function formatTime(sec) {
    const s = Math.max(0, Math.round(sec));
    const m = Math.floor(s / 60);
    const r = s % 60;
    return `${String(m).padStart(2, "0")}:${String(r).padStart(2, "0")}`;
  }

  // =========================================================================
  // 2) HIGH-DETAIL PROCEDURAL 3D TACTICAL QUADCOPTER (FREEFLY ASTRO STYLE)
  //    Local Axes: +X = East/Right, +Y = UP, -Z = Forward Nose
  // =========================================================================
  function createRotorBlurTexture() {
    const sz = 128;
    const c = document.createElement("canvas");
    c.width = sz;
    c.height = sz;
    const ctx = c.getContext("2d");
    const cx = sz / 2;
    const cy = sz / 2;
    ctx.clearRect(0, 0, sz, sz);

    const grad = ctx.createRadialGradient(cx, cy, 6, cx, cy, sz * 0.49);
    grad.addColorStop(0.0, "rgba(30, 34, 42, 0.35)");
    grad.addColorStop(0.22, "rgba(180, 195, 212, 0.14)");
    grad.addColorStop(0.76, "rgba(215, 226, 238, 0.24)");
    grad.addColorStop(0.92, "rgba(241, 106, 54, 0.18)");
    grad.addColorStop(1.0, "rgba(255, 255, 255, 0.0)");
    ctx.fillStyle = grad;
    ctx.beginPath();
    ctx.arc(cx, cy, sz * 0.49, 0, Math.PI * 2);
    ctx.fill();

    // Subtle radial motion streaks for spinning blades
    for (let k = 0; k < 4; k++) {
      const a0 = (k * Math.PI) / 2;
      ctx.fillStyle = "rgba(20, 24, 30, 0.16)";
      ctx.beginPath();
      ctx.moveTo(cx, cy);
      ctx.arc(cx, cy, sz * 0.47, a0, a0 + 0.42);
      ctx.closePath();
      ctx.fill();
    }

    const tex = new THREE.CanvasTexture(c);
    tex.needsUpdate = true;
    return tex;
  }

  function buildTacticalDroneModel() {
    const root = new THREE.Group();
    const body = new THREE.Group();
    root.add(body);

    const matCanopy = new THREE.MeshPhongMaterial({
      color: 0x3b424d,
      emissive: 0x05070a,
      specular: 0x8ea0b5,
      shininess: 54
    });
    const matShellDark = new THREE.MeshPhongMaterial({
      color: 0x1b2028,
      emissive: 0x020305,
      specular: 0x4b5563,
      shininess: 30
    });
    const matCarbon = new THREE.MeshPhongMaterial({
      color: 0x12151b,
      emissive: 0x020203,
      specular: 0x3c4452,
      shininess: 22
    });
    const matMetal = new THREE.MeshPhongMaterial({
      color: 0x5c6675,
      emissive: 0x080a0e,
      specular: 0xb8c5d6,
      shininess: 76
    });
    const matCopper = new THREE.MeshPhongMaterial({
      color: 0xd47c2c,
      emissive: 0x261103,
      specular: 0xffd094,
      shininess: 92
    });
    const matAccent = new THREE.MeshPhongMaterial({
      color: 0xf16a36,
      emissive: 0x5c1a04,
      specular: 0xffa77a,
      shininess: 42
    });
    const matWireRed = new THREE.MeshPhongMaterial({
      color: 0xc9351e,
      emissive: 0x240602,
      shininess: 18
    });
    const matLedFront = new THREE.MeshBasicMaterial({
      color: 0xff7b29
    });
    const matLedRed = new THREE.MeshBasicMaterial({
      color: 0xff2e2e
    });
    const matLedGreen = new THREE.MeshBasicMaterial({
      color: 0x1ee870
    });
    const matLensGlass = new THREE.MeshPhongMaterial({
      color: 0x144b91,
      emissive: 0x061936,
      specular: 0x93c5fd,
      shininess: 130
    });
    const matProp = new THREE.MeshPhongMaterial({
      color: 0x15181e,
      emissive: 0x020204,
      specular: 0x526072,
      shininess: 34,
      side: THREE.DoubleSide
    });
    const matRubber = new THREE.MeshLambertMaterial({
      color: 0x0c0e12
    });

    const rotorTex = createRotorBlurTexture();
    const matRotorDisc = new THREE.MeshBasicMaterial({
      map: rotorTex,
      transparent: true,
      opacity: 0.85,
      depthWrite: false,
      side: THREE.DoubleSide
    });

    // --- A. SCULPTED AERODYNAMIC CENTER CANOPY & CHASSIS ---
    // Lower carbon center hub chassis
    const hubLower = new THREE.Mesh(new THREE.CylinderGeometry(0.185, 0.16, 0.065, 8), matCarbon);
    hubLower.rotation.y = Math.PI / 8;
    hubLower.scale.set(1.05, 1.0, 1.32);
    hubLower.position.set(0, 0.0, 0.0);
    body.add(hubLower);

    // Mid electronics collar with recessed orange telemetry accent strip
    const hubMid = new THREE.Mesh(new THREE.CylinderGeometry(0.195, 0.185, 0.032, 8), matShellDark);
    hubMid.rotation.y = Math.PI / 8;
    hubMid.scale.set(1.06, 1.0, 1.34);
    hubMid.position.set(0, 0.042, 0.0);
    body.add(hubMid);

    const accentTrim = new THREE.Mesh(new THREE.CylinderGeometry(0.197, 0.197, 0.011, 8), matAccent);
    accentTrim.rotation.y = Math.PI / 8;
    accentTrim.scale.set(1.065, 1.0, 1.345);
    accentTrim.position.set(0, 0.046, 0.0);
    body.add(accentTrim);

    // Upper sculpted aerodynamic gunmetal dome (sleek tapered Freefly Astro shell)
    const domeGeo = new THREE.SphereGeometry(0.195, 20, 12, 0, Math.PI * 2, 0, Math.PI * 0.56);
    const dome = new THREE.Mesh(domeGeo, matCanopy);
    dome.scale.set(1.04, 0.62, 1.38);
    dome.position.set(0, 0.048, -0.01);
    body.add(dome);

    // Rear recessed avionics / dual battery module & anti-jam GNSS antenna puck
    const rearPack = new THREE.Mesh(new THREE.BoxGeometry(0.17, 0.068, 0.13), matShellDark);
    rearPack.position.set(0, 0.035, 0.21);
    rearPack.rotation.x = 0.14;
    body.add(rearPack);

    const gnssPuck = new THREE.Mesh(new THREE.CylinderGeometry(0.055, 0.062, 0.022, 16), matCanopy);
    gnssPuck.position.set(0, 0.168, 0.02);
    body.add(gnssPuck);

    const gnssRing = new THREE.Mesh(new THREE.TorusGeometry(0.056, 0.004, 8, 20), matCopper);
    gnssRing.rotation.x = Math.PI / 2;
    gnssRing.position.set(0, 0.166, 0.02);
    body.add(gnssRing);

    // Forward status visor bar (clearly distinguishes nose direction!)
    const noseVisor = new THREE.Mesh(new THREE.BoxGeometry(0.13, 0.016, 0.024), matLedFront);
    noseVisor.position.set(0, 0.056, -0.252);
    body.add(noseVisor);

    // --- B. 4 SIGNATURE CRANKED / BENT CARBON X-ARMS + INVERTED UNDERSLUNG MOTORS ---
    const propellers = [];
    const rotorDiscs = [];
    const armAngles = [
      { deg: -45, front: true, side: "right", cw: 1 },   // Front-Right (+X, -Z)
      { deg: 45, front: true, side: "left", cw: -1 },    // Front-Left (-X, -Z)
      { deg: -135, front: false, side: "right", cw: -1 },// Rear-Right (+X, +Z)
      { deg: 135, front: false, side: "left", cw: 1 }    // Rear-Left (-X, +Z)
    ];

    armAngles.forEach((cfg) => {
      const armGroup = new THREE.Group();
      armGroup.rotation.y = cfg.deg * DEG;
      body.add(armGroup);

      // Cranked S-bend arm along local -Z (radius 0.16 -> dips smoothly -> extends to 0.62)
      const curve = new THREE.CatmullRomCurve3([
        new THREE.Vector3(0, 0.038, -0.15),
        new THREE.Vector3(0, 0.046, -0.23),
        new THREE.Vector3(0, -0.012, -0.32),
        new THREE.Vector3(0, -0.026, -0.45),
        new THREE.Vector3(0, -0.020, -0.61)
      ]);
      const armTube = new THREE.Mesh(new THREE.TubeGeometry(curve, 16, 0.022, 10, false), matCanopy);
      armGroup.add(armTube);

      // Arm root clamp bracket
      const clamp = new THREE.Mesh(new THREE.CylinderGeometry(0.031, 0.031, 0.048, 10), matCarbon);
      clamp.rotation.x = Math.PI / 2;
      clamp.position.set(0, 0.036, -0.18);
      armGroup.add(clamp);

      // Subtle braided red/orange ESC power wire loop underneath arm root (exact photo detail!)
      const wireCurve = new THREE.CatmullRomCurve3([
        new THREE.Vector3(0.022, -0.005, -0.14),
        new THREE.Vector3(0.030, -0.048, -0.21),
        new THREE.Vector3(0.012, -0.024, -0.30)
      ]);
      const wireMesh = new THREE.Mesh(new THREE.TubeGeometry(wireCurve, 8, 0.0045, 6, false), matWireRed);
      armGroup.add(wireMesh);

      // --- MOTOR POD AT ARM TIP (z = -0.62) ---
      const tipX = 0;
      const tipY = -0.018;
      const tipZ = -0.62;

      // Top rounded motor pod housing
      const podBody = new THREE.Mesh(new THREE.CylinderGeometry(0.048, 0.052, 0.044, 16), matCanopy);
      podBody.position.set(tipX, tipY + 0.018, tipZ);
      armGroup.add(podBody);

      const podCap = new THREE.Mesh(
        new THREE.SphereGeometry(0.048, 14, 8, 0, Math.PI * 2, 0, Math.PI * 0.5),
        matShellDark
      );
      podCap.scale.set(1, 0.52, 1);
      podCap.position.set(tipX, tipY + 0.039, tipZ);
      armGroup.add(podCap);

      // Glowing 360° navigation LED dome ring (Front = Amber-Orange, Rear-Right = Green, Rear-Left = Red)
      const ledMat = cfg.front ? matLedFront : (cfg.side === "right" ? matLedGreen : matLedRed);
      const ledRing = new THREE.Mesh(new THREE.CylinderGeometry(0.0505, 0.0505, 0.012, 16), ledMat);
      ledRing.position.set(tipX, tipY + 0.028, tipZ);
      armGroup.add(ledRing);

      // UNDERSLUNG Copper-Bronze Brushless Motor Stator & Bell (facing DOWN like Freefly Astro!)
      const motorMount = new THREE.Mesh(new THREE.CylinderGeometry(0.042, 0.038, 0.016, 16), matCarbon);
      motorMount.position.set(tipX, tipY - 0.010, tipZ);
      armGroup.add(motorMount);

      const copperBell = new THREE.Mesh(new THREE.CylinderGeometry(0.039, 0.037, 0.028, 18), matCopper);
      copperBell.position.set(tipX, tipY - 0.030, tipZ);
      armGroup.add(copperBell);

      const motorCapBot = new THREE.Mesh(new THREE.CylinderGeometry(0.032, 0.022, 0.014, 14), matCarbon);
      motorCapBot.position.set(tipX, tipY - 0.050, tipZ);
      armGroup.add(motorCapBot);

      // UNDERSLUNG 2-Blade Tapered Carbon Propeller + Motion-Blur Disc
      const propGroup = new THREE.Group();
      propGroup.position.set(tipX, tipY - 0.058, tipZ);
      propGroup.userData.dir = cfg.cw;
      armGroup.add(propGroup);

      const hubNut = new THREE.Mesh(new THREE.CylinderGeometry(0.013, 0.016, 0.016, 10), matMetal);
      propGroup.add(hubNut);

      // Sculpted 2-blade prop
      const bladeGeo = new THREE.BoxGeometry(0.56, 0.0045, 0.042);
      const blade = new THREE.Mesh(bladeGeo, matProp);
      blade.rotation.x = 0.08 * cfg.cw;
      propGroup.add(blade);

      // Orange safety tips on propeller ends
      for (const sgn of [-1, 1]) {
        const tipMark = new THREE.Mesh(new THREE.BoxGeometry(0.036, 0.0052, 0.038), matAccent);
        tipMark.position.set(sgn * 0.265, 0, 0);
        propGroup.add(tipMark);
      }
      propellers.push(propGroup);

      // Translucent spinning blur disc
      const disc = new THREE.Mesh(new THREE.CircleGeometry(0.285, 24), matRotorDisc);
      disc.rotation.x = Math.PI / 2;
      disc.position.set(tipX, tipY - 0.060, tipZ);
      armGroup.add(disc);
      rotorDiscs.push(disc);
    });

    // --- C. TALL V-ANGLED CARBON LANDING GEAR SKIDS (EXACT SILHOUETTE FROM PHOTO) ---
    for (const sgn of [-1, 1]) {
      // Main tall angled strut flaring down & outward from belly to horizontal skid
      const legStart = new THREE.Vector3(sgn * 0.105, -0.028, 0.02);
      const legEnd = new THREE.Vector3(sgn * 0.34, -0.47, 0.04);
      const legCurve = new THREE.LineCurve3(legStart, legEnd);
      const leg = new THREE.Mesh(new THREE.TubeGeometry(legCurve, 4, 0.013, 8, false), matCarbon);
      body.add(leg);

      // Secondary upper brace strut for realistic industrial strength
      const braceStart = new THREE.Vector3(sgn * 0.095, -0.025, -0.10);
      const braceEnd = new THREE.Vector3(sgn * 0.24, -0.26, -0.01);
      const brace = new THREE.Mesh(new THREE.TubeGeometry(new THREE.LineCurve3(braceStart, braceEnd), 4, 0.008, 6, false), matCarbon);
      body.add(brace);

      // T-joint clamp where leg meets horizontal skid
      const tJoint = new THREE.Mesh(new THREE.CylinderGeometry(0.019, 0.019, 0.042, 10), matMetal);
      tJoint.rotation.x = Math.PI / 2;
      tJoint.position.set(sgn * 0.34, -0.47, 0.04);
      body.add(tJoint);

      // Long horizontal tubular carbon landing skid
      const skid = new THREE.Mesh(new THREE.CylinderGeometry(0.012, 0.012, 0.72, 10), matCarbon);
      skid.rotation.x = Math.PI / 2;
      skid.position.set(sgn * 0.34, -0.47, -0.01);
      body.add(skid);

      // Rubber shock end-caps on front & back of each skid
      for (const zEnd of [-0.37, 0.35]) {
        const foot = new THREE.Mesh(new THREE.CylinderGeometry(0.018, 0.018, 0.036, 10), matRubber);
        foot.rotation.x = Math.PI / 2;
        foot.position.set(sgn * 0.34, -0.47, zEnd);
        body.add(foot);
      }
    }

    // --- D. DETAILED UNDERSLUNG 3-AXIS EO/IR GIMBAL CAMERA PAYLOAD ---
    const gimbalBase = new THREE.Group();
    gimbalBase.position.set(0, -0.045, -0.04);
    body.add(gimbalBase);

    // Vibration-damping top plate + 4 rubber isolator balls
    const dampPlateTop = new THREE.Mesh(new THREE.BoxGeometry(0.13, 0.014, 0.13), matCarbon);
    gimbalBase.add(dampPlateTop);
    for (const dx of [-0.048, 0.048]) {
      for (const dz of [-0.048, 0.048]) {
        const ball = new THREE.Mesh(new THREE.SphereGeometry(0.014, 8, 8), matRubber);
        ball.position.set(dx, -0.018, dz);
        gimbalBase.add(ball);
      }
    }
    const dampPlateBot = new THREE.Mesh(new THREE.BoxGeometry(0.115, 0.012, 0.115), matCarbon);
    dampPlateBot.position.set(0, -0.034, 0);
    gimbalBase.add(dampPlateBot);

    // Yaw motor housing
    const yawMotor = new THREE.Mesh(new THREE.CylinderGeometry(0.034, 0.034, 0.036, 14), matShellDark);
    yawMotor.position.set(0, -0.056, 0);
    gimbalBase.add(yawMotor);

    const yawCopper = new THREE.Mesh(new THREE.CylinderGeometry(0.035, 0.035, 0.008, 14), matCopper);
    yawCopper.position.set(0, -0.058, 0);
    gimbalBase.add(yawCopper);

    // 3-Axis L-Yoke Roll & Pitch Arm
    const yokeArmTop = new THREE.Mesh(new THREE.BoxGeometry(0.028, 0.016, 0.12), matMetal);
    yokeArmTop.position.set(0, -0.080, 0.035);
    gimbalBase.add(yokeArmTop);

    const yokeArmVert = new THREE.Mesh(new THREE.BoxGeometry(0.028, 0.135, 0.022), matMetal);
    yokeArmVert.position.set(0, -0.142, 0.085);
    gimbalBase.add(yokeArmVert);

    const rollMotor = new THREE.Mesh(new THREE.CylinderGeometry(0.026, 0.026, 0.028, 12), matShellDark);
    rollMotor.rotation.x = Math.PI / 2;
    rollMotor.position.set(0, -0.195, 0.078);
    gimbalBase.add(rollMotor);

    // Side pitch yoke arms cradling camera body
    const pitchYoke = new THREE.Mesh(new THREE.BoxGeometry(0.135, 0.020, 0.022), matMetal);
    pitchYoke.position.set(0, -0.195, 0.055);
    gimbalBase.add(pitchYoke);

    for (const sgn of [-1, 1]) {
      const sideArm = new THREE.Mesh(new THREE.BoxGeometry(0.018, 0.022, 0.095), matCarbon);
      sideArm.position.set(sgn * 0.068, -0.195, 0.012);
      gimbalBase.add(sideArm);
    }

    // Stabilized EO/IR Camera Head (counter-stabilizes pitch/roll!)
    const camHead = new THREE.Group();
    camHead.position.set(0, -0.195, -0.012);
    gimbalBase.add(camHead);

    // Camera main body housing
    const camBody = new THREE.Mesh(new THREE.BoxGeometry(0.112, 0.092, 0.098), matShellDark);
    camHead.add(camBody);

    // Stepped main EO telephoto lens barrel facing forward (-Z)
    const lensBarrelOuter = new THREE.Mesh(new THREE.CylinderGeometry(0.042, 0.046, 0.072, 18), matCarbon);
    lensBarrelOuter.rotation.x = Math.PI / 2;
    lensBarrelOuter.position.set(-0.012, 0.0, -0.076);
    camHead.add(lensBarrelOuter);

    // Machined copper-orange optical focus ring
    const lensRing = new THREE.Mesh(new THREE.CylinderGeometry(0.0435, 0.0435, 0.009, 18), matCopper);
    lensRing.rotation.x = Math.PI / 2;
    lensRing.position.set(-0.012, 0.0, -0.094);
    camHead.add(lensRing);

    // Deep sapphire-coated optical objective glass
    const lensGlass = new THREE.Mesh(new THREE.CylinderGeometry(0.033, 0.033, 0.008, 18), matLensGlass);
    lensGlass.rotation.x = Math.PI / 2;
    lensGlass.position.set(-0.012, 0.0, -0.112);
    camHead.add(lensGlass);

    // Secondary Thermal IR mini-aperture beside main EO barrel
    const irBarrel = new THREE.Mesh(new THREE.CylinderGeometry(0.018, 0.020, 0.042, 14), matMetal);
    irBarrel.rotation.x = Math.PI / 2;
    irBarrel.position.set(0.036, 0.016, -0.062);
    camHead.add(irBarrel);

    const irGlass = new THREE.Mesh(new THREE.CylinderGeometry(0.013, 0.013, 0.006, 12), matAccent);
    irGlass.rotation.x = Math.PI / 2;
    irGlass.position.set(0.036, 0.016, -0.083);
    camHead.add(irGlass);

    return { root, body, camHead, propellers, rotorDiscs };
  }

  // =========================================================================
  // 3) MISSION KINEMATICS & ULOG FLIGHT COMPILER (REAL SPEED + REAL DEM ALT)
  // =========================================================================
  async function fetchMissionTerrainElevations(mission) {
    const pts = [];
    if (mission.home) pts.push([mission.home.lat, mission.home.lon]);
    for (const wp of mission.waypoints || []) {
      if (!NON_POS_CMDS.has(wp.command) && wp.lat != null && wp.lon != null) {
        pts.push([wp.lat, wp.lon]);
      }
    }
    if (pts.length === 0) return [];
    try {
      const resp = await fetch("/api/elevation/batch", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ points: pts })
      });
      if (!resp.ok) return [];
      const data = await resp.json();
      return Array.isArray(data.elevations_m) ? data.elevations_m : [];
    } catch (_e) {
      return [];
    }
  }

  function compileTimeline(mission, demElevs) {
    const timeline = [];
    const params = mission.params || {};
    const cruiseSpeed = Math.max(2, Number(params.cruiseSpeed) || 15);
    const loiterRadius = Math.max(8, Number(params.loiterRadius) || 45);
    const frame = params.frame || "Relative";

    const homeTerrainAsl =
      (demElevs && typeof demElevs[0] === "number" ? demElevs[0] : null) ??
      (mission.home && typeof mission.home.terrainAsl === "number" ? mission.home.terrainAsl : 0);
    sim.homeTerrainAsl = homeTerrainAsl;

    // CASE A: Exact recorded PX4 .ulg kinematics track available!
    if (
      mission.source === "ulg" &&
      Array.isArray(mission.rawTrack) &&
      mission.rawTrack.length >= 4
    ) {
      sim.sourceLabel = "PX4 ULOG REAL TELEMETRY";
      for (let i = 0; i < mission.rawTrack.length; i++) {
        const pt = mission.rawTrack[i];
        const altAgl = Math.max(0.5, Number(pt.alt) || 0);
        const altMsl = Number.isFinite(pt.altMsl) ? pt.altMsl : homeTerrainAsl + altAgl;
        timeline.push({
          t: Number(pt.t) || 0,
          lat: pt.lat,
          lon: pt.lon,
          altAgl,
          altMsl,
          terrainAsl: homeTerrainAsl,
          speed: Number(pt.speed) || 0,
          roll: Number(pt.roll) || 0,
          pitch: Number(pt.pitch) || 0,
          yaw: Number(pt.yaw) || 0,
          wpIdx: Math.min(
            (mission.waypoints || []).length - 1,
            Math.floor((i / mission.rawTrack.length) * (mission.waypoints || []).length)
          ),
          cmd: i === 0 ? "TAKEOFF" : i === mission.rawTrack.length - 1 ? "LAND" : "ULOG FLIGHT"
        });
      }
      return timeline;
    }

    // CASE B: Mission Planner Kinematic Compiler driven by exact Cruise Speed, Loiter Radius, Alt Frame & Real DEM
    sim.sourceLabel = `CRUISE ${cruiseSpeed.toFixed(0)} m/s · ${frame.toUpperCase()}`;
    const home = mission.home || (() => {
      const firstPos = (mission.waypoints || []).find((w) => !NON_POS_CMDS.has(w.command) && w.lat != null && w.lon != null);
      return firstPos ? { lat: firstPos.lat, lon: firstPos.lon, alt: 0 } : null;
    })();
    if (!home) return timeline;

    let t = 0;
    let curLat = home.lat;
    let curLon = home.lon;
    let curAltAgl = 0.6;
    let curYaw = 0;
    let demCursor = 1; // index 0 was home

    const toAltAgl = (wpAlt, localTerrain) => {
      const a = Number(wpAlt) || 0;
      if (frame === "Absolute") {
        return Math.max(1.0, a - localTerrain);
      }
      return Math.max(0.6, a);
    };

    const pushSample = (lat, lon, altAgl, terrainAsl, speed, roll, pitch, yaw, wpIdx, cmd) => {
      timeline.push({
        t,
        lat,
        lon,
        altAgl,
        altMsl: terrainAsl + altAgl,
        terrainAsl,
        speed,
        roll,
        pitch,
        yaw,
        wpIdx,
        cmd
      });
    };

    // Initial ground idle point at Home
    pushSample(curLat, curLon, 0.6, homeTerrainAsl, 0, 0, 0, curYaw, 0, "HOME");

    const wps = mission.waypoints || [];
    for (let i = 0; i < wps.length; i++) {
      const wp = wps[i];
      const cmd = wp.command || "WAYPOINT";

      if (cmd === "DELAY") {
        const waitSec = Math.max(1, Number(wp.param) || 10);
        t += waitSec;
        pushSample(curLat, curLon, curAltAgl, homeTerrainAsl, 0, 0, 0, curYaw, i, "DELAY");
        continue;
      }

      if (cmd === "CONDITION_YAW") {
        const targetYaw = ((Number(wp.param) || 0) % 360 + 360) % 360;
        const turnSteps = 8;
        const startYaw = curYaw;
        for (let s = 1; s <= turnSteps; s++) {
          t += 0.25;
          curYaw = lerpAngleDeg(startYaw, targetYaw, s / turnSteps);
          pushSample(curLat, curLon, curAltAgl, homeTerrainAsl, 0, 0, 0, curYaw, i, "COND_YAW");
        }
        continue;
      }

      let tgtLat = curLat;
      let tgtLon = curLon;
      let localTerrain = homeTerrainAsl;

      if (cmd === "RETURN_TO_LAUNCH") {
        tgtLat = home.lat;
        tgtLon = home.lon;
        localTerrain = homeTerrainAsl;
      } else if (wp.lat != null && wp.lon != null) {
        tgtLat = wp.lat;
        tgtLon = wp.lon;
        if (demElevs && typeof demElevs[demCursor] === "number") {
          localTerrain = demElevs[demCursor];
        }
        demCursor++;
      }

      const tgtAltAgl = cmd === "LAND" ? 0.6 : toAltAgl(wp.alt ?? params.defaultAlt ?? 60, localTerrain);
      const horizDist = haversineM(curLat, curLon, tgtLat, tgtLon);
      const vertDist = Math.abs(tgtAltAgl - curAltAgl);

      if (cmd === "TAKEOFF") {
        // Climb vertically first (if close) or sloped takeoff
        const climbRate = Math.max(2.5, cruiseSpeed * 0.28);
        const legDur = Math.max(2.0, Math.max(vertDist / climbRate, horizDist / (cruiseSpeed * 0.65)));
        if (horizDist > 2) curYaw = bearingDeg(curLat, curLon, tgtLat, tgtLon);
        const steps = Math.max(6, Math.min(24, Math.ceil(legDur * 2)));
        const startLat = curLat, startLon = curLon, startAlt = curAltAgl;
        for (let s = 1; s <= steps; s++) {
          const uRaw = s / steps;
          // Smooth S-curve liftoff ramp (gentle acceleration off the pad like real PX4 takeoff!)
          const u = uRaw * uRaw * (3 - 2 * uRaw);
          const du = 6 * uRaw * (1 - uRaw);
          t += legDur / steps;
          curLat = startLat + (tgtLat - startLat) * u;
          curLon = startLon + (tgtLon - startLon) * u;
          curAltAgl = startAlt + (tgtAltAgl - startAlt) * u;
          const spd = (Math.hypot(horizDist, vertDist) / legDur) * Math.max(0.15, du);
          pushSample(curLat, curLon, curAltAgl, localTerrain, spd, 0, horizDist > 2 ? -6 * Math.min(1, du) : 0, curYaw, i, "TAKEOFF");
        }
        continue;
      }

      // Transit leg to target coordinates
      if (horizDist > 1.5 || vertDist > 0.5) {
        const legSpeed = cmd === "LAND" ? Math.min(cruiseSpeed, 6.0) : cruiseSpeed;
        const vertRate = cmd === "LAND" ? 2.2 : Math.max(3.5, cruiseSpeed * 0.35);
        const legDur = Math.max(0.8, Math.max(horizDist / legSpeed, vertDist / vertRate));
        const nextYaw = horizDist > 1.5 ? bearingDeg(curLat, curLon, tgtLat, tgtLon) : curYaw;
        const yawDelta = ((nextYaw - curYaw + 540) % 360) - 180;
        const turnRoll = Math.max(-22, Math.min(22, yawDelta * 0.22));
        const forwardPitch = horizDist > 3 ? -Math.min(14, 3.5 + legSpeed * 0.45) : 0;

        const steps = Math.max(8, Math.min(48, Math.ceil(legDur * 1.5)));
        const startLat = curLat, startLon = curLon, startAlt = curAltAgl, startYaw = curYaw;
        for (let s = 1; s <= steps; s++) {
          const u = s / steps;
          t += legDur / steps;
          curLat = startLat + (tgtLat - startLat) * u;
          curLon = startLon + (tgtLon - startLon) * u;
          curAltAgl = startAlt + (tgtAltAgl - startAlt) * u;
          curYaw = lerpAngleDeg(startYaw, nextYaw, Math.min(1, u * 4.5));
          const rollNow = u < 0.28 ? turnRoll * Math.sin((u / 0.28) * Math.PI) : 0;
          const spdNow = horizDist / legDur;
          pushSample(curLat, curLon, curAltAgl, localTerrain, spdNow, rollNow, forwardPitch, curYaw, i, cmd);
        }
      }

      // Loiter orbit for LOITER_TURNS / LOITER_TIME
      if (cmd === "LOITER_TURNS" || cmd === "LOITER_TIME") {
        const circ = 2 * Math.PI * loiterRadius;
        const orbitSpd = Math.max(3, Math.min(cruiseSpeed, 18));
        const turns =
          cmd === "LOITER_TURNS"
            ? Math.max(0.5, Number(wp.param) || 2)
            : Math.max(0.25, ((Number(wp.param) || 20) * orbitSpd) / circ);
        const totalAngle = turns * Math.PI * 2;
        const orbitDur = (turns * circ) / orbitSpd;
        const segs = Math.max(24, Math.min(144, Math.ceil(turns * 36)));
        const bankDeg = Math.min(28, (Math.atan((orbitSpd * orbitSpd) / (G_ACCEL * loiterRadius)) * 180) / Math.PI);

        const cLat = curLat;
        const cLon = curLon;
        for (let s = 1; s <= segs; s++) {
          const a = (s / segs) * totalAngle;
          t += orbitDur / segs;
          const pt = offsetLatLon(cLat, cLon, Math.cos(a) * loiterRadius, Math.sin(a) * loiterRadius);
          curLat = pt.lat;
          curLon = pt.lon;
          curYaw = ((a * 180) / Math.PI + 90) % 360;
          pushSample(curLat, curLon, curAltAgl, localTerrain, orbitSpd, bankDeg, -5, curYaw, i, cmd);
        }
      }

      // RTL finishes with gentle landing at Home
      if (cmd === "RETURN_TO_LAUNCH" && curAltAgl > 1.0) {
        const landDur = Math.max(2.5, curAltAgl / 2.2);
        const steps = 10;
        const startAlt = curAltAgl;
        for (let s = 1; s <= steps; s++) {
          t += landDur / steps;
          curAltAgl = startAlt + (0.6 - startAlt) * (s / steps);
          pushSample(curLat, curLon, curAltAgl, homeTerrainAsl, 1.8, 0, 0, curYaw, i, "RTL LAND");
        }
      }
    }

    return timeline;
  }

  function samplePoseAt(timeSec) {
    const tl = sim.timeline;
    if (!tl || tl.length === 0) return null;
    if (timeSec <= tl[0].t) return Object.assign({}, tl[0]);
    const last = tl[tl.length - 1];
    if (timeSec >= last.t) return Object.assign({}, last);

    // Binary search for segment [lo, lo + 1]
    let lo = 0;
    let hi = tl.length - 1;
    while (lo + 1 < hi) {
      const mid = (lo + hi) >> 1;
      if (tl[mid].t <= timeSec) lo = mid;
      else hi = mid;
    }
    const a = tl[lo];
    const b = tl[lo + 1];
    const dt = Math.max(1e-5, b.t - a.t);
    const u = Math.max(0, Math.min(1, (timeSec - a.t) / dt));

    return {
      lat: a.lat + (b.lat - a.lat) * u,
      lon: a.lon + (b.lon - a.lon) * u,
      altAgl: a.altAgl + (b.altAgl - a.altAgl) * u,
      altMsl: a.altMsl + (b.altMsl - a.altMsl) * u,
      terrainAsl: a.terrainAsl + (b.terrainAsl - a.terrainAsl) * u,
      speed: a.speed + (b.speed - a.speed) * u,
      roll: a.roll + (b.roll - a.roll) * u,
      pitch: a.pitch + (b.pitch - a.pitch) * u,
      yaw: lerpAngleDeg(a.yaw, b.yaw, u),
      wpIdx: b.wpIdx,
      cmd: b.cmd
    };
  }

  // =========================================================================
  // 4) 3D ELEVATED TRAJECTORY & PROXIMITY LABEL BUILDER (HOME 3D ONLY!)
  // =========================================================================
  function formatHomeMissionLabel(wp, counters) {
    const cmd = wp.command || "WAYPOINT";
    if (cmd === "WAYPOINT") {
      counters.WAYPOINT += 1;
      return `WAYPOINT ${counters.WAYPOINT}`;
    }
    if (cmd === "LOITER_TURNS") {
      counters.LOITER_TURNS += 1;
      return `LOITER_TURNS ${counters.LOITER_TURNS}`;
    }
    if (cmd === "LOITER_TIME") {
      counters.LOITER_TIME += 1;
      return `LOITER_TIME ${counters.LOITER_TIME}`;
    }
    if (cmd === "TAKEOFF") return "TAKEOFF";
    if (cmd === "RETURN_TO_LAUNCH") return "RETURN_TO_LAUNCH";
    if (cmd === "LAND") return "LAND";
    if (cmd === "DELAY") {
      const sec = Math.max(0, Math.round(Number(wp.param) || 0));
      return `DELAY ${sec}s`;
    }
    if (cmd === "CONDITION_YAW") {
      const deg = Math.round(Number(wp.param) || 0);
      return `YAW ${deg}°`;
    }
    return cmd;
  }

  function createTextLabelTexture(text, fillColor, shadowColor, fontPx) {
    const padX = 16;
    const fpx = fontPx || 44;
    const h = Math.round(fpx * 1.54);
    const fontStr = `700 ${fpx}px 'Plus Jakarta Sans', 'Segoe UI', system-ui, sans-serif`;
    const c = document.createElement("canvas");
    const ctx = c.getContext("2d");
    ctx.font = fontStr;
    const textW = Math.ceil(ctx.measureText(text).width);
    const w = Math.max(64, textW + padX * 2);
    c.width = w;
    c.height = h;

    ctx.clearRect(0, 0, w, h);
    ctx.font = fontStr;
    ctx.textAlign = "center";
    ctx.textBaseline = "middle";
    // Subtle halo/shadow solely for legibility — ZERO background pill, ZERO border, ZERO dot!
    ctx.shadowColor = shadowColor || "rgba(8, 10, 16, 0.85)";
    ctx.shadowBlur = 8;
    ctx.shadowOffsetX = 0;
    ctx.shadowOffsetY = 2;
    ctx.fillStyle = fillColor || "#FF7A38";
    ctx.fillText(text, w * 0.5, h * 0.52);

    const tex = new THREE.CanvasTexture(c);
    tex.minFilter = THREE.LinearFilter;
    tex.magFilter = THREE.LinearFilter;
    tex.generateMipmaps = false;
    tex.needsUpdate = true;
    return { tex, aspect: w / h };
  }

  function createOrangeTextTexture(text) {
    return createTextLabelTexture(text, "#FF7A38", "rgba(8, 10, 16, 0.85)", 44);
  }

  function disposeWaypointLabels() {
    for (const item of sim.waypointLabels) {
      if (item.mesh) {
        if (item.mesh.geometry) item.mesh.geometry.dispose();
        if (item.mesh.material) {
          if (item.mesh.material.map) item.mesh.material.map.dispose();
          item.mesh.material.dispose();
        }
      }
    }
    sim.waypointLabels = [];
  }

  function updateProximityLabels(map, origin, cosLat, p, mvpMat) {
    const labels = sim.waypointLabels;
    if (!labels || labels.length === 0) return;

    // Labels ONLY appear while actively playing (Start); completely hidden when idle or stopped!
    const isPlaying = sim.status === "running";
    if (!isPlaying) {
      for (let i = 0; i < labels.length; i++) {
        labels[i].mesh.visible = false;
      }
      return;
    }

    const dx0 = (p.lon - origin.lon) * 111319.49 * cosLat;
    const dy0 = Math.max(0.5, p.altAgl);
    const dz0 = -(p.lat - origin.lat) * 111132.92;

    const bearRad = -map.getBearing() * DEG;
    const depRad = (90 - map.getPitch()) * DEG;
    const pitchRad = -depRad;
    const rollRad = -(typeof map.getRoll === "function" ? map.getRoll() : 0) * DEG;

    // Billboard's exact local +Y unit vector in world ENU space (perpendicular to camera ray!)
    const sinDep = Math.sin(depRad);
    const cosDep = Math.cos(depRad);
    const upX = -sinDep * Math.sin(bearRad);
    const upY = cosDep;
    const upZ = -sinDep * Math.cos(bearRad);

    const m = mvpMat.elements;
    const halfW = (sim.canvasWidth || window.innerWidth || 1280) * 0.5;
    const halfH = (sim.canvasHeight || window.innerHeight || 768) * 0.5;

    // Fixed constant on-screen text box height in CSS pixels (NEVER grows/shrinks with distance or zoom!)
    const FIXED_LABEL_PX = 21;
    const MAX_PROX_M = 115;
    const FULL_ALPHA_M = 72;
    const curWp = p.wpIdx != null ? p.wpIdx : 0;

    for (let i = 0; i < labels.length; i++) {
      const item = labels[i];
      // Only show upcoming/active mission items near the drone (prevents LAND/RTL at Home showing during TAKEOFF!)
      if (item.wpIdx < curWp - 1 || item.wpIdx > curWp + 3) {
        item.mesh.visible = false;
        continue;
      }
      const dist3D = Math.hypot(item.x - dx0, item.y - dy0, item.z - dz0);
      if (dist3D > MAX_PROX_M) {
        item.mesh.visible = false;
        continue;
      }

      const fade = dist3D <= FULL_ALPHA_M ? 1.0 : Math.max(0, (MAX_PROX_M - dist3D) / (MAX_PROX_M - FULL_ALPHA_M));
      if (fade <= 0.02) {
        item.mesh.visible = false;
        continue;
      }

      // Compute exact screen pixels per 1 meter at this label's exact 3D anchor via mvpMat
      const ax = item.x;
      const ay = item.y + 0.65;
      const az = item.z;
      const w0 = m[3] * ax + m[7] * ay + m[11] * az + m[15];
      if (w0 <= 0.1) {
        item.mesh.visible = false;
        continue;
      }
      const nx0 = (m[0] * ax + m[4] * ay + m[8] * az + m[12]) / w0;
      const ny0 = (m[1] * ax + m[5] * ay + m[9] * az + m[13]) / w0;

      const bx = ax + upX;
      const by = ay + upY;
      const bz = az + upZ;
      const w1 = m[3] * bx + m[7] * by + m[11] * bz + m[15];
      if (w1 <= 0.1) {
        item.mesh.visible = false;
        continue;
      }
      const nx1 = (m[0] * bx + m[4] * by + m[8] * bz + m[12]) / w1;
      const ny1 = (m[1] * bx + m[5] * by + m[9] * bz + m[13]) / w1;

      const pxPerMeter = Math.hypot((nx1 - nx0) * halfW, (ny1 - ny0) * halfH);
      if (!Number.isFinite(pxPerMeter) || pxPerMeter < 0.05) {
        item.mesh.visible = false;
        continue;
      }

      const worldH = FIXED_LABEL_PX / pxPerMeter;
      const worldW = worldH * item.aspect;

      // Offset slightly above sphere along camera-up so text never collides with sphere or stacked siblings
      const stackOffsetM = worldH * (0.65 + item.stackIdx * 1.08);
      item.mesh.position.set(
        ax + upX * stackOffsetM,
        ay + upY * stackOffsetM,
        az + upZ * stackOffsetM
      );
      item.mesh.rotation.order = "YXZ";
      item.mesh.rotation.y = bearRad;
      item.mesh.rotation.x = pitchRad;
      item.mesh.rotation.z = rollRad;
      item.mesh.scale.set(worldW, worldH, 1);
      item.mesh.material.opacity = fade;
      item.mesh.visible = true;
    }
  }

  function rebuild3DRouteGeometry() {
    if (!sim.routeGroup) return;
    disposeWaypointLabels();
    sim.groundRouteGroup = null;
    while (sim.routeGroup.children.length > 0) {
      const ch = sim.routeGroup.children.pop();
      ch.traverse((obj) => {
        if (obj.geometry) obj.geometry.dispose();
        if (obj.material) {
          if (obj.material.map) obj.material.map.dispose();
          obj.material.dispose();
        }
      });
    }

    if (!sim.mission || !sim.timeline || sim.timeline.length < 2) return;
    const origin = sim.timeline[0];
    const cosLat = Math.max(0.1, Math.cos(origin.lat * DEG));
    const groundRouteGroup = new THREE.Group();
    sim.groundRouteGroup = groundRouteGroup;
    sim.routeGroup.add(groundRouteGroup);

    const pts3D = sim.timeline.map((s) => {
      const x = (s.lon - origin.lon) * 111319.49 * cosLat;
      const y = Math.max(0.5, s.altAgl);
      const z = -(s.lat - origin.lat) * 111132.92;
      return new THREE.Vector3(x, y, z);
    });

    // Deduplicate near-identical consecutive samples so TubeGeometry tangents are always clean
    const dedupPts = [];
    for (const v of pts3D) {
      if (dedupPts.length === 0 || dedupPts[dedupPts.length - 1].distanceTo(v) > 0.35) {
        dedupPts.push(v);
      }
    }

    // Bold, thick 3D elevated Safety Orange flight path (depthTest: true so 3D buildings occlude it naturally,
    // depthWrite: false so the translucent path never blocks the 1:1 drone or gimbal camera in Chase POV!)
    if (dedupPts.length >= 2) {
      const curve = new THREE.CatmullRomCurve3(dedupPts, false, "centripetal", 0.25);
      const tubularSegs = Math.max(24, Math.min(320, dedupPts.length * 2));
      const tubeGeo = new THREE.TubeGeometry(curve, tubularSegs, 0.16, 8, false);
      const tubeMat = new THREE.MeshBasicMaterial({
        color: 0xff6b2b,
        transparent: true,
        opacity: 0.92,
        depthTest: true,
        depthWrite: false
      });
      sim.routeGroup.add(new THREE.Mesh(tubeGeo, tubeMat));

      const coreGeo = new THREE.BufferGeometry().setFromPoints(dedupPts);
      const coreMat = new THREE.LineBasicMaterial({
        color: 0xffb085,
        transparent: true,
        opacity: 0.85,
        depthTest: true,
        depthWrite: false
      });
      sim.routeGroup.add(new THREE.Line(coreGeo, coreMat));

      // Thin Safety Orange ground projection underneath (Home 3D)
      const groundPts = dedupPts.map((v) => new THREE.Vector3(v.x, 0.25, v.z));
      const groundGeo = new THREE.BufferGeometry().setFromPoints(groundPts);
      const groundMat = new THREE.LineBasicMaterial({
        color: 0xff6b2b,
        transparent: true,
        opacity: 0.65,
        depthTest: true,
        depthWrite: false
      });
      groundRouteGroup.add(new THREE.Line(groundGeo, groundMat));
    }

    // 3D elevated waypoint beacons + auto-numbered Home 3D proximity labels (auto re-indexed!)
    const poleCoords = [];
    const wps = sim.mission.waypoints || [];
    const params = sim.mission.params || {};
    const frame = params.frame || "Relative";

    // Lookup last compiled timeline pose per wpIdx (accurate for both positional & non-positional commands!)
    const wpPoseMap = new Map();
    for (const s of sim.timeline) {
      if (s.wpIdx != null) wpPoseMap.set(s.wpIdx, s);
    }

    const counters = { WAYPOINT: 0, LOITER_TURNS: 0, LOITER_TIME: 0 };
    const stackCounts = new Map();
    let lastX = 0;
    let lastY = 0.6;
    let lastZ = 0;

    for (let i = 0; i < wps.length; i++) {
      const wp = wps[i];
      const cmd = wp.command || "WAYPOINT";
      const labelText = formatHomeMissionLabel(wp, counters);
      const tlSample = wpPoseMap.get(i);

      let x = lastX;
      let y = lastY;
      let z = lastZ;
      const isPos = !NON_POS_CMDS.has(cmd) && wp.lat != null && wp.lon != null;

      if (isPos) {
        x = (wp.lon - origin.lon) * 111319.49 * cosLat;
        z = -(wp.lat - origin.lat) * 111132.92;
        y = tlSample
          ? Math.max(0.6, tlSample.altAgl)
          : Math.max(0.6, frame === "Absolute" ? (Number(wp.alt) || 0) - sim.homeTerrainAsl : Number(wp.alt) || 0);

        // 3D floating waypoint sphere right on the elevated flight path
        const colorHex = cmd === "TAKEOFF" ? 0x22c55e : cmd === "LAND" ? 0xef4444 : 0xff6b2b;
        const nodeGeo = new THREE.SphereGeometry(0.38, 12, 10);
        const nodeMat = new THREE.MeshBasicMaterial({
          color: colorHex,
          depthTest: true
        });
        const nodeMesh = new THREE.Mesh(nodeGeo, nodeMat);
        nodeMesh.position.set(x, y, z);
        sim.routeGroup.add(nodeMesh);

        if (y > 1.2) {
          poleCoords.push(new THREE.Vector3(x, 0, z), new THREE.Vector3(x, y, z));
        }

        const gDotGeo = new THREE.CircleGeometry(0.45, 14);
        const gDotMat = new THREE.MeshBasicMaterial({
          color: 0xff6b2b,
          transparent: true,
          opacity: 0.78,
          depthTest: true,
          depthWrite: false,
          side: THREE.DoubleSide
        });
        const gDotMesh = new THREE.Mesh(gDotGeo, gDotMat);
        gDotMesh.rotation.x = -Math.PI / 2;
        gDotMesh.position.set(x, 0.28, z);
        groundRouteGroup.add(gDotMesh);
      } else if (cmd === "RETURN_TO_LAUNCH" && sim.mission.home) {
        x = (sim.mission.home.lon - origin.lon) * 111319.49 * cosLat;
        z = -(sim.mission.home.lat - origin.lat) * 111132.92;
        y = tlSample ? Math.max(1.2, tlSample.altAgl) : Math.max(1.2, lastY);
      } else if (tlSample) {
        x = (tlSample.lon - origin.lon) * 111319.49 * cosLat;
        z = -(tlSample.lat - origin.lat) * 111132.92;
        y = Math.max(0.6, tlSample.altAgl);
      }

      lastX = x;
      lastY = y;
      lastZ = z;

      // Stack labels vertically if multiple commands occur at the same 3D coordinate (e.g. WP + DELAY + YAW)
      const locKey = `${Math.round(x)}|${Math.round(z)}|${Math.round(y)}`;
      const stackIdx = stackCounts.get(locKey) || 0;
      stackCounts.set(locKey, stackIdx + 1);

      const { tex, aspect } = createOrangeTextTexture(labelText);
      const lblGeo = new THREE.PlaneGeometry(1, 1);
      const lblMat = new THREE.MeshBasicMaterial({
        map: tex,
        transparent: true,
        opacity: 1.0,
        depthTest: true,
        depthWrite: false,
        side: THREE.DoubleSide
      });
      const lblMesh = new THREE.Mesh(lblGeo, lblMat);
      lblMesh.visible = false; // Hidden until playing AND drone approaches within proximity!
      sim.routeGroup.add(lblMesh);
      sim.waypointLabels.push({
        wpIdx: i,
        text: labelText,
        x,
        y,
        z,
        stackIdx,
        aspect,
        mesh: lblMesh
      });
    }
    if (poleCoords.length >= 2) {
      const poleGeo = new THREE.BufferGeometry().setFromPoints(poleCoords);
      const poleMat = new THREE.LineBasicMaterial({
        color: 0xffd2ad,
        transparent: true,
        opacity: 0.35,
        depthTest: true
      });
      sim.routeGroup.add(new THREE.LineSegments(poleGeo, poleMat));
    }
  }

  // =========================================================================
  // 4B) PROXIMITY CULLING FOR MAP ROAD & BUILDING/PLACE LABELS DURING FLIGHT
  //     Shows only nearby road names & POI/building/place names (<= 190 m around drone)
  //     aligned with Waypoint proximity, drastically reducing symbol computation!
  // =========================================================================
  const PROX_MAP_LAYER_SOURCES = new Set(["transportation_name", "poi", "aerodrome_label"]);
  const PROX_MAP_PLACE_IDS = new Set([
    "place_other",
    "place_suburb",
    "place_village",
    "place_town",
    "label_other",
    "label_village",
    "label_town",
    "poi-landmark-dark"
  ]);
  const PROX_MAP_RADIUS_M = 190;
  const PROX_MAP_STEP_M = 32;

  function disposePoiLabels() {
    if (sim.poiGroup) {
      while (sim.poiGroup.children.length > 0) {
        const ch = sim.poiGroup.children.pop();
        if (ch.geometry) ch.geometry.dispose();
        if (ch.material) {
          if (ch.material.map) ch.material.map.dispose();
          ch.material.dispose();
        }
      }
    }
    sim.poiLabels = [];
  }

  function pointInRing(lon, lat, ring) {
    let inside = false;
    for (let i = 0, j = ring.length - 1; i < ring.length; j = i++) {
      const xi = ring[i][0], yi = ring[i][1];
      const xj = ring[j][0], yj = ring[j][1];
      const intersect = (yi > lat) !== (yj > lat) && lon < ((xj - xi) * (lat - yi)) / (yj - yi + 1e-12) + xi;
      if (intersect) inside = !inside;
    }
    return inside;
  }

  function buildLocalBuildingFootprints(map, centerLat, centerLon, radiusM) {
    const out = [];
    let feats = [];
    try {
      feats = map.querySourceFeatures("openmaptiles", { sourceLayer: "building" }) || [];
    } catch (_e) {
      return out;
    }
    const dLatMax = (radiusM + 40) / 111132.92;
    const dLonMax = (radiusM + 40) / (111319.49 * Math.max(0.15, Math.cos(centerLat * DEG)));
    for (let i = 0; i < feats.length; i++) {
      const f = feats[i];
      if (!f || !f.geometry) continue;
      const g = f.geometry;
      const rings =
        g.type === "Polygon"
          ? [g.coordinates[0]]
          : g.type === "MultiPolygon"
            ? g.coordinates.map((poly) => poly[0])
            : null;
      if (!rings) continue;
      const rh = Number(f.properties && f.properties.render_height);
      const height = Number.isFinite(rh) && rh > 0 ? rh : 8;
      for (const ring of rings) {
        if (!ring || ring.length < 3) continue;
        let minX = Infinity, maxX = -Infinity, minY = Infinity, maxY = -Infinity;
        for (let k = 0; k < ring.length; k++) {
          const x = ring[k][0], y = ring[k][1];
          if (x < minX) minX = x;
          if (x > maxX) maxX = x;
          if (y < minY) minY = y;
          if (y > maxY) maxY = y;
        }
        if (maxX < centerLon - dLonMax || minX > centerLon + dLonMax || maxY < centerLat - dLatMax || minY > centerLat + dLatMax) {
          continue;
        }
        out.push({ minX, maxX, minY, maxY, ring, height });
      }
    }
    return out;
  }

  function findExactBuildingRoofHeight(footprints, lon, lat) {
    let bestH = 0;
    for (let i = 0; i < footprints.length; i++) {
      const b = footprints[i];
      if (lon < b.minX || lon > b.maxX || lat < b.minY || lat > b.maxY) continue;
      if (pointInRing(lon, lat, b.ring) && b.height > bestH) {
        bestH = b.height;
      }
    }
    return bestH; // 0 if open street/plaza, exact render_height if inside a building!
  }

  const POI_CATEGORY_COLORS = {
    food: "#F28B20",
    cafe: "#F28B20",
    lodging: "#E94D91",
    shop: "#7C3AED",
    health: "#EA4335",
    worship: "#607D8B",
    edu: "#5C6BC0",
    park: "#34A853",
    parking: "#1D8BF1",
    toilet: "#64748B",
    fuel: "#0284C7",
    bank: "#0F766E",
    transit: "#2563EB",
    auto: "#6C8292",
    place: "#6C8292"
  };

  function classifyOsmPoiCategory(props) {
    const cls = String((props && props.class) || "").toLowerCase();
    const sub = String((props && props.subclass) || "").toLowerCase();
    const name = String((props && (props["name:latin"] || props.name)) || "").toLowerCase();
    const all = `${cls} ${sub}`;

    if (/(parking|bicycle_parking|motorcycle_parking)/.test(all) || /(parkir|parking)/.test(name)) return "parking";
    if (/(toilet|restroom|wc\b)/.test(all)) return "toilet";
    if (/(fuel|charging_station|gas_station)/.test(all) || /(spbu|pertamina|shell|fuel)/.test(name)) return "fuel";
    if (/(bank|atm\b|bureau_de_change)/.test(all) || /(bank\b|atm\b|bca\b|bri\b|bni\b|mandiri)/.test(name)) return "bank";
    if (/(cafe|coffee|bakery|tea|ice_cream)/.test(all) || /(kopi|coffee|cafe|kedai)/.test(name)) return "cafe";
    if (/(restaurant|fast_food|food|bar|pub|biergarten|canteen|bbq)/.test(all) || /(warung|resto|bakso|soto|bubur|bakwan|ayam|sate|mie|nasi|culinary|food)/.test(name)) return "food";
    if (/(lodging|hotel|motel|hostel|guest_house|dormitory|camp_site)/.test(all) || /(hotel|kos\b|kost|guest house|homestay|living space|residence|apartemen|apartment)/.test(name)) return "lodging";
    if (/(hospital|clinic|doctors|dentist|pharmacy|veterinary|health)/.test(all) || /(apotek|klinik|rs\b|rumah sakit|puskesmas|dokter|farma)/.test(name)) return "health";
    if (/(shop|grocery|supermarket|convenience|mall|department_store|clothes|clothing|marketplace|greengrocer|butcher|electronics|hardware|furniture|books|stationery|kiosk|boutique|hairdresser|beauty|laundry|florist|gift|jewelry|shoes|optician|chemist|alcohol|beverages|variety_store|mobile_phone)/.test(all) || /(indomaret|alfamart|mart|toko|store|market|mall|plaza|swalayan|boutique|salon)/.test(name)) return "shop";
    if (/(place_of_worship|church|mosque|temple|synagogue|religion)/.test(all) || /(masjid|musholla|gereja|gki|gpib|pura|vihara|klenteng)/.test(name)) return "worship";
    if (/(school|college|university|kindergarten|library|education)/.test(all) || /(universitas|sekolah|sd\b|smp\b|sma\b|smk\b|tk\b|kampus|institut|its\b|unair|bimbel)/.test(name)) return "edu";
    if (/(park|garden|tree|forest|wood|plant|flower|botanical|nature|grass|meadow|orchard|recreation_ground|village_green|playground|pitch|stadium|sports|swimming|golf|cemetery|zoo|fountain)/.test(all) || /(taman|park|lapangan|gor\b|gym|fitness|kebun|hutan)/.test(name)) return "park";
    if (/(railway|station|subway|tram|bus|ferry|aerodrome|airport|heliport|transit|taxi)/.test(all) || /(stasiun|terminal|halte|bandara|station|subway|伏見駅|駅)/.test(name)) return "transit";
    if (/(car|bicycle|motorcycle|auto|tyres)/.test(all) || /(autocare|bengkel|car wash|motor|garage|auto)/.test(name)) return "auto";
    return "place";
  }

  function drawCategoryGlyph(ctx, cat, cx, cy, r) {
    ctx.save();
    ctx.fillStyle = "#FFFFFF";
    ctx.strokeStyle = "#FFFFFF";
    ctx.lineCap = "round";
    ctx.lineJoin = "round";

    if (cat === "food") {
      // Fork (left) & Knife (right)
      ctx.lineWidth = 2.4;
      ctx.beginPath();
      ctx.moveTo(cx - r * 0.28, cy - r * 0.48);
      ctx.lineTo(cx - r * 0.28, cy + r * 0.48);
      ctx.moveTo(cx - r * 0.45, cy - r * 0.48);
      ctx.lineTo(cx - r * 0.45, cy - r * 0.08);
      ctx.lineTo(cx - r * 0.11, cy - r * 0.08);
      ctx.lineTo(cx - r * 0.11, cy - r * 0.48);
      ctx.stroke();
      ctx.beginPath();
      ctx.moveTo(cx + r * 0.26, cy - r * 0.48);
      ctx.lineTo(cx + r * 0.26, cy + r * 0.48);
      ctx.moveTo(cx + r * 0.26, cy - r * 0.48);
      ctx.quadraticCurveTo(cx + r * 0.50, cy - r * 0.25, cx + r * 0.26, cy + r * 0.04);
      ctx.stroke();
    } else if (cat === "cafe") {
      // Coffee cup + handle
      ctx.fillRect(cx - r * 0.36, cy - r * 0.22, r * 0.58, r * 0.48);
      ctx.lineWidth = 2.3;
      ctx.beginPath();
      ctx.arc(cx + r * 0.24, cy, r * 0.18, -Math.PI / 2, Math.PI / 2);
      ctx.stroke();
      ctx.beginPath();
      ctx.moveTo(cx - r * 0.42, cy + r * 0.38);
      ctx.lineTo(cx + r * 0.32, cy + r * 0.38);
      ctx.stroke();
    } else if (cat === "lodging") {
      // Bed icon (Google Maps Pink Lodging style)
      ctx.lineWidth = 2.4;
      ctx.beginPath();
      ctx.moveTo(cx - r * 0.46, cy - r * 0.28);
      ctx.lineTo(cx - r * 0.46, cy + r * 0.38);
      ctx.moveTo(cx - r * 0.46, cy + r * 0.16);
      ctx.lineTo(cx + r * 0.46, cy + r * 0.16);
      ctx.lineTo(cx + r * 0.46, cy + r * 0.38);
      ctx.stroke();
      ctx.beginPath();
      ctx.arc(cx - r * 0.22, cy - r * 0.06, r * 0.14, 0, Math.PI * 2);
      ctx.fill();
      ctx.fillRect(cx - r * 0.02, cy - r * 0.14, r * 0.44, r * 0.22);
    } else if (cat === "shop") {
      // Shopping cart icon (Google Maps Blue Shop style)
      ctx.lineWidth = 2.3;
      ctx.beginPath();
      ctx.moveTo(cx - r * 0.46, cy - r * 0.34);
      ctx.lineTo(cx - r * 0.28, cy - r * 0.34);
      ctx.lineTo(cx - r * 0.14, cy + r * 0.16);
      ctx.lineTo(cx + r * 0.36, cy + r * 0.16);
      ctx.lineTo(cx + r * 0.46, cy - r * 0.20);
      ctx.lineTo(cx - r * 0.22, cy - r * 0.20);
      ctx.stroke();
      ctx.beginPath();
      ctx.arc(cx - r * 0.08, cy + r * 0.36, r * 0.10, 0, Math.PI * 2);
      ctx.arc(cx + r * 0.28, cy + r * 0.36, r * 0.10, 0, Math.PI * 2);
      ctx.fill();
    } else if (cat === "health") {
      // Medical plus cross
      const a = r * 0.44;
      const t = r * 0.18;
      ctx.fillRect(cx - a, cy - t, a * 2, t * 2);
      ctx.fillRect(cx - t, cy - a, t * 2, a * 2);
    } else if (cat === "worship") {
      // Clean worship dome / cross emblem
      ctx.beginPath();
      ctx.arc(cx, cy - r * 0.06, r * 0.30, Math.PI, 0);
      ctx.lineTo(cx + r * 0.30, cy + r * 0.36);
      ctx.lineTo(cx - r * 0.30, cy + r * 0.36);
      ctx.closePath();
      ctx.fill();
      ctx.lineWidth = 2.2;
      ctx.beginPath();
      ctx.moveTo(cx, cy - r * 0.50);
      ctx.lineTo(cx, cy - r * 0.34);
      ctx.stroke();
    } else if (cat === "edu") {
      // Graduation cap
      ctx.beginPath();
      ctx.moveTo(cx, cy - r * 0.38);
      ctx.lineTo(cx + r * 0.48, cy - r * 0.10);
      ctx.lineTo(cx, cy + r * 0.16);
      ctx.lineTo(cx - r * 0.48, cy - r * 0.10);
      ctx.closePath();
      ctx.fill();
      ctx.fillRect(cx - r * 0.26, cy + r * 0.10, r * 0.52, r * 0.22);
    } else if (cat === "park") {
      // Crisp tree / plant sprout icon
      ctx.beginPath();
      ctx.moveTo(cx, cy - r * 0.50);
      ctx.lineTo(cx + r * 0.40, cy + r * 0.16);
      ctx.lineTo(cx - r * 0.40, cy + r * 0.16);
      ctx.closePath();
      ctx.fill();
      ctx.fillRect(cx - r * 0.09, cy + r * 0.14, r * 0.18, r * 0.34);
    } else if (cat === "parking") {
      // Bold crisp "P" parking glyph
      ctx.font = `800 ${Math.round(r * 1.38)}px 'Plus Jakarta Sans', 'Segoe UI', system-ui, sans-serif`;
      ctx.textAlign = "center";
      ctx.textBaseline = "middle";
      ctx.fillText("P", cx + 0.5, cy + 1);
    } else if (cat === "toilet") {
      // Clean restroom dual-figure glyph
      ctx.beginPath();
      ctx.arc(cx - r * 0.24, cy - r * 0.34, r * 0.12, 0, Math.PI * 2);
      ctx.arc(cx + r * 0.24, cy - r * 0.34, r * 0.12, 0, Math.PI * 2);
      ctx.fill();
      ctx.fillRect(cx - r * 0.35, cy - r * 0.16, r * 0.22, r * 0.56);
      ctx.beginPath();
      ctx.moveTo(cx + r * 0.24, cy - r * 0.16);
      ctx.lineTo(cx + r * 0.42, cy + r * 0.40);
      ctx.lineTo(cx + r * 0.06, cy + r * 0.40);
      ctx.closePath();
      ctx.fill();
    } else if (cat === "fuel") {
      // Clean fuel pump glyph
      ctx.fillRect(cx - r * 0.34, cy - r * 0.40, r * 0.48, r * 0.80);
      ctx.fillStyle = POI_CATEGORY_COLORS.fuel;
      ctx.fillRect(cx - r * 0.24, cy - r * 0.30, r * 0.28, r * 0.24);
      ctx.fillStyle = "#FFFFFF";
      ctx.lineWidth = 2.2;
      ctx.beginPath();
      ctx.moveTo(cx + r * 0.14, cy - r * 0.20);
      ctx.lineTo(cx + r * 0.36, cy - r * 0.20);
      ctx.lineTo(cx + r * 0.36, cy + r * 0.28);
      ctx.stroke();
    } else if (cat === "bank") {
      ctx.font = `800 ${Math.round(r * 1.25)}px 'Plus Jakarta Sans', 'Segoe UI', system-ui, sans-serif`;
      ctx.textAlign = "center";
      ctx.textBaseline = "middle";
      ctx.fillText("$", cx, cy + 1);
    } else if (cat === "transit") {
      // Train / Transit icon
      ctx.fillRect(cx - r * 0.32, cy - r * 0.42, r * 0.64, r * 0.64);
      ctx.fillStyle = POI_CATEGORY_COLORS.transit;
      ctx.fillRect(cx - r * 0.22, cy - r * 0.30, r * 0.44, r * 0.24);
      ctx.fillStyle = "#FFFFFF";
      ctx.lineWidth = 2.2;
      ctx.beginPath();
      ctx.moveTo(cx - r * 0.20, cy + r * 0.22);
      ctx.lineTo(cx - r * 0.34, cy + r * 0.44);
      ctx.moveTo(cx + r * 0.20, cy + r * 0.22);
      ctx.lineTo(cx + r * 0.34, cy + r * 0.44);
      ctx.stroke();
    } else if (cat === "auto") {
      // Car / Service silhouette
      ctx.fillRect(cx - r * 0.42, cy - r * 0.06, r * 0.84, r * 0.32);
      ctx.beginPath();
      ctx.moveTo(cx - r * 0.28, cy - r * 0.06);
      ctx.lineTo(cx - r * 0.18, cy - r * 0.32);
      ctx.lineTo(cx + r * 0.18, cy - r * 0.32);
      ctx.lineTo(cx + r * 0.28, cy - r * 0.06);
      ctx.closePath();
      ctx.fill();
      ctx.beginPath();
      ctx.arc(cx - r * 0.24, cy + r * 0.30, r * 0.11, 0, Math.PI * 2);
      ctx.arc(cx + r * 0.24, cy + r * 0.30, r * 0.11, 0, Math.PI * 2);
      ctx.fill();
    } else {
      // Google Maps Blue-Grey place/building pin inner dot
      ctx.beginPath();
      ctx.arc(cx, cy, r * 0.32, 0, Math.PI * 2);
      ctx.fill();
    }
    ctx.restore();
  }

  const NOISE_UNNAMED_SPRITES = new Set([
    "waste_basket", "bollard", "gate", "lift_gate", "cycle_barrier",
    "entrance", "circle", "circle_11", "circle_11_black", "circle_stroked",
    "circle_stroked_11", "dot_9", "dot_10", "dot_11", "arrow", "building"
  ]);

  const CAT_TO_OFM_SPRITE = {
    food: "restaurant",
    cafe: "cafe",
    lodging: "lodging",
    shop: "shop",
    health: "hospital",
    worship: "place_of_worship",
    edu: "school",
    park: "park",
    parking: "parking",
    toilet: "toilets",
    fuel: "fuel",
    bank: "bank",
    transit: "bus",
    auto: "car",
    place: "building"
  };

  function loadOfmSpriteSheet() {
    const sp = sim.ofmSprite;
    if (!sp || sp.ready || sp.loading) return;
    sp.loading = true;

    Promise.all([
      fetch("/api/sprite/ofm@2x.json").then((r) => (r.ok ? r.json() : null)),
      new Promise((resolve) => {
        const img = new Image();
        img.onload = () => resolve(img);
        img.onerror = () => resolve(null);
        img.src = "/api/sprite/ofm@2x.png";
      })
    ])
      .then(([json, img]) => {
        sp.loading = false;
        if (json && img) {
          sp.json = json;
          sp.img = img;
          sp.ready = true;
          if (sim.map && (sim.status === "running" || sim.status === "stopped")) {
            rebuildNearbyPoiLabels(sim.map);
            sim.map.triggerRepaint();
          }
        }
      })
      .catch(() => {
        sp.loading = false;
      });
  }

  function resolveOfmSpriteKey(props, fallbackCategory) {
    const idx = sim.ofmSprite && sim.ofmSprite.json;
    if (!idx) return null;
    if (props) {
      const sub = String(props.subclass || "").trim();
      const cls = String(props.class || "").trim();
      // Exact match to Home Default MapLibre icon-image expression!
      const primary = sub === "florist" || sub === "furniture" ? sub : cls;
      if (primary && idx[primary]) return primary;
      if (sub && idx[sub]) return sub;
      if (cls && idx[cls]) return cls;
    }
    const mapped = CAT_TO_OFM_SPRITE[fallbackCategory || "place"];
    return mapped && idx[mapped] ? mapped : null;
  }

  function drawHomeMatchedBadge(ctx, cx, cy, badgeR, spriteKey, category) {
    const sp = sim.ofmSprite;
    const entry = sp && sp.ready && spriteKey && sp.json ? sp.json[spriteKey] : null;
    if (entry && sp.img) {
      // Draw exact 1:1 Home Default sprite icon (zero style drift!)
      const maxDim = badgeR * 2.15;
      const scale = Math.min(maxDim / Math.max(1, entry.width), maxDim / Math.max(1, entry.height));
      const drawW = entry.width * scale;
      const drawH = entry.height * scale;
      ctx.save();
      ctx.shadowColor = "rgba(8, 12, 20, 0.45)";
      ctx.shadowBlur = 5;
      ctx.shadowOffsetY = 1.5;
      ctx.drawImage(
        sp.img,
        entry.x,
        entry.y,
        entry.width,
        entry.height,
        cx - drawW * 0.5,
        cy - drawH * 0.5,
        drawW,
        drawH
      );
      ctx.restore();
      return;
    }

    // Fallback circular badge if sprite not loaded yet or key absent
    const bgCol = POI_CATEGORY_COLORS[category] || POI_CATEGORY_COLORS.place;
    ctx.save();
    ctx.shadowColor = "rgba(8, 12, 20, 0.55)";
    ctx.shadowBlur = 7;
    ctx.shadowOffsetY = 2;
    ctx.beginPath();
    ctx.arc(cx, cy, badgeR, 0, Math.PI * 2);
    ctx.fillStyle = bgCol;
    ctx.fill();
    ctx.restore();

    ctx.beginPath();
    ctx.arc(cx, cy, badgeR - 1.5, 0, Math.PI * 2);
    ctx.lineWidth = 3.0;
    ctx.strokeStyle = "#FFFFFF";
    ctx.stroke();

    drawCategoryGlyph(ctx, category, cx, cy, badgeR * 0.72);
  }

  function createPoiPinTexture(text, category, isDark, spriteKey) {
    const cleanText = String(text || "").trim();
    const h = 64;
    const badgeR = 21;
    const c = document.createElement("canvas");
    const ctx = c.getContext("2d");

    if (!cleanText) {
      // Compact icon-only badge using the exact Home Default sprite icon
      const w = h;
      c.width = w;
      c.height = h;
      ctx.clearRect(0, 0, w, h);
      drawHomeMatchedBadge(ctx, w * 0.5, h * 0.5, badgeR, spriteKey, category);

      const tex = new THREE.CanvasTexture(c);
      tex.minFilter = THREE.LinearFilter;
      tex.magFilter = THREE.LinearFilter;
      tex.generateMipmaps = false;
      tex.needsUpdate = true;
      return { tex, aspect: 1.0 };
    }

    const fpx = 34;
    const padL = 8;
    const gap = 10;
    const padR = 14;
    const fontStr = `700 ${fpx}px 'Plus Jakarta Sans', 'Segoe UI', system-ui, sans-serif`;

    ctx.font = fontStr;
    const textW = Math.ceil(ctx.measureText(cleanText).width);
    const w = Math.max(96, padL + badgeR * 2 + gap + textW + padR);
    c.width = w;
    c.height = h;

    ctx.clearRect(0, 0, w, h);

    // 1) Exact Home Default logo icon (pixel-identical to Home idle map!)
    const cx = padL + badgeR;
    const cy = h * 0.5;
    drawHomeMatchedBadge(ctx, cx, cy, badgeR, spriteKey, category);

    // 2) Crisp readable building/place label right beside the logo (zero background box!)
    ctx.font = fontStr;
    ctx.textAlign = "left";
    ctx.textBaseline = "middle";
    const textX = padL + badgeR * 2 + gap;
    const textY = h * 0.52;
    ctx.lineJoin = "round";
    ctx.lineWidth = 6;
    ctx.strokeStyle = isDark ? "rgba(12, 16, 24, 0.88)" : "rgba(255, 255, 255, 0.94)";
    ctx.strokeText(cleanText, textX, textY);
    ctx.fillStyle = isDark ? "#F4F8FC" : "#1E293B";
    ctx.fillText(cleanText, textX, textY);

    const tex = new THREE.CanvasTexture(c);
    tex.minFilter = THREE.LinearFilter;
    tex.magFilter = THREE.LinearFilter;
    tex.generateMipmaps = false;
    tex.needsUpdate = true;
    return { tex, aspect: w / h };
  }

  function fetchGooglePoisNearbyAsync(map, lat, lon) {
    const cellLat = Math.round(lat / 0.0018) * 0.0018;
    const cellLon = Math.round(lon / 0.0018) * 0.0018;
    const key = `${cellLat.toFixed(4)}_${cellLon.toFixed(4)}`;
    if (sim.googlePoiCache.has(key) || sim.googlePoiFetching) return;
    sim.googlePoiLastCell = key;
    sim.googlePoiFetching = true;

    fetch(`/api/pois/nearby?lat=${lat.toFixed(5)}&lon=${lon.toFixed(5)}&radius=220`)
      .then((r) => (r.ok ? r.json() : null))
      .then((data) => {
        sim.googlePoiFetching = false;
        if (!data) return;
        const places = Array.isArray(data.places) ? data.places : [];
        // Cache result (even empty if no key, so we don't spam backend!)
        sim.googlePoiCache.set(key, places);
        if (places.length > 0 && (sim.status === "running" || sim.status === "stopped")) {
          rebuildNearbyPoiLabels(map);
          if (sim.map) sim.map.triggerRepaint();
        }
      })
      .catch(() => {
        sim.googlePoiFetching = false;
      });
  }

  function rebuildNearbyPoiLabels(map) {
    disposePoiLabels();
    if (!map || !sim.poiGroup || !sim.timeline || sim.timeline.length < 2) return;
    if (sim.status !== "running" && sim.status !== "stopped") return;

    const p = sim.pose;
    const origin = sim.timeline[0];
    const cosLat = Math.max(0.1, Math.cos(origin.lat * DEG));
    const isDark = !(window.__studioApi && window.__studioApi.getTheme && window.__studioApi.getTheme() === "light");

    // Ensure Home Default sprite sheet is preloaded (for 1:1 identical logos!)
    loadOfmSpriteSheet();
    // Trigger async Google Places fetch (instant hit from cache or fills automatically when Google key is set)
    fetchGooglePoisNearbyAsync(map, p.lat, p.lon);

    const footprints = buildLocalBuildingFootprints(map, p.lat, p.lon, PROX_MAP_RADIUS_M);
    const candidates = [];
    const iconCandidates = [];
    const seenNames = new Set();
    const seenIconCells = new Set();

    const addCandidate = (rawName, lon, lat, category, priority, spriteKey) => {
      const name = String(rawName || "").trim();
      const d = haversineM(p.lat, p.lon, lat, lon);
      if (d > PROX_MAP_RADIUS_M) return;
      const cat = category || "place";

      if (!name || name.length < 2) {
        // Unnamed icon-only POI: include ANY POI that has a crisp Home Default sprite icon (excluding noise)
        const hasValidSprite = spriteKey && !NOISE_UNNAMED_SPRITES.has(spriteKey);
        if (!hasValidSprite && (sim.ofmSprite.ready || cat === "place")) return;
        const cellKey = `${Math.round(lat * 20000)}_${Math.round(lon * 20000)}_${spriteKey || cat}`;
        if (seenIconCells.has(cellKey)) return;
        seenIconCells.add(cellKey);
        iconCandidates.push({
          name: "",
          lon,
          lat,
          d,
          category: cat,
          spriteKey: spriteKey || null,
          priority
        });
        return;
      }

      const normKey = name.toLowerCase();
      if (seenNames.has(normKey)) return;
      seenNames.add(normKey);
      candidates.push({
        name: name.length > 26 ? name.slice(0, 25) + "…" : name,
        lon,
        lat,
        d,
        category: cat,
        spriteKey: spriteKey || null,
        priority
      });
    };

    // 1) Official Google Places POIs (highest priority when Google API Key is configured!)
    for (const places of sim.googlePoiCache.values()) {
      for (let i = 0; i < places.length; i++) {
        const pl = places[i];
        addCandidate(pl.name, pl.lon, pl.lat, pl.category, -50 + i, resolveOfmSpriteKey(null, pl.category));
      }
    }

    // 2) Full OpenMapTiles vector POIs (all ranks — exact same icons as Home Default!)
    let rawFeats = [];
    try {
      rawFeats = map.querySourceFeatures("openmaptiles", { sourceLayer: "poi" }) || [];
    } catch (_e) {
      rawFeats = [];
    }
    for (let i = 0; i < rawFeats.length; i++) {
      const f = rawFeats[i];
      if (!f || !f.geometry || f.geometry.type !== "Point") continue;
      const coords = f.geometry.coordinates;
      if (!coords || coords.length < 2) continue;
      const props = f.properties || {};
      const rawName = props["name:latin"] || props["name:en"] || props.name || "";
      const rank = Number.isFinite(Number(props.rank)) ? Number(props.rank) : 25;
      const cat = classifyOsmPoiCategory(props);
      const spKey = resolveOfmSpriteKey(props, cat);
      addCandidate(rawName, coords[0], coords[1], cat, rank * 2, spKey);
    }

    // 3) Local neighborhood / residential cluster / aerodrome labels if nearby
    try {
      const placeFeats = map.querySourceFeatures("openmaptiles", { sourceLayer: "place" }) || [];
      for (let i = 0; i < placeFeats.length; i++) {
        const f = placeFeats[i];
        if (!f || !f.geometry || f.geometry.type !== "Point") continue;
        const props = f.properties || {};
        if (props.class !== "neighbourhood" && props.class !== "quarter" && props.class !== "isolated_dwelling") continue;
        const coords = f.geometry.coordinates;
        if (!coords || coords.length < 2) continue;
        addCandidate(props["name:latin"] || props.name, coords[0], coords[1], "place", 35, resolveOfmSpriteKey(null, "place"));
      }
    } catch (_e) {}

    if (candidates.length === 0 && iconCandidates.length === 0) return;

    // 1) Pick up to 24 crisp nearby NAMED buildings/places (>= 13 m apart)
    candidates.sort((a, b) => a.priority + a.d * 0.65 - (b.priority + b.d * 0.65));

    const picked = [];
    for (const c of candidates) {
      if (picked.length >= 24) break;
      let tooClose = false;
      for (const prev of picked) {
        if (haversineM(prev.lat, prev.lon, c.lat, c.lon) < 13) {
          tooClose = true;
          break;
        }
      }
      if (tooClose) continue;
      picked.push(c);
    }

    // 2) Pick up to 28 nearby ICON-ONLY POIs (plants/trees/parks, parking P, toilets, unnamed shops/bus/fuel)
    //    so crisp environmental logos remain visible around the drone during simulation!
    iconCandidates.sort((a, b) => a.d - b.d);
    let iconPicked = 0;
    for (const c of iconCandidates) {
      if (iconPicked >= 28) break;
      let tooClose = false;
      for (const prev of picked) {
        if (haversineM(prev.lat, prev.lon, c.lat, c.lon) < 9) {
          tooClose = true;
          break;
        }
      }
      if (tooClose) continue;
      picked.push(c);
      iconPicked++;
    }

    for (const item of picked) {
      const x = (item.lon - origin.lon) * 111319.49 * cosLat;
      const z = -(item.lat - origin.lat) * 111132.92;
      const roofH = findExactBuildingRoofHeight(footprints, item.lon, item.lat);
      const y = roofH > 0 ? roofH + 2.2 : (item.name ? 3.2 : 2.6);

      const { tex, aspect } = createPoiPinTexture(item.name, item.category, isDark, item.spriteKey);
      const geo = new THREE.PlaneGeometry(1, 1);
      const mat = new THREE.MeshBasicMaterial({
        map: tex,
        transparent: true,
        opacity: 0.95,
        depthTest: true,
        depthWrite: false,
        side: THREE.DoubleSide
      });
      const mesh = new THREE.Mesh(geo, mat);
      mesh.visible = false;
      sim.poiGroup.add(mesh);
      sim.poiLabels.push({
        text: item.name,
        category: item.category,
        lon: item.lon,
        lat: item.lat,
        x,
        y,
        z,
        aspect,
        mesh
      });
    }
  }

  function updatePoiBillboards(map, origin, cosLat, p, mvpMat) {
    const items = sim.poiLabels;
    if (!items || items.length === 0) return;

    const showPois = sim.status === "running" || sim.status === "stopped";
    if (!showPois) {
      for (let i = 0; i < items.length; i++) items[i].mesh.visible = false;
      return;
    }

    const dx0 = (p.lon - origin.lon) * 111319.49 * cosLat;
    const dy0 = Math.max(0.5, p.altAgl);
    const dz0 = -(p.lat - origin.lat) * 111132.92;

    const bearRad = -map.getBearing() * DEG;
    const depRad = (90 - map.getPitch()) * DEG;
    const pitchRad = -depRad;
    const rollRad = -(typeof map.getRoll === "function" ? map.getRoll() : 0) * DEG;

    const sinDep = Math.sin(depRad);
    const cosDep = Math.cos(depRad);
    const upX = -sinDep * Math.sin(bearRad);
    const upY = cosDep;
    const upZ = -sinDep * Math.cos(bearRad);

    const m = mvpMat.elements;
    const halfW = (sim.canvasWidth || window.innerWidth || 1280) * 0.5;
    const halfH = (sim.canvasHeight || window.innerHeight || 768) * 0.5;

    const FIXED_POI_PX = 25;
    const FIXED_ICON_PX = 24;
    const MAX_DIST = PROX_MAP_RADIUS_M;
    const FULL_DIST = 125;

    for (let i = 0; i < items.length; i++) {
      const item = items[i];
      const dist3D = Math.hypot(item.x - dx0, item.y - dy0, item.z - dz0);
      if (dist3D > MAX_DIST) {
        item.mesh.visible = false;
        continue;
      }
      const fade = dist3D <= FULL_DIST ? 0.90 : Math.max(0, 0.90 * ((MAX_DIST - dist3D) / (MAX_DIST - FULL_DIST)));
      if (fade <= 0.02) {
        item.mesh.visible = false;
        continue;
      }

      const ax = item.x;
      const ay = item.y;
      const az = item.z;
      const w0 = m[3] * ax + m[7] * ay + m[11] * az + m[15];
      if (w0 <= 0.2) {
        item.mesh.visible = false;
        continue;
      }
      const nx0 = (m[0] * ax + m[4] * ay + m[8] * az + m[12]) / w0;
      const ny0 = (m[1] * ax + m[5] * ay + m[9] * az + m[13]) / w0;

      const bx = ax + upX;
      const by = ay + upY;
      const bz = az + upZ;
      const w1 = m[3] * bx + m[7] * by + m[11] * bz + m[15];
      if (w1 <= 0.2) {
        item.mesh.visible = false;
        continue;
      }
      const nx1 = (m[0] * bx + m[4] * by + m[8] * bz + m[12]) / w1;
      const ny1 = (m[1] * bx + m[5] * by + m[9] * bz + m[13]) / w1;

      const pxPerMeter = Math.hypot((nx1 - nx0) * halfW, (ny1 - ny0) * halfH);
      if (!Number.isFinite(pxPerMeter) || pxPerMeter < 0.05) {
        item.mesh.visible = false;
        continue;
      }

      const targetPx = item.text ? FIXED_POI_PX : FIXED_ICON_PX;
      const worldH = targetPx / pxPerMeter;
      const worldW = worldH * item.aspect;

      item.mesh.position.set(ax + upX * (worldH * 0.5), ay + upY * (worldH * 0.5), az + upZ * (worldH * 0.5));
      item.mesh.rotation.order = "YXZ";
      item.mesh.rotation.y = bearRad;
      item.mesh.rotation.x = pitchRad;
      item.mesh.rotation.z = rollRad;
      item.mesh.scale.set(worldW, worldH, 1);
      item.mesh.material.opacity = fade;
      item.mesh.visible = true;
    }
  }

  function captureMapLabelBaseFilters(map) {
    sim.proxBaseFilters.clear();
    sim.proxBaseMeta.clear();
    sim.proxUrbanOrder = [];
    sim.proxFlightStylingActive = false;
    sim.proxLastLat = null;
    sim.proxLastLon = null;
    sim.proxActive = false;
    if (!map || typeof map.getStyle !== "function") return;
    const style = map.getStyle();
    if (!style || !Array.isArray(style.layers)) return;
    for (const l of style.layers) {
      if (l.type !== "symbol") continue;
      const srcLyr = l["source-layer"] || "";
      if (PROX_MAP_LAYER_SOURCES.has(srcLyr) || PROX_MAP_PLACE_IDS.has(l.id)) {
        const lay = l.layout || {};
        const pnt = l.paint || {};
        const isShield = l.id.includes("shield") || l.id === "highway_ref";
        const isPoi = srcLyr === "poi" || l.id === "poi-landmark-dark";
        const baseFilter = l.filter ? JSON.parse(JSON.stringify(l.filter)) : null;
        sim.proxBaseFilters.set(l.id, baseFilter);
        sim.proxUrbanOrder.push(l.id);
        sim.proxBaseMeta.set(l.id, {
          sourceLayer: srcLyr,
          isShield,
          isPoi,
          visibility: lay.visibility || "visible",
          symbolSpacing: lay["symbol-spacing"] !== undefined ? lay["symbol-spacing"] : undefined,
          textPadding: lay["text-padding"] !== undefined ? lay["text-padding"] : undefined,
          iconPadding: lay["icon-padding"] !== undefined ? lay["icon-padding"] : undefined,
          textPitchAlignment: lay["text-pitch-alignment"] !== undefined ? lay["text-pitch-alignment"] : undefined,
          iconPitchAlignment: lay["icon-pitch-alignment"] !== undefined ? lay["icon-pitch-alignment"] : undefined,
          textOpacity: pnt["text-opacity"] !== undefined ? JSON.parse(JSON.stringify(pnt["text-opacity"])) : 1,
          iconOpacity: pnt["icon-opacity"] !== undefined ? JSON.parse(JSON.stringify(pnt["icon-opacity"])) : 1
        });
      }
    }
  }

  function applyFlightLabelMode(map, isFlight) {
    if (!map || sim.proxUrbanOrder.length === 0) return;
    if (sim.proxFlightStylingActive === isFlight) return;
    sim.proxFlightStylingActive = isFlight;

    if (isFlight) {
      const hasBuildings = Boolean(map.getLayer("building-3d-colored"));
      for (const layerId of sim.proxUrbanOrder) {
        if (!map.getLayer(layerId)) continue;
        const meta = sim.proxBaseMeta.get(layerId);
        try {
          if (hasBuildings) map.moveLayer(layerId, "building-3d-colored");
          if (meta && meta.isPoi) {
            // Keep source-layer active for querySourceFeatures while hiding flat 2D ground POIs cleanly
            // so our rooftop-elevated 3D Google-style badges replace them with zero duplicate ghost text!
            map.setPaintProperty(layerId, "text-opacity", 0);
            map.setPaintProperty(layerId, "icon-opacity", 0);
          } else if (meta && meta.sourceLayer === "transportation_name") {
            if (meta.isShield) {
              map.setLayoutProperty(layerId, "symbol-spacing", 900);
              map.setLayoutProperty(layerId, "icon-padding", 38);
              map.setLayoutProperty(layerId, "text-padding", 38);
              map.setLayoutProperty(layerId, "icon-pitch-alignment", "map");
              map.setLayoutProperty(layerId, "text-pitch-alignment", "map");
            } else {
              map.setLayoutProperty(layerId, "symbol-spacing", 950);
              map.setLayoutProperty(layerId, "text-padding", 28);
              map.setLayoutProperty(layerId, "text-pitch-alignment", "map");
              map.setPaintProperty(layerId, "text-opacity", [
                "interpolate", ["linear"], ["zoom"], 13, 0.72, 17, 0.78, 19.5, 0.62
              ]);
            }
          }
        } catch (_e) {}
      }
      return;
    }

    // Restore full rich Default/Idle Home labels ABOVE building-3d-colored (and strictly below macro/GNSS/drone layers)
    let anchorId = null;
    try {
      const layers = (map.getStyle() && map.getStyle().layers) || [];
      const bldIdx = layers.findIndex((l) => l.id === "building-3d-colored");
      if (bldIdx !== -1) {
        for (let i = bldIdx + 1; i < layers.length; i++) {
          if (!sim.proxBaseMeta.has(layers[i].id)) {
            anchorId = layers[i].id;
            break;
          }
        }
      }
    } catch (_e) {}

    for (const layerId of sim.proxUrbanOrder) {
      if (!map.getLayer(layerId)) continue;
      const meta = sim.proxBaseMeta.get(layerId);
      try {
        if (anchorId && map.getLayer(anchorId)) {
          map.moveLayer(layerId, anchorId);
        } else {
          map.moveLayer(layerId);
        }
        if (meta) {
          map.setLayoutProperty(layerId, "visibility", meta.visibility || "visible");
          if (meta.isPoi) {
            map.setPaintProperty(layerId, "text-opacity", meta.textOpacity);
            map.setPaintProperty(layerId, "icon-opacity", meta.iconOpacity);
          } else if (meta.sourceLayer === "transportation_name") {
            if (meta.symbolSpacing !== undefined) map.setLayoutProperty(layerId, "symbol-spacing", meta.symbolSpacing);
            if (meta.textPadding !== undefined) map.setLayoutProperty(layerId, "text-padding", meta.textPadding);
            if (meta.iconPadding !== undefined) map.setLayoutProperty(layerId, "icon-padding", meta.iconPadding);
            if (meta.textPitchAlignment !== undefined) map.setLayoutProperty(layerId, "text-pitch-alignment", meta.textPitchAlignment);
            if (meta.iconPitchAlignment !== undefined) map.setLayoutProperty(layerId, "icon-pitch-alignment", meta.iconPitchAlignment);
            if (meta.textOpacity !== undefined) map.setPaintProperty(layerId, "text-opacity", meta.textOpacity);
          }
        }
      } catch (_e) {}
    }
  }

  function syncMapLabelProximity(forceClear) {
    const map = sim.map;
    if (!map || !sim.is3DMode || sim.proxBaseFilters.size === 0) return;

    const shouldFilter = !forceClear && (sim.status === "running" || sim.status === "stopped");
    if (!shouldFilter) {
      disposePoiLabels();
      applyFlightLabelMode(map, false);
      if (!sim.proxActive) return;
      sim.proxActive = false;
      sim.proxLastLat = null;
      sim.proxLastLon = null;
      for (const [layerId, baseFilter] of sim.proxBaseFilters.entries()) {
        if (!map.getLayer(layerId)) continue;
        try {
          map.setFilter(layerId, baseFilter);
        } catch (_e) {}
      }
      return;
    }

    applyFlightLabelMode(map, true);

    const p = sim.pose;
    const nowTs = performance.now();
    const movedEnough =
      !sim.proxActive ||
      sim.proxLastLat == null ||
      sim.proxLastLon == null ||
      haversineM(sim.proxLastLat, sim.proxLastLon, p.lat, p.lon) >= PROX_MAP_STEP_M;
    const retryPoi = sim.poiLabels.length === 0 && nowTs - sim.poiLastRetryTs > 1200;

    if (!movedEnough) {
      if (retryPoi) {
        sim.poiLastRetryTs = nowTs;
        rebuildNearbyPoiLabels(map);
      }
      return;
    }

    sim.proxActive = true;
    sim.proxLastLat = p.lat;
    sim.proxLastLon = p.lon;
    sim.poiLastRetryTs = nowTs;

    const distExpr = [
      "<=",
      ["distance", { type: "Point", coordinates: [p.lon, p.lat] }],
      PROX_MAP_RADIUS_M
    ];

    for (const [layerId, baseFilter] of sim.proxBaseFilters.entries()) {
      if (!map.getLayer(layerId)) continue;
      try {
        const combined = baseFilter ? ["all", baseFilter, distExpr] : distExpr;
        map.setFilter(layerId, combined);
      } catch (_e) {}
    }

    // Build true rooftop-elevated, WebGL depth-tested 3D building/place labels for nearby POIs!
    rebuildNearbyPoiLabels(map);
  }

  // =========================================================================
  // 4C) LIVE GNSS CONSTELLATION BRIDGE (C++ GNSSConstellation + 3D BUILDING
  //     RAYCAST NLOS + ANIMATED 3D SINE WAVE SIGNAL RAYS + CLICK-TO-INSPECT)
  // =========================================================================
  const SIGNAL_RAY_POOL_SIZE = 28;
  const SIGNAL_RAY_VERTS = 96;
  const SIGNAL_CONST_HEX = {
    GPS: 0x22d3ee,
    GLONASS: 0x34d399,
    Galileo: 0xa78bfa,
    BeiDou: 0xfbbf24
  };
  const SIGNAL_CONST_CSS = {
    GPS: "#22d3ee",
    GLONASS: "#34d399",
    Galileo: "#a78bfa",
    BeiDou: "#fbbf24"
  };
  const SIGNAL_STATE_COLORS = {
    LOCKED_HEALTHY: 0x34d399,   // Emerald green (fallback)
    LOCKED_DEGRADED: 0xfb923c,  // Orange (degraded / FLL / high jitter)
    JAMMED_LOST_LOCK: 0xf87171, // Red (jammed lost lock)
    OBSTRUCTED_NLOS: 0x94a3b8   // Slate grey (blocked by 3D building / body)
  };

  function raySegmentHit2D(dx, dy, x1, y1, x2, y2) {
    // Ray P(t) = t * (dx, dy), t > 0; Segment Q(u) = (x1, y1) + u * (sx, sy), u in [0, 1]
    const sx = x2 - x1;
    const sy = y2 - y1;
    const denom = dx * sy - dy * sx;
    if (Math.abs(denom) < 1e-9) return -1;
    const t = (x1 * sy - y1 * sx) / denom;
    const u = (x1 * dy - y1 * dx) / denom;
    if (t > 0.3 && u >= 0 && u <= 1) return t;
    return -1;
  }

  function computeBuildingRayHit(footprints, droneLon, droneLat, droneAltAgl, uN, uE, uD) {
    if (!footprints || footprints.length === 0) return null;
    const sinElev = -uD;
    if (sinElev <= 0.01) return null;
    const horiz = Math.hypot(uN, uE);
    if (horiz < 1e-5) return null; // Straight zenith — cannot hit side wall unless inside roof

    const cosLat = Math.max(0.1, Math.cos(droneLat * DEG));
    const mPerLon = 111319.49 * cosLat;
    const mPerLat = 111132.92;
    const dirX = uE / horiz; // East unit
    const dirY = uN / horiz; // North unit
    const tanElev = sinElev / horiz;

    let bestDist3D = Infinity;
    for (let i = 0; i < footprints.length; i++) {
      const fp = footprints[i];
      if (!fp || fp.height <= droneAltAgl + 0.5) continue;
      // Quick radial distance upper bound: beyond this horizontal dist, ray is already above roof
      const maxReachH = Math.min(260, (fp.height - droneAltAgl) / tanElev + 2.0);
      if (maxReachH <= 0.5) continue;

      // Bounding box early reject
      const minX = (fp.minLon - droneLon) * mPerLon;
      const maxX = (fp.maxLon - droneLon) * mPerLon;
      const minY = (fp.minLat - droneLat) * mPerLat;
      const maxY = (fp.maxLat - droneLat) * mPerLat;
      if (minX > maxReachH || maxX < -maxReachH || minY > maxReachH || maxY < -maxReachH) continue;

      const ring = fp.ring;
      for (let k = 0; k < ring.length - 1; k++) {
        const x1 = (ring[k][0] - droneLon) * mPerLon;
        const y1 = (ring[k][1] - droneLat) * mPerLat;
        const x2 = (ring[k + 1][0] - droneLon) * mPerLon;
        const y2 = (ring[k + 1][1] - droneLat) * mPerLat;
        const tH = raySegmentHit2D(dirX, dirY, x1, y1, x2, y2);
        if (tH > 0 && tH <= maxReachH) {
          const rayAlt = droneAltAgl + tH * tanElev;
          if (rayAlt < fp.height) {
            const dist3D = tH / horiz;
            if (dist3D < bestDist3D) bestDist3D = dist3D;
          }
        }
      }
    }
    return Number.isFinite(bestDist3D) ? bestDist3D : null;
  }

  function curvilinearToEcefJs(latRad, lonRad, altM) {
    const R0 = 6378137.0;
    const E2 = 0.00669437999014;
    const sL = Math.sin(latRad);
    const cL = Math.cos(latRad);
    const RE = R0 / Math.sqrt(1.0 - E2 * sL * sL);
    return [
      (RE + altM) * cL * Math.cos(lonRad),
      (RE + altM) * cL * Math.sin(lonRad),
      ((1.0 - E2) * RE + altM) * sL
    ];
  }

  function getSignalRayLabelTexture(text, dotCss, isSelected) {
    const isLight = typeof document !== "undefined" && document.body && document.body.classList.contains("theme-light");
    const key = `${text}|${isLight ? "L" : "D"}|${isSelected ? 1 : 0}`;
    if (sim.signalLabelTexCache.has(key)) return sim.signalLabelTexCache.get(key);
    const fpx = isSelected ? 29 : 25;
    const h = 44;
    const fontStr = `700 ${fpx}px 'Plus Jakarta Sans', 'Segoe UI', system-ui, sans-serif`;
    const c = document.createElement("canvas");
    const ctx = c.getContext("2d");
    ctx.font = fontStr;
    const tw = Math.ceil(ctx.measureText(text).width);
    const padX = isSelected ? 14 : 10;
    const w = Math.max(58, padX * 2 + tw);
    c.width = w;
    c.height = h;
    ctx.clearRect(0, 0, w, h);

    if (isSelected) {
      ctx.fillStyle = isLight ? "rgba(255, 255, 255, 0.88)" : "rgba(16, 18, 22, 0.84)";
      ctx.strokeStyle = "#FF6B2B";
      ctx.lineWidth = 2.4;
      const r = 13;
      ctx.beginPath();
      ctx.moveTo(r, 3);
      ctx.lineTo(w - r, 3);
      ctx.quadraticCurveTo(w - 3, 3, w - 3, r);
      ctx.lineTo(w - 3, h - r);
      ctx.quadraticCurveTo(w - 3, h - 3, w - r, h - 3);
      ctx.lineTo(r, h - 3);
      ctx.quadraticCurveTo(3, h - 3, 3, h - r);
      ctx.lineTo(3, r);
      ctx.quadraticCurveTo(3, 3, r, 3);
      ctx.closePath();
      ctx.fill();
      ctx.stroke();
    }

    // Label text (no colorful dot)
    ctx.font = fontStr;
    ctx.textAlign = "left";
    ctx.textBaseline = "middle";
    ctx.lineJoin = "round";
    if (isSelected) {
      ctx.fillStyle = isLight ? "#1F2937" : "#FFFFFF";
      ctx.fillText(text, padX, h * 0.52);
    } else {
      ctx.lineWidth = 4.5;
      ctx.strokeStyle = "rgba(9, 14, 22, 0.92)";
      ctx.strokeText(text, padX, h * 0.52);
      ctx.fillStyle = "#FFFFFF";
      ctx.fillText(text, padX, h * 0.52);
    }

    const tex = new THREE.CanvasTexture(c);
    tex.minFilter = THREE.LinearFilter;
    tex.magFilter = THREE.LinearFilter;
    tex.generateMipmaps = false;
    tex.needsUpdate = true;
    const entry = { tex, aspect: w / h };
    if (sim.signalLabelTexCache.size > 160) {
      const firstKey = sim.signalLabelTexCache.keys().next().value;
      const old = sim.signalLabelTexCache.get(firstKey);
      if (old && old.tex) old.tex.dispose();
      sim.signalLabelTexCache.delete(firstKey);
    }
    sim.signalLabelTexCache.set(key, entry);
    return entry;
  }

  function initSignalRayPool() {
    if (!sim.signalGroup || typeof THREE === "undefined") return;
    while (sim.signalGroup.children.length > 0) {
      const ch = sim.signalGroup.children.pop();
      if (ch.geometry) ch.geometry.dispose();
      if (ch.material) ch.material.dispose();
    }
    sim.signalRayPool = [];

    const vertSrc =
      "attribute float aAlpha;\n" +
      "varying float vAlpha;\n" +
      "void main() {\n" +
      "  vAlpha = aAlpha;\n" +
      "  gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0);\n" +
      "}";
    const fragSrc =
      "uniform vec3 uColor;\n" +
      "uniform float uOpacity;\n" +
      "varying float vAlpha;\n" +
      "void main() {\n" +
      "  gl_FragColor = vec4(uColor, uOpacity * vAlpha);\n" +
      "}";

    for (let i = 0; i < SIGNAL_RAY_POOL_SIZE; i++) {
      const positions = new Float32Array(SIGNAL_RAY_VERTS * 3);
      const alphas = new Float32Array(SIGNAL_RAY_VERTS);
      const geo = new THREE.BufferGeometry();
      geo.setAttribute("position", new THREE.BufferAttribute(positions, 3));
      geo.setAttribute("aAlpha", new THREE.BufferAttribute(alphas, 1));
      const mat = new THREE.ShaderMaterial({
        uniforms: {
          uColor: { value: new THREE.Color(0xffffff) },
          uOpacity: { value: 0.92 }
        },
        vertexShader: vertSrc,
        fragmentShader: fragSrc,
        transparent: true,
        depthTest: true,
        depthWrite: false
      });
      const line = new THREE.Line(geo, mat);
      line.visible = false;
      line.frustumCulled = false;
      sim.signalGroup.add(line);

      const lblGeo = new THREE.PlaneGeometry(1, 1);
      const lblMat = new THREE.MeshBasicMaterial({
        transparent: true,
        opacity: 0.94,
        depthTest: false,
        depthWrite: false,
        side: THREE.DoubleSide
      });
      const lblMesh = new THREE.Mesh(lblGeo, lblMat);
      lblMesh.visible = false;
      lblMesh.frustumCulled = false;
      lblMesh.renderOrder = 20;
      sim.signalGroup.add(lblMesh);

      sim.signalRayPool.push({ line, positions, alphas, lblMesh, lastTexKey: "" });
    }
  }

  function selectGnssSatellite(noradId, syncLiveLayers = true) {
    sim.selectedGnssNorad = noradId || null;
    const sol = sim.gnssSolution;
    let channel = null;
    let peers = [];
    if (sol && Array.isArray(sol.channels) && sim.selectedGnssNorad) {
      channel = sol.channels.find((c) => c.noradId === sim.selectedGnssNorad) || null;
      if (channel) {
        peers = sol.channels
          .filter((c) => c.used && c.const === channel.const && c.noradId !== channel.noradId)
          .map((c) => ({ noradId: c.noradId, name: c.name, elev: c.elev, cn0: c.cn0 }));
      }
    }
    window.dispatchEvent(
      new CustomEvent("studio:gnss-select", {
        detail: {
          noradId: sim.selectedGnssNorad,
          channel,
          peers,
          solution: sol
        }
      })
    );
    if (syncLiveLayers && window.__liveLayers && typeof window.__liveLayers.selectSatellite === "function") {
      window.__liveLayers.selectSatellite(sim.selectedGnssNorad);
    }
    syncGlobeDroneSignalLinks();
    if (sim.map) sim.map.triggerRepaint();
  }

  function syncGlobeDroneSignalLinks() {
    if (!window.__liveLayers || typeof window.__liveLayers.setDroneSignalLinks !== "function") return;
    const sol = sim.gnssSolution;
    const hasMission = Boolean(sim.mission && sim.timeline && sim.timeline.length >= 2);
    const map = sim.map;
    const lat = hasMission ? sim.pose.lat : (map ? map.getCenter().lat : 0);
    const lon = hasMission ? sim.pose.lon : (map ? map.getCenter().lng : 0);
    const activeChannels =
      sol && Array.isArray(sol.channels)
        ? sol.channels.filter((c) => c.used || c.noradId === sim.selectedGnssNorad)
        : [];
    window.__liveLayers.setDroneSignalLinks({
      enabled: sim.signalRaysEnabled,
      opacity: sim.signalOpacity,
      droneLat: lat,
      droneLon: lon,
      selectedNorad: sim.selectedGnssNorad,
      activeChannels
    });
  }

  function pointToSegDistSq(px, py, x1, y1, x2, y2) {
    const dx = x2 - x1;
    const dy = y2 - y1;
    const lenSq = dx * dx + dy * dy;
    if (lenSq < 1e-6) return (px - x1) * (px - x1) + (py - y1) * (py - y1);
    const t = Math.max(0, Math.min(1, ((px - x1) * dx + (py - y1) * dy) / lenSq));
    const qx = x1 + t * dx;
    const qy = y1 + t * dy;
    return (px - qx) * (px - qx) + (py - qy) * (py - qy);
  }

  function getCachedCanvasRect() {
    if (sim.canvasRect) return sim.canvasRect;
    const cv = sim.map && typeof sim.map.getCanvas === "function" ? sim.map.getCanvas() : null;
    if (!cv) return { left: 0, top: 0, width: window.innerWidth || 1280, height: window.innerHeight || 768 };
    const rc = cv.getBoundingClientRect();
    sim.canvasRect = { left: rc.left, top: rc.top, width: rc.width, height: rc.height };
    return sim.canvasRect;
  }

  function pickSignalRayAtScreen(clientX, clientY) {
    if (!sim.signalRaysEnabled || !sim.signalScreenRays.length || !sim.map) return null;
    const rect = getCachedCanvasRect();
    const sx = clientX - rect.left;
    const sy = clientY - rect.top;

    // Pass 1a: Exact visual text-label box (guaranteed 1:1 match with the text under the cursor!)
    let bestLbl = null;
    let bestNorm = Infinity;
    for (let i = 0; i < sim.signalScreenRays.length; i++) {
      const r = sim.signalScreenRays[i];
      if (!r.lblPt) continue;
      const lx = sx - r.lblPt[0];
      const ly = sy - r.lblPt[1];
      const hw = Math.max(12, r.visHalfW || 30);
      const hh = Math.max(8, r.visHalfH || 10);
      if (Math.abs(lx) <= hw + 3 && Math.abs(ly) <= hh + 3) {
        const norm = Math.max(Math.abs(lx) / hw, Math.abs(ly) / hh);
        if (norm < bestNorm) {
          bestNorm = norm;
          bestLbl = r;
        }
      }
    }
    if (bestLbl) return { hit: bestLbl, onLabel: true };

    // Pass 1b: Gentle outer padding around text label (for effortless hovering near edges)
    let bestSoft = null;
    let bestSoftDist = Infinity;
    for (let i = 0; i < sim.signalScreenRays.length; i++) {
      const r = sim.signalScreenRays[i];
      if (!r.lblPt) continue;
      const lx = sx - r.lblPt[0];
      const ly = sy - r.lblPt[1];
      const hw = Math.max(12, r.visHalfW || 30) + 8;
      const hh = Math.max(8, r.visHalfH || 10) + 6;
      if (Math.abs(lx) <= hw && Math.abs(ly) <= hh) {
        const dx = Math.max(0, Math.abs(lx) - (r.visHalfW || 30));
        const dy = Math.max(0, Math.abs(ly) - (r.visHalfH || 10));
        const d = Math.hypot(dx, dy);
        if (d < bestSoftDist) {
          bestSoftDist = d;
          bestSoft = r;
        }
      }
    }
    if (bestSoft) return { hit: bestSoft, onLabel: true };

    // Pass 2: Fallback to hovering/clicking directly along the sine wave line (11 px tolerance)
    let best = null;
    let bestD2 = 11 * 11;
    for (let i = 0; i < sim.signalScreenRays.length; i++) {
      const r = sim.signalScreenRays[i];
      const pts = r.pts;
      for (let k = 0; k < pts.length - 1; k++) {
        const d2 = pointToSegDistSq(sx, sy, pts[k][0], pts[k][1], pts[k + 1][0], pts[k + 1][1]);
        if (d2 < bestD2) {
          bestD2 = d2;
          best = r;
        }
      }
    }
    return best ? { hit: best, onLabel: false } : null;
  }

  function setHoveredGnssSatellite(hitInfo, clientX, clientY) {
    const nextNorad = hitInfo && hitInfo.hit ? hitInfo.hit.noradId : null;
    const changed = sim.hoveredGnssNorad !== nextNorad;
    sim.hoveredGnssNorad = nextNorad;

    const map = sim.map;
    if (map && typeof map.getCanvas === "function") {
      const cv = map.getCanvas();
      if (cv && !sim.chaseDragActive && !sim.fpvDragActive) {
        cv.style.cursor = nextNorad ? "pointer" : "";
      }
    }

    const sol = sim.gnssSolution;
    if (!nextNorad || !sol || !Array.isArray(sol.channels)) {
      if (changed) {
        window.dispatchEvent(new CustomEvent("studio:gnss-hover", { detail: { noradId: null } }));
        if (map) map.triggerRepaint();
      }
      return;
    }

    const ch = hitInfo.hit.ch || sol.channels.find((c) => c.noradId === nextNorad);
    if (!ch) return;
    const peers = sol.channels
      .filter((c) => c.used && c.const === ch.const && c.noradId !== ch.noradId)
      .map((c) => ({ noradId: c.noradId, name: c.name, elev: c.elev, cn0: c.cn0 }));

    // Anchor hover card cleanly to the right edge of the hovered label (never covering the label text!)
    const rect = map ? getCachedCanvasRect() : { left: 0, top: 0 };
    const anchorX =
      hitInfo.onLabel && hitInfo.hit.lblPt
        ? rect.left + hitInfo.hit.lblPt[0] + (hitInfo.hit.visHalfW || 36)
        : clientX;
    const anchorY = hitInfo.onLabel && hitInfo.hit.lblPt ? rect.top + hitInfo.hit.lblPt[1] : clientY;

    window.dispatchEvent(
      new CustomEvent("studio:gnss-hover", {
        detail: {
          noradId: nextNorad,
          channel: ch,
          peers,
          solution: sol,
          screenX: anchorX,
          screenY: anchorY
        }
      })
    );
    if (changed && map) map.triggerRepaint();
  }

  function updateSignalWaveRays(map, smartScale, mvpMat) {
    sim.signalScreenRays = [];
    if (!sim.signalGroup) return;
    const sol = sim.gnssSolution;
    if (!sim.signalRaysEnabled || !sol || !Array.isArray(sol.channels) || sol.channels.length === 0) {
      sim.signalGroup.visible = false;
      return;
    }

    // Select ONLY the active satellites actually used in the drone's fix (e.g. 12-16 SVs, matching Mission Planner!)
    // plus up to 4 nearest NLOS building-blocked rays so obstruction is clearly visible without spaghetti clutter!
    const drawList = [];
    let nlosAdded = 0;
    for (let i = 0; i < sol.channels.length; i++) {
      const ch = sol.channels[i];
      if (ch.used || ch.noradId === sim.selectedGnssNorad || ch.vis === "JAMMED_LOST_LOCK") {
        drawList.push(ch);
      }
    }
    for (let i = 0; i < sol.channels.length && nlosAdded < 4; i++) {
      const ch = sol.channels[i];
      if (ch.vis === "OBSTRUCTED_NLOS" && ch.noradId !== sim.selectedGnssNorad) {
        drawList.push(ch);
        nlosAdded++;
      }
    }

    if (drawList.length === 0) {
      sim.signalGroup.visible = false;
      return;
    }

    // Deterministic NORAD order so anti-overlap slots never shuffle on epoch refresh or hover
    drawList.sort((a, b) => String(a.noradId || "").localeCompare(String(b.noradId || "")));

    const zoom = map.getZoom();
    // Below z=7.8, hand off cleanly to MapLibre Globe direct drone-to-satellite-icon geodesic arcs!
    if (zoom < 7.8 || sim.signalOpacity <= 0.01) {
      sim.signalGroup.visible = false;
      return;
    }

    sim.signalGroup.visible = true;
    const tSec = performance.now() * 0.001;
    const startY = 0.34 * Math.max(1.0, smartScale);
    // Extend unobstructed rays continuously all the way past the sky/horizon toward the real satellite (never cut off!)
    const baseRayLen = Math.min(260000.0, Math.max(2400.0, 5.5e8 / Math.pow(2, zoom)));
    const nearWaveLen = 95.0 * Math.max(1.0, Math.min(4.0, smartScale));
    const maxDraw = Math.min(drawList.length, sim.signalRayPool.length);
    const userOp = Math.max(0, Math.min(1, sim.signalOpacity));
    const zoomFade = zoom < 9.5 ? Math.max(0, Math.min(1, (zoom - 7.8) / 1.7)) : 1.0;

    // Find selected satellite's constellation so we can highlight its entire constellation group!
    let selectedConst = null;
    if (sim.selectedGnssNorad) {
      const selCh = sol.channels.find((c) => c.noradId === sim.selectedGnssNorad);
      if (selCh) selectedConst = selCh.const;
    }

    // Camera billboard vectors for fixed-pixel floating satellite labels
    const bearRad = -map.getBearing() * DEG;
    const depRad = (90 - map.getPitch()) * DEG;
    const pitchRad = -depRad;
    const rollRad = -(typeof map.getRoll === "function" ? map.getRoll() : 0) * DEG;
    const upX = -Math.sin(depRad) * Math.sin(bearRad);
    const upY = Math.cos(depRad);
    const upZ = -Math.sin(depRad) * Math.cos(bearRad);
    const m = mvpMat.elements;
    const liveW = (map.transform && map.transform.width) || sim.canvasWidth || window.innerWidth || 1280;
    const liveH = (map.transform && map.transform.height) || sim.canvasHeight || window.innerHeight || 768;
    const halfW = liveW * 0.5;
    const halfH = liveH * 0.5;
    const placedLabelBoxes = [];

    const projectLocal = (lx, ly, lz) => {
      const w = m[3] * lx + m[7] * ly + m[11] * lz + m[15];
      if (w <= 0.15) return null;
      const nx = (m[0] * lx + m[4] * ly + m[8] * lz + m[12]) / w;
      const ny = (m[1] * lx + m[5] * ly + m[9] * lz + m[13]) / w;
      return [(nx + 1) * halfW, (1 - ny) * halfH];
    };

    const NEAR_VERTS = 64;
    const FAR_VERTS = SIGNAL_RAY_VERTS - NEAR_VERTS;

    for (let i = 0; i < sim.signalRayPool.length; i++) {
      const slot = sim.signalRayPool[i];
      if (i >= maxDraw) {
        slot.line.visible = false;
        slot.lblMesh.visible = false;
        continue;
      }

      const ch = drawList[i];
      const u = ch.u;
      if (!u || u.length < 3) {
        slot.line.visible = false;
        slot.lblMesh.visible = false;
        continue;
      }

      // Local Three.js PASS 2 frame at drone: +X=East (uE), +Y=Up (-uD), +Z=South (-uN)
      const dx = u[1];
      const dy = -u[2];
      const dz = -u[0];
      const dLen = Math.hypot(dx, dy, dz) || 1.0;
      const ux = dx / dLen;
      const uy = dy / dLen;
      const uz = dz / dLen;

      // Orthogonal basis (px, py, pz) perpendicular to ray for smooth 3D transverse sine wave
      let refX = 0, refY = 1, refZ = 0;
      if (Math.abs(uy) > 0.92) {
        refX = 1; refY = 0; refZ = 0;
      }
      let px = uy * refZ - uz * refY;
      let py = uz * refX - ux * refZ;
      let pz = ux * refY - uy * refX;
      const pLen = Math.hypot(px, py, pz) || 1.0;
      px /= pLen; py /= pLen; pz /= pLen;

      const vis = ch.vis || "LOCKED_HEALTHY";
      const isNlos = vis === "OBSTRUCTED_NLOS";
      const isDegraded = vis === "LOCKED_DEGRADED";
      const isJammed = vis === "JAMMED_LOST_LOCK";
      const isSelected = sim.selectedGnssNorad === ch.noradId;
      const isHovered = sim.hoveredGnssNorad === ch.noradId;
      const isPeer = Boolean(selectedConst && ch.const === selectedConst && !isSelected);
      const isDimmed = Boolean(selectedConst && ch.const !== selectedConst && !isHovered);

      const hitDist = isNlos ? sim.gnssRayHits.get(ch.noradId) : null;
      const rayLen = hitDist && hitDist > 1.0 ? Math.min(baseRayLen, hitDist) : baseRayLen;

      const ampBase = isNlos ? 0.04 : 0.24;
      const amp = ampBase * Math.max(1.0, Math.min(2.4, smartScale));
      const waveLenM = Math.max(9.0, 13.5 * Math.max(1.0, Math.min(2.5, smartScale)));
      const speed = isNlos ? 1.2 : isJammed ? 12.0 : 6.2;
      const posArr = slot.positions;
      const alphaArr = slot.alphas;
      const fadeSpanM = Math.max(48.0, 68.0 * Math.max(1.0, Math.min(2.6, smartScale)));

      for (let v = 0; v < SIGNAL_RAY_VERTS; v++) {
        let dist;
        if (isNlos || rayLen <= nearWaveLen) {
          dist = (v / (SIGNAL_RAY_VERTS - 1)) * rayLen;
        } else if (v < NEAR_VERTS) {
          // Dense uniform vertices in near-field (0 .. nearWaveLen) for silky-smooth traveling sine wave!
          dist = (v / (NEAR_VERTS - 1)) * nearWaveLen;
        } else {
          // Continuous smooth extension from nearWaveLen all the way to rayLen (sky/satellite!)
          const g = (v - (NEAR_VERTS - 1)) / FAR_VERTS;
          dist = nearWaveLen + (rayLen - nearWaveLen) * (g * g);
        }

        const fNear = Math.min(1.0, dist / Math.max(1.0, nearWaveLen));
        // Taper smoothly to 0 right at the drone GNSS puck & smoothly straighten into a beam in deep sky
        const startTaper = Math.sin(Math.min(1.0, dist / (4.5 * Math.max(1.0, smartScale))) * (Math.PI * 0.5));
        const farTaper = isNlos ? 1.0 : Math.max(0.0, 1.0 - Math.max(0.0, (dist - nearWaveLen) / (nearWaveLen * 2.5)));
        const env = startTaper * (0.25 + 0.75 * farTaper);

        let wave = Math.sin((dist / waveLenM) * Math.PI * 2.0 + tSec * speed + i * 0.65);
        if (isDegraded || isJammed) {
          wave += 0.28 * Math.sin((dist / waveLenM) * 3.5 * Math.PI * 2.0 - tSec * 16.0 + i);
        }
        const offset = wave * amp * env * (fNear >= 1.0 && !isNlos ? farTaper : 1.0);
        const idx = v * 3;
        posArr[idx] = ux * dist + px * offset;
        posArr[idx + 1] = startY + uy * dist + py * offset;
        posArr[idx + 2] = uz * dist + pz * offset;

        // Smooth white radiation gradient: fades out near the drone -> luminous bright white toward satellite!
        const tGrad = Math.max(0.0, Math.min(1.0, dist / fadeSpanM));
        alphaArr[v] = isNlos ? (0.12 + 0.55 * tGrad) : (0.03 + 0.97 * Math.pow(tGrad, 1.35));
      }

      slot.line.geometry.attributes.position.needsUpdate = true;
      slot.line.geometry.attributes.aAlpha.needsUpdate = true;

      // Pure crisp white signal beam (with subtle alert tint only on degraded/jammed/NLOS)
      let hexColor = 0xffffff;
      if (isNlos) hexColor = SIGNAL_STATE_COLORS.OBSTRUCTED_NLOS;
      else if (isJammed) hexColor = SIGNAL_STATE_COLORS.JAMMED_LOST_LOCK;
      else if (isDegraded) hexColor = SIGNAL_STATE_COLORS.LOCKED_DEGRADED;

      const baseLineOp = isSelected || isHovered
        ? 1.0
        : isDimmed
        ? 0.16
        : isPeer
        ? 0.92
        : isNlos
        ? 0.48
        : 0.88;
      slot.line.material.uniforms.uColor.value.setHex(hexColor);
      slot.line.material.uniforms.uOpacity.value = baseLineOp * zoomFade;
      slot.line.visible = true;

      // Project 6 sample points along the near/mid sky ray for crisp click-to-inspect hit-testing
      const screenPts = [];
      const hitMaxDist = isNlos ? rayLen : Math.min(rayLen, nearWaveLen * 2.6);
      for (const frac of [0.06, 0.18, 0.36, 0.58, 0.80, 1.0]) {
        const dS = hitMaxDist * frac;
        const sp = projectLocal(ux * dS, startY + uy * dS, uz * dS);
        if (sp) screenPts.push(sp);
      }

      // Deterministic rock-steady label anchor per NORAD ID (never jumps when channel order refreshes!)
      const nidNum = parseInt(ch.noradId, 10) || i;
      const staggerM = 20.0 + (nidNum % 5) * 9.5 + (Number(ch.elev) || 20) * 0.16;
      const lblDist = Math.min(isNlos ? rayLen * 0.65 : rayLen * 0.4, staggerM * Math.max(1.0, Math.min(2.6, smartScale)));
      const ax = ux * lblDist;
      const ay = startY + uy * lblDist;
      const az = uz * lblDist;
      const p0 = projectLocal(ax, ay, az);
      const p1 = projectLocal(ax + upX, ay + upY, az + upZ);
      let lblPt = null;
      let visHalfW = 30;
      let visHalfH = 10;

      // Smooth spring-like hover scale animation (1.0 -> 1.24 when hovered/selected)
      const prevHScale = sim.hoverAnimScales.get(ch.noradId) || 1.0;
      const targetHScale = isHovered ? 1.24 : isSelected ? 1.16 : 1.0;
      const curHScale = prevHScale + (targetHScale - prevHScale) * 0.24;
      sim.hoverAnimScales.set(ch.noradId, Math.abs(curHScale - targetHScale) < 0.004 ? targetHScale : curHScale);

      if (p0 && p1 && !isDimmed) {
        const pxPerM = Math.hypot(p1[0] - p0[0], p1[1] - p0[1]);
        if (Number.isFinite(pxPerM) && pxPerM >= 0.05) {
          const isHighlight = isSelected || isHovered;
          const shortLbl = isHighlight
            ? `${ch.name} · ${Math.round(ch.elev)}°`
            : isNlos
            ? `${ch.name} (NLOS)`
            : ch.name;
          const dotCss = isNlos ? "#94a3b8" : (SIGNAL_CONST_CSS[ch.const] || "#34d399");
          const texInfo = getSignalRayLabelTexture(shortLbl, dotCss, isHighlight);
          if (slot.lblMesh.material.map !== texInfo.tex) {
            slot.lblMesh.material.map = texInfo.tex;
            slot.lblMesh.material.needsUpdate = true;
          }

          // Stable base box for exact post-projection screen-space anti-overlap (100% invariant on hover/select!)
          const baseHalfH = 11.5;
          const baseHalfW = Math.max(28, ((ch.name || "").length + (isNlos ? 7 : 0)) * 5.0 + 16);
          const stepY = baseHalfH * 2 + 6;
          let fx = ax, fy = ay, fz = az;
          let finalP0 = p0;
          for (const mult of [0, -1, 1, -2, 2, -3, 3, -4, 4, -5, 5, -6, 6]) {
            const wNudge = -(mult * stepY) / pxPerM;
            const cx3 = ax + upX * wNudge;
            const cy3 = ay + upY * wNudge;
            const cz3 = az + upZ * wNudge;
            const candP0 = mult === 0 ? p0 : projectLocal(cx3, cy3, cz3);
            if (!candP0) continue;
            let overlaps = false;
            for (let b = 0; b < placedLabelBoxes.length; b++) {
              const box = placedLabelBoxes[b];
              if (
                Math.abs(candP0[0] - box.cx) < baseHalfW + box.hw + 6 &&
                Math.abs(candP0[1] - box.cy) < baseHalfH + box.hh + 4
              ) {
                overlaps = true;
                break;
              }
            }
            if (!overlaps) {
              fx = cx3; fy = cy3; fz = cz3;
              finalP0 = candP0;
              break;
            }
          }
          placedLabelBoxes.push({ cx: finalP0[0], cy: finalP0[1], hw: baseHalfW, hh: baseHalfH });

          const basePx = isHighlight ? 20 : 17;
          const targetPx = basePx * curHScale;
          const worldH = targetPx / pxPerM;
          const worldW = worldH * texInfo.aspect;
          slot.lblMesh.position.set(fx, fy, fz);
          slot.lblMesh.rotation.order = "YXZ";
          slot.lblMesh.rotation.y = bearRad;
          slot.lblMesh.rotation.x = pitchRad;
          slot.lblMesh.rotation.z = rollRad;
          slot.lblMesh.scale.set(worldW, worldH, 1);
          slot.lblMesh.renderOrder = isHovered ? 32 : isSelected ? 28 : 20;
          const lblBaseOp = isHighlight ? 1.0 : isNlos ? 0.78 : 0.96;
          slot.lblMesh.material.opacity = lblBaseOp * zoomFade;
          slot.lblMesh.visible = true;
          lblPt = finalP0;
          visHalfW = Math.max(18, targetPx * texInfo.aspect * 0.5);
          visHalfH = Math.max(9, targetPx * 0.5);
        } else {
          slot.lblMesh.visible = false;
        }
      } else {
        slot.lblMesh.visible = false;
      }

      if (screenPts.length >= 2 || lblPt) {
        sim.signalScreenRays.push({ noradId: ch.noradId, ch, pts: screenPts, lblPt, visHalfW, visHalfH });
      }
    }
  }

  function evaluateGnssConstellationEpoch(force) {
    const map = sim.map;
    if (!map || !sim.is3DMode || sim.gnssEvalInFlight || document.hidden) return;
    if (!window.__liveLayers || typeof window.__liveLayers.getSatelliteEcefSnapshot !== "function") return;

    const hudVisible = document.body.classList.contains("gnss-hud-on");
    const ekfVisible = document.body.classList.contains("ekf-panel-on");
    const isActiveConsumer = hudVisible || ekfVisible || sim.signalRaysEnabled || sim.status === "running";
    const minIntervalMs = sim.status === "running" ? 650 : isActiveConsumer ? 850 : 3000;
    const nowMs = performance.now();
    if (!force && nowMs - sim.gnssLastEvalMs < minIntervalMs) return;

    const snap = window.__liveLayers.getSatelliteEcefSnapshot();
    if (!snap || !Array.isArray(snap.satellites) || snap.satellites.length === 0) return;

    sim.gnssLastEvalMs = nowMs;
    sim.gnssEvalInFlight = true;

    const hasMission = Boolean(sim.mission && sim.timeline && sim.timeline.length >= 2);
    let latDeg, lonDeg, altMsl, altAgl, rollDeg, pitchDeg, yawDeg;
    if (hasMission) {
      latDeg = sim.pose.lat;
      lonDeg = sim.pose.lon;
      altMsl = Number.isFinite(sim.pose.altMsl) ? sim.pose.altMsl : 25.0;
      altAgl = Math.max(0.5, Number.isFinite(sim.pose.altAgl) ? sim.pose.altAgl : 1.0);
      rollDeg = sim.pose.roll || 0;
      pitchDeg = sim.pose.pitch || 0;
      yawDeg = sim.pose.yaw || 0;
    } else {
      const c = map.getCenter();
      latDeg = c.lat;
      lonDeg = c.lng;
      altMsl = 25.0;
      altAgl = 15.0;
      rollDeg = 0;
      pitchDeg = 0;
      yawDeg = 0;
    }

    // Estimate 3D NED acceleration from velocity changes during active flight
    let accelNed = [0, 0, 0];
    if (hasMission && sim.status === "running") {
      const yawR = yawDeg * DEG;
      const vN = (sim.pose.speed || 0) * Math.cos(yawR);
      const vE = (sim.pose.speed || 0) * Math.sin(yawR);
      const vD = 0;
      if (sim.gnssPrevPose && nowMs > sim.gnssPrevPose.ts) {
        const dt = Math.max(0.1, (nowMs - sim.gnssPrevPose.ts) * 0.001);
        accelNed = [
          Math.max(-15, Math.min(15, (vN - sim.gnssPrevPose.vN) / dt)),
          Math.max(-15, Math.min(15, (vE - sim.gnssPrevPose.vE) / dt)),
          Math.max(-15, Math.min(15, (vD - sim.gnssPrevPose.vD) / dt))
        ];
      }
      sim.gnssPrevPose = { ts: nowMs, vN, vE, vD };
    } else {
      sim.gnssPrevPose = null;
    }

    // Cached local 3D building footprints for true Urban Canyon NLOS raycasting (avoids 650ms queryRenderedFeatures churn!)
    let footprints = [];
    if (map.getZoom() >= 14.2) {
      const fc = sim.gnssFootprintCache;
      if (
        fc &&
        nowMs - fc.ts < 2500 &&
        Math.abs(fc.lat - latDeg) < 0.00008 &&
        Math.abs(fc.lon - lonDeg) < 0.00008
      ) {
        footprints = fc.footprints;
      } else {
        footprints = buildLocalBuildingFootprints(map, latDeg, lonDeg, 250);
        sim.gnssFootprintCache = { ts: nowMs, lat: latDeg, lon: lonDeg, footprints };
      }
    }
    const latRad = latDeg * DEG;
    const lonRad = lonDeg * DEG;
    const rDroneE = curvilinearToEcefJs(latRad, lonRad, altMsl);
    const sL = Math.sin(latRad), cL = Math.cos(latRad);
    const sl = Math.sin(lonRad), cl = Math.cos(lonRad);

    const newHits = new Map();
    const maskSin = Math.sin(Math.max(0, sim.gnssElevationMaskDeg - 1.0) * DEG);
    const satPayload = [];

    for (let i = 0; i < snap.satellites.length; i++) {
      const s = snap.satellites[i];
      const ecef = s.ecef;
      const dx = ecef[0] - rDroneE[0];
      const dy = ecef[1] - rDroneE[1];
      const dz = ecef[2] - rDroneE[2];
      const dist = Math.hypot(dx, dy, dz) || 1.0;
      const ux = dx / dist, uy = dy / dist, uz = dz / dist;

      // ECEF -> Local NED unit LOS (Groves Eq. 2.150)
      const uN = -sL * cl * ux - sL * sl * uy + cL * uz;
      const uE = -sl * ux + cl * uy;
      const uD = -cL * cl * ux - cL * sl * uy - sL * uz;

      let blocked = false;
      if (footprints.length > 0 && -uD >= maskSin) {
        const hitDist = computeBuildingRayHit(footprints, lonDeg, latDeg, altAgl, uN, uE, uD);
        if (hitDist !== null) {
          blocked = true;
          newHits.set(s.noradId, hitDist);
        }
      }

      satPayload.push({
        noradId: s.noradId,
        name: s.shortName || s.name,
        constellation: s.constellation,
        blocked,
        ecef
      });
    }

    const cf = snap.constellationFilter || "ALL";
    const reqBody = {
      latDeg,
      lonDeg,
      altMsl,
      rollDeg,
      pitchDeg,
      yawDeg,
      accelNed,
      config: {
        elevationMaskDeg: sim.gnssElevationMaskDeg,
        enableGPS: cf === "ALL" || cf === "GPS",
        enableGLONASS: cf === "ALL" || cf === "GLONASS",
        enableGalileo: cf === "ALL" || cf === "Galileo",
        enableBeiDou: cf === "ALL" || cf === "BeiDou",
        enableBodyMasking: hasMission,
        solveInterSystemBias: false,
        useWeightedLeastSquares: true,
        maxTrackedChannels: sim.gnssMaxChannels
      },
      satellites: satPayload
    };

    // Compute exact 3D NED velocity (vN, vE, vD) from active mission pose/timeline for live EKF coupling
    let kinVn = 0, kinVe = 0, kinVd = 0;
    if (hasMission) {
      const dtV = 0.2;
      const tA = Math.max(0, sim.elapsed - dtV);
      const tB = Math.min(sim.totalDuration || sim.elapsed, sim.elapsed + dtV);
      const span = tB - tA;
      if (span > 0.05 && typeof samplePoseAt === "function") {
        const pA = samplePoseAt(tA);
        const pB = samplePoseAt(tB);
        if (pA && pB) {
          const cosL = Math.max(Math.abs(Math.cos(latDeg * DEG)), 1e-6);
          kinVn = ((pB.lat - pA.lat) * 111132.92) / span;
          kinVe = ((pB.lon - pA.lon) * 111319.49 * cosL) / span;
          const hA = Number.isFinite(pA.altMsl) ? pA.altMsl : (Number(pA.altAgl) || 0);
          const hB = Number.isFinite(pB.altMsl) ? pB.altMsl : (Number(pB.altAgl) || 0);
          kinVd = -((hB - hA) / span);
        }
      } else {
        const yawR = yawDeg * DEG;
        kinVn = (sim.pose.speed || 0) * Math.cos(yawR);
        kinVe = (sim.pose.speed || 0) * Math.sin(yawR);
      }
    }
    const kinSnapshot = {
      t: hasMission ? Number(sim.elapsed) || 0 : performance.now() * 0.001,
      latDeg,
      lonDeg,
      altMsl,
      vN: kinVn,
      vE: kinVe,
      vD: kinVd,
      rollDeg,
      pitchDeg,
      yawDeg,
      status: sim.status,
      hasMission
    };

    fetch("/api/gnss/evaluate", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify(reqBody)
    })
      .then((r) => (r.ok ? r.json() : null))
      .then((data) => {
        sim.gnssEvalInFlight = false;
        if (data && data.ok) {
          data.kinematics = kinSnapshot;
          sim.gnssRayHits = newHits;
          sim.gnssSolution = data;
          window.dispatchEvent(new CustomEvent("studio:gnss-solution", { detail: data }));
          syncGlobeDroneSignalLinks();
          if (sim.signalRaysEnabled && sim.map) sim.map.triggerRepaint();
        }
      })
      .catch(() => {
        sim.gnssEvalInFlight = false;
      });
  }

  // =========================================================================
  // 5) MAPLIBRE v5 THREE.JS CUSTOM LAYER (WORKS IN BOTH GLOBE & MERCATOR!)
  // =========================================================================
  function createCustomLayer() {
    return {
      id: CUSTOM_LAYER_ID,
      type: "custom",
      renderingMode: "3d",

      onAdd(map, gl) {
        sim.camera = new THREE.Camera();
        sim.scene = new THREE.Scene();

        // Balanced aviation studio lighting — keeps matte carbon stealthy while metallic canopy & copper motors gleam!
        const amb = new THREE.AmbientLight(0xd8e2ee, 0.28);
        sim.scene.add(amb);

        const hemi = new THREE.HemisphereLight(0xf1f5f9, 0x26211c, 0.48);
        sim.scene.add(hemi);

        const sun = new THREE.DirectionalLight(0xfff3e0, 0.92);
        sun.position.set(45, 95, 55);
        sim.scene.add(sun);

        const rim = new THREE.DirectionalLight(0x93c5fd, 0.42);
        rim.position.set(-55, 38, -65);
        sim.scene.add(rim);

        // Elevated 3D mission path group + rooftop building/place landmark label group + 3D GNSS sine-wave rays
        sim.routeGroup = new THREE.Group();
        sim.scene.add(sim.routeGroup);
        sim.poiGroup = new THREE.Group();
        sim.scene.add(sim.poiGroup);
        sim.signalGroup = new THREE.Group();
        sim.signalGroup.visible = false;
        sim.scene.add(sim.signalGroup);
        initSignalRayPool();

        // Drone model
        const built = buildTacticalDroneModel();
        sim.droneRoot = built.root;
        sim.droneBodyGroup = built.body;
        sim.gimbalPitchGroup = built.camHead;
        sim.propellers = built.propellers;
        sim.rotorDiscs = built.rotorDiscs;
        sim.scene.add(sim.droneRoot);

        // Vertical orange altitude laser beam & compact 1:1 ground footprint ring beneath drone (depth-tested!)
        const beamGeo = new THREE.BufferGeometry().setFromPoints([
          new THREE.Vector3(0, 0, 0),
          new THREE.Vector3(0, -1, 0)
        ]);
        const beamMat = new THREE.LineBasicMaterial({
          color: 0xf16a36,
          transparent: true,
          opacity: 0.65,
          depthTest: true
        });
        sim.dropBeamLine = new THREE.Line(beamGeo, beamMat);
        sim.scene.add(sim.dropBeamLine);

        const ringGeo = new THREE.RingGeometry(0.68, 0.88, 28);
        const ringMat = new THREE.MeshBasicMaterial({
          color: 0xf16a36,
          transparent: true,
          opacity: 0.62,
          side: THREE.DoubleSide,
          depthTest: true,
          depthWrite: false
        });
        sim.groundRing = new THREE.Mesh(ringGeo, ringMat);
        sim.groundRing.rotation.x = -Math.PI / 2;
        sim.scene.add(sim.groundRing);

        sim.renderer = new THREE.WebGLRenderer({
          canvas: map.getCanvas(),
          context: gl,
          antialias: false
        });
        sim.renderer.autoClear = false;

        sim._projMat = new THREE.Matrix4();
        sim._modelMat = new THREE.Matrix4();
        sim._mvpMat = new THREE.Matrix4();

        rebuild3DRouteGeometry();
        sim.layerAttached = true;
      },

      render(gl, options) {
        if (!sim.renderer || !sim.scene || !sim.camera || !sim.is3DMode) return;
        if (!sim.mission || !sim.timeline || sim.timeline.length < 2) return;

        const map = sim.map;
        if (!map || !map.transform || typeof map.transform.getMatrixForModel !== "function") return;

        const mainMatrixArr =
          options && options.defaultProjectionData && options.defaultProjectionData.mainMatrix
            ? options.defaultProjectionData.mainMatrix
            : options;
        if (!mainMatrixArr || mainMatrixArr.length !== 16) return;

        const projMat = sim._projMat.fromArray(mainMatrixArr);
        const modelMat = sim._modelMat;
        const mvpMat = sim._mvpMat;
        const p = sim.pose;
        const zoom = map.getZoom();

        // Hide drone body once camera is inside the onboard EO/IR lens (FPV mode settled)
        const showDrone = !sim.fpvMode || sim.fpvTransitioning;
        if (sim.droneRoot) sim.droneRoot.visible = showDrone;
        if (sim.dropBeamLine) sim.dropBeamLine.visible = showDrone && p.altAgl > 1.0;
        if (sim.groundRing) sim.groundRing.visible = showDrone;

        // Spin 4 underslung propellers smoothly (with realistic pre-flight RPM spool-up during 3s init!)
        let spinSpeed = sim.status === "running" ? 0.58 : (sim.status === "stopped" ? 0.36 : 0.08);
        let discOp = sim.status === "idle" ? 0.12 : 0.78;
        if (sim.initPhase) {
          const spool = Math.max(0, Math.min(1, (sim.initElapsed - 0.6) / 2.2));
          const easeSpool = spool * spool;
          spinSpeed = 0.08 + 0.52 * easeSpool;
          discOp = 0.12 + 0.66 * easeSpool;
        }
        sim.rotorAngle += spinSpeed;
        for (let i = 0; i < sim.propellers.length; i++) {
          const prop = sim.propellers[i];
          prop.rotation.y = sim.rotorAngle * (prop.userData.dir || 1);
        }
        for (let i = 0; i < sim.rotorDiscs.length; i++) {
          sim.rotorDiscs[i].material.opacity = discOp;
        }

        // --- PASS 1: Render 3D Elevated Mission Route, Waypoint Labels & Rooftop Building/Place Labels ---
        const origin = sim.timeline[0];
        if (sim.routeGroup && (sim.routeGroup.children.length > 0 || (sim.poiGroup && sim.poiGroup.children.length > 0))) {
          const cosLat = Math.max(0.1, Math.cos(origin.lat * DEG));
          const routeModelArr = map.transform.getMatrixForModel([origin.lon, origin.lat], 0);
          modelMat.fromArray(routeModelArr);
          mvpMat.multiplyMatrices(projMat, modelMat);
          updateProximityLabels(map, origin, cosLat, p, mvpMat);
          updatePoiBillboards(map, origin, cosLat, p, mvpMat);
          sim.camera.projectionMatrix.copy(mvpMat);
          sim.droneRoot.visible = false;
          if (sim.dropBeamLine) sim.dropBeamLine.visible = false;
          if (sim.groundRing) sim.groundRing.visible = false;
          sim.routeGroup.visible = true;
          if (sim.groundRouteGroup) sim.groundRouteGroup.visible = window.__activeViewMode !== "attack";
          if (sim.poiGroup) sim.poiGroup.visible = true;
          if (sim.signalGroup) sim.signalGroup.visible = false;
          sim.renderer.resetState();
          sim.renderer.render(sim.scene, sim.camera);
        }

        // --- PASS 2: Render High-Detail 3D Drone, Live Altitude Drop-Beam & 3D GNSS Signal Sine Waves ---
        if ((showDrone || sim.signalRaysEnabled) && sim.droneRoot) {
          const droneModelArr = map.transform.getMatrixForModel([p.lon, p.lat], p.altAgl);
          modelMat.fromArray(droneModelArr);

          // TRUE 1:1 PHYSICAL DRONE SCALE (1.24 m wheelbase / 1.81 m prop tip-to-tip / 0.65 m tall)!
          const smartScale =
            zoom >= 16.0
              ? 1.0
              : Math.min(18.0, Math.pow(2, (16.0 - zoom) * 0.72));
          sim.droneRoot.scale.setScalar(smartScale);

          // Attitude: +Y=UP, -Z=North -> Yaw clockwise around +Y is -yawDeg; Pitch around +X; Roll around -Z
          sim.droneBodyGroup.rotation.order = "YXZ";
          sim.droneBodyGroup.rotation.y = -p.yaw * DEG;
          sim.droneBodyGroup.rotation.x = p.pitch * DEG;
          sim.droneBodyGroup.rotation.z = -p.roll * DEG;

          // Gimbal counter-stabilizes pitch/roll smoothly while keeping slight downward inspection tilt (-10 deg)
          if (sim.gimbalPitchGroup) {
            sim.gimbalPitchGroup.rotation.x = -p.pitch * DEG - 10 * DEG;
            sim.gimbalPitchGroup.rotation.z = p.roll * DEG;
          }

          // Update live drop-beam length directly to ground (y = -altAgl)
          if (sim.dropBeamLine) {
            const posAttr = sim.dropBeamLine.geometry.attributes.position;
            posAttr.setXYZ(0, 0, -0.45 * smartScale, 0);
            posAttr.setXYZ(1, 0, -p.altAgl, 0);
            posAttr.needsUpdate = true;
            sim.dropBeamLine.visible = showDrone && p.altAgl > 1.0;
          }
          if (sim.groundRing) {
            sim.groundRing.position.set(0, -p.altAgl + 0.12, 0);
            sim.groundRing.scale.setScalar(Math.max(1.0, smartScale));
            sim.groundRing.visible = showDrone;
          }

          mvpMat.multiplyMatrices(projMat, modelMat);
          updateSignalWaveRays(map, smartScale, mvpMat);

          sim.routeGroup.visible = false;
          if (sim.poiGroup) sim.poiGroup.visible = false;
          sim.droneRoot.visible = showDrone;
          sim.camera.projectionMatrix.copy(mvpMat);
          sim.renderer.resetState();
          sim.renderer.render(sim.scene, sim.camera);
        }

        // Throttled ~30 FPS self-repaint while hovering (stopped) or animating idle 3D sine waves (zoom>=7.8)
        // Active flight (status==="running") already repaints at 60 FPS via tickSim -> jumpTo!
        const needIdleAnim =
          !document.hidden &&
          (sim.status === "stopped" ||
            (sim.signalRaysEnabled && sim.gnssSolution && sim.status === "idle" && zoom >= 7.8));
        if (needIdleAnim && !sim.idleRepaintTimer) {
          sim.idleRepaintTimer = setTimeout(() => {
            sim.idleRepaintTimer = 0;
            if (sim.map && sim.is3DMode && !document.hidden) sim.map.triggerRepaint();
          }, 32);
        }
      },

      onRemove() {
        if (sim.idleRepaintTimer) {
          clearTimeout(sim.idleRepaintTimer);
          sim.idleRepaintTimer = 0;
        }
        disposeWaypointLabels();
        disposePoiLabels();
        sim.signalRayPool = [];
        sim.signalGroup = null;
        sim.layerAttached = false;
        sim.renderer = null;
        sim.scene = null;
        sim.camera = null;
        sim.droneRoot = null;
        sim.routeGroup = null;
        sim.poiGroup = null;
      }
    };
  }

  // =========================================================================
  // 6) CAMERA CONTROLLERS (CHASE PILOT FOLLOW POV & LIVE 3D DRONE FPV POV)
  //    Ground-clamped (elevation=0) analytical camera placement so MapLibre v5
  //    Globe + 3D buildings render with 100% stability and zero horizon errors!
  // =========================================================================
  function zoomForCameraDistance(latDeg, distMeters) {
    const map = sim.map;
    // Use cached canvas height (updated on resize) so we NEVER force synchronous browser reflow at 60 FPS!
    const h = sim.canvasHeight || window.innerHeight || 768;
    const fovRad =
      map && map.transform && Number.isFinite(map.transform.fovInRadians)
        ? map.transform.fovInRadians
        : 36.87 * DEG;
    const camToCenterPx = (0.5 * h) / Math.tan(fovRad * 0.5);
    const mpp = Math.max(0.03, distMeters / Math.max(200, camToCenterPx));
    const cosLat = Math.max(0.15, Math.cos(latDeg * DEG));
    return Math.log2((40075016.686 * cosLat) / (512 * mpp));
  }

  function isUserControllingCamera() {
    return sim.chaseDragActive || sim.fpvDragActive;
  }

  function updateMapFov(map, targetFov, dt) {
    if (!map || typeof map.setVerticalFieldOfView !== "function") return;
    if (Math.abs(targetFov - sim.fovCurrent) <= 0.01) return;
    const stepDt = Math.min(0.08, Math.max(0.012, dt || 0.016));
    const alpha = 1 - Math.exp(-7.5 * stepDt);
    if (Math.abs(targetFov - sim.fovCurrent) < 0.08) {
      sim.fovCurrent = targetFov;
    } else {
      sim.fovCurrent += (targetFov - sim.fovCurrent) * alpha;
    }
    try {
      map.setVerticalFieldOfView(sim.fovCurrent);
    } catch (_e) {}
  }

  const MAX_CHASE_ZOOM = 20.45;

  function minAchievableChaseDist(latDeg, altAgl, pitchDeg) {
    const map = sim.map;
    const h = sim.canvasHeight || window.innerHeight || 768;
    const fovRad =
      map && map.transform && Number.isFinite(map.transform.fovInRadians)
        ? map.transform.fovInRadians
        : 36.87 * DEG;
    const camToCenterPx = (0.5 * h) / Math.tan(fovRad * 0.5);
    const cosLat = Math.max(0.15, Math.cos(latDeg * DEG));
    // Minimum slant distance corresponding to MAX_CHASE_ZOOM (keeps GPU fragment fill-rate locked at 60 FPS!)
    const minMpp = (40075016.686 * cosLat) / (512 * Math.pow(2, MAX_CHASE_ZOOM));
    const minSlantM = camToCenterPx * minMpp;
    const groundRayM = Math.max(0.6, altAgl) / Math.cos(pitchDeg * DEG);
    return Math.max(2.0, minSlantM - groundRayM);
  }

  function computeDefaultChaseTarget(dt) {
    const p = sim.pose;
    const stepDt = Math.min(0.08, Math.max(0.012, dt || 0.016));
    if (sim.chaseYawSmooth === null) {
      sim.chaseYawSmooth = p.yaw;
    } else {
      const yawAlpha = 1 - Math.exp(-5.4 * stepDt);
      sim.chaseYawSmooth = lerpAngleDeg(sim.chaseYawSmooth, p.yaw, yawAlpha);
    }

    // EXACT DRONE-LOCKED PERSISTENT ORBIT CHASE GEOMETRY:
    // Left/right click drag orbits 360° & tilts around the MOVING 3D drone while keeping
    // [p.lon, p.lat, p.altAgl] 100% dead-center on screen — AND holds that exact angle after release!
    const pitchDeg = Math.max(24, Math.min(80, 68 + sim.chaseOrbitPitchOffset));
    const pitchRad = pitchDeg * DEG;
    const alt = Math.max(0.6, p.altAgl);
    const groundRayM = alt / Math.cos(pitchRad);
    const desiredSlantM = groundRayM + sim.chaseDistM;
    const targetZoom = Math.max(12.8, Math.min(MAX_CHASE_ZOOM, zoomForCameraDistance(p.lat, desiredSlantM)));
    const droneToGroundCenterM = alt * Math.tan(pitchRad);

    const effectiveBearing = ((sim.chaseYawSmooth + sim.chaseOrbitYawOffset) % 360 + 360) % 360;
    const yawRad = effectiveBearing * DEG;
    const centerPt = offsetLatLon(
      p.lat,
      p.lon,
      Math.cos(yawRad) * droneToGroundCenterM,
      Math.sin(yawRad) * droneToGroundCenterM
    );

    return {
      center: [centerPt.lon, centerPt.lat],
      zoom: targetZoom,
      bearing: effectiveBearing,
      pitch: pitchDeg,
      roll: 0
    };
  }

  function computeOnboardFpvTarget() {
    const p = sim.pose;
    // TRUE ONBOARD DRONE CAMERA (FPV POV):
    // Mounted directly at the drone's underslung EO/IR camera nose [p.lon, p.lat, altAgl - 0.22]
    // with wide-angle 60° vertical FOV looking straight out along the drone's heading,
    // coupled dynamically to the drone's actual pitch & roll attitude + live gimbal tilt!
    const eyeAlt = Math.max(3.5, p.altAgl - 0.22);
    const baseTiltDown = -sim.fpvGimbalTiltDeg; // default 8° downward horizon look
    const pitchCoupledDown = Math.max(5.5, Math.min(58, baseTiltDown - (p.pitch || 0) * 0.45));
    const pitchDeg = Math.max(32, Math.min(84.2, 90 - pitchCoupledDown));
    const pitchRad = pitchDeg * DEG;

    const viewYaw = ((p.yaw + sim.fpvYawOffsetDeg) % 360 + 360) % 360;
    const hdgRad = viewYaw * DEG;
    const lookAheadM = eyeAlt * Math.tan(pitchRad);
    const slantDistM = eyeAlt / Math.cos(pitchRad);
    const lookPt = offsetLatLon(p.lat, p.lon, Math.cos(hdgRad) * lookAheadM, Math.sin(hdgRad) * lookAheadM);
    const targetZoom = Math.max(13.0, Math.min(20.8, zoomForCameraDistance(p.lat, slantDistM)));
    const rollDeg = Math.max(-22, Math.min(22, (p.roll || 0) * 0.68));

    return {
      center: [lookPt.lon, lookPt.lat],
      zoom: targetZoom,
      bearing: viewYaw,
      pitch: pitchDeg,
      roll: rollDeg
    };
  }

  function applyCameraFollow(dt) {
    const map = sim.map;
    if (!map || !sim.is3DMode) return;

    const stepDt = Math.min(0.08, Math.max(0.012, dt || 0.016));

    // Snappy, zero-lag persistent wheel zoom distance (settles cleanly without micro-zoom stutter!)
    const distDiff = sim.chaseDistTargetM - sim.chaseDistM;
    if (Math.abs(distDiff) / Math.max(1.0, sim.chaseDistM) < 0.004) {
      sim.chaseDistM = sim.chaseDistTargetM;
    } else {
      const zoomAlpha = 1 - Math.exp(-18.0 * stepDt);
      sim.chaseDistM += distDiff * zoomAlpha;
    }

    // Smooth FOV transition: 36.87° (Chase) <-> 60.0° (Wide-Angle Onboard Drone Camera FPV)
    updateMapFov(map, sim.fpvMode ? 60.0 : 36.87, stepDt);

    if (sim.fpvMode) {
      const target = computeOnboardFpvTarget();

      // Smoothly fly INTO the drone's onboard camera lens when entering FPV!
      if (sim.fpvTransitioning) {
        const alpha = 1 - Math.exp(-7.2 * stepDt);
        const curC = map.getCenter();
        const curZ = map.getZoom();
        const curB = ((map.getBearing() % 360) + 360) % 360;
        const curP = map.getPitch();
        const curR = typeof map.getRoll === "function" ? map.getRoll() : 0;

        const nextLon = curC.lng + (target.center[0] - curC.lng) * alpha;
        const nextLat = curC.lat + (target.center[1] - curC.lat) * alpha;
        const nextZ = curZ + (target.zoom - curZ) * alpha;
        const nextB = lerpAngleDeg(curB, target.bearing, alpha);
        const nextP = curP + (target.pitch - curP) * alpha;
        const nextR = curR + (target.roll - curR) * alpha;

        map.jumpTo({
          center: [nextLon, nextLat],
          zoom: nextZ,
          bearing: nextB,
          pitch: nextP,
          roll: nextR
        });

        const dP = Math.abs(target.pitch - nextP);
        const dZ = Math.abs(target.zoom - nextZ);
        const dFov = Math.abs(60.0 - sim.fovCurrent);
        if (dP < 0.9 && dZ < 0.12 && dFov < 2.0) {
          sim.fpvTransitioning = false;
        }
        return;
      }

      map.jumpTo(target);
      return;
    }

    const target = computeDefaultChaseTarget(stepDt);

    // Smooth cinematic glide ONLY when entering from wide environment on Start or exiting FPV
    if (sim.returningToChase && !sim.chaseDragActive) {
      const rate = sim.introTransition ? 3.4 : 6.5;
      const alpha = 1 - Math.exp(-rate * stepDt);
      const curC = map.getCenter();
      const curZ = map.getZoom();
      const curB = ((map.getBearing() % 360) + 360) % 360;
      const curP = map.getPitch();
      const curR = typeof map.getRoll === "function" ? map.getRoll() : 0;

      const nextLon = curC.lng + (target.center[0] - curC.lng) * alpha;
      const nextLat = curC.lat + (target.center[1] - curC.lat) * alpha;
      const nextZ = curZ + (target.zoom - curZ) * alpha;
      const nextB = lerpAngleDeg(curB, target.bearing, alpha);
      const nextP = curP + (target.pitch - curP) * alpha;
      const nextR = curR * (1 - alpha);

      map.jumpTo({
        center: [nextLon, nextLat],
        zoom: nextZ,
        bearing: nextB,
        pitch: nextP,
        roll: Math.abs(nextR) < 0.05 ? 0 : nextR
      });

      const dLat = Math.abs(target.center[1] - nextLat);
      const dLon = Math.abs(target.center[0] - nextLon);
      const dZ = Math.abs(target.zoom - nextZ);
      const dP = Math.abs(target.pitch - nextP);
      const dB = Math.abs(((target.bearing - nextB + 540) % 360) - 180);
      if (dLat < 0.000004 && dLon < 0.000004 && dZ < 0.015 && dP < 0.25 && dB < 0.35 && Math.abs(36.87 - sim.fovCurrent) < 0.2) {
        sim.returningToChase = false;
        sim.introTransition = false;
      }
      return;
    }

    map.jumpTo(target);
  }

  function scheduleAuxCameraLoop() {
    if (sim.auxRafId || sim.status !== "stopped") return;
    sim.auxLastTs = 0;
    const stepAux = (ts) => {
      const needsZoom = Math.abs(sim.chaseDistTargetM - sim.chaseDistM) / Math.max(1.0, sim.chaseDistM) >= 0.004;
      const needsFov = Math.abs((sim.fpvMode ? 60.0 : 36.87) - sim.fovCurrent) > 0.1;
      const needsWork =
        sim.returningToChase ||
        sim.fpvTransitioning ||
        sim.chaseDragActive ||
        sim.fpvDragActive ||
        needsZoom ||
        needsFov;
      if (sim.status !== "stopped" || !needsWork) {
        sim.auxRafId = 0;
        return;
      }
      const dt = sim.auxLastTs ? Math.min(0.08, (ts - sim.auxLastTs) / 1000) : 0.016;
      sim.auxLastTs = ts;
      applyCameraFollow(dt);
      updateTelemetryReadouts(ts, false);
      sim.auxRafId = requestAnimationFrame(stepAux);
    };
    sim.auxRafId = requestAnimationFrame(stepAux);
  }

  function bindMapInteractionListeners(map) {
    if (!map || sim.mapInputBound) return;
    const canvas = typeof map.getCanvas === "function" ? map.getCanvas() : null;
    if (!canvas) return;
    sim.mapInputBound = true;
    const refreshCanvasMetrics = () => {
      const rc = canvas.getBoundingClientRect();
      sim.canvasRect = { left: rc.left, top: rc.top, width: rc.width, height: rc.height };
      sim.canvasWidth = rc.width || canvas.clientWidth || window.innerWidth || 1280;
      sim.canvasHeight = rc.height || canvas.clientHeight || window.innerHeight || 768;
    };
    refreshCanvasMetrics();
    window.addEventListener("resize", refreshCanvasMetrics, { passive: true });
    map.on("resize", refreshCanvasMetrics);

    let clickDownX = 0, clickDownY = 0, clickDownBtn = -1;
    let hoverRafId = 0, hoverLastX = 0, hoverLastY = 0;

    const onCanvasPointerMoveForWave = (e) => {
      if (!sim.is3DMode || !sim.signalRaysEnabled || sim.chaseDragActive || sim.fpvDragActive) {
        if (sim.hoveredGnssNorad) setHoveredGnssSatellite(null, 0, 0);
        return;
      }
      hoverLastX = e.clientX || 0;
      hoverLastY = e.clientY || 0;
      if (hoverRafId) return;
      hoverRafId = requestAnimationFrame(() => {
        hoverRafId = 0;
        if (!sim.is3DMode || !sim.signalRaysEnabled) return;
        const hitInfo = pickSignalRayAtScreen(hoverLastX, hoverLastY);
        setHoveredGnssSatellite(hitInfo, hoverLastX, hoverLastY);
      });
    };

    const onCanvasPointerLeaveForWave = () => {
      if (sim.hoveredGnssNorad) setHoveredGnssSatellite(null, 0, 0);
    };

    const onCanvasPointerDownForWave = (e) => {
      if (!sim.is3DMode || e.button !== 0) return;
      clickDownX = e.clientX || 0;
      clickDownY = e.clientY || 0;
      clickDownBtn = e.button;
    };

    const onCanvasPointerUpForWave = (e) => {
      if (!sim.is3DMode || !sim.signalRaysEnabled || clickDownBtn !== 0) return;
      clickDownBtn = -1;
      const dist = Math.hypot((e.clientX || 0) - clickDownX, (e.clientY || 0) - clickDownY);
      if (dist > 6) return;
      // Instant zero-miss click: if already hovering a label, lock straight onto it; else hit-test
      if (sim.hoveredGnssNorad) {
        selectGnssSatellite(sim.hoveredGnssNorad, true);
        return;
      }
      const hitInfo = pickSignalRayAtScreen(e.clientX, e.clientY);
      if (hitInfo && hitInfo.hit) {
        selectGnssSatellite(hitInfo.hit.noradId, true);
      } else if (sim.selectedGnssNorad) {
        selectGnssSatellite(null, true);
      }
    };

    canvas.addEventListener("pointermove", onCanvasPointerMoveForWave, { passive: true });
    canvas.addEventListener("pointerleave", onCanvasPointerLeaveForWave, { passive: true });
    canvas.addEventListener("pointerdown", onCanvasPointerDownForWave, true);
    canvas.addEventListener("pointerup", onCanvasPointerUpForWave, true);

    const onContextMenu = (e) => {
      if (sim.is3DMode && sim.status !== "idle") {
        e.preventDefault();
      }
    };

    const onPointerDown = (e) => {
      if (!sim.is3DMode || sim.status === "idle") return;
      // Capture BOTH left-click and right-click drag so camera NEVER detaches from the moving 3D Drone!
      e.preventDefault();
      e.stopPropagation();

      if (sim.fpvMode) {
        sim.fpvDragActive = true;
        sim.fpvDragLastX = e.clientX || 0;
        sim.fpvDragLastY = e.clientY || 0;
        return;
      }

      sim.chaseDragActive = true;
      sim.chaseDragLastX = e.clientX || 0;
      sim.chaseDragLastY = e.clientY || 0;
      sim.returningToChase = false;
      sim.introTransition = false;
      if (sim.status === "stopped") scheduleAuxCameraLoop();
    };

    const onPointerMove = (e) => {
      if (sim.fpvDragActive && sim.fpvMode) {
        const dx = (e.clientX || 0) - sim.fpvDragLastX;
        const dy = (e.clientY || 0) - sim.fpvDragLastY;
        sim.fpvDragLastX = e.clientX || 0;
        sim.fpvDragLastY = e.clientY || 0;
        sim.fpvYawOffsetDeg = Math.max(-70, Math.min(70, sim.fpvYawOffsetDeg + dx * 0.22));
        sim.fpvGimbalTiltDeg = Math.max(-48, Math.min(-4, sim.fpvGimbalTiltDeg - dy * 0.15));
        if (sim.status === "stopped") {
          applyCameraFollow(0.016);
          updateTelemetryReadouts(performance.now(), true);
        }
        return;
      }

      if (sim.chaseDragActive && !sim.fpvMode) {
        const dx = (e.clientX || 0) - sim.chaseDragLastX;
        const dy = (e.clientY || 0) - sim.chaseDragLastY;
        sim.chaseDragLastX = e.clientX || 0;
        sim.chaseDragLastY = e.clientY || 0;
        // Orbit smoothly 360° around the moving 3D drone while keeping drone DEAD-CENTER!
        sim.chaseOrbitYawOffset = (sim.chaseOrbitYawOffset + dx * 0.34) % 360;
        sim.chaseOrbitPitchOffset = Math.max(-44, Math.min(12, sim.chaseOrbitPitchOffset - dy * 0.22));
        if (sim.status === "stopped") {
          applyCameraFollow(0.016);
        }
      }
    };

    const onPointerUp = () => {
      // Keep exact camera orbit angle & FPV gimbal aim right where the user released mouse!
      sim.fpvDragActive = false;
      sim.chaseDragActive = false;
    };

    const onWheel = (e) => {
      if (!sim.is3DMode || sim.status === "idle") return;
      // Ignore wheel scrolls inside interactive UI popovers/docks so map viewport captures 100% reliably
      const tgt = e.target;
      if (tgt && typeof tgt.closest === "function" && tgt.closest("#dock-popover, #side-glass-dock, #sim-control-bar, #center-mode-pill, #gnss-rx-hud, #home-sidebar, #home-panel-wrap")) {
        return;
      }
      e.preventDefault();
      e.stopPropagation();

      // Normalize deltaY across pixel-mode, line-mode (Windows mice), and page-mode scrolling
      let dy = e.deltaY || 0;
      if (e.deltaMode === 1) dy *= 40;
      else if (e.deltaMode === 2) dy *= 300;
      if (Math.abs(dy) < 0.01) return;
      dy = Math.max(-240, Math.min(240, dy));

      if (sim.fpvMode) {
        // In FPV mode, mouse wheel tilts the onboard drone gimbal up/down (-4° horizon .. -48° inspect)
        const step = dy > 0 ? -3.5 : 3.5;
        sim.fpvGimbalTiltDeg = Math.max(-48, Math.min(-4, sim.fpvGimbalTiltDeg + step));
        updateTelemetryReadouts(performance.now(), true);
        if (sim.status === "stopped") {
          applyCameraFollow(0.016);
        }
        return;
      }

      // Immediately release any intro transition so wheel zoom responds on the very first notch!
      sim.returningToChase = false;
      sim.introTransition = false;

      // Zero dead-zone at low altitude: anchor from actual minimum achievable distance when zooming out
      const p = sim.pose;
      const pitchDeg = Math.max(24, Math.min(80, 68 + sim.chaseOrbitPitchOffset));
      const effMin = minAchievableChaseDist(p.lat, p.altAgl, pitchDeg);
      if (dy > 0 && sim.chaseDistTargetM < effMin) {
        sim.chaseDistTargetM = effMin;
        sim.chaseDistM = effMin;
      }

      // Snappy responsive sensitivity (~1.40x per wheel notch, range 2.0 m close-up .. 360 m wide view)
      const factor = Math.exp(dy * 0.0034);
      sim.chaseDistTargetM = Math.max(2.0, Math.min(360, sim.chaseDistTargetM * factor));
      if (sim.status === "stopped") scheduleAuxCameraLoop();
    };

    canvas.addEventListener("contextmenu", onContextMenu, { passive: false, capture: true });
    canvas.addEventListener("pointerdown", onPointerDown, { passive: false, capture: true });
    window.addEventListener("wheel", onWheel, { passive: false, capture: true });

    window.addEventListener("pointermove", onPointerMove, { passive: true });
    window.addEventListener("pointerup", onPointerUp, { passive: true });
    window.addEventListener("mouseup", onPointerUp, { passive: true });
    window.addEventListener("touchend", onPointerUp, { passive: true });
    window.addEventListener("pointercancel", onPointerUp, { passive: true });
    window.addEventListener("blur", onPointerUp, { passive: true });
  }

  // =========================================================================
  // 7) UI SYNCHRONIZATION (START / STOP / END BAR, CAMERA BUTTON, FPV HUD)
  // =========================================================================
  function syncUI() {
    const hasMission = !!(sim.mission && sim.timeline && sim.timeline.length >= 2);
    const isRunning = sim.status === "running";
    const isActiveSession = sim.status === "running" || sim.status === "stopped";

    // Bottom-center Start / Stop / End control bar (visible only in Home 3D when a mission exists)
    const bar = document.getElementById("sim-control-bar");
    if (bar) {
      bar.classList.toggle("visible", sim.is3DMode && hasMission);
    }

    const btnStart = document.getElementById("sim-btn-start");
    const btnStop = document.getElementById("sim-btn-stop");
    const btnEnd = document.getElementById("sim-btn-end");
    if (btnStart) {
      btnStart.disabled = isRunning || !hasMission;
      btnStart.classList.toggle("is-active", isRunning);
    }
    if (btnStop) {
      btnStop.disabled = !isRunning;
    }
    if (btnEnd) {
      btnEnd.disabled = !isActiveSession;
    }

    // Left Liquid Glass Dock 4th Button: Camera (slashed/locked when idle, unlocked when Start pressed!)
    const camBtn = document.getElementById("dock-btn-camera");
    if (camBtn) {
      camBtn.classList.toggle("locked", !isActiveSession);
      camBtn.classList.toggle("open", isActiveSession && sim.fpvMode);
      camBtn.setAttribute("aria-disabled", String(!isActiveSession));
      camBtn.setAttribute(
        "data-label",
        !isActiveSession ? "Camera (Start Mission First)" : sim.fpvMode ? "Exit Drone POV" : "Drone 3D Camera"
      );
    }

    // Tactical EO/IR FPV HUD overlay
    const fpvHud = document.getElementById("fpv-hud-overlay");
    if (fpvHud) {
      fpvHud.classList.toggle("visible", sim.is3DMode && isActiveSession && sim.fpvMode);
    }

    updateTelemetryReadouts(performance.now(), true);
  }

  function updateTelemetryReadouts(nowTs, force) {
    const p = sim.pose;

    // Keep GPU-accelerated Artificial Horizon smooth at full 60 FPS in FPV
    if (sim.fpvMode) {
      const fHoriz = document.getElementById("fpv-horizon-bar");
      if (fHoriz) {
        const horizRoll = -(p.roll || 0) * 0.68;
        const horizShiftY = Math.max(-42, Math.min(42, (p.pitch || 0) * 2.4 + (sim.fpvGimbalTiltDeg + 8) * 1.1));
        fHoriz.style.transform = `translate(-50%, -50%) translateY(${horizShiftY.toFixed(1)}px) rotate(${horizRoll.toFixed(1)}deg)`;
      }
    }

    // Throttle DOM text updates to ~15 Hz (65 ms) to eliminate 60 Hz DOM layout/recalc overhead!
    const tNow = nowTs || performance.now();
    if (!force && tNow - sim.lastDomUpdateTs < 65) return;
    sim.lastDomUpdateTs = tNow;

    const pct = sim.totalDuration > 0 ? Math.max(0, Math.min(100, (sim.elapsed / sim.totalDuration) * 100)) : 0;

    const progFill = document.getElementById("sim-prog-fill");
    if (progFill) progFill.style.width = `${pct.toFixed(2)}%`;

    const progThumb = document.getElementById("sim-prog-thumb");
    if (progThumb) progThumb.style.left = `${pct.toFixed(2)}%`;

    const elTime = document.getElementById("sim-stat-time");
    if (elTime && !elTime.classList.contains("editing")) {
      elTime.textContent = `${formatTime(sim.elapsed)} / ${formatTime(sim.totalDuration)}`;
    }

    const elSpd = document.getElementById("sim-stat-spd");
    if (elSpd) elSpd.textContent = `${p.speed.toFixed(1)} m/s`;

    const elAlt = document.getElementById("sim-stat-alt");
    if (elAlt) elAlt.textContent = `${p.altAgl.toFixed(0)} m AGL`;

    const elAsl = document.getElementById("sim-stat-asl");
    if (elAsl) elAsl.textContent = `${p.terrainAsl.toFixed(0)} m ASL`;

    const elSrc = document.getElementById("sim-stat-src");
    if (elSrc) {
      if (sim.initPhase) {
        const rem = Math.max(1, Math.ceil(3.0 - sim.initElapsed));
        elSrc.textContent = sim.initElapsed < 1.85 ? `INITIALIZING CAM · ${rem}s` : `ARMING MOTORS · ${rem}s`;
      } else {
        elSrc.textContent = sim.sourceLabel;
      }
    }

    // Update live FPV HUD text values
    if (sim.fpvMode) {
      const fHdg = document.getElementById("fpv-hdg");
      const fSpd = document.getElementById("fpv-spd");
      const fAgl = document.getElementById("fpv-agl");
      const fMsl = document.getElementById("fpv-msl");
      const fTerr = document.getElementById("fpv-terr");
      const fAtt = document.getElementById("fpv-att");
      const fCoord = document.getElementById("fpv-coord");
      const fLbl = document.getElementById("fpv-cam-label");
      const viewHdg = ((p.yaw + sim.fpvYawOffsetDeg) % 360 + 360) % 360;
      if (fHdg) fHdg.textContent = `${String(Math.round(viewHdg) % 360).padStart(3, "0")}°`;
      if (fSpd) fSpd.textContent = `${p.speed.toFixed(1)} m/s`;
      if (fAgl) fAgl.textContent = `${p.altAgl.toFixed(1)} m`;
      if (fMsl) fMsl.textContent = `${p.altMsl.toFixed(1)} m`;
      if (fTerr) fTerr.textContent = `${p.terrainAsl.toFixed(1)} m`;
      if (fAtt) fAtt.textContent = `R ${p.roll.toFixed(1)}° · P ${p.pitch.toFixed(1)}°`;
      if (fCoord) fCoord.textContent = `${p.lat.toFixed(6)}, ${p.lon.toFixed(6)}`;
      if (fLbl) {
        fLbl.textContent = `ONBOARD DRONE CAM · FOV ${Math.round(sim.fovCurrent)}° · TILT ${Math.round(sim.fpvGimbalTiltDeg)}°`;
      }
    }
  }

  // =========================================================================
  // 8) ANIMATION LOOP & PUBLIC SIMULATION COMMANDS (START / STOP / END / FPV)
  // =========================================================================
  const INIT_CAM_GLIDE_SEC = 1.85;
  const INIT_TOTAL_SEC = 3.0;

  function easeInOutCubic(x) {
    return x < 0.5 ? 4 * x * x * x : 1 - Math.pow(-2 * x + 2, 3) / 2;
  }

  function stepInitSequence(dt, ts) {
    sim.initElapsed += dt;
    const map = sim.map;

    // Phase 1a (0.0s .. 1.85s): Smoothly glide camera from environment overview to grounded Drone POV
    if (sim.initElapsed < INIT_CAM_GLIDE_SEC && map && sim.initStartCam && !sim.chaseDragActive && !sim.fpvMode) {
      const target = computeDefaultChaseTarget(dt);
      const u = easeInOutCubic(Math.min(1, sim.initElapsed / INIT_CAM_GLIDE_SEC));
      const s = sim.initStartCam;
      const nextLon = s.lon + (target.center[0] - s.lon) * u;
      const nextLat = s.lat + (target.center[1] - s.lat) * u;
      const nextZ = s.zoom + (target.zoom - s.zoom) * u;
      const nextB = lerpAngleDeg(s.bearing, target.bearing, u);
      const nextP = s.pitch + (target.pitch - s.pitch) * u;
      const nextR = s.roll * (1 - u);
      map.jumpTo({
        center: [nextLon, nextLat],
        zoom: nextZ,
        bearing: nextB,
        pitch: nextP,
        roll: Math.abs(nextR) < 0.05 ? 0 : nextR
      });
    } else {
      // Phase 1b (1.85s .. 3.0s): Camera settled behind grounded drone — 3D tiles & buildings warm up in VRAM
      // while 4 motors spool up smoothly to takeoff RPM!
      sim.returningToChase = false;
      sim.introTransition = false;
      if (!sim.initCamArrived || sim.chaseDragActive || sim.fpvMode) {
        sim.initCamArrived = true;
        applyCameraFollow(dt);
      } else if (map) {
        // Hold camera perfectly still while rotors spool up (zero extra tile/label churn!)
        map.triggerRepaint();
      }
    }

    updateTelemetryReadouts(ts, false);

    if (sim.initElapsed >= INIT_TOTAL_SEC) {
      sim.initPhase = false;
      sim.initElapsed = 0;
      sim.initStartCam = null;
      sim.returningToChase = false;
      sim.introTransition = false;
      updateTelemetryReadouts(ts, true);
    }
  }

  function tickSim(ts) {
    if (sim.status !== "running") {
      sim.rafId = 0;
      window.__drone3dActiveFlight = false;
      return;
    }
    if (!sim.lastFrameTs) sim.lastFrameTs = ts;
    const dt = Math.min(0.08, (ts - sim.lastFrameTs) / 1000);
    sim.lastFrameTs = ts;

    // 3-second pre-flight initialization: move camera to drone first + spool up motors before liftoff!
    if (sim.initPhase) {
      stepInitSequence(dt, ts);
      sim.rafId = requestAnimationFrame(tickSim);
      return;
    }

    sim.elapsed += dt * sim.timeScale;
    if (sim.elapsed >= sim.totalDuration) {
      sim.elapsed = sim.totalDuration;
      const finalPose = samplePoseAt(sim.elapsed);
      if (finalPose) sim.pose = finalPose;
      applyCameraFollow(dt);
      updateTelemetryReadouts(ts, true);
      // Mission reached End -> transition gracefully to stopped/finished state
      sim.status = "stopped";
      window.__drone3dActiveFlight = false;
      sim.rafId = 0;
      syncUI();
      if (sim.map) sim.map.triggerRepaint();
      return;
    }

    const nextPose = samplePoseAt(sim.elapsed);
    if (nextPose) sim.pose = nextPose;
    applyCameraFollow(dt);
    syncMapLabelProximity(false);
    updateTelemetryReadouts(ts, false);
    emitDronePose(false, ts);

    // During active flight, jumpTo() bypasses MapLibre moveend — refresh 3D trees every ~1.5s when zoomed >= 13.5
    if (
      sim.map &&
      sim.is3DMode &&
      typeof window.__refreshRealTrees === "function" &&
      ts - (sim.lastTreeRefreshTs || 0) > 1500
    ) {
      sim.lastTreeRefreshTs = ts;
      if (sim.map.getZoom() >= 13.5) {
        window.__refreshRealTrees(0);
      }
    }

    sim.rafId = requestAnimationFrame(tickSim);
  }

  let _lastPoseEmitTs = 0;
  function emitDronePose(force = false, nowTs = performance.now()) {
    if (!force && nowTs - _lastPoseEmitTs < 180) return;
    const p = sim.pose;
    if (!p || !Number.isFinite(p.lat) || !Number.isFinite(p.lon)) return;
    _lastPoseEmitTs = nowTs;
    window.dispatchEvent(
      new CustomEvent("studio:drone-pose", {
        detail: {
          elapsed: sim.elapsed || 0,
          status: sim.status || "idle",
          lat: p.lat,
          lon: p.lon,
          altAgl: Number.isFinite(p.altAgl) ? p.altAgl : 50.0,
          altMsl: Number.isFinite(p.altMsl) ? p.altMsl : 50.0,
          speed: p.speed || 0,
          roll: p.roll || 0,
          pitch: p.pitch || 0,
          yaw: p.yaw || 0,
        },
      })
    );
  }

  function syncCameraLimits(map) {
    if (!map || !sim.is3DMode) return;
    const isFlight = sim.status !== "idle";
    if (typeof map.setMaxPitch === "function") map.setMaxPitch(isFlight ? 84.5 : 72);
    if (typeof map.setMaxZoom === "function") map.setMaxZoom(isFlight ? 21.2 : 19.8);
  }

  function startSimulation() {
    if (!sim.mission || !sim.timeline || sim.timeline.length < 2) return;
    const wasIdle = sim.status === "idle";
    const restarting = sim.elapsed >= sim.totalDuration - 0.05;
    if (restarting) {
      sim.elapsed = 0;
      window.dispatchEvent(new CustomEvent("studio:ekf-reset"));
    }
    sim.status = "running";
    window.__drone3dActiveFlight = true;
    sim.lastFrameTs = 0;
    sim.chaseDragActive = false;
    sim.fpvDragActive = false;
    syncCameraLimits(sim.map);
    if (sim.auxRafId) {
      cancelAnimationFrame(sim.auxRafId);
      sim.auxRafId = 0;
    }
    const pose = samplePoseAt(sim.elapsed);
    if (pose) {
      sim.pose = pose;
      if (wasIdle || restarting) sim.chaseYawSmooth = pose.yaw;
    }
    if (wasIdle || restarting) {
      // Fresh launch: 3-second initialization (smooth camera approach -> tile warmup + motor spool-up -> takeoff!)
      sim.chaseDistM = 6.8;
      sim.chaseDistTargetM = 6.8;
      sim.chaseOrbitYawOffset = 0;
      sim.chaseOrbitPitchOffset = 0;
      sim.fpvGimbalTiltDeg = -8;
      sim.fpvYawOffsetDeg = 0;
      sim.returningToChase = false;
      sim.introTransition = false;
      sim.initPhase = true;
      sim.initElapsed = 0;
      sim.initCamArrived = false;
      if (sim.map) {
        const c = sim.map.getCenter();
        sim.initStartCam = {
          lon: c.lng,
          lat: c.lat,
          zoom: sim.map.getZoom(),
          bearing: ((sim.map.getBearing() % 360) + 360) % 360,
          pitch: sim.map.getPitch(),
          roll: typeof sim.map.getRoll === "function" ? sim.map.getRoll() : 0
        };
      }
    }
    syncUI();
    syncMapLabelProximity(false);
    updateTelemetryReadouts(performance.now(), true);
    emitDronePose(true);
    // Pre-fetch 3D trees around launch/mission area immediately on Start
    if (typeof window.__refreshRealTrees === "function") {
      window.__refreshRealTrees(0);
    }
    if (!sim.rafId) {
      sim.rafId = requestAnimationFrame(tickSim);
    }
  }

  function stopSimulation() {
    if (sim.status !== "running") return;
    sim.status = "stopped";
    sim.initPhase = false;
    sim.initStartCam = null;
    window.__drone3dActiveFlight = false;
    if (sim.rafId) {
      cancelAnimationFrame(sim.rafId);
      sim.rafId = 0;
    }
    syncUI();
    updateTelemetryReadouts(performance.now(), true);
    emitDronePose(true);
    if (sim.map) sim.map.triggerRepaint();
  }

  function endSimulation() {
    sim.status = "idle";
    sim.initPhase = false;
    sim.initElapsed = 0;
    sim.initStartCam = null;
    window.__drone3dActiveFlight = false;
    sim.fpvMode = false;
    sim.fpvTransitioning = false;
    sim.fpvDragActive = false;
    sim.fpvYawOffsetDeg = 0;
    sim.fpvGimbalTiltDeg = -8;
    sim.elapsed = 0;
    syncCameraLimits(sim.map);
    window.dispatchEvent(new CustomEvent("studio:ekf-reset"));
    sim.chaseYawSmooth = null;
    sim.chaseDistM = 6.8;
    sim.chaseDistTargetM = 6.8;
    sim.chaseOrbitYawOffset = 0;
    sim.chaseOrbitPitchOffset = 0;
    sim.chaseDragActive = false;
    sim.returningToChase = false;
    sim.introTransition = false;
    if (sim.rafId) {
      cancelAnimationFrame(sim.rafId);
      sim.rafId = 0;
    }
    if (sim.auxRafId) {
      cancelAnimationFrame(sim.auxRafId);
      sim.auxRafId = 0;
    }
    const startPose = samplePoseAt(0);
    if (startPose) sim.pose = startPose;
    syncMapLabelProximity(true);
    syncUI();
    updateTelemetryReadouts(performance.now(), true);
    emitDronePose(true);
    if (sim.map) {
      // Restore neutral standard FOV (36.87°) & roll = 0 cleanly
      sim.fovCurrent = 36.87;
      try {
        if (typeof sim.map.setVerticalFieldOfView === "function") sim.map.setVerticalFieldOfView(36.87);
        sim.map.jumpTo({ roll: 0 });
      } catch (_e) {}
      if (window.__missionPlanner && typeof window.__missionPlanner.flyToMission3D === "function") {
        window.__missionPlanner.flyToMission3D(sim.map);
      }
      sim.map.triggerRepaint();
    }
  }

  function toggleFpvCamera() {
    if (sim.status === "idle") return;
    sim.fpvMode = !sim.fpvMode;
    sim.chaseDragActive = false;
    sim.fpvDragActive = false;
    sim.chaseOrbitYawOffset = 0;
    sim.chaseOrbitPitchOffset = 0;
    sim.fpvYawOffsetDeg = 0;
    if (sim.fpvMode) {
      // Smoothly fly INTO the drone's onboard camera lens & widen FOV to 60°!
      sim.fpvTransitioning = true;
      sim.returningToChase = false;
      sim.introTransition = false;
    } else {
      // Smoothly glide OUT of the onboard camera lens back behind the 1:1 drone (preserving user's zoom!)
      sim.fpvTransitioning = false;
      sim.returningToChase = true;
      sim.introTransition = false;
    }
    syncUI();
    updateTelemetryReadouts(performance.now(), true);
    if (sim.status === "stopped") {
      scheduleAuxCameraLoop();
    }
    if (sim.map) sim.map.triggerRepaint();
  }

  function seekTo(targetSec, opts = {}) {
    if (!sim.mission || !sim.timeline || sim.timeline.length < 2 || sim.totalDuration <= 0) return false;
    const clamped = Math.max(0, Math.min(sim.totalDuration, Number(targetSec) || 0));

    // Cancel any 3-second pre-flight intro so seeking jumps straight to the requested timestamp!
    sim.initPhase = false;
    sim.initElapsed = 0;
    sim.initStartCam = null;
    sim.returningToChase = false;
    sim.introTransition = false;

    const wasIdle = sim.status === "idle";
    if (wasIdle) {
      sim.status = "stopped";
      if (sim.map && typeof sim.map.setMaxPitch === "function") {
        sim.map.setMaxPitch(84.5);
      }
    }

    const prevElapsed = sim.elapsed;
    sim.elapsed = clamped;
    if (clamped < prevElapsed - 0.5 && !opts.scrubbing) {
      window.dispatchEvent(new CustomEvent("studio:ekf-reset"));
    }
    sim.lastFrameTs = 0;
    const pose = samplePoseAt(sim.elapsed);
    if (pose) {
      sim.pose = pose;
      sim.chaseYawSmooth = pose.yaw;
    }
    emitDronePose(true);

    if (sim.status === "running" && sim.elapsed >= sim.totalDuration - 0.01) {
      sim.status = "stopped";
      window.__drone3dActiveFlight = false;
      if (sim.rafId) {
        cancelAnimationFrame(sim.rafId);
        sim.rafId = 0;
      }
    }

    applyCameraFollow(0.016);
    if (!opts.scrubbing) {
      syncMapLabelProximity(false);
      evaluateGnssConstellationEpoch(true);
    }
    syncUI();
    updateTelemetryReadouts(performance.now(), true);
    emitDronePose(true);
    if (sim.map) sim.map.triggerRepaint();
    return true;
  }

  function parseUserTimeToSec(raw) {
    const str = String(raw || "").trim();
    if (!str) return null;
    if (str.includes(":")) {
      const parts = str.split(":").map((p) => Number(p.trim()));
      if (parts.some((n) => !Number.isFinite(n) || n < 0)) return null;
      if (parts.length === 2) return parts[0] * 60 + parts[1];
      if (parts.length === 3) return parts[0] * 3600 + parts[1] * 60 + parts[2];
      return null;
    }
    const sec = Number(str.replace(/[^0-9.]/g, ""));
    return Number.isFinite(sec) && sec >= 0 ? sec : null;
  }

  function bindControls() {
    const btnStart = document.getElementById("sim-btn-start");
    const btnStop = document.getElementById("sim-btn-stop");
    const btnEnd = document.getElementById("sim-btn-end");
    const camBtn = document.getElementById("dock-btn-camera");
    const btnSpeed = document.getElementById("sim-btn-speed");
    const btnExitFpv = document.getElementById("fpv-exit-btn");
    const progTrack = document.getElementById("sim-prog-track");
    const progTip = document.getElementById("sim-prog-tip");
    const timeEl = document.getElementById("sim-stat-time");

    if (btnStart) btnStart.addEventListener("click", startSimulation);
    if (btnStop) btnStop.addEventListener("click", stopSimulation);
    if (btnEnd) btnEnd.addEventListener("click", endSimulation);
    if (camBtn) {
      camBtn.addEventListener("click", (e) => {
        e.stopPropagation();
        toggleFpvCamera();
      });
    }
    if (btnExitFpv) {
      btnExitFpv.addEventListener("click", () => {
        if (sim.fpvMode) toggleFpvCamera();
      });
    }
    if (btnSpeed) {
      const scales = [1, 2, 5];
      btnSpeed.addEventListener("click", () => {
        const nextIdx = (scales.indexOf(sim.timeScale) + 1) % scales.length;
        sim.timeScale = scales[nextIdx];
        btnSpeed.textContent = `${sim.timeScale}x`;
      });
    }

    // Interactive scrubbable timeline slider (click or drag to any second / minute!)
    if (progTrack) {
      let scrubbing = false;
      const calcRatioAndSec = (clientX) => {
        const rect = progTrack.getBoundingClientRect();
        const w = Math.max(1, rect.width);
        const ratio = Math.max(0, Math.min(1, (clientX - rect.left) / w));
        return { ratio, sec: ratio * (sim.totalDuration || 0) };
      };
      const showTip = (ratio, sec) => {
        if (!progTip) return;
        progTip.textContent = formatTime(sec);
        progTip.style.left = `${(ratio * 100).toFixed(2)}%`;
        progTip.classList.add("visible");
      };
      const hideTip = () => {
        if (progTip) progTip.classList.remove("visible");
      };

      progTrack.addEventListener("pointermove", (e) => {
        if (sim.totalDuration <= 0) return;
        const { ratio, sec } = calcRatioAndSec(e.clientX);
        showTip(ratio, sec);
        if (scrubbing) {
          seekTo(sec, { scrubbing: true });
        }
      });

      progTrack.addEventListener("pointerleave", () => {
        if (!scrubbing) hideTip();
      });

      progTrack.addEventListener("pointerdown", (e) => {
        if (e.button !== 0 || sim.totalDuration <= 0) return;
        e.preventDefault();
        e.stopPropagation();
        scrubbing = true;
        progTrack.classList.add("scrubbing");
        if (typeof progTrack.setPointerCapture === "function") {
          try { progTrack.setPointerCapture(e.pointerId); } catch (_e) {}
        }
        const { ratio, sec } = calcRatioAndSec(e.clientX);
        showTip(ratio, sec);
        seekTo(sec, { scrubbing: true });
      });

      const finishScrub = (e) => {
        if (!scrubbing) return;
        scrubbing = false;
        progTrack.classList.remove("scrubbing");
        hideTip();
        const { sec } = calcRatioAndSec(e.clientX);
        seekTo(sec, { scrubbing: false });
      };

      progTrack.addEventListener("pointerup", finishScrub);
      progTrack.addEventListener("pointercancel", finishScrub);
    }

    // Click "00:00 / 02:14" readout to type an exact MM:SS or seconds timestamp directly!
    if (timeEl) {
      timeEl.addEventListener("click", (e) => {
        if (sim.totalDuration <= 0 || timeEl.classList.contains("editing")) return;
        e.stopPropagation();
        timeEl.classList.add("editing");
        const curStr = formatTime(sim.elapsed);
        const inp = document.createElement("input");
        inp.type = "text";
        inp.className = "sim-time-jump-inp";
        inp.value = curStr;
        inp.placeholder = "MM:SS";
        inp.title = "Enter MM:SS or seconds, then press Enter";
        timeEl.textContent = "";
        timeEl.appendChild(inp);
        inp.focus();
        inp.select();

        let done = false;
        const closeEdit = (commit) => {
          if (done) return;
          done = true;
          const val = inp.value;
          timeEl.classList.remove("editing");
          if (commit) {
            const parsed = parseUserTimeToSec(val);
            if (parsed !== null) seekTo(parsed, { scrubbing: false });
          }
          updateTelemetryReadouts(performance.now(), true);
        };
        inp.addEventListener("keydown", (ke) => {
          if (ke.key === "Enter") {
            ke.preventDefault();
            closeEdit(true);
          } else if (ke.key === "Escape") {
            ke.preventDefault();
            closeEdit(false);
          }
        });
        inp.addEventListener("blur", () => closeEdit(true));
      });
    }
  }

  async function setMission(missionData) {
    if (!missionData || !Array.isArray(missionData.waypoints) || missionData.waypoints.length === 0) {
      sim.mission = null;
      sim.timeline = [];
      sim.totalDuration = 0;
      sim.status = "idle";
      sim.fpvMode = false;
      if (sim.rafId) {
        cancelAnimationFrame(sim.rafId);
        sim.rafId = 0;
      }
      rebuild3DRouteGeometry();
      syncUI();
      if (sim.map) sim.map.triggerRepaint();
      return;
    }

    // Stop any prior run before switching mission
    if (sim.rafId) {
      cancelAnimationFrame(sim.rafId);
      sim.rafId = 0;
    }
    sim.status = "idle";
    sim.fpvMode = false;
    sim.elapsed = 0;
    syncCameraLimits(sim.map);
    window.dispatchEvent(new CustomEvent("studio:ekf-reset"));
    sim.chaseYawSmooth = null;
    sim.mission = missionData;

    // Compile immediately with cached/default terrain so UI is instant, then enrich with live DEM ASL
    sim.timeline = compileTimeline(missionData, []);
    sim.totalDuration = sim.timeline.length ? sim.timeline[sim.timeline.length - 1].t : 0;
    const p0 = samplePoseAt(0);
    if (p0) sim.pose = p0;
    rebuild3DRouteGeometry();
    syncUI();
    if (sim.map) sim.map.triggerRepaint();

    // Enrich asynchronously with exact AWS Terrarium DEM terrain elevations
    const demElevs = await fetchMissionTerrainElevations(missionData);
    if (sim.mission === missionData && demElevs.length > 0) {
      sim.terrainAslPts = demElevs;
      sim.timeline = compileTimeline(missionData, demElevs);
      sim.totalDuration = sim.timeline.length ? sim.timeline[sim.timeline.length - 1].t : 0;
      const pNow = samplePoseAt(sim.elapsed);
      if (pNow) sim.pose = pNow;
      rebuild3DRouteGeometry();
      syncUI();
      if (sim.map) sim.map.triggerRepaint();
    }
  }

  function attachLayerIfNeeded(map) {
    if (!map || !sim.is3DMode || typeof THREE === "undefined") return;
    if (map.getLayer(CUSTOM_LAYER_ID)) return;
    try {
      map.addLayer(createCustomLayer());
    } catch (err) {
      console.error("Failed to attach 3D Drone layer:", err);
    }
  }

  window.__drone3d = {
    init(map) {
      sim.map = map;
      loadOfmSpriteSheet();
      bindControls();
      bindMapInteractionListeners(map);
      syncUI();
      if (!sim.gnssPollTimer) {
        sim.gnssPollTimer = setInterval(() => {
          if (sim.is3DMode) evaluateGnssConstellationEpoch(false);
        }, 650);
      }
    },

    onStyleLoaded(map, isMissionMode) {
      sim.map = map;
      bindMapInteractionListeners(map);
      sim.is3DMode = !isMissionMode;
      if (isMissionMode) {
        if (sim.status === "running") stopSimulation();
        window.__drone3dActiveFlight = false;
        sim.fpvMode = false;
        sim.proxBaseFilters.clear();
        sim.proxActive = false;
      } else {
        syncCameraLimits(map);
        captureMapLabelBaseFilters(map);
        attachLayerIfNeeded(map);
        if (sim.status !== "idle") syncMapLabelProximity(false);
      }
      syncUI();
    },

    setMode(mode) {
      sim.is3DMode = mode !== "mission";
      if (!sim.is3DMode) {
        if (sim.status === "running") stopSimulation();
        sim.fpvMode = false;
      }
      syncUI();
    },

    setMission,
    start: startSimulation,
    stop: stopSimulation,
    end: endSimulation,
    seekTo,
    toggleFpv: toggleFpvCamera,

    refreshPois() {
      sim.googlePoiCache.clear();
      sim.googlePoiLastCell = "";
      sim.proxLastLat = null;
      sim.proxLastLon = null;
      if (sim.map && (sim.status === "running" || sim.status === "stopped")) {
        rebuildNearbyPoiLabels(sim.map);
        sim.map.triggerRepaint();
      }
    },

    setSignalRaysEnabled(enabled) {
      sim.signalRaysEnabled = !!enabled;
      if (!sim.signalRaysEnabled) selectGnssSatellite(null, false);
      if (sim.signalRaysEnabled) evaluateGnssConstellationEpoch(true);
      syncGlobeDroneSignalLinks();
      if (sim.map) sim.map.triggerRepaint();
    },

    setSignalOpacity(alpha) {
      const v = Number(alpha);
      if (Number.isFinite(v)) {
        sim.signalOpacity = Math.max(0, Math.min(1, v));
        syncGlobeDroneSignalLinks();
        if (sim.map) sim.map.triggerRepaint();
      }
    },

    setElevationMaskDeg(deg) {
      const v = Number(deg);
      if (Number.isFinite(v) && v >= 0 && v <= 45) {
        sim.gnssElevationMaskDeg = v;
        evaluateGnssConstellationEpoch(true);
      }
    },

    setMaxChannels(maxCh) {
      const v = Math.max(0, Math.min(64, parseInt(maxCh, 10) || 0));
      sim.gnssMaxChannels = v;
      evaluateGnssConstellationEpoch(true);
    },

    selectSatellite(noradId) {
      selectGnssSatellite(noradId, true);
    },

    clickSignalWaveAt(clientX, clientY) {
      const res = pickSignalRayAtScreen(clientX, clientY);
      if (res && res.hit) {
        selectGnssSatellite(res.hit.noradId, true);
        return res.hit.ch;
      }
      return null;
    },

    getDebugScreenRays() {
      return sim.signalScreenRays.map((r) => ({
        noradId: r.noradId,
        name: r.ch ? r.ch.name : "",
        lblPt: r.lblPt || null
      }));
    },

    triggerGnssEval() {
      evaluateGnssConstellationEpoch(true);
    },

    getGnssSolution() {
      return sim.gnssSolution;
    },

    getTimelineSnapshot() {
      const tl = sim.timeline || [];
      const maxPts = 400;
      const poses = [];
      if (tl.length > 0) {
        if (tl.length <= maxPts) {
          for (let i = 0; i < tl.length; i++) {
            const s = tl[i];
            poses.push({
              t: Number(s.t) || 0,
              lat: Number(s.lat) || 0,
              lon: Number(s.lon) || 0,
              altMsl: Number.isFinite(s.altMsl) ? s.altMsl : (Number(s.altAgl) || 0),
              roll: Number(s.roll) || 0,
              pitch: Number(s.pitch) || 0,
              yaw: Number(s.yaw) || 0
            });
          }
        } else {
          const step = (tl.length - 1) / (maxPts - 1);
          for (let i = 0; i < maxPts; i++) {
            const idx = i === maxPts - 1 ? tl.length - 1 : Math.round(i * step);
            const s = tl[idx];
            poses.push({
              t: Number(s.t) || 0,
              lat: Number(s.lat) || 0,
              lon: Number(s.lon) || 0,
              altMsl: Number.isFinite(s.altMsl) ? s.altMsl : (Number(s.altAgl) || 0),
              roll: Number(s.roll) || 0,
              pitch: Number(s.pitch) || 0,
              yaw: Number(s.yaw) || 0
            });
          }
        }
      }
      return {
        poses,
        totalDuration: sim.totalDuration || 0,
        elapsed: sim.elapsed || 0,
        status: sim.status,
        sourceLabel: sim.sourceLabel || "Active Mission"
      };
    },

    getState() {
      return {
        status: sim.status,
        fpvMode: sim.fpvMode,
        elapsed: sim.elapsed,
        totalDuration: sim.totalDuration,
        sourceLabel: sim.sourceLabel,
        poiCount: sim.poiLabels.length,
        poiIconOnlyCount: sim.poiLabels.filter((it) => !it.text).length,
        ofmSpriteReady: Boolean(sim.ofmSprite && sim.ofmSprite.ready),
        signalRaysEnabled: sim.signalRaysEnabled,
        gnssElevationMaskDeg: sim.gnssElevationMaskDeg,
        gnssSolution: sim.gnssSolution
          ? {
              fixType: sim.gnssSolution.fixType,
              locked: sim.gnssSolution.locked,
              visible: sim.gnssSolution.visible,
              obstructed: sim.gnssSolution.obstructed,
              hdop: sim.gnssSolution.hdop,
              vdop: sim.gnssSolution.vdop,
              pdop: sim.gnssSolution.pdop,
              gdop: sim.gnssSolution.gdop,
              ephTotal: sim.gnssSolution.ephTotal,
              engine: sim.gnssSolution.engine,
              channelCount: sim.gnssSolution.channels ? sim.gnssSolution.channels.length : 0
            }
          : null,
        pose: Object.assign({}, sim.pose),
        timelineLength: sim.timeline.length,
        hasLayer: !!(sim.map && sim.map.getLayer(CUSTOM_LAYER_ID)),
        initPhase: sim.initPhase,
        initElapsed: Number(sim.initElapsed.toFixed(2)),
        userControlling: isUserControllingCamera(),
        returningToChase: sim.returningToChase,
        chaseDistM: Number(sim.chaseDistM.toFixed(2)),
        chaseDistTargetM: Number(sim.chaseDistTargetM.toFixed(2)),
        orbitYaw: Number(sim.chaseOrbitYawOffset.toFixed(1)),
        orbitPitch: Number(sim.chaseOrbitPitchOffset.toFixed(1)),
        fovCurrent: Number(sim.fovCurrent.toFixed(1)),
        fpvGimbalTiltDeg: sim.fpvGimbalTiltDeg,
        labels: sim.waypointLabels.map((l) => ({
          text: l.text,
          visible: !!(l.mesh && l.mesh.visible)
        })),
        poiLabels: sim.poiLabels.map((l) => ({
          text: l.text,
          roofY: Number(l.y.toFixed(1)),
          visible: !!(l.mesh && l.mesh.visible)
        }))
      };
    },

    captureWebGLFrame() {
      return new Promise((resolve) => {
        if (!sim.map) return resolve(null);
        sim.map.once("render", () => {
          try {
            resolve(sim.map.getCanvas().toDataURL("image/png"));
          } catch (err) {
            resolve("ERR:" + err.message);
          }
        });
        sim.map.triggerRepaint();
      });
    }
  };
})();
