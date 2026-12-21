/**
 * 3D Directional Jammer + Semi-Transparent Altitude Ruler + RF Beam Cone
 * Custom Three.js layer for MapLibre GL JS v5.3.1 (globe/mercator).
 */
(function () {
  "use strict";

  const LAYER_ID = "attack-jammer-3d-layer";
  const DEG = Math.PI / 180;
  const EARTH_R = 6378137.0;

  const state = {
    map: null,
    attached: false,
    visible: false,
    renderer: null,
    scene: null,
    camera: null,
    rootGroup: null,
    headGroup: null,
    modelMount: null,
    beamGroup: null,
    rulerMesh: null,
    rulerBuiltHeight: -1,
    losLine: null,
    _projMat: null,
    _modelMat: null,
    _mvpMat: null,
    glbCache: new Map(),
    glbInFlight: new Map(),
    activeModelKey: "",
    cfg: {
      lon: 0,
      lat: 0,
      heightAGL_m: 2.0,
      azimuthDeg: 0.0,
      elevationDeg: 10.0,
      beamwidthDeg: 35.0,
      modelType: "edm4s",
      modelUrl: "assets/models/jammers/edm4s.glb",
      target: null,
      inBeam: true,
      hasJammer: false,
    },
  };

  function toLocalENU(lon0, lat0, lon1, lat1) {
    const cosLat = Math.max(0.1, Math.cos(lat0 * DEG));
    const dE = (lon1 - lon0) * DEG * EARTH_R * cosLat;
    const dN = (lat1 - lat0) * DEG * EARTH_R;
    return { dE, dN };
  }

  // --- Minimal binary glTF 2.0 (.glb) parser -> THREE.Group ---
  function readAccessorFloatArray(json, binView, accIdx) {
    if (accIdx === undefined || accIdx === null) return null;
    const acc = json.accessors && json.accessors[accIdx];
    if (!acc || acc.bufferView === undefined) return null;
    const bv = json.bufferViews[acc.bufferView];
    if (!bv) return null;
    const compMap = { SCALAR: 1, VEC2: 2, VEC3: 3, VEC4: 4, MAT4: 16 };
    const nComp = compMap[acc.type] || 1;
    const byteOffset = (bv.byteOffset || 0) + (acc.byteOffset || 0);
    const stride = bv.byteStride || 0;
    const count = acc.count || 0;
    if (acc.componentType !== 5126) return null; // FLOAT
    const out = new Float32Array(count * nComp);
    if (!stride || stride === nComp * 4) {
      for (let i = 0; i < count * nComp; i++) {
        out[i] = binView.getFloat32(byteOffset + i * 4, true);
      }
    } else {
      for (let i = 0; i < count; i++) {
        const base = byteOffset + i * stride;
        for (let c = 0; c < nComp; c++) {
          out[i * nComp + c] = binView.getFloat32(base + c * 4, true);
        }
      }
    }
    return out;
  }

  function readAccessorIndices(json, binView, accIdx) {
    if (accIdx === undefined || accIdx === null) return null;
    const acc = json.accessors && json.accessors[accIdx];
    if (!acc || acc.bufferView === undefined) return null;
    const bv = json.bufferViews[acc.bufferView];
    if (!bv) return null;
    const byteOffset = (bv.byteOffset || 0) + (acc.byteOffset || 0);
    const count = acc.count || 0;
    const out = new Uint32Array(count);
    if (acc.componentType === 5123) {
      for (let i = 0; i < count; i++) out[i] = binView.getUint16(byteOffset + i * 2, true);
    } else if (acc.componentType === 5125) {
      for (let i = 0; i < count; i++) out[i] = binView.getUint32(byteOffset + i * 4, true);
    } else if (acc.componentType === 5121) {
      for (let i = 0; i < count; i++) out[i] = binView.getUint8(byteOffset + i);
    } else {
      return null;
    }
    return out;
  }

  function parseGlbBuffer(buf) {
    const dv = new DataView(buf);
    if (dv.byteLength < 20 || dv.getUint32(0, true) !== 0x46546c67) {
      throw new Error("Invalid GLB magic");
    }
    let offset = 12;
    let json = null;
    let binSlice = null;
    while (offset + 8 <= dv.byteLength) {
      const chunkLen = dv.getUint32(offset, true);
      const chunkType = dv.getUint32(offset + 4, true);
      const dataStart = offset + 8;
      if (chunkType === 0x4e4f534a) {
        const dec = new TextDecoder("utf-8");
        json = JSON.parse(dec.decode(new Uint8Array(buf, dataStart, chunkLen)));
      } else if (chunkType === 0x004e4942) {
        binSlice = new DataView(buf, dataStart, chunkLen);
      }
      offset = dataStart + chunkLen;
    }
    if (!json || !binSlice || !Array.isArray(json.meshes) || json.meshes.length === 0) {
      throw new Error("Empty GLB meshes");
    }

    const group = new THREE.Group();
    const buildNode = (nodeIdx, parent) => {
      const node = (json.nodes && json.nodes[nodeIdx]) || {};
      const nodeGrp = new THREE.Group();
      if (Array.isArray(node.translation)) {
        nodeGrp.position.set(node.translation[0], node.translation[1], node.translation[2]);
      }
      if (Array.isArray(node.rotation)) {
        nodeGrp.quaternion.set(node.rotation[0], node.rotation[1], node.rotation[2], node.rotation[3]);
      }
      if (Array.isArray(node.scale)) {
        nodeGrp.scale.set(node.scale[0], node.scale[1], node.scale[2]);
      }
      if (node.mesh !== undefined && json.meshes[node.mesh]) {
        const meshDef = json.meshes[node.mesh];
        (meshDef.primitives || []).forEach((prim) => {
          const pos = readAccessorFloatArray(json, binSlice, prim.attributes && prim.attributes.POSITION);
          if (!pos) return;
          const geo = new THREE.BufferGeometry();
          geo.setAttribute("position", new THREE.BufferAttribute(pos, 3));
          const norm = readAccessorFloatArray(json, binSlice, prim.attributes && prim.attributes.NORMAL);
          if (norm) geo.setAttribute("normal", new THREE.BufferAttribute(norm, 3));
          const idx = readAccessorIndices(json, binSlice, prim.indices);
          if (idx) geo.setIndex(new THREE.BufferAttribute(idx, 1));
          if (!norm) geo.computeVertexNormals();

          let color = 0x2a2f38;
          let metalness = 0.45;
          let roughness = 0.52;
          if (prim.material !== undefined && json.materials && json.materials[prim.material]) {
            const pbr = json.materials[prim.material].pbrMetallicRoughness || {};
            if (Array.isArray(pbr.baseColorFactor)) {
              const c = pbr.baseColorFactor;
              color = new THREE.Color(c[0], c[1], c[2]).getHex();
            }
            if (typeof pbr.metallicFactor === "number") metalness = pbr.metallicFactor;
            if (typeof pbr.roughnessFactor === "number") roughness = pbr.roughnessFactor;
          }
          const mat = new THREE.MeshStandardMaterial({ color, metalness, roughness });
          nodeGrp.add(new THREE.Mesh(geo, mat));
        });
      }
      if (Array.isArray(node.children)) {
        node.children.forEach((cIdx) => buildNode(cIdx, nodeGrp));
      }
      parent.add(nodeGrp);
    };

    const sceneIdx = typeof json.scene === "number" ? json.scene : 0;
    const sc = json.scenes && json.scenes[sceneIdx];
    const roots = (sc && sc.nodes) || [0];
    roots.forEach((r) => buildNode(r, group));

    // Normalize scale & center so muzzle points toward -Z
    const box = new THREE.Box3().setFromObject(group);
    const size = new THREE.Vector3();
    box.getSize(size);
    const maxDim = Math.max(size.x, size.y, size.z, 0.001);
    const targetSize = 1.6;
    const s = targetSize / maxDim;
    group.scale.setScalar(s);
    const center = new THREE.Vector3();
    box.getCenter(center);
    group.position.set(-center.x * s, -center.y * s, -center.z * s);
    return group;
  }

  function loadGlbIntoMount(url, modelType) {
    if (!url) return;
    if (state.glbCache.has(url)) {
      const cached = state.glbCache.get(url);
      if (cached && state.cfg.modelUrl === url && state.modelMount) {
        clearGroup(state.modelMount);
        state.modelMount.add(cached.clone());
      }
      return;
    }
    if (state.glbInFlight.has(url)) return;
    state.glbInFlight.set(url, true);

    if (typeof THREE !== "undefined" && typeof THREE.GLTFLoader === "function") {
      try {
        const loader = new THREE.GLTFLoader();
        loader.load(
          url,
          (gltf) => {
            state.glbInFlight.delete(url);
            if (gltf && gltf.scene) {
              state.glbCache.set(url, gltf.scene);
              if (state.cfg.modelUrl === url && state.modelMount) {
                clearGroup(state.modelMount);
                state.modelMount.add(gltf.scene.clone());
                if (state.map) state.map.triggerRepaint();
              }
            }
          },
          undefined,
          () => {
            state.glbInFlight.delete(url);
            state.glbCache.set(url, null);
          }
        );
        return;
      } catch (_) {}
    }

    fetch(url)
      .then((resp) => {
        if (!resp.ok) throw new Error("GLB not found");
        return resp.arrayBuffer();
      })
      .then((buf) => {
        const grp = parseGlbBuffer(buf);
        state.glbInFlight.delete(url);
        state.glbCache.set(url, grp);
        if (state.cfg.modelUrl === url && state.modelMount) {
          clearGroup(state.modelMount);
          state.modelMount.add(grp.clone());
          if (state.map) state.map.triggerRepaint();
        }
      })
      .catch(() => {
        state.glbInFlight.delete(url);
        state.glbCache.set(url, null); // fallback procedural already visible
      });
  }

  function clearGroup(grp) {
    while (grp.children.length > 0) {
      const c = grp.children[0];
      grp.remove(c);
    }
  }

  // --- Low-poly Procedural Jammer Models (muzzle points along -Z) ---
  function buildProceduralJammer(modelType) {
    const g = new THREE.Group();
    const darkMat = new THREE.MeshStandardMaterial({ color: 0x222730, metalness: 0.55, roughness: 0.45 });
    const slateMat = new THREE.MeshStandardMaterial({ color: 0x3b4252, metalness: 0.45, roughness: 0.55 });
    const orangeMat = new THREE.MeshStandardMaterial({
      color: 0xff6b2b,
      emissive: 0xff6b2b,
      emissiveIntensity: 0.42,
      metalness: 0.3,
      roughness: 0.35,
    });

    if (modelType === "pocket_omni") {
      const puck = new THREE.Mesh(new THREE.CylinderGeometry(0.46, 0.5, 0.28, 24), darkMat);
      g.add(puck);
      const ring = new THREE.Mesh(new THREE.TorusGeometry(0.42, 0.035, 8, 24), orangeMat);
      ring.rotation.x = Math.PI / 2;
      ring.position.y = 0.14;
      g.add(ring);
      const stub = new THREE.Mesh(new THREE.CylinderGeometry(0.05, 0.06, 0.34, 12), slateMat);
      stub.position.y = 0.26;
      g.add(stub);
      return g;
    }

    if (modelType === "helical_turret") {
      // Pan-tilt yoke + twin helical/dish pods
      const base = new THREE.Mesh(new THREE.CylinderGeometry(0.32, 0.38, 0.26, 16), darkMat);
      base.position.y = -0.22;
      g.add(base);
      const yoke = new THREE.Mesh(new THREE.BoxGeometry(0.68, 0.34, 0.32), slateMat);
      g.add(yoke);
      const dishL = new THREE.Mesh(new THREE.CylinderGeometry(0.26, 0.18, 0.85, 16), darkMat);
      dishL.rotation.x = Math.PI / 2;
      dishL.position.set(-0.24, 0.12, -0.35);
      g.add(dishL);
      const dishR = new THREE.Mesh(new THREE.CylinderGeometry(0.26, 0.18, 0.85, 16), darkMat);
      dishR.rotation.x = Math.PI / 2;
      dishR.position.set(0.24, 0.12, -0.35);
      g.add(dishR);
      const tipL = new THREE.Mesh(new THREE.RingGeometry(0.18, 0.24, 16), orangeMat);
      tipL.position.set(-0.24, 0.12, -0.78);
      g.add(tipL);
      const tipR = new THREE.Mesh(new THREE.RingGeometry(0.18, 0.24, 16), orangeMat);
      tipR.position.set(0.24, 0.12, -0.78);
      g.add(tipR);
      const optic = new THREE.Mesh(new THREE.BoxGeometry(0.18, 0.16, 0.42), slateMat);
      optic.position.set(0, 0.36, -0.15);
      g.add(optic);
      return g;
    }

    if (modelType === "dronegun") {
      // Twin-barrel tactical rifle jammer
      const receiver = new THREE.Mesh(new THREE.BoxGeometry(0.24, 0.26, 0.72), darkMat);
      receiver.position.set(0, 0, 0.1);
      g.add(receiver);
      const stock = new THREE.Mesh(new THREE.BoxGeometry(0.14, 0.22, 0.48), slateMat);
      stock.position.set(0, -0.02, 0.65);
      g.add(stock);
      const grip = new THREE.Mesh(new THREE.BoxGeometry(0.11, 0.28, 0.13), slateMat);
      grip.position.set(0, -0.22, 0.24);
      grip.rotation.x = 0.28;
      g.add(grip);
      const barrelTop = new THREE.Mesh(new THREE.CylinderGeometry(0.11, 0.11, 0.92, 14), slateMat);
      barrelTop.rotation.x = Math.PI / 2;
      barrelTop.position.set(0, 0.08, -0.64);
      g.add(barrelTop);
      const barrelBot = new THREE.Mesh(new THREE.CylinderGeometry(0.11, 0.11, 0.86, 14), darkMat);
      barrelBot.rotation.x = Math.PI / 2;
      barrelBot.position.set(0, -0.12, -0.60);
      g.add(barrelBot);
      const scope = new THREE.Mesh(new THREE.CylinderGeometry(0.06, 0.06, 0.32, 12), orangeMat);
      scope.rotation.x = Math.PI / 2;
      scope.position.set(0, 0.24, 0.02);
      g.add(scope);
      return g;
    }

    // Default: edm4s (tapered directional shroud rifle)
    const body = new THREE.Mesh(new THREE.BoxGeometry(0.20, 0.24, 0.68), darkMat);
    body.position.set(0, 0, 0.12);
    g.add(body);
    const shroud = new THREE.Mesh(new THREE.CylinderGeometry(0.22, 0.12, 0.88, 4), slateMat);
    shroud.rotation.x = Math.PI / 2;
    shroud.rotation.z = Math.PI / 4;
    shroud.position.set(0, 0.02, -0.62);
    g.add(shroud);
    const stock = new THREE.Mesh(new THREE.BoxGeometry(0.12, 0.20, 0.44), slateMat);
    stock.position.set(0, -0.02, 0.62);
    g.add(stock);
    const grip = new THREE.Mesh(new THREE.BoxGeometry(0.10, 0.26, 0.12), darkMat);
    grip.position.set(0, -0.20, 0.22);
    grip.rotation.x = 0.26;
    g.add(grip);
    const optic = new THREE.Mesh(new THREE.CylinderGeometry(0.055, 0.055, 0.28, 12), orangeMat);
    optic.rotation.x = Math.PI / 2;
    optic.position.set(0, 0.20, 0.06);
    g.add(optic);
    return g;
  }

  // --- Semi-Transparent Vertical Altitude Ruler (no physical pole) ---
  function buildRulerTexture(heightM) {
    const cv = document.createElement("canvas");
    cv.width = 192;
    cv.height = 512;
    const ctx = cv.getContext("2d");
    ctx.clearRect(0, 0, cv.width, cv.height);

    // Subtle frosted translucent strip
    const grad = ctx.createLinearGradient(0, 0, cv.width, 0);
    grad.addColorStop(0.0, "rgba(255, 255, 255, 0.03)");
    grad.addColorStop(0.32, "rgba(255, 255, 255, 0.13)");
    grad.addColorStop(0.56, "rgba(255, 255, 255, 0.05)");
    grad.addColorStop(1.0, "rgba(255, 255, 255, 0.0)");
    ctx.fillStyle = grad;
    ctx.fillRect(16, 10, 92, cv.height - 20);

    // Thin vertical edge lines
    ctx.strokeStyle = "rgba(255, 255, 255, 0.34)";
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.moveTo(24, 12);
    ctx.lineTo(24, cv.height - 12);
    ctx.stroke();

    ctx.strokeStyle = "rgba(255, 107, 43, 0.45)";
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    ctx.moveTo(96, 12);
    ctx.lineTo(96, cv.height - 12);
    ctx.stroke();

    // Choose clean step (1m, 2m, 5m, 10m, 20m, 50m)
    const maxH = Math.max(1, heightM);
    let step = 1;
    if (maxH > 120) step = 25;
    else if (maxH > 50) step = 10;
    else if (maxH > 20) step = 5;
    else if (maxH > 8) step = 2;

    const topY = 18;
    const botY = cv.height - 18;
    const spanY = botY - topY;
    const subStep = step / 4;

    ctx.font = '700 22px "Plus Jakarta Sans", sans-serif';
    ctx.textAlign = "left";
    ctx.textBaseline = "middle";

    for (let m = 0; m <= maxH + 1e-4; m += subStep) {
      const frac = Math.min(1, m / maxH);
      const y = botY - frac * spanY;
      const isMajor = Math.abs(m / step - Math.round(m / step)) < 0.05;
      ctx.strokeStyle = isMajor ? "rgba(255, 255, 255, 0.62)" : "rgba(255, 255, 255, 0.28)";
      ctx.lineWidth = isMajor ? 2.5 : 1.4;
      ctx.beginPath();
      ctx.moveTo(24, y);
      ctx.lineTo(isMajor ? 58 : 42, y);
      ctx.stroke();

      if (isMajor) {
        const lbl = `${Math.round(m)}m`;
        ctx.fillStyle = "rgba(248, 250, 252, 0.78)";
        ctx.fillText(lbl, 106, y);
      }
    }

    // Top marker dot at Height AGL
    ctx.fillStyle = "rgba(255, 107, 43, 0.85)";
    ctx.beginPath();
    ctx.arc(96, topY, 4.5, 0, Math.PI * 2);
    ctx.fill();

    const tex = new THREE.CanvasTexture(cv);
    tex.needsUpdate = true;
    return tex;
  }

  function rebuildAltitudeRuler(heightM) {
    if (!state.rulerMesh) return;
    const h = Math.max(0.5, Number(heightM) || 2.0);
    if (Math.abs(state.rulerBuiltHeight - h) < 0.02) return;
    state.rulerBuiltHeight = h;

    const oldTex = state.rulerMesh.material.map;
    state.rulerMesh.material.map = buildRulerTexture(h);
    state.rulerMesh.material.needsUpdate = true;
    if (oldTex) oldTex.dispose();

    const widthM = Math.max(1.4, Math.min(4.2, h * 0.26));
    state.rulerMesh.scale.set(widthM, h, 1);
    state.rulerMesh.position.set(widthM * 0.15, h * 0.5, 0);
  }

  // --- Transparent Orange RF Beam Cone (#FF6B2B) or 360° Omni Sphere ---
  function rebuildBeamGeometry(beamwidthDeg, rangeM) {
    if (!state.beamGroup) return;
    clearGroup(state.beamGroup);

    const bw = Math.max(4, Math.min(360, Number(beamwidthDeg) || 35));
    const len = Math.max(70, Math.min(380, Number(rangeM) || 140));

    if (bw >= 359) {
      // 360° Omni translucent Safety Orange sphere/dome
      const r = Math.min(95, Math.max(36, len * 0.45));
      const sphGeo = new THREE.SphereGeometry(r, 28, 18);
      const sphMat = new THREE.MeshBasicMaterial({
        color: 0xff6b2b,
        transparent: true,
        opacity: 0.16,
        side: THREE.DoubleSide,
        depthWrite: false,
      });
      state.beamGroup.add(new THREE.Mesh(sphGeo, sphMat));

      const eqGeo = new THREE.RingGeometry(r * 0.985, r, 48);
      const eqMat = new THREE.MeshBasicMaterial({
        color: 0xff6b2b,
        transparent: true,
        opacity: 0.52,
        side: THREE.DoubleSide,
        depthWrite: false,
      });
      const eq = new THREE.Mesh(eqGeo, eqMat);
      eq.rotation.x = -Math.PI / 2;
      state.beamGroup.add(eq);
      return;
    }

    // Directional beam cone along -Z from jammer muzzle
    const halfRad = (bw * 0.5) * DEG;
    const radius = Math.tan(halfRad) * len;
    const coneGeo = new THREE.ConeGeometry(radius, len, 32, 1, true);
    // Cone tip at origin (0,0,0), base at -Z = -len
    coneGeo.translate(0, -len * 0.5, 0);
    coneGeo.rotateX(Math.PI / 2);

    const coneMat = new THREE.MeshBasicMaterial({
      color: 0xff6b2b,
      transparent: true,
      opacity: state.cfg.inBeam ? 0.22 : 0.14,
      side: THREE.DoubleSide,
      depthWrite: false,
    });
    const coneMesh = new THREE.Mesh(coneGeo, coneMat);
    coneMesh.position.set(0, 0, -0.75);
    state.beamGroup.add(coneMesh);

    // 4 concentric translucent orange RF wavefront rings inside the cone
    for (let i = 1; i <= 4; i++) {
      const t = i / 4;
      const d = len * t;
      const r = Math.tan(halfRad) * d;
      const ringGeo = new THREE.RingGeometry(Math.max(0.2, r * 0.94), r, 32);
      const ringMat = new THREE.MeshBasicMaterial({
        color: 0xff824d,
        transparent: true,
        opacity: 0.44 - t * 0.16,
        side: THREE.DoubleSide,
        depthWrite: false,
      });
      const ring = new THREE.Mesh(ringGeo, ringMat);
      ring.position.set(0, 0, -0.75 - d);
      state.beamGroup.add(ring);
    }
  }

  function syncModelMesh() {
    if (!state.modelMount) return;
    const key = `${state.cfg.modelType}|${state.cfg.modelUrl || ""}`;
    if (state.activeModelKey === key) return;
    state.activeModelKey = key;

    clearGroup(state.modelMount);
    const proc = buildProceduralJammer(state.cfg.modelType);
    state.modelMount.add(proc);

    if (state.cfg.modelUrl) {
      loadGlbIntoMount(state.cfg.modelUrl, state.cfg.modelType);
    }
  }

  function createCustomLayer() {
    return {
      id: LAYER_ID,
      type: "custom",
      renderingMode: "3d",

      onAdd(map, gl) {
        state.camera = new THREE.Camera();
        state.scene = new THREE.Scene();

        const amb = new THREE.AmbientLight(0xd8e2ee, 0.38);
        state.scene.add(amb);
        const hemi = new THREE.HemisphereLight(0xf1f5f9, 0x26211c, 0.55);
        state.scene.add(hemi);
        const sun = new THREE.DirectionalLight(0xfff3e0, 0.95);
        sun.position.set(45, 95, 55);
        state.scene.add(sun);

        state.rootGroup = new THREE.Group();
        state.scene.add(state.rootGroup);

        // Semi-transparent vertical altitude ruler (0 m -> Height AGL)
        const rulerGeo = new THREE.PlaneGeometry(1, 1);
        const rulerMat = new THREE.MeshBasicMaterial({
          transparent: true,
          opacity: 0.85,
          side: THREE.DoubleSide,
          depthWrite: false,
        });
        state.rulerMesh = new THREE.Mesh(rulerGeo, rulerMat);
        state.rootGroup.add(state.rulerMesh);

        // Pan-tilt jammer head + RF beam cone
        state.headGroup = new THREE.Group();
        state.rootGroup.add(state.headGroup);

        state.modelMount = new THREE.Group();
        state.headGroup.add(state.modelMount);

        state.beamGroup = new THREE.Group();
        state.headGroup.add(state.beamGroup);

        // 3D dashed LOS line to drone
        const losGeo = new THREE.BufferGeometry().setFromPoints([
          new THREE.Vector3(0, 2, 0),
          new THREE.Vector3(0, 2, -10),
        ]);
        const losMat = new THREE.LineDashedMaterial({
          color: 0xff6b2b,
          dashSize: 3.0,
          gapSize: 2.0,
          transparent: true,
          opacity: 0.86,
        });
        state.losLine = new THREE.Line(losGeo, losMat);
        state.rootGroup.add(state.losLine);

        state.renderer = new THREE.WebGLRenderer({
          canvas: map.getCanvas(),
          context: gl,
          antialias: false,
        });
        state.renderer.autoClear = false;
        state._projMat = new THREE.Matrix4();
        state._modelMat = new THREE.Matrix4();
        state._mvpMat = new THREE.Matrix4();

        state.activeModelKey = "";
        state.rulerBuiltHeight = -1;
        syncModelMesh();
        rebuildAltitudeRuler(state.cfg.heightAGL_m);
        rebuildBeamGeometry(state.cfg.beamwidthDeg, 160);
      },

      render(gl, options) {
        if (!state.renderer || !state.scene || !state.camera) return;
        if (!state.visible || !state.cfg.hasJammer) return;
        const map = state.map;
        if (!map || !map.transform || typeof map.transform.getMatrixForModel !== "function") return;

        const mainMatrixArr =
          options && options.defaultProjectionData && options.defaultProjectionData.mainMatrix
            ? options.defaultProjectionData.mainMatrix
            : options;
        if (!mainMatrixArr || mainMatrixArr.length !== 16) return;

        const projMat = state._projMat.fromArray(mainMatrixArr);
        const modelArr = map.transform.getMatrixForModel([state.cfg.lon, state.cfg.lat], 0);
        const modelMat = state._modelMat.fromArray(modelArr);
        const mvpMat = state._mvpMat.multiplyMatrices(projMat, modelMat);
        state.camera.projectionMatrix.copy(mvpMat);

        const zoom = typeof map.getZoom === "function" ? map.getZoom() : 16;
        const smartScale =
          zoom >= 16.0 ? 1.0 : Math.min(18.0, Math.pow(2, (16.0 - zoom) * 0.72));

        const hAgl = Math.max(0.5, Number(state.cfg.heightAGL_m) || 2.0);
        state.headGroup.position.set(0, hAgl, 0);
        state.modelMount.scale.setScalar(smartScale);

        state.headGroup.rotation.order = "YXZ";
        state.headGroup.rotation.y = -(Number(state.cfg.azimuthDeg) || 0) * DEG;
        state.headGroup.rotation.x = (Number(state.cfg.elevationDeg) || 0) * DEG;

        rebuildAltitudeRuler(hAgl);
        if (state.rulerMesh && typeof map.getBearing === "function") {
          state.rulerMesh.rotation.y = -map.getBearing() * DEG;
        }

        // Update 3D dashed LOS line to target
        if (state.losLine && state.cfg.target) {
          const { dE, dN } = toLocalENU(
            state.cfg.lon,
            state.cfg.lat,
            state.cfg.target.lon,
            state.cfg.target.lat
          );
          const tgtAlt = Number(state.cfg.target.alt || 50);
          const posAttr = state.losLine.geometry.attributes.position;
          posAttr.setXYZ(0, 0, hAgl, 0);
          posAttr.setXYZ(1, dE, tgtAlt, -dN);
          posAttr.needsUpdate = true;
          state.losLine.computeLineDistances();
          state.losLine.visible = true;
        } else if (state.losLine) {
          state.losLine.visible = false;
        }

        state.renderer.resetState();
        state.renderer.render(state.scene, state.camera);
      },
    };
  }

  let lastBeamSig = "";

  window.__jammer3d = {
    attach(map) {
      if (!map) return;
      state.map = map;
      if (!map.getLayer(LAYER_ID)) {
        map.addLayer(createCustomLayer());
      }
      state.attached = true;
    },
    detach(map) {
      const m = map || state.map;
      if (m && m.getLayer && m.getLayer(LAYER_ID)) {
        try {
          m.removeLayer(LAYER_ID);
        } catch (_) {}
      }
      state.attached = false;
      state.renderer = null;
      state.scene = null;
      state.camera = null;
    },
    setVisible(flag) {
      state.visible = Boolean(flag);
      if (state.map) state.map.triggerRepaint();
    },
    update(nextCfg) {
      if (!nextCfg) return;
      Object.assign(state.cfg, nextCfg);
      syncModelMesh();

      let rangeM = 160;
      if (state.cfg.target && state.cfg.hasJammer) {
        const { dE, dN } = toLocalENU(
          state.cfg.lon,
          state.cfg.lat,
          state.cfg.target.lon,
          state.cfg.target.lat
        );
        const dz = Number(state.cfg.target.alt || 50) - Number(state.cfg.heightAGL_m || 2);
        rangeM = Math.hypot(dE, dN, dz);
      }
      const bSig = `${Math.round(state.cfg.beamwidthDeg)}|${Math.round(rangeM / 10)}|${state.cfg.inBeam ? 1 : 0}`;
      if (bSig !== lastBeamSig) {
        lastBeamSig = bSig;
        rebuildBeamGeometry(state.cfg.beamwidthDeg, rangeM);
      }
      if (state.map) state.map.triggerRepaint();
    },
  };
})();
