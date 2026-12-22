/* Offline Three.js URDF 3D Viewer for Gamelanku 8-DOF Robot (1024x600 RPi 5) */
(function (global) {
  "use strict";

  const PRESETS = {
    iso: { theta: 0.72, phi: 1.08, radius: 1.12, target: [0.0, 0.0, 0.30] },
    front: { theta: 0.0, phi: 1.24, radius: 1.06, target: [0.02, 0.0, 0.31] },
    side: { theta: 1.57, phi: 1.26, radius: 1.08, target: [0.0, 0.0, 0.30] },
    top: { theta: 0.0, phi: 0.25, radius: 1.15, target: [0.02, 0.0, 0.22] },
  };

  function materialForLink(THREE, name) {
    if (name === "saron_link") {
      return new THREE.MeshStandardMaterial({ color: 0xd9a441, metalness: 0.55, roughness: 0.32 });
    }
    if (name === "saron_stand_link") {
      return new THREE.MeshStandardMaterial({ color: 0x5c4632, metalness: 0.15, roughness: 0.72 });
    }
    if (name.endsWith("_tool_link")) {
      return new THREE.MeshStandardMaterial({ color: 0xc9965b, metalness: 0.12, roughness: 0.62 });
    }
    if (name.includes("shoulder_mount")) {
      return new THREE.MeshStandardMaterial({ color: 0x3b3f47, metalness: 0.45, roughness: 0.48 });
    }
    if (name === "base_link") {
      return new THREE.MeshStandardMaterial({ color: 0x9aa3b2, metalness: 0.62, roughness: 0.36 });
    }
    if (name.startsWith("left_")) {
      return new THREE.MeshStandardMaterial({ color: 0xb9c4d4, metalness: 0.65, roughness: 0.32 });
    }
    if (name.startsWith("right_")) {
      return new THREE.MeshStandardMaterial({ color: 0xd6c7a9, metalness: 0.58, roughness: 0.36 });
    }
    return new THREE.MeshStandardMaterial({ color: 0xaab2bf, metalness: 0.5, roughness: 0.45 });
  }

  class GamelankuViewer3D {
    constructor(container) {
      this.container = container;
      this.THREE = global.THREE;
      this.jointNodes = new Map();
      this.dirty = true;
      this.ready = false;
      this.destroyed = false;
      this.lastRender = 0;

      // Spherical camera around Z-up target
      this.camState = {
        theta: PRESETS.iso.theta,
        phi: PRESETS.iso.phi,
        radius: PRESETS.iso.radius,
        target: PRESETS.iso.target.slice(),
      };
      this.pointers = new Map();
      this.prevPinchDist = null;
      this.dragLast = null;
    }

    async init(meta) {
      const THREE = this.THREE;
      if (!THREE) throw new Error("Three.js offline bundle belum termuat.");

      const w = Math.max(240, this.container.clientWidth || 480);
      const h = Math.max(200, this.container.clientHeight || 360);

      this.scene = new THREE.Scene();
      this.scene.background = new THREE.Color(0x14120f);

      this.camera = new THREE.PerspectiveCamera(40, w / h, 0.02, 12.0);
      this.camera.up.set(0, 0, 1);

      this.renderer = new THREE.WebGLRenderer({ antialias: true, powerPreference: "default" });
      // Cap DPR to 1.5 for crisp look + smooth performance on RPi 5
      this.renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 1.5));
      this.renderer.setSize(w, h, false);
      this.renderer.domElement.style.width = "100%";
      this.renderer.domElement.style.height = "100%";
      this.renderer.domElement.style.display = "block";
      this.renderer.domElement.style.touchAction = "none";
      this.container.innerHTML = "";
      this.container.appendChild(this.renderer.domElement);

      // Warm studio lights
      this.scene.add(new THREE.HemisphereLight(0xfff6e5, 0x26211a, 0.95));
      const key = new THREE.DirectionalLight(0xfff1d6, 1.15);
      key.position.set(1.2, 0.9, 1.8);
      this.scene.add(key);
      const rim = new THREE.DirectionalLight(0x9bc4ff, 0.45);
      rim.position.set(-1.3, -1.1, 0.9);
      this.scene.add(rim);

      // Floor grid in XY plane (Z=0)
      const grid = new THREE.GridHelper(1.2, 12, 0x5c4c32, 0x2a241c);
      grid.rotation.x = Math.PI / 2;
      this.scene.add(grid);

      await this._buildUrdfScene(meta);
      this._bindPointerControls();
      this._updateCamera();

      this.ready = true;
      this.dirty = true;
      this._startLoop();
    }

    async _buildUrdfScene(meta) {
      const THREE = this.THREE;
      const linkGroups = new Map();
      const rootGroup = new THREE.Group();
      this.scene.add(rootGroup);
      linkGroups.set("world", rootGroup);

      const links = meta.links || [];
      for (const lk of links) {
        if (!linkGroups.has(lk.name)) {
          linkGroups.set(lk.name, new THREE.Group());
        }
      }

      const joints = meta.urdf_joints || [];
      for (const j of joints) {
        const parentGrp = linkGroups.get(j.parent) || rootGroup;
        if (!linkGroups.has(j.child)) linkGroups.set(j.child, new THREE.Group());
        const childGrp = linkGroups.get(j.child);

        const baseGrp = new THREE.Group();
        const xyz = j.xyz || [0, 0, 0];
        const rpy = j.rpy || [0, 0, 0];
        baseGrp.position.set(xyz[0], xyz[1], xyz[2]);
        // URDF extrinsic XYZ == Three.js intrinsic ZYX
        baseGrp.quaternion.setFromEuler(new THREE.Euler(rpy[0], rpy[1], rpy[2], "ZYX"));
        parentGrp.add(baseGrp);

        if (j.type === "revolute" || j.type === "continuous") {
          const rotGrp = new THREE.Group();
          baseGrp.add(rotGrp);
          rotGrp.add(childGrp);
          const ax = j.axis || [0, 0, 1];
          const axisVec = new THREE.Vector3(ax[0], ax[1], ax[2]).normalize();
          this.jointNodes.set(j.name, { group: rotGrp, axis: axisVec });
        } else {
          baseGrp.add(childGrp);
        }
      }

      // Load all STL meshes in parallel (STL files are in mm -> scale 0.001)
      const jobs = links
        .filter((lk) => lk.stl_file)
        .map(async (lk) => {
          try {
            const geom = await global.GamelankuSTLLoader.loadSTL(`/meshes/${encodeURIComponent(lk.stl_file)}`);
            const mat = materialForLink(THREE, lk.name);
            const mesh = new THREE.Mesh(geom, mat);
            const sc = lk.stl_scale || 0.001;
            mesh.scale.set(sc, sc, sc);
            const vxyz = lk.visual_xyz || [0, 0, 0];
            const vrpy = lk.visual_rpy || [0, 0, 0];
            mesh.position.set(vxyz[0], vxyz[1], vxyz[2]);
            mesh.quaternion.setFromEuler(new THREE.Euler(vrpy[0], vrpy[1], vrpy[2], "ZYX"));
            linkGroups.get(lk.name).add(mesh);
            this.dirty = true;
          } catch (err) {
            console.warn("Mesh gagal dimuat:", lk.stl_file, err);
          }
        });
      await Promise.all(jobs);
    }

    setJointPositions(posMap) {
      if (!posMap) return;
      let changed = false;
      for (const [name, rad] of Object.entries(posMap)) {
        const entry = this.jointNodes.get(name);
        if (!entry || typeof rad !== "number" || Number.isNaN(rad)) continue;
        entry.group.quaternion.setFromAxisAngle(entry.axis, rad);
        changed = true;
      }
      if (changed) this.dirty = true;
    }

    setCameraPreset(name) {
      const p = PRESETS[name] || PRESETS.iso;
      this.camState.theta = p.theta;
      this.camState.phi = p.phi;
      this.camState.radius = p.radius;
      this.camState.target = p.target.slice();
      this._updateCamera();
    }

    zoomBy(factor) {
      this.camState.radius = Math.max(0.55, Math.min(2.4, this.camState.radius * factor));
      this._updateCamera();
    }

    resize() {
      if (!this.renderer || !this.camera) return;
      const w = this.container.clientWidth;
      const h = this.container.clientHeight;
      if (w < 20 || h < 20) return;
      this.camera.aspect = w / h;
      this.camera.updateProjectionMatrix();
      this.renderer.setSize(w, h, false);
      this.dirty = true;
    }

    _updateCamera() {
      if (!this.camera) return;
      const { theta, phi, radius, target } = this.camState;
      const sp = Math.sin(phi);
      const x = target[0] + radius * sp * Math.cos(theta);
      const y = target[1] + radius * sp * Math.sin(theta);
      const z = target[2] + radius * Math.cos(phi);
      this.camera.position.set(x, y, z);
      this.camera.lookAt(target[0], target[1], target[2]);
      this.dirty = true;
    }

    _bindPointerControls() {
      const dom = this.renderer.domElement;
      dom.addEventListener("pointerdown", (e) => {
        dom.setPointerCapture(e.pointerId);
        this.pointers.set(e.pointerId, { x: e.clientX, y: e.clientY });
        if (this.pointers.size === 1) {
          this.dragLast = { x: e.clientX, y: e.clientY };
        } else if (this.pointers.size === 2) {
          this.prevPinchDist = this._pinchDist();
        }
      });

      dom.addEventListener("pointermove", (e) => {
        if (!this.pointers.has(e.pointerId)) return;
        this.pointers.set(e.pointerId, { x: e.clientX, y: e.clientY });
        if (this.pointers.size === 1 && this.dragLast) {
          const dx = e.clientX - this.dragLast.x;
          const dy = e.clientY - this.dragLast.y;
          this.dragLast = { x: e.clientX, y: e.clientY };
          this.camState.theta -= dx * 0.0085;
          this.camState.phi = Math.max(0.18, Math.min(2.65, this.camState.phi - dy * 0.0085));
          this._updateCamera();
        } else if (this.pointers.size === 2) {
          const d = this._pinchDist();
          if (this.prevPinchDist && d > 10) {
            this.zoomBy(this.prevPinchDist / d);
          }
          this.prevPinchDist = d;
        }
      });

      const endPtr = (e) => {
        this.pointers.delete(e.pointerId);
        if (this.pointers.size < 2) this.prevPinchDist = null;
        if (this.pointers.size === 1) {
          const rem = Array.from(this.pointers.values())[0];
          this.dragLast = { x: rem.x, y: rem.y };
        } else {
          this.dragLast = null;
        }
      };
      dom.addEventListener("pointerup", endPtr);
      dom.addEventListener("pointercancel", endPtr);
      dom.addEventListener("wheel", (e) => {
        e.preventDefault();
        this.zoomBy(e.deltaY > 0 ? 1.08 : 0.92);
      }, { passive: false });
    }

    _pinchDist() {
      const pts = Array.from(this.pointers.values());
      if (pts.length < 2) return null;
      return Math.hypot(pts[0].x - pts[1].x, pts[0].y - pts[1].y);
    }

    _startLoop() {
      const tick = (ts) => {
        if (this.destroyed) return;
        requestAnimationFrame(tick);
        // On-demand render capped at ~30 FPS to stay gentle on RPi 5 CPU/GPU
        if (!this.dirty || ts - this.lastRender < 32) return;
        this.lastRender = ts;
        this.dirty = false;
        this.renderer.render(this.scene, this.camera);
      };
      requestAnimationFrame(tick);
    }
  }

  global.GamelankuViewer3D = GamelankuViewer3D;
})(window);
