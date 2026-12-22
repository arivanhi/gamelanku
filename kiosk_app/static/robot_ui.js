/* Gamelanku Robot 3D, 8-Servo ROS 2 Control, and USB/Audio Settings UI */
(() => {
  "use strict";

  const { api, showToast, openConfirm, escapeHtml } = window.GamelankuApp;
  const $ = (id) => document.getElementById(id);

  const rState = {
    meta: null,
    viewer: null,
    robot: null,
    devices: null,
    selectedPort: "",
    selectedBaud: 1000000,
    armTab: "left",
    activeTab: "home",
    draggingJoint: null,
    holdUntil: {},
    pendingJoints: {},
    flushTimer: null,
    pollTimer: null,
    pollInFlight: false,
    slidersBuiltMode: null,
    servoRowsBuilt: false,
  };

  function radToDeg(rad) {
    return (rad * 180) / Math.PI;
  }
  function degToRad(deg) {
    return (deg * Math.PI) / 180;
  }

  function currentBounds(j, mode) {
    if (mode === "live") {
      return [Number(j.live_min_deg), Number(j.live_max_deg)];
    }
    return [Number(j.sim_min_deg), Number(j.sim_max_deg)];
  }

  function buildSliders(mode) {
    if (!rState.meta || !rState.meta.joints) return;
    rState.slidersBuiltMode = mode;
    rState.draggingJoint = null;
    rState.holdUntil = {};

    for (const arm of ["left", "right"]) {
      const pane = $(`arm-pane-${arm}`);
      if (!pane) continue;
      const list = rState.meta.joints.filter((j) => j.arm === arm);
      pane.innerHTML = list
        .map((j) => {
          const [lo, hi] = currentBounds(j, mode);
          return `
            <div class="joint-row" data-joint-row="${escapeHtml(j.urdf_name)}" data-servo-id="${j.id}">
              <div class="joint-head">
                <div class="joint-title">
                  <span class="jid-pill">ID ${j.id}</span>
                  <span>${escapeHtml(j.label)}</span>
                  <span class="jmodel">${escapeHtml(j.model)}</span>
                </div>
                <div class="joint-val mono" id="jval-${escapeHtml(j.urdf_name)}">0.0°</div>
              </div>
              <div class="joint-ctrl">
                <button class="step-btn" data-step="${escapeHtml(j.urdf_name)}" data-delta="-5">−5°</button>
                <input
                  type="range"
                  class="joint-slider"
                  id="jsld-${escapeHtml(j.urdf_name)}"
                  data-joint="${escapeHtml(j.urdf_name)}"
                  min="${lo}"
                  max="${hi}"
                  step="0.5"
                  value="0"
                />
                <button class="step-btn" data-step="${escapeHtml(j.urdf_name)}" data-delta="5">+5°</button>
              </div>
            </div>
          `;
        })
        .join("");

      pane.querySelectorAll(".joint-slider").forEach((el) => {
        const jname = el.dataset.joint;
        el.addEventListener("pointerdown", () => {
          rState.draggingJoint = jname;
        });
        el.addEventListener("input", () => {
          const deg = parseFloat(el.value);
          const lbl = $(`jval-${jname}`);
          if (lbl) lbl.textContent = `${deg.toFixed(1)}°`;
          queueJointTarget(jname, degToRad(deg));
        });
        const release = () => {
          if (rState.draggingJoint === jname) rState.draggingJoint = null;
          rState.holdUntil[jname] = Date.now() + 900;
          flushJointTargets();
        };
        el.addEventListener("pointerup", release);
        el.addEventListener("pointercancel", release);
        el.addEventListener("change", release);
      });

      pane.querySelectorAll(".step-btn").forEach((btn) => {
        btn.addEventListener("click", () => {
          const jname = btn.dataset.step;
          const delta = parseFloat(btn.dataset.delta);
          const sld = $(`jsld-${jname}`);
          if (!sld || sld.disabled) return;
          const next = Math.max(parseFloat(sld.min), Math.min(parseFloat(sld.max), parseFloat(sld.value) + delta));
          sld.value = String(next);
          rState.holdUntil[jname] = Date.now() + 900;
          const lbl = $(`jval-${jname}`);
          if (lbl) lbl.textContent = `${next.toFixed(1)}°`;
          queueJointTarget(jname, degToRad(next));
          flushJointTargets();
        });
      });
    }
  }

  function queueJointTarget(jname, rad) {
    rState.pendingJoints[jname] = rad;
    // Immediate local 3D responsiveness in Simulation mode
    if (rState.viewer && (!rState.robot || rState.robot.mode === "sim")) {
      rState.viewer.setJointPositions({ [jname]: rad });
    }
    if (!rState.flushTimer) {
      rState.flushTimer = setTimeout(flushJointTargets, 65); // ~15 Hz throttle
    }
  }

  async function flushJointTargets() {
    clearTimeout(rState.flushTimer);
    rState.flushTimer = null;
    const keys = Object.keys(rState.pendingJoints);
    if (!keys.length) return;
    const batch = { ...rState.pendingJoints };
    rState.pendingJoints = {};
    try {
      await api("/api/robot/command", {
        method: "POST",
        body: JSON.stringify({ cmd: "set_joints", joints: batch }),
      });
    } catch (err) {
      console.warn("joint cmd failed:", err.message);
    }
  }

  async function sendRobotCmd(payload, okToast = true) {
    try {
      const res = await api("/api/robot/command", {
        method: "POST",
        body: JSON.stringify(payload),
      });
      if (okToast && res.message) showToast(res.message, "ok");
      await pollRobotState();
      return res;
    } catch (err) {
      showToast(err.message, "error", 4800);
      await pollRobotState();
      return null;
    }
  }

  function renderRobotState(st) {
    rState.robot = st;
    const mode = st.mode || "sim";
    const isLive = mode === "live";
    const torque = Boolean(st.torque_enabled);
    const estop = Boolean(st.estop_active);
    const alive = Boolean(st.ros_node_alive);

    if (rState.slidersBuiltMode !== mode) {
      buildSliders(mode);
    }

    // Update 3D model (preserve actively dragged joint in Sim mode to avoid visual jitter)
    if (rState.viewer && st.joint_positions) {
      if (!isLive && rState.draggingJoint) {
        const filtered = { ...st.joint_positions };
        delete filtered[rState.draggingJoint];
        rState.viewer.setJointPositions(filtered);
      } else {
        rState.viewer.setJointPositions(st.joint_positions);
      }
    }

    // Topbar E-Stop & Banner
    $("estop-banner").classList.toggle("hidden", !estop);
    $("btn-estop").classList.toggle("active-estop", estop);

    // Mode & ROS badges
    const mBadge = $("robot-mode-badge");
    if (estop) {
      mBadge.className = "badge badge-red";
      mBadge.textContent = "E-STOP AKTIF";
    } else if (isLive) {
      mBadge.className = torque ? "badge badge-green" : "badge badge-gold";
      mBadge.textContent = torque ? "LIVE · TORQUE ON" : "LIVE · TORQUE OFF";
    } else {
      mBadge.className = "badge badge-gold";
      mBadge.textContent = st.demo_running ? "SIMULASI · DEMO" : "SIMULASI 3D";
    }

    const onlineIds = Array.isArray(st.online_ids) ? st.online_ids : [];
    const rBadge = $("robot-ros-badge");
    rBadge.className = alive ? "badge badge-green" : "badge badge-red";
    rBadge.textContent = alive
      ? `ROS 2 OK${st.openrb_connected ? ` · ${onlineIds.length}/8 Servo` : ""}`
      : "ROS 2 Offline";

    // Mode toggle buttons
    $("btn-mode-sim").classList.toggle("active", !isLive);
    $("btn-mode-live").classList.toggle("active", isLive);

    // Torque button
    const tBtn = $("btn-torque");
    tBtn.textContent = torque ? "Torque: ON" : "Torque: OFF";
    tBtn.className = `btn btn-sm ${torque ? "btn-torque-on" : "btn-torque-off"}`;
    tBtn.disabled = !isLive || estop || !alive;

    // Presets & Demo lock in Live
    $("btn-pose-ready").disabled = isLive || estop || !alive;
    const dBtn = $("btn-demo-toggle");
    dBtn.textContent = st.demo_running ? "Stop Demo" : "Demo 3D";
    dBtn.disabled = isLive || estop || !alive;
    $("btn-pose-home").disabled = estop || !alive || (isLive && !torque);

    // Speed buttons (highlight single closest preset)
    const curSpd = Number(st.profile_velocity || 30);
    const spdBtns = Array.from(document.querySelectorAll(".spd-btn"));
    let closestBtn = null;
    let bestDiff = Infinity;
    for (const b of spdBtns) {
      const diff = Math.abs(Number(b.dataset.speed) - curSpd);
      if (diff < bestDiff) {
        bestDiff = diff;
        closestBtn = b;
      }
    }
    spdBtns.forEach((b) => b.classList.toggle("active", b === closestBtn));

    // Status message line
    const infoLine = $("robot-info-line");
    if (st.last_error) {
      infoLine.textContent = `⚠ ${st.last_error}`;
      infoLine.style.color = "#ffb4b4";
    } else if (st.last_info) {
      infoLine.textContent = st.last_info;
      infoLine.style.color = "";
    }

    // Update sliders values & enable/disable state
    const onlineSet = new Set(onlineIds);
    const posMap = st.joint_positions || {};
    const servosById = new Map((st.servos || []).map((s) => [s.id, s]));
    const nowMs = Date.now();

    if (rState.meta && rState.meta.joints) {
      for (const j of rState.meta.joints) {
        const sld = $(`jsld-${j.urdf_name}`);
        const lbl = $(`jval-${j.urdf_name}`);
        const row = document.querySelector(`[data-joint-row="${j.urdf_name}"]`);
        if (!sld || !row) continue;

        const servoInfo = servosById.get(j.id);
        const isOnline = onlineSet.has(j.id);
        const disabled = estop || !alive || (isLive && (!isOnline || !torque || (servoInfo && servoInfo.wrapped)));
        sld.disabled = disabled;
        row.querySelectorAll(".step-btn").forEach((b) => (b.disabled = disabled));
        row.classList.toggle("joint-offline", isLive && !isOnline);

        if (isLive && !isOnline) {
          if (lbl) lbl.textContent = "Offline";
          continue;
        }

        if (rState.draggingJoint !== j.urdf_name && typeof posMap[j.urdf_name] === "number") {
          const deg = radToDeg(posMap[j.urdf_name]);
          const held = nowMs < (rState.holdUntil[j.urdf_name] || 0);
          if (!held) {
            sld.value = String(Math.max(parseFloat(sld.min), Math.min(parseFloat(sld.max), deg)));
          }
          if (lbl) {
            if (isLive && servoInfo && servoInfo.servo_deg !== null) {
              lbl.textContent = `${deg.toFixed(1)}° (${servoInfo.servo_deg.toFixed(0)}°)`;
            } else if (!held) {
              lbl.textContent = `${deg.toFixed(1)}°`;
            }
          }
        }
      }
    }

    // Render Status Servo sub-tab only when visible (in-place DOM update for touchscreen safety)
    if (rState.armTab === "status") {
      renderServoStatusTable(st);
    }

    // Update Perangkat tab live pieces (ID chips + OpenRB status + VU meter)
    renderOpenRBStatus(st);
    renderVuMeter(st.audio || {});

    // Notify Teaching & other modules without duplicate polling
    window.dispatchEvent(new CustomEvent("gamelanku:robot-state", { detail: st }));
  }

  function renderServoStatusTable(st) {
    const wrap = $("servo-status-list");
    if (!wrap || !st) return;
    const servos = st.servos || [];
    if (!servos.length) {
      if (rState.servoRowsBuilt || !wrap.children.length) {
        rState.servoRowsBuilt = false;
        wrap.innerHTML = `<div class="empty-state">Node ROS 2 belum mengirim telemetri servo.</div>`;
      }
      return;
    }

    if (!rState.servoRowsBuilt) {
      wrap.innerHTML = servos
        .map(
          (s) => `
          <div class="servo-st-row" data-servo-row-id="${s.id}">
            <div class="servo-st-left">
              <div class="servo-st-title"><strong>ID ${s.id}</strong> ${escapeHtml(s.model)} · ${escapeHtml(s.label)}</div>
              <div class="servo-st-meta mono" id="sst-meta-${s.id}">—</div>
            </div>
            <div class="servo-st-right">
              <span class="badge badge-muted" id="sst-badge-${s.id}">OFF</span>
              <button type="button" class="btn btn-outline btn-xs" id="sst-reboot-${s.id}" data-reboot-id="${s.id}" disabled>Reboot</button>
            </div>
          </div>
        `
        )
        .join("");
      rState.servoRowsBuilt = true;
    }

    for (const s of servos) {
      const metaEl = $(`sst-meta-${s.id}`);
      const badgeEl = $(`sst-badge-${s.id}`);
      const btnEl = $(`sst-reboot-${s.id}`);
      if (metaEl) {
        metaEl.textContent = s.online
          ? `${s.servo_deg ?? "—"}° · ${s.voltage_v ?? "—"}V · ${s.temp_c ?? "—"}°C · ${s.current_ma ?? 0}mA`
          : "Tidak terdeteksi di bus";
      }
      if (badgeEl) {
        if (s.wrapped) {
          badgeEl.className = "badge badge-red";
          badgeEl.textContent = "WRAP";
        } else if (s.hw_error) {
          badgeEl.className = "badge badge-red";
          badgeEl.textContent = `ERR ${s.hw_error}`;
        } else if (s.online) {
          badgeEl.className = "badge badge-green";
          badgeEl.textContent = `ON · M${s.mode}`;
        } else {
          badgeEl.className = "badge badge-muted";
          badgeEl.textContent = "OFF";
        }
      }
      if (btnEl) {
        btnEl.disabled = !(st.openrb_connected && !st.torque_enabled && s.online);
      }
    }
  }

  function renderOpenRBStatus(st) {
    const onlineIds = Array.isArray(st.online_ids) ? st.online_ids : [];
    const chips = $("openrb-id-chips");
    if (chips) {
      const online = new Set(onlineIds);
      chips.innerHTML = [1, 2, 3, 4, 5, 6, 7, 8]
        .map((id) => `<span class="id-chip ${online.has(id) ? "online" : ""}">ID ${id}</span>`)
        .join("");
    }
    const msg = $("openrb-conn-msg");
    if (msg) {
      msg.textContent = st.openrb_connected
        ? `Terhubung: ${st.openrb_port} (${st.openrb_baudrate} bps) · ${onlineIds.length}/8 servo online`
        : st.last_error || "Status: OpenRB-150 belum terhubung (Mode Simulasi aktif)";
    }
    const discBtn = $("btn-openrb-disconnect");
    if (discBtn) discBtn.classList.toggle("hidden", !st.openrb_connected);
    const scanBtn = $("btn-openrb-scan");
    if (scanBtn) scanBtn.disabled = !st.openrb_connected || st.torque_enabled;
  }

  function renderVuMeter(audio) {
    const bar = $("vu-bar");
    const txt = $("vu-readout");
    const btn = $("btn-audio-monitor");
    const msg = $("audio-status-msg");
    if (!bar || !txt || !btn) return;
    const active = Boolean(audio.active);
    const pct = Math.max(0, Math.min(100, Number(audio.peak_pct || 0)));
    bar.style.width = `${active ? pct : 0}%`;
    bar.classList.toggle("clipping", Boolean(audio.clipping));
    txt.textContent = active ? `${Number(audio.rms_db || -96).toFixed(1)} dB (${pct.toFixed(0)}%)` : "— dB";
    btn.textContent = active ? "Stop Uji Input" : "Uji Level Input";
    btn.classList.toggle("btn-danger-text", active);
    if (audio.error) {
      msg.textContent = `⚠ ${audio.error}`;
    } else if (active) {
      msg.textContent = audio.clipping
        ? `⚠ CLIPPING di ${audio.device}! Turunkan gain Teyun Q12.`
        : `Memantau input live: ${audio.device}`;
    } else {
      msg.textContent = `Siap uji input audio (${rState.devices?.config?.audio?.capture_device || "belum dipilih"}).`;
    }
  }

  async function refreshDevices() {
    try {
      const data = await api("/api/devices");
      rState.devices = data;
      const cfg = data.config || {};
      if (!rState.selectedPort && cfg.openrb?.port) rState.selectedPort = cfg.openrb.port;
      rState.selectedBaud = Number(cfg.openrb?.baudrate || 1000000);

      document.querySelectorAll("[data-baud]").forEach((b) => {
        b.classList.toggle("active", Number(b.dataset.baud) === rState.selectedBaud);
      });

      const ports = data.serial_ports || [];
      const plist = $("serial-port-list");
      if (!ports.length) {
        rState.selectedPort = "";
        plist.innerHTML = `<div class="empty-state">Belum ada perangkat USB serial tercolok (/dev/ttyACM* / ttyUSB*). Colok OpenRB-150 lalu tekan Pindai USB.</div>`;
      } else {
        const hasMatch = ports.some((p) => p.path === rState.selectedPort || p.real_path === rState.selectedPort);
        if (!hasMatch) {
          rState.selectedPort = ports[0].path;
        }
        plist.innerHTML = ports
          .map((p) => {
            const sel = p.path === rState.selectedPort || p.real_path === rState.selectedPort;
            return `
              <button type="button" class="dev-row ${sel ? "selected" : ""}" data-port="${escapeHtml(p.path)}">
                <div class="dev-row-main">
                  <div class="dev-row-title">
                    ${escapeHtml(p.label)}
                    ${p.is_openrb_hint ? `<span class="badge badge-gold">OpenRB</span>` : ""}
                  </div>
                  <div class="dev-row-sub mono">${escapeHtml(p.short_name)} · ${escapeHtml(p.path)}</div>
                </div>
                <span class="badge ${sel ? "badge-green" : "badge-muted"}">${sel ? "Dipilih" : "Pilih"}</span>
              </button>
            `;
          })
          .join("");
        plist.querySelectorAll("[data-port]").forEach((btn) => {
          btn.addEventListener("click", () => {
            rState.selectedPort = btn.dataset.port;
            plist.querySelectorAll("[data-port]").forEach((x) => {
              const s = x.dataset.port === rState.selectedPort;
              x.classList.toggle("selected", s);
              const bd = x.querySelector(".badge:last-child");
              if (bd) {
                bd.className = `badge ${s ? "badge-green" : "badge-muted"}`;
                bd.textContent = s ? "Dipilih" : "Pilih";
              }
            });
          });
        });
      }

      // Audio selects
      const selIn = $("select-audio-in");
      const selOut = $("select-audio-out");
      const capList = data.audio?.capture || [];
      const playList = data.audio?.playback || [];
      const savedIn = cfg.audio?.capture_device || "";
      const savedOut = cfg.audio?.playback_device || "";

      selIn.innerHTML =
        `<option value="">— Pilih USB Sound Card Input —</option>` +
        capList
          .map((d) => `<option value="${escapeHtml(d.device)}" ${d.device === savedIn ? "selected" : ""}>${d.is_usb ? "[USB] " : ""}${escapeHtml(d.label)} (${escapeHtml(d.device)})</option>`)
          .join("");
      selOut.innerHTML =
        `<option value="">— Pilih Output Audio —</option>` +
        playList
          .map((d) => `<option value="${escapeHtml(d.device)}" ${d.device === savedOut ? "selected" : ""}>${d.is_usb ? "[USB] " : ""}${escapeHtml(d.label)} (${escapeHtml(d.device)})</option>`)
          .join("");
    } catch (err) {
      showToast(`Gagal pindai perangkat: ${err.message}`, "error");
    }
  }

  async function pollRobotState() {
    if (rState.pollInFlight) return;
    rState.pollInFlight = true;
    try {
      const st = await api("/api/robot/state");
      renderRobotState(st);
    } catch (err) {
      console.warn("robot state poll error", err);
    } finally {
      rState.pollInFlight = false;
    }
  }

  function schedulePolling() {
    clearInterval(rState.pollTimer);
    const fast = rState.activeTab === "home" || rState.activeTab === "teaching" || rState.activeTab === "devices";
    rState.pollTimer = setInterval(pollRobotState, fast ? 200 : 1200);
  }

  function mountViewportForTab(tab) {
    const vp = $("robot-3d-viewport");
    const targetHost = tab === "teaching" ? $("teach-3d-host") : $("home-3d-host");
    if (vp && targetHost && vp.parentElement !== targetHost) {
      targetHost.appendChild(vp);
    }
    if (rState.viewer && (tab === "home" || tab === "teaching")) {
      setTimeout(() => rState.viewer.resize(), 45);
    }
  }

  async function initRobotModule() {
    try {
      rState.meta = await api("/api/robot/meta");
      buildSliders("sim");
      const vp = $("robot-3d-viewport");
      rState.viewer = new window.GamelankuViewer3D(vp);
      await rState.viewer.init(rState.meta);
      window.addEventListener("resize", () => rState.viewer && rState.viewer.resize());
    } catch (err) {
      const vp = $("robot-3d-viewport");
      if (vp) vp.innerHTML = `<div class="empty-state">Gagal memuat 3D Viewer: ${escapeHtml(err.message)}</div>`;
    }

    await pollRobotState();
    await refreshDevices();
    schedulePolling();
  }

  // Bind UI events
  $("btn-estop").addEventListener("click", () => sendRobotCmd({ cmd: "estop" }));
  $("btn-clear-estop").addEventListener("click", () => sendRobotCmd({ cmd: "clear_estop" }));

  document.querySelectorAll(".cam-btn").forEach((btn) => {
    btn.addEventListener("click", () => {
      if (!rState.viewer) return;
      const c = btn.dataset.cam;
      if (c === "zoom-in") rState.viewer.zoomBy(0.86);
      else if (c === "zoom-out") rState.viewer.zoomBy(1.16);
      else {
        rState.viewer.setCameraPreset(c);
        document.querySelectorAll(".cam-btn[data-cam='front'],.cam-btn[data-cam='iso'],.cam-btn[data-cam='side']").forEach((x) => {
          x.classList.toggle("active", x === btn);
        });
      }
    });
  });

  document.querySelectorAll("[data-robot-mode]").forEach((btn) => {
    btn.addEventListener("click", () => {
      const target = btn.dataset.robotMode;
      const cur = rState.robot?.mode || "sim";
      if (target === cur) return;
      if (cur === "live" && target === "sim" && rState.robot?.torque_enabled) {
        openConfirm(
          "Kembali ke Mode Simulasi?",
          "Torque servo fisik akan dimatikan (Torque OFF) sebelum beralih ke Mode Simulasi.",
          () => sendRobotCmd({ cmd: "set_mode", mode: "sim" })
        );
        return;
      }
      sendRobotCmd({ cmd: "set_mode", mode: target });
    });
  });

  $("btn-torque").addEventListener("click", () => {
    const turningOn = !Boolean(rState.robot?.torque_enabled);
    if (turningOn) {
      openConfirm(
        "Aktifkan Torque Servo Fisik?",
        "Servo yang online akan mengunci posisi saat ini (Mode 5 arus terbatas). Pastikan tangan & area sekitar lengan aman.",
        () => sendRobotCmd({ cmd: "set_torque", enabled: true })
      );
    } else {
      sendRobotCmd({ cmd: "set_torque", enabled: false });
    }
  });

  $("btn-pose-home").addEventListener("click", () => {
    if (rState.robot?.mode === "live") {
      openConfirm(
        "Gerakkan Lengan Fisik ke Home (θ₀)?",
        "Seluruh servo online akan bergerak pelan ke posisi awal kalibrasi (θ₀). Pastikan jalur lengan bebas hambatan.",
        () => sendRobotCmd({ cmd: "go_pose", pose: "home" })
      );
    } else {
      sendRobotCmd({ cmd: "go_pose", pose: "home" });
    }
  });

  $("btn-pose-ready").addEventListener("click", () => sendRobotCmd({ cmd: "go_pose", pose: "ready" }));

  $("btn-demo-toggle").addEventListener("click", () => {
    const running = Boolean(rState.robot?.demo_running);
    sendRobotCmd({ cmd: "demo", action: running ? "stop" : "start" });
  });

  document.querySelectorAll(".spd-btn").forEach((btn) => {
    btn.addEventListener("click", async () => {
      const res = await sendRobotCmd({ cmd: "set_speed", profile_velocity: Number(btn.dataset.speed) }, false);
      if (res && res.ok) showToast(`Kecepatan disetel (${btn.textContent})`, "ok", 1800);
    });
  });

  document.querySelectorAll("[data-arm-tab]").forEach((btn) => {
    btn.addEventListener("click", () => {
      rState.armTab = btn.dataset.armTab;
      document.querySelectorAll("[data-arm-tab]").forEach((x) => x.classList.toggle("active", x === btn));
      document.querySelectorAll(".arm-pane").forEach((p) => p.classList.toggle("active", p.id === `arm-pane-${rState.armTab}`));
      if (rState.armTab === "status" && rState.robot) {
        renderServoStatusTable(rState.robot);
      }
    });
  });

  // Single delegated click listener for Reboot buttons (touchscreen-safe)
  const servoStatusWrap = $("servo-status-list");
  if (servoStatusWrap) {
    servoStatusWrap.addEventListener("click", (e) => {
      const btn = e.target.closest("[data-reboot-id]");
      if (!btn || btn.disabled) return;
      const sid = Number(btn.dataset.rebootId);
      openConfirm(
        `Reboot Servo ID ${sid}?`,
        `Servo ID ${sid} akan di-restart dan dikonfigurasi ulang (Mode 5 / kecepatan aman). Pastikan Torque OFF.`,
        () => sendRobotCmd({ cmd: "reboot_servo", id: sid })
      );
    });
  }

  // Perangkat tab bindings
  $("btn-refresh-usb").addEventListener("click", () => refreshDevices());
  $("btn-refresh-audio").addEventListener("click", () => refreshDevices());

  document.querySelectorAll("[data-baud]").forEach((btn) => {
    btn.addEventListener("click", () => {
      rState.selectedBaud = Number(btn.dataset.baud);
      document.querySelectorAll("[data-baud]").forEach((x) => x.classList.toggle("active", x === btn));
    });
  });

  $("btn-openrb-connect").addEventListener("click", async () => {
    if (!rState.selectedPort) {
      showToast("Pilih port USB OpenRB-150 terlebih dahulu.", "error");
      return;
    }
    try {
      await api("/api/devices/save", {
        method: "POST",
        body: JSON.stringify({ openrb_port: rState.selectedPort, openrb_baudrate: rState.selectedBaud }),
      });
      await sendRobotCmd({ cmd: "connect_openrb", port: rState.selectedPort, baudrate: rState.selectedBaud });
    } catch (err) {
      showToast(err.message, "error", 4500);
    }
  });

  $("btn-openrb-disconnect").addEventListener("click", () => sendRobotCmd({ cmd: "disconnect_openrb" }));
  $("btn-openrb-scan").addEventListener("click", () => sendRobotCmd({ cmd: "scan_servos" }));

  $("btn-audio-save").addEventListener("click", async () => {
    try {
      const res = await api("/api/devices/save", {
        method: "POST",
        body: JSON.stringify({
          audio_capture: $("select-audio-in").value,
          audio_playback: $("select-audio-out").value,
        }),
      });
      showToast(res.message || "Audio tersimpan", "ok");
      await refreshDevices();
    } catch (err) {
      showToast(err.message, "error");
    }
  });

  $("btn-audio-monitor").addEventListener("click", () => {
    const active = Boolean(rState.robot?.audio?.active);
    const dev = $("select-audio-in").value;
    if (!active && !dev) {
      showToast("Pilih USB Sound Card Input terlebih dahulu.", "error");
      return;
    }
    sendRobotCmd({ cmd: "audio_monitor", enabled: !active, device: dev }, false);
  });

  window.addEventListener("gamelanku:tab", (e) => {
    rState.activeTab = e.detail.tab;
    schedulePolling();
    if (rState.activeTab === "home" || rState.activeTab === "teaching") {
      mountViewportForTab(rState.activeTab);
    }
    if (rState.activeTab === "devices") {
      refreshDevices();
    }
  });

  window.GamelankuRobot = {
    getState: () => rState.robot,
    getMeta: () => rState.meta,
    sendCmd: sendRobotCmd,
    queueJointTarget,
    flushJointTargets,
  };

  initRobotModule();
})();
