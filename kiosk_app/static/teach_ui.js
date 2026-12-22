/* Dobot-Style Robot Teaching Pendant UI (Free-Drive + Jog + Waypoint Playback + JSON Export/Import) */
(() => {
  "use strict";

  const { api, showToast, openConfirm, escapeHtml } = window.GamelankuApp;
  const $ = (id) => document.getElementById(id);

  const QUICK_LABELS = [
    "Home",
    "B1 Hover", "B1 Pukul",
    "B2 Hover", "B2 Pukul",
    "B3 Hover", "B3 Pukul",
    "B4 Hover", "B4 Pukul",
    "B5 Hover", "B5 Pukul",
    "B6 Hover", "B6 Pukul",
    "B7 Hover", "B7 Pukul",
  ];

  const tState = {
    data: null,
    selectedIndex: 0,
    robot: null,
    meta: null,
    nameCb: null,
    jogBuilt: false,
    jogTargetRad: {},
    jogHoldUntil: {},
    lastModeKey: "",
  };

  function radToDeg(r) {
    return (r * 180) / Math.PI;
  }
  function degToRad(d) {
    return (d * Math.PI) / 180;
  }

  function activeProgram() {
    if (!tState.data || !Array.isArray(tState.data.programs)) return null;
    return (
      tState.data.programs.find((p) => p.id === tState.data.active_program_id) ||
      tState.data.programs[0] ||
      null
    );
  }

  function openNameModal(title, sub, defaultVal, cb) {
    tState.nameCb = cb;
    $("name-modal-title").textContent = title;
    $("name-modal-sub").textContent = sub;
    const inp = $("name-modal-input");
    inp.value = defaultVal || "";
    $("name-modal").classList.remove("hidden");
    setTimeout(() => inp.focus(), 40);
  }

  function closeNameModal() {
    tState.nameCb = null;
    $("name-modal").classList.add("hidden");
  }

  $("name-modal-cancel").addEventListener("click", closeNameModal);
  $("name-modal-ok").addEventListener("click", () => {
    const val = $("name-modal-input").value.trim();
    const cb = tState.nameCb;
    closeNameModal();
    if (cb && val) cb(val);
  });
  $("name-modal-input").addEventListener("keydown", (e) => {
    if (e.key === "Enter") $("name-modal-ok").click();
    if (e.key === "Escape") closeNameModal();
  });

  function buildQuickChips() {
    const wrap = $("teach-label-chips");
    if (!wrap) return;
    wrap.innerHTML = QUICK_LABELS.map(
      (lbl) => `<button type="button" class="t-chip" data-chip="${escapeHtml(lbl)}">${escapeHtml(lbl)}</button>`
    ).join("");
    wrap.addEventListener("click", (e) => {
      const btn = e.target.closest("[data-chip]");
      if (!btn) return;
      $("teach-pt-name").value = btn.dataset.chip;
    });
  }

  function ensureJogJointSelect() {
    if (tState.jogBuilt) return;
    const meta = window.GamelankuRobot && window.GamelankuRobot.getMeta();
    if (!meta || !meta.joints || !meta.joints.length) return;
    tState.meta = meta;
    const sel = $("teach-jog-joint");
    if (!sel) return;
    sel.innerHTML = meta.joints
      .map(
        (j) =>
          `<option value="${escapeHtml(j.urdf_name)}">ID ${j.id} · ${escapeHtml(j.label)} (${escapeHtml(j.model)})</option>`
      )
      .join("");
    tState.jogBuilt = true;
    updateJogReadout();
  }

  function updateJogReadout() {
    const sel = $("teach-jog-joint");
    const lbl = $("teach-jog-val");
    if (!sel || !lbl || !tState.robot) return;
    const jn = sel.value;
    if (Date.now() < (tState.jogHoldUntil[jn] || 0) && typeof tState.jogTargetRad[jn] === "number") {
      lbl.textContent = `${radToDeg(tState.jogTargetRad[jn]).toFixed(1)}°`;
      return;
    }
    const posMap = tState.robot.joint_positions || {};
    if (typeof posMap[jn] === "number") {
      lbl.textContent = `${radToDeg(posMap[jn]).toFixed(1)}°`;
    }
  }

  function formatPointAngles(jointsRad) {
    if (!jointsRad) return "—";
    const keys = [
      ["L1", "left_shoulder_swing_joint"],
      ["L4", "left_shoulder_pitch_joint"],
      ["L2", "left_elbow_pitch_joint"],
      ["L3", "left_wrist_pitch_joint"],
      ["R5", "right_shoulder_swing_joint"],
      ["R6", "right_shoulder_pitch_joint"],
      ["R7", "right_elbow_pitch_joint"],
      ["R8", "right_wrist_pitch_joint"],
    ];
    return keys
      .map(([tag, k]) => `${tag}:${radToDeg(Number(jointsRad[k] || 0)).toFixed(0)}°`)
      .join(" ");
  }

  function renderProgramSelector() {
    const sel = $("teach-prog-select");
    if (!sel || !tState.data) return;
    const cur = activeProgram();
    sel.innerHTML = (tState.data.programs || [])
      .map(
        (p) =>
          `<option value="${escapeHtml(p.id)}" ${cur && p.id === cur.id ? "selected" : ""}>${escapeHtml(p.name)} (${(p.points || []).length})</option>`
      )
      .join("");
  }

  function renderPointList() {
    const wrap = $("teach-point-list");
    const prog = activeProgram();
    if (!wrap) return;
    const pts = (prog && prog.points) || [];
    $("teach-pt-count").textContent = String(pts.length);

    if (!pts.length) {
      wrap.innerHTML = `<div class="empty-state">Program masih kosong. Arahkan robot lalu klik "+ Rekam Posisi Sekarang".</div>`;
      return;
    }

    if (tState.selectedIndex >= pts.length) tState.selectedIndex = pts.length - 1;
    if (tState.selectedIndex < 0) tState.selectedIndex = 0;

    wrap.innerHTML = pts
      .map(
        (pt, idx) => `
        <div class="teach-pt-row ${idx === tState.selectedIndex ? "selected" : ""}" data-pt-idx="${idx}">
          <div class="teach-pt-main">
            <div class="teach-pt-title">
              <span class="jid-pill">#${idx + 1}</span>
              <strong>${escapeHtml(pt.name)}</strong>
              <span class="badge badge-muted mono">V${pt.speed} · ${pt.delay_ms}ms</span>
            </div>
            <div class="teach-pt-angles mono">${formatPointAngles(pt.joints_rad)}</div>
          </div>
          <div class="teach-pt-actions">
            <button type="button" class="btn btn-xs btn-primary" data-pt-act="move" data-pt-idx="${idx}">Jalan</button>
            <button type="button" class="btn btn-xs btn-outline" data-pt-act="update" data-pt-idx="${idx}" title="Timpa dengan posisi robot saat ini">Timpa</button>
            <button type="button" class="btn btn-xs btn-outline" data-pt-act="up" data-pt-idx="${idx}" ${idx === 0 ? "disabled" : ""}>↑</button>
            <button type="button" class="btn btn-xs btn-outline" data-pt-act="down" data-pt-idx="${idx}" ${idx === pts.length - 1 ? "disabled" : ""}>↓</button>
            <button type="button" class="btn btn-xs btn-outline btn-danger-text" data-pt-act="del" data-pt-idx="${idx}">✕</button>
          </div>
        </div>
      `
      )
      .join("");

    syncPlayingHighlight();
  }

  function syncPlayingHighlight() {
    const pb = tState.robot && tState.robot.playback;
    const curProg = activeProgram();
    const sameProg = !pb || !pb.program_id || (curProg && pb.program_id === curProg.id);
    const playingIdx = pb && pb.running && sameProg ? pb.current_index : -1;
    const wrap = $("teach-point-list");
    if (!wrap) return;
    wrap.querySelectorAll(".teach-pt-row").forEach((row) => {
      const idx = Number(row.dataset.ptIdx);
      row.classList.toggle("is-playing", idx === playingIdx);
      row.classList.toggle("selected", idx === tState.selectedIndex);
    });
  }

  async function loadPrograms() {
    try {
      tState.data = await api("/api/teach/programs");
      renderProgramSelector();
      renderPointList();
    } catch (err) {
      showToast(`Gagal memuat program teaching: ${err.message}`, "error");
    }
  }

  async function persistPoints(points, toastMsg = "") {
    const prog = activeProgram();
    if (!prog) return;
    try {
      const res = await api("/api/teach/programs", {
        method: "POST",
        body: JSON.stringify({
          action: "save_points",
          program_id: prog.id,
          points,
        }),
      });
      tState.data = res.data;
      renderProgramSelector();
      renderPointList();
      $("teach-save-hint").textContent = `Tersimpan ${new Date().toLocaleTimeString("id-ID", { hour: "2-digit", minute: "2-digit", second: "2-digit" })}`;
      if (toastMsg) showToast(toastMsg, "ok", 2200);
    } catch (err) {
      showToast(err.message, "error");
    }
  }

  function snapshotCurrentJoints() {
    const st = tState.robot || (window.GamelankuRobot && window.GamelankuRobot.getState());
    const pos = (st && st.joint_positions) || {};
    const out = {};
    const meta = window.GamelankuRobot && window.GamelankuRobot.getMeta();
    const list = (meta && meta.joints) || [];
    for (const j of list) {
      const val = Number(pos[j.urdf_name] || 0);
      out[j.urdf_name] = Number.isFinite(val) ? Number(val.toFixed(5)) : 0;
    }
    return out;
  }

  function renderRobotTelemetry(st) {
    const modeKey = `${st.mode}|${st.torque_enabled}|${st.estop_active}`;
    if (modeKey !== tState.lastModeKey) {
      tState.lastModeKey = modeKey;
      tState.jogTargetRad = {};
      tState.jogHoldUntil = {};
    }
    tState.robot = st;
    ensureJogJointSelect();
    updateJogReadout();

    const isLive = st.mode === "live";
    const torque = Boolean(st.torque_enabled);
    const estop = Boolean(st.estop_active);
    const alive = Boolean(st.ros_node_alive);
    const pb = st.playback || {};

    const pill = $("teach-mode-pill");
    if (pill) {
      if (estop) {
        pill.className = "badge badge-red";
        pill.textContent = "E-STOP AKTIF";
      } else if (isLive) {
        pill.className = torque ? "badge badge-green" : "badge badge-gold";
        pill.textContent = torque ? "LIVE · TORQUE ON" : "LIVE · TANGAN BEBAS";
      } else {
        pill.className = "badge badge-gold";
        pill.textContent = "SIMULASI 3D";
      }
    }

    const fdBtn = $("btn-teach-freedrive");
    if (fdBtn) {
      fdBtn.disabled = !isLive || estop || !alive;
      if (!isLive) {
        fdBtn.textContent = "Tangan Bebas (Khusus Live)";
        fdBtn.className = "btn btn-sm btn-outline";
      } else if (torque) {
        fdBtn.textContent = "Aktifkan Tangan Bebas (Torque OFF)";
        fdBtn.className = "btn btn-sm btn-warn";
      } else {
        fdBtn.textContent = "Tangan Bebas AKTIF · Kunci Torsi";
        fdBtn.className = "btn btn-sm btn-torque-on";
      }
    }

    $("btn-teach-home").disabled = estop || !alive || (isLive && !torque);
    $("btn-teach-record").disabled = !alive;

    // Playback buttons
    const canMove = alive && !estop && (!isLive || torque);
    const running = Boolean(pb.running);
    const paused = Boolean(pb.paused);

    $("btn-teach-play").disabled = !canMove || (running && !paused);
    $("btn-teach-play").textContent = running && paused ? "▶ Lanjut" : "▶ Play";
    $("btn-teach-pause").disabled = !running || paused;
    $("btn-teach-stop").disabled = !running;
    $("btn-teach-prev").disabled = !canMove || running;
    $("btn-teach-next").disabled = !canMove || running;

    const jogDisabled = !canMove;
    document.querySelectorAll(".teach-jog-btn").forEach((b) => (b.disabled = jogDisabled));

    const pbEl = $("teach-pb-status");
    if (pbEl) {
      if (estop) {
        pbEl.textContent = "⚠ E-STOP AKTIF — Playback dihentikan & torsi diputus.";
      } else if (running) {
        const phaseTxt = paused ? "DIJEDA" : pb.phase === "dwelling" ? "Jeda di titik" : "Bergerak menuju";
        pbEl.textContent = `${phaseTxt}: [${(pb.current_index || 0) + 1}/${pb.total_steps || 0}] ${pb.current_name || ""}${pb.loop ? " (Loop)" : ""}`;
      } else if (isLive && !torque) {
        pbEl.textContent = "Mode Tangan Bebas: gerakkan lengan langsung pakai tangan, lalu klik '+ Rekam Posisi Sekarang'.";
      } else {
        pbEl.textContent = "Siap — Pilih titik lalu klik 'Jalan' / 'Prev-Next' atau tekan '▶ Play' untuk menjalankan urutan.";
      }
    }

    syncPlayingHighlight();
  }

  function runMoveToPoint(pt) {
    if (!pt || !window.GamelankuRobot) return;
    const st = tState.robot;
    if (st && st.mode === "live") {
      openConfirm(
        `Gerakkan Lengan Fisik ke "${pt.name}"?`,
        `Robot fisik akan bergerak menuju titik "${pt.name}" (kecepatan V${pt.speed}). Pastikan area sekitar bilah saron aman.`,
        () => window.GamelankuRobot.sendCmd({ cmd: "teach_move_to", point: pt })
      );
    } else {
      window.GamelankuRobot.sendCmd({ cmd: "teach_move_to", point: pt });
    }
  }

  // Event bindings
  $("teach-prog-select").addEventListener("change", async (e) => {
    try {
      const res = await api("/api/teach/programs", {
        method: "POST",
        body: JSON.stringify({ action: "select", program_id: e.target.value }),
      });
      tState.data = res.data;
      tState.selectedIndex = 0;
      renderPointList();
    } catch (err) {
      showToast(err.message, "error");
    }
  });

  $("btn-teach-new").addEventListener("click", () => {
    openNameModal("Buat Program Teaching Baru", "Nama program baru (mis. Gending Lancaran):", "", async (name) => {
      try {
        const res = await api("/api/teach/programs", {
          method: "POST",
          body: JSON.stringify({ action: "create", name }),
        });
        tState.data = res.data;
        tState.selectedIndex = 0;
        renderProgramSelector();
        renderPointList();
        showToast(res.message, "ok");
      } catch (err) {
        showToast(err.message, "error");
      }
    });
  });

  $("btn-teach-dup").addEventListener("click", () => {
    const cur = activeProgram();
    if (!cur) return;
    openNameModal("Duplikat Program Teaching", `Salin semua titik dari "${cur.name}" ke program baru:`, `${cur.name} (Salinan)`, async (name) => {
      try {
        const res = await api("/api/teach/programs", {
          method: "POST",
          body: JSON.stringify({ action: "create", name, copy_from_id: cur.id }),
        });
        tState.data = res.data;
        tState.selectedIndex = 0;
        renderProgramSelector();
        renderPointList();
        showToast(res.message, "ok");
      } catch (err) {
        showToast(err.message, "error");
      }
    });
  });

  $("btn-teach-del-prog").addEventListener("click", () => {
    const cur = activeProgram();
    if (!cur) return;
    openConfirm(
      `Hapus Program "${cur.name}"?`,
      "Seluruh titik posisi pada program ini akan dihapus permanen.",
      async () => {
        try {
          const res = await api("/api/teach/programs", {
            method: "POST",
            body: JSON.stringify({ action: "delete", program_id: cur.id }),
          });
          tState.data = res.data;
          tState.selectedIndex = 0;
          renderProgramSelector();
          renderPointList();
          showToast(res.message, "ok");
        } catch (err) {
          showToast(err.message, "error");
        }
      }
    );
  });

  $("btn-teach-export").addEventListener("click", () => {
    const cur = activeProgram();
    if (!cur) return;
    window.location.href = `/api/teach/export/${encodeURIComponent(cur.id)}`;
  });

  $("btn-teach-import").addEventListener("click", () => {
    $("teach-import-file").value = "";
    $("teach-import-file").click();
  });

  $("teach-import-file").addEventListener("change", async (e) => {
    const file = e.target.files && e.target.files[0];
    if (!file) return;
    try {
      const txt = await file.text();
      const parsed = JSON.parse(txt);
      const res = await api("/api/teach/import", {
        method: "POST",
        body: JSON.stringify(parsed),
      });
      tState.data = res.data;
      tState.selectedIndex = 0;
      renderProgramSelector();
      renderPointList();
      showToast(res.message || "Program berhasil diimpor", "ok");
    } catch (err) {
      showToast(`Gagal impor JSON: ${err.message}`, "error", 4500);
    }
  });

  $("btn-teach-freedrive").addEventListener("click", () => {
    if (!tState.robot || tState.robot.mode !== "live") return;
    const turningOn = !Boolean(tState.robot.torque_enabled);
    if (turningOn) {
      openConfirm(
        "Kunci Torsi Servo (Torque ON)?",
        "Servo online akan mengunci posisi saat ini agar siap menerima perintah Jog atau Playback.",
        () => window.GamelankuRobot.sendCmd({ cmd: "set_torque", enabled: true })
      );
    } else {
      window.GamelankuRobot.sendCmd({ cmd: "set_torque", enabled: false });
    }
  });

  $("btn-teach-home").addEventListener("click", () => {
    if (tState.robot && tState.robot.mode === "live") {
      openConfirm(
        "Gerakkan Lengan Fisik ke Home (θ₀)?",
        "Seluruh servo online akan bergerak ke posisi awal kalibrasi.",
        () => window.GamelankuRobot.sendCmd({ cmd: "go_pose", pose: "home" })
      );
    } else {
      window.GamelankuRobot.sendCmd({ cmd: "go_pose", pose: "home" });
    }
  });

  $("teach-jog-joint").addEventListener("change", updateJogReadout);

  document.querySelectorAll(".teach-jog-btn").forEach((btn) => {
    btn.addEventListener("click", () => {
      const sel = $("teach-jog-joint");
      if (!sel || !sel.value || !tState.robot || !window.GamelankuRobot) return;
      const jn = sel.value;
      const deltaDeg = Number(btn.dataset.tjog || 0);
      const now = Date.now();
      const baseRad =
        now < (tState.jogHoldUntil[jn] || 0) && typeof tState.jogTargetRad[jn] === "number"
          ? tState.jogTargetRad[jn]
          : Number((tState.robot.joint_positions || {})[jn] || 0);
      let nextDeg = radToDeg(baseRad) + deltaDeg;
      const metaJoint = tState.meta && (tState.meta.joints || []).find((j) => j.urdf_name === jn);
      if (metaJoint) {
        const isLive = tState.robot.mode === "live";
        const lo = Number(isLive ? metaJoint.live_min_deg : metaJoint.sim_min_deg);
        const hi = Number(isLive ? metaJoint.live_max_deg : metaJoint.sim_max_deg);
        nextDeg = Math.max(lo, Math.min(hi, nextDeg));
      }
      const nextRad = degToRad(nextDeg);
      tState.jogTargetRad[jn] = nextRad;
      tState.jogHoldUntil[jn] = now + 900;
      window.GamelankuRobot.queueJointTarget(jn, nextRad);
      window.GamelankuRobot.flushJointTargets();
      $("teach-jog-val").textContent = `${nextDeg.toFixed(1)}°`;
    });
  });

  $("btn-teach-record").addEventListener("click", async () => {
    const prog = activeProgram();
    if (!prog) return;
    const pts = [...(prog.points || [])];
    const nameInp = $("teach-pt-name");
    const name = (nameInp.value || "").trim() || `Titik ${pts.length + 1}`;
    const speed = Math.max(10, Math.min(120, Number($("teach-pt-speed").value || 30)));
    const delay_ms = Math.max(0, Math.min(30000, Number($("teach-pt-delay").value || 350)));
    const newPt = {
      name,
      joints_rad: snapshotCurrentJoints(),
      speed,
      delay_ms,
    };
    pts.push(newPt);
    tState.selectedIndex = pts.length - 1;
    nameInp.value = "";
    await persistPoints(pts, `Titik "${name}" direkam (#${pts.length}).`);
  });

  // Delegated click handler on waypoint table (touchscreen-safe)
  $("teach-point-list").addEventListener("click", async (e) => {
    const prog = activeProgram();
    if (!prog) return;
    const pts = [...(prog.points || [])];
    const btn = e.target.closest("[data-pt-act]");
    if (btn) {
      if (btn.disabled) return;
      const idx = Number(btn.dataset.ptIdx);
      const act = btn.dataset.ptAct;
      if (idx < 0 || idx >= pts.length) return;
      tState.selectedIndex = idx;

      if (act === "move") {
        syncPlayingHighlight();
        runMoveToPoint(pts[idx]);
      } else if (act === "update") {
        pts[idx] = { ...pts[idx], joints_rad: snapshotCurrentJoints() };
        await persistPoints(pts, `Titik #${idx + 1} "${pts[idx].name}" diperbarui dengan posisi saat ini.`);
      } else if (act === "up" && idx > 0) {
        [pts[idx - 1], pts[idx]] = [pts[idx], pts[idx - 1]];
        tState.selectedIndex = idx - 1;
        await persistPoints(pts);
      } else if (act === "down" && idx < pts.length - 1) {
        [pts[idx + 1], pts[idx]] = [pts[idx], pts[idx + 1]];
        tState.selectedIndex = idx + 1;
        await persistPoints(pts);
      } else if (act === "del") {
        const removed = pts[idx].name;
        pts.splice(idx, 1);
        await persistPoints(pts, `Titik "${removed}" dihapus.`);
      }
      return;
    }
    const row = e.target.closest(".teach-pt-row");
    if (row) {
      tState.selectedIndex = Number(row.dataset.ptIdx);
      syncPlayingHighlight();
    }
  });

  $("btn-teach-prev").addEventListener("click", () => {
    const prog = activeProgram();
    const pts = (prog && prog.points) || [];
    if (!pts.length) return;
    tState.selectedIndex = Math.max(0, tState.selectedIndex - 1);
    syncPlayingHighlight();
    runMoveToPoint(pts[tState.selectedIndex]);
  });

  $("btn-teach-next").addEventListener("click", () => {
    const prog = activeProgram();
    const pts = (prog && prog.points) || [];
    if (!pts.length) return;
    tState.selectedIndex = Math.min(pts.length - 1, tState.selectedIndex + 1);
    syncPlayingHighlight();
    runMoveToPoint(pts[tState.selectedIndex]);
  });

  $("btn-teach-play").addEventListener("click", () => {
    const pb = tState.robot && tState.robot.playback;
    if (pb && pb.running && pb.paused) {
      window.GamelankuRobot.sendCmd({ cmd: "teach_resume" });
      return;
    }
    const prog = activeProgram();
    const pts = (prog && prog.points) || [];
    if (!pts.length) {
      showToast("Program masih kosong. Rekam minimal 1 titik dulu.", "error");
      return;
    }
    const loop = Boolean($("teach-loop").checked);
    const payload = {
      cmd: "teach_play",
      program_id: prog.id,
      points: pts,
      start_index: 0,
      loop,
    };
    if (tState.robot && tState.robot.mode === "live") {
      openConfirm(
        `Jalankan Program Fisik "${prog.name}"?`,
        `Robot fisik akan menjalankan ${pts.length} titik secara berurutan${loop ? " (Loop berulang)" : ""}. Tekan E-STOP kapan saja untuk berhenti mendadak.`,
        () => window.GamelankuRobot.sendCmd(payload)
      );
    } else {
      window.GamelankuRobot.sendCmd(payload);
    }
  });

  $("btn-teach-pause").addEventListener("click", () => window.GamelankuRobot.sendCmd({ cmd: "teach_pause" }));
  $("btn-teach-stop").addEventListener("click", () => window.GamelankuRobot.sendCmd({ cmd: "teach_stop" }));

  window.addEventListener("gamelanku:robot-state", (e) => renderRobotTelemetry(e.detail));
  window.addEventListener("gamelanku:tab", (e) => {
    if (e.detail.tab === "teaching") {
      ensureJogJointSelect();
      loadPrograms();
    }
  });

  buildQuickChips();
  loadPrograms();
})();
