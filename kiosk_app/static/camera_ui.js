/* Sony IMX219 Camera Test Dashboard (Live MJPEG, WB, Contrast, Cahaya, Zoom, Gamma, Capture & Download) */
(() => {
  "use strict";

  const { api, showToast, openConfirm, escapeHtml } = window.GamelankuApp;
  const $ = (id) => document.getElementById(id);

  const cState = {
    activeTab: false,
    streaming: false,
    previewGen: 0,
    status: null,
    debounceTimer: null,
    pollTimer: null,
    retryTimer: null,
  };

  function formatBytes(n) {
    if (!n) return "0 B";
    if (n < 1024) return `${n} B`;
    if (n < 1024 * 1024) return `${(n / 1024).toFixed(1)} KB`;
    return `${(n / (1024 * 1024)).toFixed(2)} MB`;
  }

  function updateLanBadge() {
    const el = $("cam-lan-badge");
    if (!el) return;
    const host = window.location.hostname;
    const port = window.location.port || "8080";
    if (host && host !== "127.0.0.1" && host !== "localhost") {
      el.textContent = `http://${host}:${port}`;
      return;
    }
    const pillIp = $("pill-ip");
    const m = pillIp && pillIp.textContent.match(/(\d+\.\d+\.\d+\.\d+)/);
    el.textContent = m ? `http://${m[1]}:${port}` : `LAN :${port}`;
  }

  function applySettingsToControls(s) {
    if (!s) return;
    $("cam-source").value = s.source || "auto";
    $("cam-resolution").value = s.resolution || "1280x720";
    $("cam-wb-mode").value = s.wb_mode || "auto";
    $("cam-wb-manual-box").classList.toggle("hidden", s.wb_mode !== "custom");

    $("cam-wb-red").value = String(s.wb_red ?? 1.8);
    $("cam-wb-red-val").textContent = Number(s.wb_red ?? 1.8).toFixed(2);
    $("cam-wb-blue").value = String(s.wb_blue ?? 1.6);
    $("cam-wb-blue-val").textContent = Number(s.wb_blue ?? 1.6).toFixed(2);

    $("cam-contrast").value = String(s.contrast ?? 1.0);
    $("cam-contrast-val").textContent = Number(s.contrast ?? 1.0).toFixed(2);

    $("cam-gamma").value = String(s.gamma ?? 1.0);
    $("cam-gamma-val").textContent = Number(s.gamma ?? 1.0).toFixed(2);

    $("cam-brightness").value = String(s.brightness ?? 0.0);
    $("cam-brightness-val").textContent = Number(s.brightness ?? 0.0).toFixed(2);

    $("cam-ev").value = String(s.exposure_ev ?? 0.0);
    $("cam-ev-val").textContent = Number(s.exposure_ev ?? 0.0).toFixed(1);

    const ae = s.ae_enable !== false;
    $("cam-ae-enable").checked = ae;
    $("cam-manual-exp-box").classList.toggle("hidden", ae);

    $("cam-exp-us").value = String(s.exposure_us ?? 15000);
    $("cam-exp-us-val").textContent = String(s.exposure_us ?? 15000);
    $("cam-gain").value = String(s.analogue_gain ?? 2.0);
    $("cam-gain-val").textContent = Number(s.analogue_gain ?? 2.0).toFixed(2);

    $("cam-zoom").value = String(s.zoom ?? 1.0);
    $("cam-zoom-val").textContent = `${Number(s.zoom ?? 1.0).toFixed(1)}×`;
    $("cam-pan-x").value = String(s.pan_x ?? 0.0);
    $("cam-pan-x-val").textContent = Number(s.pan_x ?? 0.0).toFixed(2);
    $("cam-pan-y").value = String(s.pan_y ?? 0.0);
    $("cam-pan-y-val").textContent = Number(s.pan_y ?? 0.0).toFixed(2);

    $("cam-hflip").checked = Boolean(s.hflip);
    $("cam-vflip").checked = Boolean(s.vflip);
  }

  function collectSettingsFromControls() {
    return {
      source: $("cam-source").value,
      resolution: $("cam-resolution").value,
      wb_mode: $("cam-wb-mode").value,
      wb_red: Number($("cam-wb-red").value),
      wb_blue: Number($("cam-wb-blue").value),
      contrast: Number($("cam-contrast").value),
      gamma: Number($("cam-gamma").value),
      brightness: Number($("cam-brightness").value),
      exposure_ev: Number($("cam-ev").value),
      ae_enable: Boolean($("cam-ae-enable").checked),
      exposure_us: Number($("cam-exp-us").value),
      analogue_gain: Number($("cam-gain").value),
      zoom: Number($("cam-zoom").value),
      pan_x: Number($("cam-pan-x").value),
      pan_y: Number($("cam-pan-y").value),
      hflip: Boolean($("cam-hflip").checked),
      vflip: Boolean($("cam-vflip").checked),
    };
  }

  function renderCameraStatus(st, syncInputs = false) {
    cState.status = st;
    if (!st) return;

    const bdg = $("cam-backend-badge");
    const fps = $("cam-fps-badge");
    const btn = $("btn-cam-toggle");
    const hint = $("cam-csi-hint");

    if (st.running) {
      if (st.active_backend === "libcamera" || st.active_backend === "csi_imx219") {
        bdg.className = "badge badge-green";
        bdg.textContent = `${st.active_camera || "Sony IMX219 CSI"}`;
      } else if (st.active_backend === "v4l2") {
        bdg.className = "badge badge-green";
        bdg.textContent = `USB · ${st.active_camera || "V4L2"}`;
      } else {
        bdg.className = "badge badge-gold";
        bdg.textContent = "POLA UJI (SIMULASI)";
      }
      fps.textContent = `${Number(st.fps || 0).toFixed(1)} FPS`;
      btn.textContent = "Stop Preview";
      btn.className = "btn btn-sm btn-outline btn-danger-text";
    } else {
      bdg.className = "badge badge-muted";
      bdg.textContent = "IDLE (HEMAT RAM)";
      fps.textContent = "0 FPS";
      btn.textContent = "Mulai Preview";
      btn.className = "btn btn-sm btn-primary";
    }

    if (hint) {
      hint.textContent = st.last_error ? `⚠ ${st.last_error}` : st.csi_hint || "";
    }

    if (syncInputs && st.settings) {
      applySettingsToControls(st.settings);
    }
  }

  function attachStream() {
    const img = $("cam-stream-img");
    const ph = $("cam-placeholder");
    if (!img || !ph) return;
    clearTimeout(cState.retryTimer);
    cState.streaming = true;
    img.src = `/api/camera/stream.mjpg?t=${Date.now()}`;
    img.classList.remove("hidden");
    ph.classList.add("hidden");
  }

  function detachStream() {
    const img = $("cam-stream-img");
    const ph = $("cam-placeholder");
    clearTimeout(cState.retryTimer);
    cState.streaming = false;
    if (img) {
      img.removeAttribute("src");
      img.classList.add("hidden");
    }
    if (ph) ph.classList.remove("hidden");
  }

  async function startPreview() {
    const gen = ++cState.previewGen;
    try {
      const res = await api("/api/camera/control", {
        method: "POST",
        body: JSON.stringify({ action: "start" }),
      });
      if (!cState.activeTab || gen !== cState.previewGen) {
        api("/api/camera/control", { method: "POST", body: JSON.stringify({ action: "stop" }) }).catch(() => {});
        return;
      }
      renderCameraStatus(res.status, true);
      attachStream();
    } catch (err) {
      if (cState.activeTab && gen === cState.previewGen) {
        showToast(`Gagal membuka kamera: ${err.message}`, "error");
      }
    }
  }

  async function stopPreview() {
    cState.previewGen++;
    detachStream();
    try {
      const res = await api("/api/camera/control", {
        method: "POST",
        body: JSON.stringify({ action: "stop" }),
      });
      renderCameraStatus(res.status, false);
    } catch (err) {
      console.warn("stop camera:", err);
    }
  }

  async function refreshCameraStatus(syncInputs = false) {
    try {
      const st = await api("/api/camera/status");
      renderCameraStatus(st, syncInputs);
    } catch (err) {
      console.warn("camera status error:", err);
    }
  }

  async function refreshPhotoGallery() {
    const wrap = $("cam-photo-gallery");
    if (!wrap) return;
    try {
      const res = await api("/api/camera/photos");
      const photos = res.photos || [];
      $("cam-photo-count").textContent = String(photos.length);
      if (!photos.length) {
        wrap.innerHTML = `<div class="empty-state">Belum ada foto tersimpan. Klik "📷 Tangkap Foto" untuk menyimpan gambar.</div>`;
        return;
      }
      wrap.innerHTML = photos
        .map(
          (p) => `
          <div class="cam-photo-card" data-photo="${escapeHtml(p.filename)}">
            <a href="/api/camera/photos/${encodeURIComponent(p.filename)}" target="_blank" title="Buka ukuran penuh">
              <img src="/api/camera/photos/${encodeURIComponent(p.filename)}" loading="lazy" alt="${escapeHtml(p.filename)}" />
            </a>
            <div class="cam-photo-meta">
              <div class="cam-photo-name mono" title="${escapeHtml(p.filename)}">${escapeHtml(p.filename)}</div>
              <div class="cam-photo-sub">${p.width || "?"}×${p.height || "?"} · ${formatBytes(p.size_bytes)}</div>
            </div>
            <div class="cam-photo-actions">
              <a class="btn btn-xs btn-primary" href="/api/camera/photos/${encodeURIComponent(p.filename)}?download=1" download="${escapeHtml(p.filename)}">⬇ Download</a>
              <button type="button" class="btn btn-xs btn-outline btn-danger-text" data-del-photo="${escapeHtml(p.filename)}">Hapus</button>
            </div>
          </div>
        `
        )
        .join("");
    } catch (err) {
      showToast(`Gagal memuat galeri: ${err.message}`, "error");
    }
  }

  function pushSettingsDebounced(immediate = false) {
    const body = collectSettingsFromControls();
    $("cam-wb-manual-box").classList.toggle("hidden", body.wb_mode !== "custom");
    $("cam-manual-exp-box").classList.toggle("hidden", body.ae_enable);

    clearTimeout(cState.debounceTimer);
    const send = async () => {
      const prevRes = cState.status && cState.status.settings && cState.status.settings.resolution;
      const prevSrc = cState.status && cState.status.settings && cState.status.settings.source;
      try {
        const res = await api("/api/camera/settings", {
          method: "POST",
          body: JSON.stringify(body),
        });
        renderCameraStatus(res.status, false);
        if (cState.streaming && res.status && res.status.running) {
          if (immediate || (prevRes && prevRes !== body.resolution) || (prevSrc && prevSrc !== body.source)) {
            attachStream();
          }
        }
      } catch (err) {
        showToast(`Gagal setel kamera: ${err.message}`, "error");
      }
    };
    if (immediate) send();
    else cState.debounceTimer = setTimeout(send, 85);
  }

  // Bind sliders & readouts
  const sliderBindings = [
    ["cam-wb-red", "cam-wb-red-val", (v) => Number(v).toFixed(2)],
    ["cam-wb-blue", "cam-wb-blue-val", (v) => Number(v).toFixed(2)],
    ["cam-contrast", "cam-contrast-val", (v) => Number(v).toFixed(2)],
    ["cam-gamma", "cam-gamma-val", (v) => Number(v).toFixed(2)],
    ["cam-brightness", "cam-brightness-val", (v) => Number(v).toFixed(2)],
    ["cam-ev", "cam-ev-val", (v) => Number(v).toFixed(1)],
    ["cam-exp-us", "cam-exp-us-val", (v) => String(Math.round(Number(v)))],
    ["cam-gain", "cam-gain-val", (v) => Number(v).toFixed(2)],
    ["cam-zoom", "cam-zoom-val", (v) => `${Number(v).toFixed(1)}×`],
    ["cam-pan-x", "cam-pan-x-val", (v) => Number(v).toFixed(2)],
    ["cam-pan-y", "cam-pan-y-val", (v) => Number(v).toFixed(2)],
  ];
  for (const [id, valId, fmt] of sliderBindings) {
    const el = $(id);
    if (!el) continue;
    el.addEventListener("input", () => {
      const lbl = $(valId);
      if (lbl) lbl.textContent = fmt(el.value);
      pushSettingsDebounced(false);
    });
  }

  ["cam-source", "cam-resolution", "cam-wb-mode", "cam-ae-enable", "cam-hflip", "cam-vflip"].forEach((id) => {
    const el = $(id);
    if (!el) return;
    el.addEventListener("change", () => {
      const needRestart = id === "cam-source" || id === "cam-resolution";
      pushSettingsDebounced(needRestart);
    });
  });

  $("btn-cam-toggle").addEventListener("click", () => {
    if (cState.streaming || (cState.status && cState.status.running)) {
      stopPreview();
    } else {
      startPreview();
    }
  });

  $("btn-cam-rescan").addEventListener("click", async () => {
    try {
      const res = await api("/api/camera/control", {
        method: "POST",
        body: JSON.stringify({ action: "rescan" }),
      });
      renderCameraStatus(res.status, true);
      if (cState.streaming) attachStream();
      showToast("Pemindaian kamera selesai.", "ok", 2200);
    } catch (err) {
      showToast(err.message, "error");
    }
  });

  $("btn-cam-reset").addEventListener("click", async () => {
    try {
      const res = await api("/api/camera/control", {
        method: "POST",
        body: JSON.stringify({ action: "reset_settings" }),
      });
      renderCameraStatus(res.status, true);
      if (cState.streaming) attachStream();
      showToast("Pengaturan kamera dikembalikan ke default.", "ok", 2200);
    } catch (err) {
      showToast(err.message, "error");
    }
  });

  $("btn-cam-capture").addEventListener("click", async () => {
    try {
      const label = ($("cam-cap-label").value || "").trim();
      const res = await api("/api/camera/capture", {
        method: "POST",
        body: JSON.stringify({ label }),
      });
      showToast(res.message || "Foto berhasil ditangkap!", "ok");
      await refreshPhotoGallery();
      await refreshCameraStatus(false);
    } catch (err) {
      showToast(`Gagal tangkap foto: ${err.message}`, "error");
    }
  });

  $("btn-cam-snap-dl").addEventListener("click", () => {
    const a = document.createElement("a");
    a.href = `/api/camera/snapshot.jpg?t=${Date.now()}`;
    a.download = `gamelanku_snapshot_${Date.now()}.jpg`;
    document.body.appendChild(a);
    a.click();
    a.remove();
  });

  $("btn-cam-refresh-photos").addEventListener("click", refreshPhotoGallery);

  $("cam-photo-gallery").addEventListener("click", (e) => {
    const btn = e.target.closest("[data-del-photo]");
    if (!btn) return;
    const fname = btn.dataset.delPhoto;
    openConfirm(`Hapus Foto "${fname}"?`, "Foto akan dihapus permanen dari penyimpanan Raspberry Pi 5.", async () => {
      try {
        const res = await api("/api/camera/photos/delete", {
          method: "POST",
          body: JSON.stringify({ filename: fname }),
        });
        showToast(res.message || "Foto dihapus.", "ok", 2000);
        await refreshPhotoGallery();
        await refreshCameraStatus(false);
      } catch (err) {
        showToast(err.message, "error");
      }
    });
  });

  const streamImg = $("cam-stream-img");
  if (streamImg) {
    streamImg.addEventListener("error", () => {
      if (!cState.activeTab || !cState.streaming) return;
      clearTimeout(cState.retryTimer);
      cState.retryTimer = setTimeout(() => {
        if (cState.activeTab && cState.streaming) attachStream();
      }, 1500);
    });
  }

  window.addEventListener("gamelanku:tab", (e) => {
    const onCam = e.detail.tab === "camera";
    cState.activeTab = onCam;
    clearInterval(cState.pollTimer);
    if (onCam) {
      updateLanBadge();
      refreshPhotoGallery();
      startPreview();
      cState.pollTimer = setInterval(() => {
        updateLanBadge();
        refreshCameraStatus(false);
      }, 1800);
    } else {
      cState.previewGen++;
      if (cState.streaming) {
        // Stop MJPEG stream cleanly when leaving Camera tab to save RPi 5 CPU/RAM
        detachStream();
      }
    }
  });

  updateLanBadge();
})();
