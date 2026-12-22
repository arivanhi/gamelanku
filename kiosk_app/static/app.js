(() => {
  "use strict";

  const state = {
    tab: "home",
    wifiView: "available",
    scanning: false,
    connecting: false,
    status: null,
    networks: [],
    saved: [],
    modal: {
      open: false,
      ssid: "",
      secured: true,
      security: "WPA2",
      saved: false,
      hidden: false,
      activeInputId: "input-password",
    },
    kbd: {
      layer: "lower", // lower | upper | num | sym
      capsLock: false,
      lastShiftTap: 0,
    },
    confirmCb: null,
    toastTimer: null,
  };

  const $ = (id) => document.getElementById(id);

  const KBD_LAYERS = {
    lower: [
      ["q", "w", "e", "r", "t", "y", "u", "i", "o", "p"],
      ["a", "s", "d", "f", "g", "h", "j", "k", "l"],
      [{ k: "SHIFT", label: "⇧", cls: "vk-key-fn vk-key-wide" }, "z", "x", "c", "v", "b", "n", "m", { k: "BACK", label: "⌫", cls: "vk-key-fn vk-key-wide" }],
      [{ k: "NUM", label: "123", cls: "vk-key-fn vk-key-wide" }, { k: "SPACE", label: "Spasi", cls: "vk-key-space" }, ".", "-", "_", { k: "ENTER", label: "Hubungkan", cls: "vk-key-enter" }],
    ],
    upper: [
      ["Q", "W", "E", "R", "T", "Y", "U", "I", "O", "P"],
      ["A", "S", "D", "F", "G", "H", "J", "K", "L"],
      [{ k: "SHIFT", label: "⇪", cls: "vk-key-fn vk-key-wide active" }, "Z", "X", "C", "V", "B", "N", "M", { k: "BACK", label: "⌫", cls: "vk-key-fn vk-key-wide" }],
      [{ k: "NUM", label: "123", cls: "vk-key-fn vk-key-wide" }, { k: "SPACE", label: "Spasi", cls: "vk-key-space" }, ".", "-", "_", { k: "ENTER", label: "Hubungkan", cls: "vk-key-enter" }],
    ],
    num: [
      ["1", "2", "3", "4", "5", "6", "7", "8", "9", "0"],
      ["@", "#", "$", "%", "&", "-", "+", "(", ")", "/"],
      [{ k: "SYM", label: "#+=", cls: "vk-key-fn vk-key-wide" }, "*", '"', "'", ":", ";", "!", "?", { k: "BACK", label: "⌫", cls: "vk-key-fn vk-key-wide" }],
      [{ k: "ABC", label: "ABC", cls: "vk-key-fn vk-key-wide" }, { k: "SPACE", label: "Spasi", cls: "vk-key-space" }, ",", ".", "_", { k: "ENTER", label: "Hubungkan", cls: "vk-key-enter" }],
    ],
    sym: [
      ["~", "`", "|", "^", "=", "{", "}", "[", "]", "\\"],
      ["<", ">", "_", "+", "-", "*", "/", "%", "$", "#"],
      [{ k: "NUM", label: "123", cls: "vk-key-fn vk-key-wide" }, "@", "!", "?", "&", ":", ";", '"', { k: "BACK", label: "⌫", cls: "vk-key-fn vk-key-wide" }],
      [{ k: "ABC", label: "ABC", cls: "vk-key-fn vk-key-wide" }, { k: "SPACE", label: "Spasi", cls: "vk-key-space" }, "'", ",", ".", { k: "ENTER", label: "Hubungkan", cls: "vk-key-enter" }],
    ],
  };

  function wifiIconSvg(signal, secured, size = 22) {
    const s = typeof signal === "number" ? signal : 0;
    const o1 = s >= 15 ? 1 : 0.22;
    const o2 = s >= 45 ? 1 : 0.22;
    const o3 = s >= 75 ? 1 : 0.22;
    const lock = secured
      ? `<rect x="15.5" y="16" width="6" height="5" rx="1" fill="currentColor"/><path d="M16.8 16v-1.3a1.7 1.7 0 0 1 3.4 0V16" stroke="currentColor" stroke-width="1.4" fill="none"/>`
      : "";
    return `<svg viewBox="0 0 24 24" width="${size}" height="${size}" fill="none" stroke="currentColor" stroke-width="2.1" stroke-linecap="round" stroke-linejoin="round">
      <path d="M2 8.8a15.5 15.5 0 0 1 20 0" opacity="${o3}"/>
      <path d="M5.5 12.6a10.2 10.2 0 0 1 13 0" opacity="${o2}"/>
      <path d="M9 16.4a4.8 4.8 0 0 1 6 0" opacity="${o1}"/>
      <circle cx="12" cy="20" r="1.1" fill="currentColor" stroke="none"/>
      ${lock}
    </svg>`;
  }

  function escapeHtml(str) {
    return String(str)
      .replace(/&/g, "&amp;")
      .replace(/</g, "&lt;")
      .replace(/>/g, "&gt;")
      .replace(/"/g, "&quot;");
  }

  function formatUptime(sec) {
    const d = Math.floor(sec / 86400);
    const h = Math.floor((sec % 86400) / 3600);
    const m = Math.floor((sec % 3600) / 60);
    if (d > 0) return `${d}h ${h}j ${m}m`;
    if (h > 0) return `${h}j ${m}m`;
    return `${m} menit`;
  }

  function showToast(msg, kind = "ok", ms = 3200) {
    const el = $("toast");
    el.textContent = msg;
    el.className = `toast ${kind}`;
    clearTimeout(state.toastTimer);
    state.toastTimer = setTimeout(() => el.classList.add("hidden"), ms);
  }

  async function api(url, opts = {}) {
    const res = await fetch(url, {
      headers: { "Content-Type": "application/json" },
      ...opts,
    });
    const data = await res.json().catch(() => ({}));
    if (!res.ok) {
      throw new Error(data.error || `HTTP ${res.status}`);
    }
    return data;
  }

  function switchTab(tab) {
    state.tab = tab;
    document.querySelectorAll(".rail-btn[data-tab]").forEach((b) => {
      b.classList.toggle("active", b.dataset.tab === tab);
    });
    document.querySelectorAll(".panel").forEach((p) => {
      p.classList.toggle("active", p.id === `tab-${tab}`);
    });
    if (tab === "wifi" && state.networks.length === 0 && !state.scanning) {
      scanWifi(true);
    }
    window.dispatchEvent(new CustomEvent("gamelanku:tab", { detail: { tab } }));
  }

  function renderStatus(data) {
    state.status = data;
    const wifi = data.wifi || {};
    const mem = data.memory || {};
    const disk = data.disk || {};
    const thr = data.throttled || {};

    // Top bar pills
    const dot = $("pill-wifi-dot");
    const wtxt = $("pill-wifi-text");
    if (!wifi.radio_enabled) {
      dot.className = "dot dot-muted";
      wtxt.textContent = "Wi-Fi Mati";
    } else if (wifi.connected) {
      dot.className = "dot dot-green";
      wtxt.textContent = wifi.ssid || "Terhubung";
    } else if (wifi.state && wifi.state.includes("connecting")) {
      dot.className = "dot dot-amber";
      wtxt.textContent = "Menghubungkan...";
    } else {
      dot.className = "dot dot-red";
      wtxt.textContent = "Tidak Terhubung";
    }

    const bestIp = wifi.ip || (data.eth && data.eth.ip) || "—";
    $("pill-ip").textContent = `IP: ${bestIp}`;
    $("pill-metrics").textContent = `${data.cpu_temp_c ?? "—"}°C · ${mem.percent ?? "—"}%`;

    // Active Wi-Fi banner
    $("wifi-radio-toggle").checked = Boolean(wifi.radio_enabled);
    const aIcon = $("active-wifi-icon");
    const aBadge = $("active-state-badge");
    const btnDisc = $("btn-disconnect");
    if (!wifi.radio_enabled) {
      aIcon.className = "active-icon";
      aIcon.innerHTML = wifiIconSvg(0, false, 24);
      $("active-ssid").textContent = "Wi-Fi Dimatikan";
      aBadge.className = "badge badge-muted";
      aBadge.textContent = "Nonaktif";
      $("active-meta").textContent = "Geser saklar di kanan untuk menyalakan radio Wi-Fi.";
      btnDisc.classList.add("hidden");
    } else if (wifi.connected) {
      aIcon.className = "active-icon connected";
      aIcon.innerHTML = wifiIconSvg(wifi.signal ?? 80, false, 24);
      $("active-ssid").textContent = wifi.ssid || wifi.connection || "Terhubung";
      aBadge.className = "badge badge-green";
      aBadge.textContent = "Terhubung";
      const bits = [
        wifi.ip ? `IP ${wifi.ip}` : null,
        wifi.band || null,
        wifi.security ? wifi.security.replace("--", "Terbuka") : null,
        typeof wifi.signal === "number" ? `Sinyal ${wifi.signal}%` : null,
      ].filter(Boolean);
      $("active-meta").textContent = bits.join("  ·  ");
      btnDisc.classList.remove("hidden");
    } else {
      aIcon.className = "active-icon";
      aIcon.innerHTML = wifiIconSvg(0, false, 24);
      $("active-ssid").textContent = "Belum terhubung";
      aBadge.className = "badge badge-red";
      aBadge.textContent = "Terputus";
      $("active-meta").textContent = "Ketuk salah satu jaringan Wi-Fi di bawah untuk masuk.";
      btnDisc.classList.add("hidden");
    }

    // System tab ROS + SSH info (replaces old static home tab cards)
    const rosSsh = $("sys-ros-ssh");
    if (rosSsh) {
      const rosTxt = data.ros_distro ? `ROS 2 ${data.ros_distro}` : "ROS 2 —";
      rosSsh.textContent = `${rosTxt} · gamelanku@${bestIp}`;
    }

    // System tab
    $("sys-host").textContent = data.hostname || "—";
    $("sys-wifi-ip").textContent = wifi.ip || "—";
    $("sys-gw").textContent = wifi.gateway || "—";
    $("sys-eth-ip").textContent = (data.eth && data.eth.ip) || "—";
    $("sys-mac").textContent = wifi.mac || "—";
    $("sys-uptime").textContent = formatUptime(data.uptime_sec || 0);
    $("sys-throttled").textContent = thr.raw || "—";

    const warn = $("power-warning");
    if (thr.undervoltage_now) {
      warn.className = "alert-banner critical";
      warn.textContent = "PERINGATAN: Tegangan adaptor Raspberry Pi 5 terlalu rendah saat ini! Cek adaptor 5.1V 5A (27W).";
    } else if (thr.undervoltage_past) {
      warn.className = "alert-banner";
      warn.textContent = `Catatan Daya (${thr.raw}): Pernah terjadi penurunan tegangan (undervoltage) sejak menyala. Pastikan memakai adaptor 5.1V 5A asli.`;
    } else {
      warn.className = "alert-banner hidden";
    }

    $("sys-ram-text").textContent = `${mem.used_mb ?? 0} / ${mem.total_mb ?? 0} MB (${mem.percent ?? 0}%)`;
    $("sys-ram-bar").style.width = `${Math.min(100, mem.percent || 0)}%`;

    const swapPct = mem.swap_total_mb ? Math.round((mem.swap_used_mb / mem.swap_total_mb) * 100) : 0;
    $("sys-swap-text").textContent = mem.swap_total_mb ? `${mem.swap_used_mb} / ${mem.swap_total_mb} MB` : "Nonaktif";
    $("sys-swap-bar").style.width = `${Math.min(100, swapPct)}%`;

    $("sys-disk-text").textContent = `${disk.used_gb ?? 0} / ${disk.total_gb ?? 0} GB (${disk.percent ?? 0}%)`;
    $("sys-disk-bar").style.width = `${Math.min(100, disk.percent || 0)}%`;

    const temp = data.cpu_temp_c || 0;
    $("sys-temp-text").textContent = `${temp.toFixed(1)} °C`;
    $("sys-temp-bar").style.width = `${Math.min(100, Math.max(0, (temp / 85) * 100))}%`;
    $("sys-temp-bar").style.background = temp >= 75 ? "var(--red)" : temp >= 60 ? "var(--amber)" : "var(--green)";
  }

  function renderWifiList() {
    const list = $("wifi-list");
    $("count-available").textContent = state.networks.length;
    $("count-saved").textContent = state.saved.length;

    const radioOn = state.status ? state.status.wifi?.radio_enabled !== false : true;
    if (!radioOn && state.wifiView === "available") {
      list.innerHTML = `<div class="empty-state">Wi-Fi sedang dimatikan. Aktifkan saklar di atas untuk memindai jaringan.</div>`;
      return;
    }

    if (state.wifiView === "saved") {
      if (state.saved.length === 0) {
        list.innerHTML = `<div class="empty-state">Belum ada jaringan Wi-Fi tersimpan.</div>`;
        return;
      }
      list.innerHTML = state.saved
        .map((p) => `
          <div class="wifi-row ${p.active ? "is-connected" : ""}">
            <div class="wifi-row-left">
              <div style="color:${p.active ? "var(--green)" : "var(--gold)"}">${wifiIconSvg(p.active ? 90 : 50, true, 22)}</div>
              <div style="min-width:0">
                <div class="wifi-name">${escapeHtml(p.name)}</div>
                <div class="wifi-sub">
                  <span>${p.active ? "Sedang aktif" : "Profil tersimpan"}</span>
                  ${p.autoconnect ? "<span>· Sambung otomatis</span>" : ""}
                </div>
              </div>
            </div>
            <div class="wifi-row-right">
              ${p.active
                ? `<span class="badge badge-green">Terhubung</span>`
                : `<button class="btn btn-primary btn-sm" data-saved-connect="${escapeHtml(p.name)}">Hubungkan</button>`}
              <button class="btn btn-outline btn-danger-text btn-sm" data-saved-forget="${escapeHtml(p.name)}">Lupakan</button>
            </div>
          </div>
        `)
        .join("");

      list.querySelectorAll("[data-saved-connect]").forEach((btn) => {
        btn.addEventListener("click", () => quickConnectSaved(btn.dataset.savedConnect));
      });
      list.querySelectorAll("[data-saved-forget]").forEach((btn) => {
        btn.addEventListener("click", () => askForget(btn.dataset.savedForget));
      });
      return;
    }

    if (state.networks.length === 0) {
      list.innerHTML = `<div class="empty-state">${state.scanning ? "Memindai jaringan Wi-Fi..." : "Tidak ada jaringan Wi-Fi ditemukan. Tekan Pindai untuk mencoba lagi."}</div>`;
      return;
    }

    list.innerHTML = state.networks
      .map((n, idx) => `
        <button class="wifi-row ${n.in_use ? "is-connected" : ""}" data-net-idx="${idx}">
          <div class="wifi-row-left">
            <div style="color:${n.in_use ? "var(--green)" : "var(--text)"}">${wifiIconSvg(n.signal, n.secured, 22)}</div>
            <div style="min-width:0">
              <div class="wifi-name">${escapeHtml(n.ssid)}</div>
              <div class="wifi-sub">
                <span>${escapeHtml(n.security)}</span>
                ${n.band ? `<span>· ${escapeHtml(n.band)}</span>` : ""}
              </div>
            </div>
          </div>
          <div class="wifi-row-right">
            ${n.in_use ? `<span class="badge badge-green">Terhubung</span>` : ""}
            ${!n.in_use && n.saved ? `<span class="badge badge-gold">Tersimpan</span>` : ""}
            <span class="sig-pct">${n.signal}%</span>
          </div>
        </button>
      `)
      .join("");

    list.querySelectorAll("[data-net-idx]").forEach((btn) => {
      btn.addEventListener("click", () => {
        const net = state.networks[Number(btn.dataset.netIdx)];
        if (net) onNetworkTap(net);
      });
    });
  }

  function onNetworkTap(net) {
    if (net.in_use) {
      showToast(`Sudah terhubung ke ${net.ssid}`, "ok");
      return;
    }
    if (!net.secured) {
      openConnectModal({ ssid: net.ssid, secured: false, security: "Terbuka", saved: net.saved, hidden: false });
      return;
    }
    if (net.saved) {
      // Allow 1-tap connect with saved password OR entering a new password / forgetting.
      openConnectModal({ ssid: net.ssid, secured: true, security: `${net.security} · Tersimpan (kosongkan sandi untuk langsung sambung)`, saved: true, hidden: false });
      return;
    }
    openConnectModal({ ssid: net.ssid, secured: true, security: net.security, saved: false, hidden: false });
  }

  async function quickConnectSaved(ssid) {
    showToast(`Menghubungkan ke ${ssid}...`, "ok", 15000);
    try {
      const res = await api("/api/wifi/connect", {
        method: "POST",
        body: JSON.stringify({ ssid, password: "", hidden: false }),
      });
      showToast(res.message || `Terhubung ke ${ssid}`, "ok");
      await refreshStatus();
      await scanWifi(false);
    } catch (err) {
      showToast(err.message, "error", 5000);
    }
  }

  function askForget(name) {
    openConfirm(
      "Lupakan Jaringan?",
      `Profil dan sandi tersimpan untuk "${name}" akan dihapus dari Raspberry Pi 5.`,
      async () => {
        try {
          const res = await api("/api/wifi/forget", {
            method: "POST",
            body: JSON.stringify({ name }),
          });
          showToast(res.message || `${name} dilupakan`, "ok");
          closeConnectModal();
          await refreshStatus();
          await scanWifi(false);
        } catch (err) {
          showToast(err.message, "error", 4500);
        }
      }
    );
  }

  async function refreshStatus() {
    try {
      const data = await api("/api/status");
      renderStatus(data);
    } catch (err) {
      console.error("status error", err);
    }
  }

  async function scanWifi(rescan = true) {
    if (state.scanning) return;
    state.scanning = true;
    $("btn-scan").disabled = true;
    $("scan-spinner").classList.add("spinning");
    if (state.networks.length === 0) renderWifiList();
    try {
      const data = await api(`/api/wifi/scan?rescan=${rescan ? "1" : "0"}`);
      state.networks = data.networks || [];
      state.saved = data.saved || [];
      if (state.status && data.active) {
        renderStatus({ ...state.status, wifi: data.active });
      }
    } catch (err) {
      showToast(err.message, "error", 4500);
    } finally {
      state.scanning = false;
      $("btn-scan").disabled = false;
      $("scan-spinner").classList.remove("spinning");
      renderWifiList();
    }
  }

  // Modal & Virtual Keyboard
  function setActiveInput(id) {
    state.modal.activeInputId = id;
    $("field-ssid").classList.toggle("focused", id === "input-ssid");
    $("field-password").classList.toggle("focused", id === "input-password");
    const el = $(id);
    if (el) el.focus();
  }

  function setModalStatus(msg, kind = "info") {
    const el = $("modal-status");
    if (!msg) {
      el.className = "modal-status hidden";
      el.textContent = "";
      return;
    }
    el.className = `modal-status ${kind}`;
    el.textContent = msg;
  }

  function openConnectModal({ ssid = "", secured = true, security = "WPA2", saved = false, hidden = false }) {
    state.modal = { open: true, ssid, secured, security, saved, hidden, activeInputId: hidden ? "input-ssid" : "input-password" };
    state.kbd = { layer: "lower", capsLock: false, lastShiftTap: 0 };

    $("modal-title").textContent = hidden ? "Jaringan Tersembunyi" : ssid;
    $("modal-sub").textContent = hidden ? "Masukkan nama SSID dan sandi (kosongkan jika terbuka)" : security;
    $("input-ssid").value = ssid;
    $("input-password").value = "";
    $("input-password").type = "password";
    $("btn-toggle-pw").textContent = "Lihat";

    $("field-ssid").classList.toggle("hidden", !hidden);
    $("field-password").classList.toggle("hidden", !secured && !hidden);
    $("modal-forget-btn").classList.toggle("hidden", !saved);
    $("modal-submit-btn").disabled = false;
    $("modal-submit-btn").textContent = "Hubungkan";
    setModalStatus("");

    const showKbd = secured || hidden;
    $("vkbd").classList.toggle("hidden", !showKbd);
    document.querySelector(".connect-sheet").classList.toggle("compact", !showKbd);
    if (showKbd) renderKeyboard();
    $("connect-modal").classList.remove("hidden");

    if (hidden) setActiveInput("input-ssid");
    else if (secured) setActiveInput("input-password");
  }

  function closeConnectModal() {
    if (state.connecting) return;
    state.modal.open = false;
    $("connect-modal").classList.add("hidden");
  }

  function renderKeyboard() {
    const wrap = $("vkbd");
    const rows = KBD_LAYERS[state.kbd.layer];
    wrap.innerHTML = rows
      .map((row) => {
        const keys = row
          .map((item) => {
            if (typeof item === "string") {
              return `<button type="button" class="vk-key" data-vk="${escapeHtml(item)}">${escapeHtml(item)}</button>`;
            }
            const extra = item.k === "SHIFT" && state.kbd.capsLock ? " active" : "";
            const label = item.k === "SHIFT" ? (state.kbd.capsLock ? "CAPS" : item.label) : item.label;
            return `<button type="button" class="vk-key ${item.cls || ""}${extra}" data-vk="${escapeHtml(item.k)}">${escapeHtml(label)}</button>`;
          })
          .join("");
        return `<div class="vk-row">${keys}</div>`;
      })
      .join("");
  }

  function handleVirtualKey(k) {
    if (state.connecting) return;
    if (k === "SHIFT") {
      const now = Date.now();
      if (state.kbd.layer === "upper" && now - state.kbd.lastShiftTap < 380 && !state.kbd.capsLock) {
        state.kbd.capsLock = true;
      } else if (state.kbd.capsLock) {
        state.kbd.capsLock = false;
        state.kbd.layer = "lower";
      } else {
        state.kbd.layer = state.kbd.layer === "upper" ? "lower" : "upper";
      }
      state.kbd.lastShiftTap = now;
      renderKeyboard();
      return;
    }
    if (k === "NUM") { state.kbd.layer = "num"; state.kbd.capsLock = false; renderKeyboard(); return; }
    if (k === "SYM") { state.kbd.layer = "sym"; state.kbd.capsLock = false; renderKeyboard(); return; }
    if (k === "ABC") { state.kbd.layer = "lower"; state.kbd.capsLock = false; renderKeyboard(); return; }
    if (k === "ENTER") { submitConnect(); return; }

    const input = $(state.modal.activeInputId);
    if (!input) return;
    const start = input.selectionStart ?? input.value.length;
    const end = input.selectionEnd ?? input.value.length;

    if (k === "BACK") {
      if (start !== end) {
        input.value = input.value.slice(0, start) + input.value.slice(end);
        input.setSelectionRange(start, start);
      } else if (start > 0) {
        input.value = input.value.slice(0, start - 1) + input.value.slice(end);
        input.setSelectionRange(start - 1, start - 1);
      }
      return;
    }

    const ch = k === "SPACE" ? " " : k;
    input.value = input.value.slice(0, start) + ch + input.value.slice(end);
    const pos = start + ch.length;
    input.setSelectionRange(pos, pos);

    if (state.kbd.layer === "upper" && !state.kbd.capsLock) {
      state.kbd.layer = "lower";
      renderKeyboard();
    }
  }

  async function submitConnect() {
    if (state.connecting) return;
    const ssid = (state.modal.hidden ? $("input-ssid").value : state.modal.ssid).trim();
    const password = $("input-password").value;

    if (!ssid) {
      setModalStatus("Nama Wi-Fi (SSID) wajib diisi.", "error");
      setActiveInput("input-ssid");
      return;
    }
    if (state.modal.secured && !state.modal.saved && !state.modal.hidden && password.length < 8) {
      setModalStatus("Sandi Wi-Fi minimal 8 karakter.", "error");
      setActiveInput("input-password");
      return;
    }
    if (password.length > 0 && password.length < 8) {
      setModalStatus("Sandi Wi-Fi minimal 8 karakter (atau kosongkan jika memakai sandi tersimpan).", "error");
      setActiveInput("input-password");
      return;
    }

    state.connecting = true;
    $("modal-submit-btn").disabled = true;
    $("modal-cancel-btn").disabled = true;
    $("modal-submit-btn").textContent = "Menghubungkan...";
    setModalStatus(`Menghubungkan ke "${ssid}"... (maks. 20 detik)`, "info");

    try {
      const res = await api("/api/wifi/connect", {
        method: "POST",
        body: JSON.stringify({ ssid, password, hidden: state.modal.hidden }),
      });
      setModalStatus(res.message || "Berhasil terhubung!", "ok");
      showToast(res.message || `Terhubung ke ${ssid}`, "ok");
      state.connecting = false;
      $("modal-cancel-btn").disabled = false;
      closeConnectModal();
      await refreshStatus();
      await scanWifi(false);
    } catch (err) {
      state.connecting = false;
      $("modal-submit-btn").disabled = false;
      $("modal-cancel-btn").disabled = false;
      $("modal-submit-btn").textContent = "Hubungkan";
      setModalStatus(err.message, "error");
    }
  }

  // Confirm Dialog
  function openConfirm(title, msg, onOk) {
    state.confirmCb = onOk;
    $("confirm-title").textContent = title;
    $("confirm-msg").textContent = msg;
    $("confirm-modal").classList.remove("hidden");
  }
  function closeConfirm() {
    state.confirmCb = null;
    $("confirm-modal").classList.add("hidden");
  }

  // Clock
  function tickClock() {
    const now = new Date();
    const hh = String(now.getHours()).padStart(2, "0");
    const mm = String(now.getMinutes()).padStart(2, "0");
    $("pill-clock").textContent = `${hh}:${mm}`;
  }

  // Bind Events
  document.querySelectorAll(".rail-btn[data-tab]").forEach((b) => {
    b.addEventListener("click", () => switchTab(b.dataset.tab));
  });
  $("pill-wifi").addEventListener("click", () => switchTab("wifi"));
  $("btn-reload").addEventListener("click", () => window.location.reload());
  $("btn-scan").addEventListener("click", () => scanWifi(true));
  $("btn-hidden-wifi").addEventListener("click", () => openConnectModal({ hidden: true, secured: true }));

  document.querySelectorAll(".seg-btn[data-wifi-view]").forEach((b) => {
    b.addEventListener("click", () => {
      state.wifiView = b.dataset.wifiView;
      document.querySelectorAll(".seg-btn[data-wifi-view]").forEach((x) => x.classList.toggle("active", x === b));
      renderWifiList();
    });
  });

  $("wifi-radio-toggle").addEventListener("change", async (e) => {
    const enabled = e.target.checked;
    try {
      await api("/api/wifi/radio", { method: "POST", body: JSON.stringify({ enabled }) });
      showToast(enabled ? "Wi-Fi diaktifkan" : "Wi-Fi dimatikan", "ok");
      await refreshStatus();
      if (enabled) await scanWifi(true);
      else { state.networks = []; renderWifiList(); }
    } catch (err) {
      e.target.checked = !enabled;
      showToast(err.message, "error");
    }
  });

  $("btn-disconnect").addEventListener("click", async () => {
    try {
      await api("/api/wifi/disconnect", { method: "POST", body: "{}" });
      showToast("Koneksi Wi-Fi diputus", "ok");
      await refreshStatus();
      await scanWifi(false);
    } catch (err) {
      showToast(err.message, "error");
    }
  });

  $("modal-cancel-btn").addEventListener("click", closeConnectModal);
  $("modal-submit-btn").addEventListener("click", submitConnect);
  $("modal-forget-btn").addEventListener("click", () => askForget(state.modal.ssid));

  $("input-ssid").addEventListener("focus", () => setActiveInput("input-ssid"));
  $("input-password").addEventListener("focus", () => setActiveInput("input-password"));

  $("btn-toggle-pw").addEventListener("click", () => {
    const pw = $("input-password");
    const show = pw.type === "password";
    pw.type = show ? "text" : "password";
    $("btn-toggle-pw").textContent = show ? "Sembunyi" : "Lihat";
  });

  document.querySelectorAll("[data-clear]").forEach((btn) => {
    btn.addEventListener("click", () => {
      const el = $(btn.dataset.clear);
      if (el) { el.value = ""; setActiveInput(el.id); }
    });
  });

  $("vkbd").addEventListener("pointerdown", (e) => {
    const btn = e.target.closest(".vk-key");
    if (!btn) return;
    e.preventDefault();
    handleVirtualKey(btn.dataset.vk);
  });

  document.addEventListener("keydown", (e) => {
    if (!state.modal.open) return;
    if (e.key === "Enter") { e.preventDefault(); submitConnect(); }
    else if (e.key === "Escape") { e.preventDefault(); closeConnectModal(); }
  });

  $("confirm-cancel").addEventListener("click", closeConfirm);
  $("confirm-ok").addEventListener("click", () => {
    const cb = state.confirmCb;
    closeConfirm();
    if (cb) cb();
  });

  const POWER_LABELS = {
    restart_ros: ["Restart Node ROS 2?", "Layanan gamelanku-ros.service akan dimulai ulang (torsi dimatikan sementara)."],
    restart_kiosk: ["Mulai Ulang Kiosk?", "Tampilan Chromium kiosk akan ditutup dan dibuka kembali."],
    reboot: ["Reboot Raspberry Pi 5?", "Perangkat akan dimulai ulang. Pastikan lengan robot dalam posisi aman."],
    poweroff: ["Matikan Raspberry Pi 5?", "Sistem akan dimatikan dengan aman. Tunggu lampu hijau mati sebelum mencabut listrik."],
  };
  document.querySelectorAll("[data-power]").forEach((btn) => {
    btn.addEventListener("click", () => {
      const action = btn.dataset.power;
      const [title, msg] = POWER_LABELS[action];
      openConfirm(title, msg, async () => {
        try {
          await api("/api/system/power", { method: "POST", body: JSON.stringify({ action }) });
          showToast("Perintah dikirim...", "ok", 6000);
        } catch (err) {
          showToast(err.message, "error");
        }
      });
    });
  });

  // Expose shared helpers for robot_ui.js
  window.GamelankuApp = { api, showToast, openConfirm, switchTab, escapeHtml };

  // Init
  tickClock();
  setInterval(tickClock, 10000);
  refreshStatus();
  setInterval(refreshStatus, 5000);
})();
