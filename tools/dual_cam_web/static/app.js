(() => {
  const workspace = document.getElementById("workspace");
  const hostMeta = document.getElementById("host-meta");
  const toastEl = document.getElementById("toast");
  const activeInputs = new Set();
  let toastTimer = null;

  function showToast(msg) {
    toastEl.textContent = msg;
    toastEl.classList.add("visible");
    clearTimeout(toastTimer);
    toastTimer = setTimeout(() => toastEl.classList.remove("visible"), 2200);
  }

  // Layout switcher
  document.querySelectorAll(".seg-btn").forEach((btn) => {
    btn.addEventListener("click", () => {
      const mode = btn.dataset.layout;
      document.querySelectorAll(".seg-btn").forEach((b) => b.classList.toggle("active", b === btn));
      workspace.classList.remove("layout-dual", "layout-csi0", "layout-csi1");
      workspace.classList.add(`layout-${mode}`);
    });
  });

  // Snapshot downloads
  function downloadSnapshot(camId) {
    const a = document.createElement("a");
    a.href = `/snapshot/${camId}?download=1&t=${Date.now()}`;
    a.download = "";
    document.body.appendChild(a);
    a.click();
    a.remove();
  }

  document.querySelectorAll("[data-snap]").forEach((btn) => {
    btn.addEventListener("click", () => {
      const cam = btn.dataset.snap;
      downloadSnapshot(cam);
      showToast(`Saved ${cam.toUpperCase()} full-resolution PNG`);
    });
  });

  document.getElementById("snap-both-btn").addEventListener("click", () => {
    downloadSnapshot("csi0");
    setTimeout(() => downloadSnapshot("csi1"), 250);
    showToast("Saved CSI0 and CSI1 full-resolution PNGs");
  });

  // Fullscreen per viewport
  document.querySelectorAll("[data-fullscreen]").forEach((btn) => {
    btn.addEventListener("click", () => {
      const el = document.getElementById(btn.dataset.fullscreen);
      if (!el) return;
      if (document.fullscreenElement === el) {
        document.exitFullscreen().catch(() => {});
      } else {
        el.requestFullscreen().catch(() => {});
      }
    });
  });

  async function postControl(camId, payload) {
    try {
      const res = await fetch(`/api/control/${camId}`, {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify(payload),
      });
      if (!res.ok) return;
      const data = await res.json();
      renderCameraStatus(camId, data);
    } catch (_) {
      // Ignore transient network errors
    }
  }

  function setDisabled(inputId, wrapId, disabled) {
    const inp = document.getElementById(inputId);
    const wrap = document.getElementById(wrapId);
    if (inp) inp.disabled = disabled;
    if (wrap) wrap.classList.toggle("is-disabled", disabled);
  }

  function bindCheckbox(camId, elId, key) {
    const el = document.getElementById(elId);
    if (!el) return;
    el.addEventListener("change", () => postControl(camId, { [key]: el.checked }));
  }

  function bindSlider(camId, elId, outId, key, formatFn, parseFn) {
    const el = document.getElementById(elId);
    const out = document.getElementById(outId);
    if (!el) return;
    let debounce = null;
    el.addEventListener("pointerdown", () => activeInputs.add(elId));
    el.addEventListener("pointerup", () => activeInputs.delete(elId));
    el.addEventListener("blur", () => activeInputs.delete(elId));
    el.addEventListener("input", () => {
      const val = parseFn(el.value);
      if (out) out.textContent = formatFn(val);
      clearTimeout(debounce);
      debounce = setTimeout(() => postControl(camId, { [key]: val }), 60);
    });
  }

  // Bind VPAC0/VISS0 Hardware ISP Tuning controls for BOTH CSI0 and CSI1
  function bindVpacDrawer(camId) {
    bindCheckbox(camId, `hwisp-${camId}`, "hw_isp");
    bindCheckbox(camId, `ccm-${camId}`, "ccm_enable");
    bindSlider(camId, `nsf4-${camId}`, `val-nsf4-${camId}`, "nsf4_strength", (v) => `${v}`, parseInt);
    bindSlider(camId, `ee-${camId}`, `val-ee-${camId}`, "ee_strength", (v) => `${v}`, parseInt);
    bindSlider(camId, `lsc-${camId}`, `val-lsc-${camId}`, "lsc_strength", (v) => `${v}%`, parseInt);
    bindSlider(camId, `glbce-${camId}`, `val-glbce-${camId}`, "glbce_strength", (v) => `${v}`, parseInt);
    bindSlider(camId, `dpc-${camId}`, `val-dpc-${camId}`, "dpc_strength", (v) => `${v}`, parseInt);
    bindSlider(camId, `sat-${camId}`, `val-sat-${camId}`, "saturation", (v) => `${v}%`, parseInt);
    bindSlider(camId, `contrast-${camId}`, `val-contrast-${camId}`, "contrast", (v) => `${v}%`, parseInt);
    bindSlider(camId, `blvl-${camId}`, `val-blvl-${camId}`, "black_level", (v) => `${v}`, parseInt);
  }

  // Bind CSI0 (IMX219)
  bindVpacDrawer("csi0");
  bindCheckbox("csi0", "ae-csi0", "ae");
  bindCheckbox("csi0", "awb-csi0", "awb");
  bindCheckbox("csi0", "fliph-csi0", "flip_h");
  bindCheckbox("csi0", "flipv-csi0", "flip_v");
  bindCheckbox("csi0", "pause-csi0", "paused");
  bindSlider("csi0", "aetarget-csi0", "val-aetarget-csi0", "ae_target", (v) => v.toFixed(2), parseFloat);
  bindSlider("csi0", "exp-csi0", "val-exp-csi0", "exposure", (v) => `${v}`, parseInt);
  bindSlider("csi0", "gain-csi0", "val-gain-csi0", "analogue_gain", (v) => `${v}`, parseInt);
  bindSlider("csi0", "gamma-csi0", "val-gamma-csi0", "gamma", (v) => v.toFixed(2), parseFloat);
  bindSlider("csi0", "rgain-csi0", "val-rgain-csi0", "r_gain", (v) => v.toFixed(2), parseFloat);
  bindSlider("csi0", "bgain-csi0", "val-bgain-csi0", "b_gain", (v) => v.toFixed(2), parseFloat);

  // Track current CSI1 sensor driver, bit depth & timing so sliders/presets adapt cleanly
  let csi1Driver = "vd56g3";
  let csi1Timing = { pixelRate: 160800000, lineLength: 1236, height: 1360 };
  const camBitDepth = { csi0: 10, csi1: 10 };

  function formatImx477Gain(reg) {
    const clamped = Math.max(0, Math.min(978, reg));
    const gx = 1024 / (1024 - clamped);
    return `${reg} (${gx.toFixed(2)}×)`;
  }

  // Bind CSI1 (IMX477 or VD66GY)
  bindVpacDrawer("csi1");
  bindCheckbox("csi1", "ae-csi1", "ae");
  bindCheckbox("csi1", "fastfps-csi1", "fast_fps");
  bindCheckbox("csi1", "aelock-csi1", "ae_lock");
  bindCheckbox("csi1", "awb-csi1", "awb");
  bindCheckbox("csi1", "fliph-csi1", "flip_h");
  bindCheckbox("csi1", "flipv-csi1", "flip_v");
  bindCheckbox("csi1", "pause-csi1", "paused");

  // Hardware VXE384 H.264 record/stop + download buttons
  const recState = { csi0: false, csi1: false };
  document.querySelectorAll("[data-rec]").forEach((btn) => {
    btn.addEventListener("click", async () => {
      const camId = btn.dataset.rec;
      const stopping = !!recState[camId];
      try {
        const res = await fetch(`/api/record/${camId}`, {
          method: "POST",
          headers: { "Content-Type": "application/json" },
          body: JSON.stringify({ action: stopping ? "stop" : "start" }),
        });
        const data = await res.json();
        if (res.ok && data.ok) {
          if (stopping) {
            showToast(`${camId.toUpperCase()}: H.264 recording stopped — downloading…`);
            setTimeout(() => {
              const a = document.createElement("a");
              a.href = `/recording/${camId}?t=${Date.now()}`;
              a.download = "";
              document.body.appendChild(a);
              a.click();
              a.remove();
            }, 350);
          } else {
            showToast(`${camId.toUpperCase()}: Hardware H.264 recording started`);
          }
        } else {
          showToast(`${camId.toUpperCase()}: Record failed (${data.error || "error"})`);
        }
      } catch (_) {}
    });
  });
  bindSlider("csi1", "aetarget-csi1", "val-aetarget-csi1", "ae_target", (v) => v.toFixed(2), parseFloat);
  bindSlider(
    "csi1",
    "evbias-csi1",
    "val-evbias-csi1",
    "ev_bias",
    (v) => {
      const ev = (v - 8) * 0.5;
      return `${ev >= 0 ? "+" : ""}${ev.toFixed(1)} EV`;
    },
    parseInt
  );
  bindSlider("csi1", "exp-csi1", "val-exp-csi1", "exposure", (v) => `${v}`, parseInt);
  bindSlider(
    "csi1",
    "gain-csi1",
    "val-gain-csi1",
    "analogue_gain",
    (v) => (csi1Driver === "imx477" ? formatImx477Gain(v) : `${v}`),
    parseInt
  );
  bindSlider("csi1", "dgain-csi1", "val-dgain-csi1", "digital_gain", (v) => `${(v / 256).toFixed(2)}×`, parseInt);
  bindSlider(
    "csi1",
    "vblank-csi1",
    "val-vblank-csi1",
    "vblank",
    (v) => {
      const nomFps = csi1Timing.pixelRate / (csi1Timing.lineLength * (csi1Timing.height + v));
      return `${v} (~${nomFps.toFixed(1)} fps)`;
    },
    parseInt
  );
  const modeEl = document.getElementById("mode-csi1");
  if (modeEl) {
    modeEl.addEventListener("focus", () => activeInputs.add("mode-csi1"));
    modeEl.addEventListener("blur", () => activeInputs.delete("mode-csi1"));
    modeEl.addEventListener("change", () => {
      const m = modeEl.value;
      postControl("csi1", { sensor_mode: m });
      showToast(`CSI1: Switching sensor mode -> ${m}`);
    });
  }
  const tpEl = document.getElementById("testpat-csi1");
  if (tpEl) {
    tpEl.addEventListener("focus", () => activeInputs.add("testpat-csi1"));
    tpEl.addEventListener("blur", () => activeInputs.delete("testpat-csi1"));
    tpEl.addEventListener("change", () => {
      const v = parseInt(tpEl.value, 10);
      postControl("csi1", { test_pattern: v });
      showToast(v === 0 ? "CSI1: Live sensor feed" : `CSI1: Test pattern -> ${tpEl.options[tpEl.selectedIndex].text}`);
    });
  }
  bindSlider("csi1", "gamma-csi1", "val-gamma-csi1", "gamma", (v) => v.toFixed(2), parseFloat);
  bindSlider("csi1", "rgain-csi1", "val-rgain-csi1", "r_gain", (v) => v.toFixed(2), parseFloat);
  bindSlider("csi1", "bgain-csi1", "val-bgain-csi1", "b_gain", (v) => v.toFixed(2), parseFloat);

  const VPAC_PRESETS = {
    balanced: {
      nsf4_strength: 30, ee_strength: 25, lsc_strength: 45, glbce_strength: 0,
      dpc_strength: 50, saturation: 100, contrast: 100, gamma: 2.2, ccm_enable: true,
    },
    lowlight: {
      nsf4_strength: 65, ee_strength: 20, lsc_strength: 55, glbce_strength: 45,
      dpc_strength: 75, saturation: 108, contrast: 104, gamma: 2.3, ccm_enable: true,
    },
    bypass: {
      nsf4_strength: 0, ee_strength: 0, lsc_strength: 0, glbce_strength: 0,
      dpc_strength: 0, saturation: 100, contrast: 100, gamma: 2.2, ccm_enable: true,
    },
  };

  document.querySelectorAll("[data-vpac-preset]").forEach((btn) => {
    btn.addEventListener("click", () => {
      const camId = btn.dataset.cam || "csi0";
      const key = btn.dataset.vpacPreset;
      const preset = VPAC_PRESETS[key];
      if (!preset) return;
      // Use 256 pedestal for 12-bit Bayer modes (e.g. IMX477 RG12), 64 for 10-bit modes;
      // VD66GY has on-sensor Duster DPC (15/30), IMX477 has on-sensor DPC (30/50).
      const black_level = camBitDepth[camId] === 12 ? 256 : 64;
      let dpc_strength = preset.dpc_strength;
      if (camId === "csi1") {
        if (csi1Driver === "vd56g3") {
          dpc_strength = key === "balanced" ? 15 : key === "lowlight" ? 30 : 0;
        } else if (csi1Driver === "imx477") {
          dpc_strength = key === "balanced" ? 30 : key === "lowlight" ? 50 : 0;
        }
      }
      postControl(camId, { ...preset, black_level, dpc_strength });
      showToast(`${camId.toUpperCase()}: Applied VPAC preset (${btn.textContent})`);
    });
  });

  document.querySelectorAll("[data-metering]").forEach((btn) => {
    btn.addEventListener("click", () => {
      const camId = btn.dataset.cam;
      const mode = btn.dataset.metering;
      if (!camId || !mode) return;
      postControl(camId, { ae_metering: mode });
      showToast(`${camId.toUpperCase()}: H3A metering -> ${mode}`);
    });
  });

  document.querySelectorAll("[data-cal-lsc]").forEach((btn) => {
    btn.addEventListener("click", async () => {
      const camId = btn.dataset.calLsc;
      btn.disabled = true;
      showToast(`${camId.toUpperCase()}: Calibrating 2D flat-field LSC…`);
      try {
        const res = await fetch(`/api/calibrate_lsc/${camId}`, { method: "POST" });
        const data = await res.json();
        if (res.ok && data.ok) {
          if (data.camera) renderCameraStatus(camId, data.camera);
          const g = data.calibration ? data.calibration.max_gains.join(", ") : "";
          showToast(`${camId.toUpperCase()}: Flat-field LSC calibrated (max gains ${g})`);
        } else {
          showToast(`${camId.toUpperCase()}: LSC calibration failed (${data.error || "error"})`);
        }
      } catch (_) {
        showToast(`${camId.toUpperCase()}: LSC calibration request failed`);
      } finally {
        btn.disabled = false;
      }
    });
  });

  document.querySelectorAll("[data-clear-lsc]").forEach((btn) => {
    btn.addEventListener("click", async () => {
      const camId = btn.dataset.clearLsc;
      try {
        const res = await fetch(`/api/clear_lsc/${camId}`, { method: "POST" });
        const data = await res.json();
        if (res.ok && data.camera) renderCameraStatus(camId, data.camera);
        showToast(`${camId.toUpperCase()}: Reverted to radial LSC`);
      } catch (_) {}
    });
  });

  document.querySelectorAll("[data-reset]").forEach((btn) => {
    btn.addEventListener("click", () => {
      const cam = btn.dataset.reset;
      postControl(cam, { reset: true });
      showToast(`Reset ${cam.toUpperCase()} controls to defaults`);
    });
  });

  function updateSliderValue(elId, outId, val, text) {
    if (activeInputs.has(elId)) return;
    const el = document.getElementById(elId);
    const out = document.getElementById(outId);
    if (el) el.value = String(val);
    if (out) out.textContent = text;
  }

  function renderCameraStatus(camId, cam) {
    const dot = document.getElementById(`dot-${camId}`);
    const chip = document.getElementById(`chip-${camId}`);
    if (dot) {
      dot.classList.toggle("live", cam.status === "streaming");
      dot.classList.toggle("err", cam.status === "error");
    }

    document.getElementById(`fps-${camId}`).textContent = cam.fps.toFixed(1);
    document.getElementById(`res-${camId}`).textContent = `${cam.width}×${cam.height}`;
    document.getElementById(`fmt-${camId}`).textContent = `${cam.pixel_format} ${cam.bit_depth}-bit`;
    camBitDepth[camId] = cam.bit_depth || 10;

    if (cam.status === "error") {
      chip.textContent = `Error: ${cam.error || "stream failed"}`;
    } else if (cam.status === "streaming") {
      let ispTag = "A72 SW ISP";
      if (cam.controls.hw_isp) {
        const vissS = (cam.hw_vpac_ms || 0).toFixed(1);
        ispTag = cam.msc_active
          ? `VPAC VISS ${vissS} + MSC ${(cam.hw_msc_ms || 0).toFixed(1)} ms`
          : `VPAC0/VISS0 (${vissS} ms)`;
      }
      const h3aTag = cam.h3a_active ? "H3A HW" : "SW stats";
      const aeTag = cam.controls.ae
        ? cam.controls.ae_lock
          ? `${cam.controls.ae_mode} (Locked)`
          : cam.controls.ae_mode
        : "Manual exp";
      const wbTag = cam.controls.awb ? "AWB" : "Manual WB";
      const tpTag = cam.controls.test_pattern > 0 ? " | TEST PAT" : "";
      chip.textContent = `${ispTag} | ${h3aTag} | ${aeTag} | ${wbTag}${tpTag} | #${cam.frame_count}`;
    } else {
      chip.textContent = "Initializing sensor…";
    }

    document.getElementById(`luma-${camId}`).textContent = cam.stats.mean_luma.toFixed(3);
    document.getElementById(`clip-${camId}`).textContent = `${cam.stats.clip_pct.toFixed(1)}%`;
    document.getElementById(`wb-${camId}`).textContent = `${cam.stats.r_gain.toFixed(2)} / ${cam.stats.b_gain.toFixed(2)}`;
    if (cam.hw_vpac_ms != null) {
      document.getElementById(`isp-${camId}`).textContent = cam.hw_msc_ms != null
        ? `VISS ${cam.hw_vpac_ms.toFixed(1)} + MSC ${cam.hw_msc_ms.toFixed(1)} ms`
        : `VISS ${cam.hw_vpac_ms.toFixed(1)} / ${cam.proc_ms.toFixed(1)} ms`;
    } else {
      document.getElementById(`isp-${camId}`).textContent = `${cam.proc_ms.toFixed(1)} ms`;
    }
    document.getElementById(`expread-${camId}`).textContent = `${cam.controls.exposure}`;
    const dgain = cam.controls.digital_gain || 256;
    const againText =
      cam.driver === "imx477"
        ? formatImx477Gain(cam.controls.analogue_gain)
        : `${cam.controls.analogue_gain}`;
    document.getElementById(`gainread-${camId}`).textContent =
      camId === "csi1" && dgain > 256
        ? `${againText} · ${(dgain / 256).toFixed(2)}×`
        : againText;

    const aeEl = document.getElementById(`ae-${camId}`);
    const awbEl = document.getElementById(`awb-${camId}`);
    const fhEl = document.getElementById(`fliph-${camId}`);
    const fvEl = document.getElementById(`flipv-${camId}`);
    if (aeEl) aeEl.checked = cam.controls.ae;
    if (awbEl) awbEl.checked = cam.controls.awb;
    if (fhEl) fhEl.checked = cam.controls.flip_h;
    if (fvEl) fvEl.checked = cam.controls.flip_v;

    setDisabled(`exp-${camId}`, `wrap-exp-${camId}`, cam.controls.ae);
    setDisabled(`gain-${camId}`, `wrap-gain-${camId}`, cam.controls.ae);
    setDisabled(`rgain-${camId}`, `wrap-rgain-${camId}`, cam.controls.awb);
    setDisabled(`bgain-${camId}`, `wrap-bgain-${camId}`, cam.controls.awb);

    // Common VPAC0/VISS0 + MSC0 + H3A + Flat-Field LSC drawer state for BOTH cameras
    const hwEl = document.getElementById(`hwisp-${camId}`);
    const hwActive = !!cam.controls.hw_isp;
    if (hwEl) hwEl.checked = hwActive;
    setDisabled(`hwisp-${camId}`, `wrap-hwisp-${camId}`, !cam.hw_isp_available);

    const badge = document.getElementById(`badge-vpac-${camId}`);
    if (badge) {
      if (hwActive) {
        badge.textContent = cam.msc_active ? "VISS0 + MSC0 + H3A active" : "VISS0 + H3A active";
      } else {
        badge.textContent = "A72 SW mode (VPAC off)";
      }
      badge.classList.toggle("is-off", !hwActive);
    }
    const ccmEl = document.getElementById(`ccm-${camId}`);
    if (ccmEl) ccmEl.checked = !!cam.controls.ccm_enable;
    setDisabled(`ccm-${camId}`, `wrap-ccm-${camId}`, !hwActive);

    document.querySelectorAll(`[data-cam="${camId}"][data-vpac-preset]`).forEach((b) => {
      b.disabled = !hwActive;
    });
    document.querySelectorAll(`[data-cam="${camId}"][data-metering]`).forEach((b) => {
      b.disabled = !hwActive;
      b.classList.toggle("active", b.dataset.metering === (cam.controls.ae_metering || "average"));
    });

    const lscCal = !!cam.controls.lsc_calibrated;
    const lscPill = document.getElementById(`lsc-pill-${camId}`);
    if (lscPill) {
      lscPill.textContent = lscCal ? "2D Flat-Field Calibrated" : "Radial LSC";
      lscPill.classList.toggle("is-cal", lscCal);
    }
    const calBtn = document.getElementById(`cal-lsc-${camId}`);
    const clrBtn = document.getElementById(`clear-lsc-${camId}`);
    if (calBtn) calBtn.disabled = !hwActive;
    if (clrBtn) clrBtn.disabled = !hwActive || !lscCal;

    const vpacSliders = [
      [`nsf4-${camId}`, `wrap-nsf4-${camId}`, `val-nsf4-${camId}`, cam.controls.nsf4_strength, (v) => `${v}`],
      [`ee-${camId}`, `wrap-ee-${camId}`, `val-ee-${camId}`, cam.controls.ee_strength, (v) => `${v}`],
      [`lsc-${camId}`, `wrap-lsc-${camId}`, `val-lsc-${camId}`, cam.controls.lsc_strength, (v) => `${v}%`],
      [`glbce-${camId}`, `wrap-glbce-${camId}`, `val-glbce-${camId}`, cam.controls.glbce_strength, (v) => `${v}`],
      [`dpc-${camId}`, `wrap-dpc-${camId}`, `val-dpc-${camId}`, cam.controls.dpc_strength, (v) => `${v}`],
      [`sat-${camId}`, `wrap-sat-${camId}`, `val-sat-${camId}`, cam.controls.saturation, (v) => `${v}%`],
      [`contrast-${camId}`, `wrap-contrast-${camId}`, `val-contrast-${camId}`, cam.controls.contrast, (v) => `${v}%`],
      [`blvl-${camId}`, `wrap-blvl-${camId}`, `val-blvl-${camId}`, cam.controls.black_level, (v) => `${v}`],
    ];
    for (const [id, wrap, out, val, fmt] of vpacSliders) {
      setDisabled(id, wrap, !hwActive);
      if (val !== undefined) updateSliderValue(id, out, val, fmt(val));
    }

    if (camId === "csi0") {
      setDisabled("aetarget-csi0", "wrap-aetarget-csi0", !cam.controls.ae);
      updateSliderValue("aetarget-csi0", "val-aetarget-csi0", cam.controls.ae_target, cam.controls.ae_target.toFixed(2));
    } else {
      const isImx477 = cam.driver === "imx477";
      if (cam.pixel_rate && cam.line_length && cam.height) {
        csi1Timing = {
          pixelRate: cam.pixel_rate,
          lineLength: cam.line_length,
          height: cam.height,
        };
      }
      if (csi1Driver !== cam.driver) {
        csi1Driver = cam.driver || "vd56g3";
        const imgEl = document.getElementById("img-csi1");
        if (imgEl) imgEl.alt = `CSI1 ${cam.sensor || "Camera 1"} live camera feed`;
        const tpSel = document.getElementById("testpat-csi1");
        if (tpSel) {
          tpSel.innerHTML = isImx477
            ? '<option value="0">Disabled (Live Sensor)</option><option value="1">Color Bars</option><option value="2">Solid Color</option><option value="3">Grey Color Bars</option><option value="4">PN9</option>'
            : '<option value="0">Disabled (Live Sensor)</option><option value="1">Solid Color</option><option value="2">Vertical Color Bars</option><option value="3">Horizontal Gray Scale</option><option value="4">Vertical Gray Scale</option><option value="5">Diagonal Gray Scale</option><option value="6">Pseudo Random</option>';
        }
      }
      const wrapMode = document.getElementById("wrap-mode-csi1");
      if (wrapMode) wrapMode.style.display = isImx477 ? "" : "none";
      if (isImx477 && cam.sensor_mode) {
        const modeSel = document.getElementById("mode-csi1");
        const modeOut = document.getElementById("val-mode-csi1");
        if (modeSel && Array.isArray(cam.available_modes) && cam.available_modes.length) {
          const curKeys = Array.from(modeSel.options).map((o) => o.value).join(",");
          const newKeys = cam.available_modes.map((m) => m.id).join(",");
          if (curKeys !== newKeys) {
            modeSel.innerHTML = "";
            for (const m of cam.available_modes) {
              const opt = document.createElement("option");
              opt.value = m.id;
              opt.textContent = m.label;
              modeSel.appendChild(opt);
            }
          }
        }
        if (modeSel && !activeInputs.has("mode-csi1")) modeSel.value = cam.sensor_mode;
        if (modeOut) modeOut.textContent = `${cam.width}×${cam.height} (${cam.bit_depth || 10}b)`;
      }
      const titleEl = document.getElementById("title-csi1");
      const subEl = document.getElementById("sub-csi1");
      if (titleEl) titleEl.textContent = `CSI1 — ${cam.sensor || "Camera 1"}`;
      if (subEl) {
        subEl.textContent = isImx477
          ? "Arducam B0242 4-lane MIPI CSI-2, rolling shutter"
          : "STEVAL-66GYMAI1 on PCB4188D, global shutter";
      }
      const aeLabel = document.getElementById("aelabel-csi1");
      if (aeLabel) aeLabel.textContent = isImx477 ? "Software auto exposure" : "Hardware auto exposure";

      const wrapAeTgt = document.getElementById("wrap-aetarget-csi1");
      const wrapFastFps = document.getElementById("wrap-fastfps-csi1");
      const wrapEvBias = document.getElementById("wrap-evbias-csi1");
      const wrapAeLock = document.getElementById("wrap-aelock-csi1");
      if (wrapAeTgt) wrapAeTgt.style.display = isImx477 ? "" : "none";
      if (wrapFastFps) wrapFastFps.style.display = isImx477 ? "" : "none";
      if (wrapEvBias) wrapEvBias.style.display = isImx477 ? "none" : "";
      if (wrapAeLock) wrapAeLock.style.display = isImx477 ? "none" : "";

      if (isImx477) {
        const ffEl = document.getElementById("fastfps-csi1");
        if (ffEl) ffEl.checked = !!cam.controls.fast_fps;
        setDisabled("aetarget-csi1", "wrap-aetarget-csi1", !cam.controls.ae);
        updateSliderValue("aetarget-csi1", "val-aetarget-csi1", cam.controls.ae_target, cam.controls.ae_target.toFixed(2));
      } else {
        setDisabled("evbias-csi1", "wrap-evbias-csi1", !cam.controls.ae);
        const ev = cam.controls.ev_bias_stops;
        updateSliderValue("evbias-csi1", "val-evbias-csi1", cam.controls.ev_bias, `${ev >= 0 ? "+" : ""}${ev.toFixed(1)} EV`);

        const lockEl = document.getElementById("aelock-csi1");
        if (lockEl) lockEl.checked = !!cam.controls.ae_lock;
        setDisabled("aelock-csi1", "wrap-aelock-csi1", !cam.controls.ae);
      }

      const expInp = document.getElementById("exp-csi1");
      if (expInp && cam.controls.exposure_max) {
        expInp.min = String(cam.controls.exposure_min || 4);
        expInp.max = String(cam.controls.exposure_max);
      }
      const gainInp = document.getElementById("gain-csi1");
      if (gainInp && cam.controls.analogue_gain_max) {
        gainInp.max = String(cam.controls.analogue_gain_max);
      }
      const vbInp = document.getElementById("vblank-csi1");
      if (vbInp && cam.controls.vblank_max) {
        vbInp.min = String(cam.controls.vblank_min || 64);
        vbInp.max = String(cam.controls.vblank_max);
      }

      setDisabled("dgain-csi1", "wrap-dgain-csi1", cam.controls.ae);
      const dg = cam.controls.digital_gain || 256;
      updateSliderValue("dgain-csi1", "val-dgain-csi1", dg, `${(dg / 256).toFixed(2)}×`);

      setDisabled("vblank-csi1", "wrap-vblank-csi1", isImx477 && cam.controls.ae);
      const vb = cam.controls.vblank != null ? cam.controls.vblank : (isImx477 ? 64 : 808);
      const nomFps = csi1Timing.pixelRate / (csi1Timing.lineLength * (csi1Timing.height + vb));
      updateSliderValue("vblank-csi1", "val-vblank-csi1", vb, `${vb} (~${nomFps.toFixed(1)} fps)`);

      const tp = cam.controls.test_pattern || 0;
      const tpSel = document.getElementById("testpat-csi1");
      const tpOut = document.getElementById("val-testpat-csi1");
      if (tpSel && !activeInputs.has("testpat-csi1")) tpSel.value = String(tp);
      if (tpOut) tpOut.textContent = tp === 0 ? "Live" : `Pat #${tp}`;
    }

    const pauseEl = document.getElementById(`pause-${camId}`);
    if (pauseEl) pauseEl.checked = !!cam.controls.paused;
    const recBtn = document.getElementById(`rec-${camId}`);
    if (recBtn) {
      recBtn.style.display = cam.vxe_available ? "" : "none";
      recState[camId] = !!cam.recording;
      recBtn.textContent = cam.recording
        ? `Stop H.264 (${cam.rec_frames || 0}f)`
        : "Rec H.264";
    }
    updateSliderValue(`exp-${camId}`, `val-exp-${camId}`, cam.controls.exposure, `${cam.controls.exposure}`);
    updateSliderValue(
      `gain-${camId}`,
      `val-gain-${camId}`,
      cam.controls.analogue_gain,
      cam.driver === "imx477" ? formatImx477Gain(cam.controls.analogue_gain) : `${cam.controls.analogue_gain}`
    );
    updateSliderValue(`gamma-${camId}`, `val-gamma-${camId}`, cam.controls.gamma, cam.controls.gamma.toFixed(2));
    updateSliderValue(`rgain-${camId}`, `val-rgain-${camId}`, cam.controls.r_gain, cam.controls.r_gain.toFixed(2));
    updateSliderValue(`bgain-${camId}`, `val-bgain-${camId}`, cam.controls.b_gain, cam.controls.b_gain.toFixed(2));
  }

  async function pollStatus() {
    try {
      const res = await fetch("/api/status", { cache: "no-store" });
      if (!res.ok) return;
      const data = await res.json();
      hostMeta.textContent = `${data.host} (${data.ip})`;
      for (const camId of ["csi0", "csi1"]) {
        if (data.cameras && data.cameras[camId]) {
          renderCameraStatus(camId, data.cameras[camId]);
        }
      }
    } catch (_) {
      hostMeta.textContent = "Reconnecting…";
    }
  }

  pollStatus();
  setInterval(pollStatus, 750);
})();
