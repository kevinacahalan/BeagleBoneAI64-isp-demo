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

  // Bind CSI0 (IMX219)
  bindCheckbox("csi0", "hwisp-csi0", "hw_isp");
  bindCheckbox("csi0", "ae-csi0", "ae");
  bindCheckbox("csi0", "awb-csi0", "awb");
  bindCheckbox("csi0", "fliph-csi0", "flip_h");
  bindCheckbox("csi0", "flipv-csi0", "flip_v");
  bindSlider("csi0", "aetarget-csi0", "val-aetarget-csi0", "ae_target", (v) => v.toFixed(2), parseFloat);
  bindSlider("csi0", "exp-csi0", "val-exp-csi0", "exposure", (v) => `${v}`, parseInt);
  bindSlider("csi0", "gain-csi0", "val-gain-csi0", "analogue_gain", (v) => `${v}`, parseInt);
  bindSlider("csi0", "gamma-csi0", "val-gamma-csi0", "gamma", (v) => v.toFixed(2), parseFloat);
  bindSlider("csi0", "rgain-csi0", "val-rgain-csi0", "r_gain", (v) => v.toFixed(2), parseFloat);
  bindSlider("csi0", "bgain-csi0", "val-bgain-csi0", "b_gain", (v) => v.toFixed(2), parseFloat);

  // Bind CSI0 VPAC0/VISS0 Hardware ISP Tuning controls
  bindCheckbox("csi0", "ccm-csi0", "ccm_enable");
  bindSlider("csi0", "nsf4-csi0", "val-nsf4-csi0", "nsf4_strength", (v) => `${v}`, parseInt);
  bindSlider("csi0", "ee-csi0", "val-ee-csi0", "ee_strength", (v) => `${v}`, parseInt);
  bindSlider("csi0", "lsc-csi0", "val-lsc-csi0", "lsc_strength", (v) => `${v}%`, parseInt);
  bindSlider("csi0", "glbce-csi0", "val-glbce-csi0", "glbce_strength", (v) => `${v}`, parseInt);
  bindSlider("csi0", "dpc-csi0", "val-dpc-csi0", "dpc_strength", (v) => `${v}`, parseInt);
  bindSlider("csi0", "sat-csi0", "val-sat-csi0", "saturation", (v) => `${v}%`, parseInt);
  bindSlider("csi0", "contrast-csi0", "val-contrast-csi0", "contrast", (v) => `${v}%`, parseInt);
  bindSlider("csi0", "blvl-csi0", "val-blvl-csi0", "black_level", (v) => `${v}`, parseInt);

  const VPAC_PRESETS = {
    balanced: {
      nsf4_strength: 30, ee_strength: 25, lsc_strength: 45, glbce_strength: 0,
      dpc_strength: 50, saturation: 100, contrast: 100, black_level: 64, gamma: 2.2, ccm_enable: true,
    },
    lowlight: {
      nsf4_strength: 65, ee_strength: 20, lsc_strength: 55, glbce_strength: 45,
      dpc_strength: 75, saturation: 108, contrast: 104, black_level: 64, gamma: 2.3, ccm_enable: true,
    },
    bypass: {
      nsf4_strength: 0, ee_strength: 0, lsc_strength: 0, glbce_strength: 0,
      dpc_strength: 0, saturation: 100, contrast: 100, black_level: 64, gamma: 2.2, ccm_enable: true,
    },
  };

  document.querySelectorAll("[data-vpac-preset]").forEach((btn) => {
    btn.addEventListener("click", () => {
      const key = btn.dataset.vpacPreset;
      const preset = VPAC_PRESETS[key];
      if (!preset) return;
      postControl("csi0", preset);
      showToast(`Applied VPAC0/VISS0 preset: ${btn.textContent}`);
    });
  });

  // Bind CSI1 (VD66GY)
  bindCheckbox("csi1", "ae-csi1", "ae");
  bindCheckbox("csi1", "awb-csi1", "awb");
  bindCheckbox("csi1", "fliph-csi1", "flip_h");
  bindCheckbox("csi1", "flipv-csi1", "flip_v");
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
  bindSlider("csi1", "gain-csi1", "val-gain-csi1", "analogue_gain", (v) => `${v}`, parseInt);
  bindSlider("csi1", "gamma-csi1", "val-gamma-csi1", "gamma", (v) => v.toFixed(2), parseFloat);
  bindSlider("csi1", "rgain-csi1", "val-rgain-csi1", "r_gain", (v) => v.toFixed(2), parseFloat);
  bindSlider("csi1", "bgain-csi1", "val-bgain-csi1", "b_gain", (v) => v.toFixed(2), parseFloat);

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

    if (cam.status === "error") {
      chip.textContent = `Error: ${cam.error || "stream failed"}`;
    } else if (cam.status === "streaming") {
      const ispTag = cam.isp_mode === "VPAC0/VISS0"
        ? `VPAC0/VISS0 (${(cam.hw_vpac_ms || 0).toFixed(1)} ms)`
        : "A72 SW ISP";
      const aeTag = cam.controls.ae ? cam.controls.ae_mode : "Manual exposure";
      const wbTag = cam.controls.awb ? "AWB" : "Manual WB";
      chip.textContent = `${ispTag} | ${aeTag} | ${wbTag} | #${cam.frame_count}`;
    } else {
      chip.textContent = "Initializing sensor…";
    }

    document.getElementById(`luma-${camId}`).textContent = cam.stats.mean_luma.toFixed(3);
    document.getElementById(`clip-${camId}`).textContent = `${cam.stats.clip_pct.toFixed(1)}%`;
    document.getElementById(`wb-${camId}`).textContent = `${cam.stats.r_gain.toFixed(2)} / ${cam.stats.b_gain.toFixed(2)}`;
    document.getElementById(`isp-${camId}`).textContent = cam.hw_vpac_ms != null
      ? `VPAC ${cam.hw_vpac_ms.toFixed(1)} / ${cam.proc_ms.toFixed(1)} ms`
      : `${cam.proc_ms.toFixed(1)} ms`;
    document.getElementById(`expread-${camId}`).textContent = `${cam.controls.exposure}`;
    document.getElementById(`gainread-${camId}`).textContent = `${cam.controls.analogue_gain}`;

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

    if (camId === "csi0") {
      const hwEl = document.getElementById("hwisp-csi0");
      const hwActive = !!cam.controls.hw_isp;
      if (hwEl) hwEl.checked = hwActive;
      setDisabled("hwisp-csi0", "wrap-hwisp-csi0", !cam.hw_isp_available);
      setDisabled("aetarget-csi0", "wrap-aetarget-csi0", !cam.controls.ae);
      updateSliderValue("aetarget-csi0", "val-aetarget-csi0", cam.controls.ae_target, cam.controls.ae_target.toFixed(2));

      const badge = document.getElementById("badge-vpac-csi0");
      if (badge) {
        badge.textContent = hwActive ? "Hardware pipeline active" : "A72 SW mode (VPAC off)";
        badge.classList.toggle("is-off", !hwActive);
      }
      const ccmEl = document.getElementById("ccm-csi0");
      if (ccmEl) ccmEl.checked = !!cam.controls.ccm_enable;
      setDisabled("ccm-csi0", "wrap-ccm-csi0", !hwActive);
      document.querySelectorAll("[data-vpac-preset]").forEach((b) => {
        b.disabled = !hwActive;
      });
      const vpacSliders = [
        ["nsf4-csi0", "wrap-nsf4-csi0", "val-nsf4-csi0", cam.controls.nsf4_strength, (v) => `${v}`],
        ["ee-csi0", "wrap-ee-csi0", "val-ee-csi0", cam.controls.ee_strength, (v) => `${v}`],
        ["lsc-csi0", "wrap-lsc-csi0", "val-lsc-csi0", cam.controls.lsc_strength, (v) => `${v}%`],
        ["glbce-csi0", "wrap-glbce-csi0", "val-glbce-csi0", cam.controls.glbce_strength, (v) => `${v}`],
        ["dpc-csi0", "wrap-dpc-csi0", "val-dpc-csi0", cam.controls.dpc_strength, (v) => `${v}`],
        ["sat-csi0", "wrap-sat-csi0", "val-sat-csi0", cam.controls.saturation, (v) => `${v}%`],
        ["contrast-csi0", "wrap-contrast-csi0", "val-contrast-csi0", cam.controls.contrast, (v) => `${v}%`],
        ["blvl-csi0", "wrap-blvl-csi0", "val-blvl-csi0", cam.controls.black_level, (v) => `${v}`],
      ];
      for (const [id, wrap, out, val, fmt] of vpacSliders) {
        setDisabled(id, wrap, !hwActive);
        if (val !== undefined) updateSliderValue(id, out, val, fmt(val));
      }
    } else {
      setDisabled("evbias-csi1", "wrap-evbias-csi1", !cam.controls.ae);
      const ev = cam.controls.ev_bias_stops;
      updateSliderValue("evbias-csi1", "val-evbias-csi1", cam.controls.ev_bias, `${ev >= 0 ? "+" : ""}${ev.toFixed(1)} EV`);
    }

    updateSliderValue(`exp-${camId}`, `val-exp-${camId}`, cam.controls.exposure, `${cam.controls.exposure}`);
    updateSliderValue(`gain-${camId}`, `val-gain-${camId}`, cam.controls.analogue_gain, `${cam.controls.analogue_gain}`);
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
