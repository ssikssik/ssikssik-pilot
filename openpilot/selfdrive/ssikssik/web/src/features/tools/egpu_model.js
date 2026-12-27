"use strict";
import { hostModelName, renderLibrary } from "./model_library.js";

const POLL_INTERVAL_MS = 2000;
let pollTimer = null;
let lastStatus = null;
let restartPending = false;

let reconnectPending = false;
let jetpackPending = false;

const FALLBACK_STRINGS = {
  reconnect: "Reconnect eGPU",
  reconnect_confirm: "Park and disengage driving assistance. Retry once without rebooting? The internal model stays active during verification.",
  reconnect_requested: "Reconnect requested. Check eGPU status for the result.",
  reconnect_hint: "Check USB, park and disengage driving assistance. Reconnect when the internal model is stable.",
  recovering: "eGPU reconnecting",
  recovering_detail: "The internal model remains in use while eGPU recovery is attempted, up to three times.",
  recovery_ready: "eGPU READY",
  recovery_ready_detail: "Test calculations passed. The internal model remains in use until the vehicle stops or you intervene with steering.",
  recovery_stopped: "eGPU recovery stopped",
  recovery_stopped_detail: "The internal model remains in use. Once parked, restart the comma. Recovery stopped because a check failed or the retry limit was reached.",
  title: "eGPU big model",
  checking: "Checking model",
  downloading: "Downloading",
  verifying: "Verifying download",
  ready: "Ready to compile",
  waiting_for_ignition: "Waiting for ignition",
  compiling: "Compiling eGPU model",
  compiled: "Ready to use",
  error: "eGPU setup failed",
  runtime_error: "eGPU unavailable",
  recovery_restart: "Once parked, open User / System below and press Reboot once. If this happens again, send a screenshot of this card for support.",
  waiting_for_network: "Waiting for network / automatic retry",
  installing: "Installing eGPU package",
  installed: "Installed · next start",
  active: "eGPU running",
  waiting_for_network_detail: "Keep an internet connection available. Installation retries automatically every 30 seconds.",
  installing_detail: "Preparing the verified model and runtime. The current driving model continues running.",
  installed_detail: "Installation is complete. The eGPU will be tried at the next ignition session; no restart is needed while driving.",
  active_detail: "The eGPU is currently running the driving model.",
  failure_dns: "Cannot resolve the download server address. Check the internet connection; retry is automatic.",
  failure_clock: "Certificate not yet valid. Waiting for the device clock/network to recover; retry is automatic.",
  failure_network: "Download connection interrupted. Retrying automatically.",
  failure_server: "The download server is temporarily unavailable. Retrying automatically.",
  failure_certificate: "Server certificate verification failed. The download was stopped; verification remains enabled.",
  failure_download: "The server refused the download or the requested file is unavailable.",
  failure_storage: "Not enough free storage to install the eGPU package.",
  failure_install: "The eGPU package could not be installed or verified. The saved diagnostic report contains the cause.",
  failure_rejected: "A previous failure blocked this model. Compiling again does not resolve a runtime failure. If it remains after a reboot, download the diagnostics and send them for support.",
  diagnostics: "Download diagnostics",
  retry_verification: "Recheck blocked model after reboot",
  retry_confirm: "Keep the diagnostic report and retry file checks and a startup inference test after the next full reboot? This does not start the GPU now.",
  retry_pending: "Verification is scheduled. Reboot comma once while parked. No files or diagnostics have been deleted.",
  retry_offroad: "Turn ignition off and wait for the offroad screen to schedule verification. Then reboot comma while parked.",
  blocked_device: "GPU/USB timeout or hang: this model is blocked for this boot. A full reboot automatically retries file checks and startup inference. Repeated failures need device/power/USB diagnosis.",
  blocked_verify: "This model is blocked after a failed check. You can schedule one new verification after reboot. File and output checks remain mandatory; another failure falls back to the internal model.",
  blocked_missing: "This model is blocked, but its diagnostic identity is missing or inconsistent. Send the diagnostic report for support; automatic release is unavailable.",
  failure_runtime: "The eGPU could not start or continue running. The internal model is selected.",
  failure_pcie: "The eGPU connection could not start. The internal model is selected.",
  failure_timeout: "The eGPU took too long to respond. The internal model is selected.",
  failure_usb: "Communication with the eGPU was interrupted. The internal model is selected.",
  checking_detail: "Checking the model catalog. You can keep using openpilot.",
  downloading_detail: "Download may continue while driving. Do not restart or power off until it finishes.",
  verifying_detail: "Checking the complete file. This can take a moment.",
  ready_detail: "Park, turn ignition on, then restart once to compile.",
  waiting_for_ignition_detail: "Keep the car parked and ignition on, then restart to compile.",
  compiling_detail: "Keep the car parked and ignition on. The screen will update when compilation finishes.",
  compiled_detail: "The eGPU big model is compiled and will be selected automatically.",
  error_detail: "The eGPU is not ready. Send a screenshot of this card for support.",
  restart: "Restart & compile",
  restart_confirm: "Park the car and turn ignition on. Restart now to compile the eGPU big model?",
  restart_requested: "Restart requested. Compilation will begin during boot.",
  host_usb_error: "Comma USB setup blocked",
  handoff_opt_in_missing: "USB ADB handoff permission is missing.",
  handoff_opt_in_invalid: "USB ADB permission marker ownership, permissions or file type failed validation.",
  handoff_controller: "The USB controller is unsupported.",
  handoff_platform: "The required comma platform marker is missing.",
  handoff_offroad: "Turn ignition off and wait for comma to enter offroad.",
  handoff_usb_role: "Comma USB has not entered device role (ufp).",
  handoff_gadget_identity: "The g1 USB identity differs from the expected ADB gadget.",
  handoff_gadget_functions: "The g1 functions differ from the expected ADB and network configuration.",
  handoff_gadget_tree: "USB gadget entry count or file type validation failed.",
  handoff_controller_changed: "The g1 USB controller binding changed during validation.",
  handoff_other_owner: "Another USB gadget has a bound controller.",
  handoff_lock_invalid: "USB handoff lock ownership or file type is invalid.",
  handoff_lock_busy: "Another USB handoff is in progress.",
  handoff_udc_attribute: "The g1 controller attribute has an invalid file type.",
  handoff_write_failed: "The USB controller unbind write was incomplete.",
  handoff_still_bound: "The g1 gadget remains bound after the unbind request.",
  handoff_io_error: "USB handoff file access failed. See the stage and error number below.",
  handoff_not_root: "The USB handoff helper requires root privileges.",
  handoff_helper_failed: "The USB handoff helper exited without a reason.",
  host_ok: "Connected",
  host_warning: "High temperature",
  host_error: "Host error / connection lost",
  host_unknown: "Waiting for current host health",
  version_server: "Jetson server",
  version_updated: "Auto-update confirmed",
  version_installed: "Installed",
  version_pending: "Auto-update pending",
  version_confirming: "Awaiting confirmation",
  version_unknown: "Version unknown",
  version_newer: "Newer version installed",
  version_unsupported: "Manual update needed",
  version_checked: "Last checked",
  version_hint: "Stay in Park or turn the ignition off. Keep the Jetson connected by USB.",
  version_downloading: "Downloading",
  version_uploading: "Sending to Jetson",
  version_keep: "Stay in Park and keep power and USB connected.",
  jetpack_available: "Update available",
  jetpack_current: "Up to date",
  jetpack_requested: "Waiting to start",
  jetpack_lost: "No response",
  jetpack_failed: "Update failed",
  jetpack_check: "Checking",
  jetpack_confirm_state: "Confirm data use",
  jetpack_download: "Downloading",
  jetpack_ready: "Waiting to install",
  jetpack_install: "Installing",
  jetpack_reboot: "Restarting",
  jetpack_finish: "Installing Jetson server",
  jetpack_wait_hint: "Stay in Park and wait for the Jetson to connect.",
  jetpack_download_hint: "Keep the Jetson powered and its USB connected. Installation starts only in Park.",
  jetpack_confirm_hint: "About {size} is downloaded over the comma's LTE. On Wi-Fi it starts automatically.",
  jetpack_install_hint: "Do not turn off the Jetson. The update continues after it restarts.",
  jetpack_lost_hint: "Check the Jetson's power and USB connection.",
  jetpack_update: "Update to {target}",
  jetpack_use_lte: "Download {size} over LTE",
  jetpack_cancel: "Don't download",
  jetpack_title: "JetPack update",
  jetpack_confirm: "Update the Jetson to JetPack {target}?\n\n\u2022 This is experimental. If it fails, you may need a PC to reinstall the Jetson.\n\u2022 The comma cannot go back to the previous version.\n\u2022 Stay in Park. Keep the Jetson powered and its USB connected.\n\u2022 If the Jetson is offline, the comma's internet is used. On LTE you see the size and are asked again.\n\u2022 About 3 GB is downloaded and the Jetson restarts. At least 10 GB must be free.\n\u2022 Model engines are built again afterwards.",
  jetpack_error_board: "This Jetson board is not supported.",
  jetpack_error_version: "This JetPack version is not supported.",
  jetpack_error_space: "The Jetson does not have enough free space.",
  jetpack_error_network: "Neither the Jetson nor the comma could reach the update servers. Check the internet connection and try again.",
  jetpack_error_data: "Stopped because LTE data use was not confirmed. Try again.",
  jetpack_error_plan: "Not started: it conflicts with other installed packages.",
  jetpack_error_packages: "Not started: the Jetson's packages have a problem.",
  jetpack_error_server: "The new Jetson server could not be prepared. Try again.",
  jetpack_error_install: "The packages were not fully installed. Keep the Jetson on and try again.",
  jetpack_error_internal: "The Jetson reported an error. Try again.",
  host_temp: "Temp",
  host_gpu: "GPU load",
  host_power: "Power",
  host_fan: "Fan",
  host_update_ip: "Update the Jetson server",
  host_no_lan: "No Wi-Fi or Ethernet IPv4 address",
  host_wait: "Waiting for readings",
  noo_preparing: "Preparing NOO v8",
  noo_steps: "Model download, engine build and inference check. Keep the ignition off and both devices powered.",
  noo_step_download: "Downloading model",
  noo_step_build: "Building engine",
  noo_step_check: "Checking inference",
  model_preparing: "Preparing model",
  model_step_download: "Downloading model",
  model_step_upload: "Sending model",
  model_step_build: "Building engine",
  noo_keep: "Keep the ignition off and both devices powered.",
  host_ip: "Host IP",
  host_last_ip: "Last confirmed IP",
  host_no_ip: "Waiting for IP address",
  host_not_connected: "Host not connected",
  host_unavailable: "Host connection unavailable",
  host_health_unavailable: "Host health unavailable",
};

function t(key) {
  return typeof getUIText === "function" ? getUIText(`egpu_model_${key}`, FALLBACK_STRINGS[key] || key) : (FALLBACK_STRINGS[key] || key);
}

function hostAddress(host, server) {
  if (host.reports_ip !== false && host.addresses?.length) return host.addresses.join(", ");
  if (host.reports_ip === true) return t("host_no_lan");
  // Idle status can omit addresses even when USB inference supports them.
  // Only known releases before 0.6 lack IP reporting altogether.
  const legacy = /^0\.10\.4-ssikssik-(?:n16\.[1-5]|0\.[1-5](?:\.[1-9]\d{0,5}[a-z]?)?)$/.test(server?.version);
  return t(host.reports_ip === false && legacy ? "host_update_ip" : "host_no_ip");
}

function hostReason(reason) {
  const code = String(reason || "").match(/\[adb-handoff:([a-z_]+)\]/)?.[1];
  const key = `handoff_${code}`;
  if (code && FALLBACK_STRINGS[key]) return `${t(key)} · ${reason}`;
  return ({
    "Host not connected": t("host_not_connected"),
    "Host connection unavailable": t("host_unavailable"),
    "Host health unavailable": t("host_health_unavailable"),
  })[reason] || reason;
}

function formatBytes(value) {
  const bytes = Math.max(0, Number(value) || 0);
  if (bytes < 1024 * 1024) return `${(bytes / 1024).toFixed(0)} KB`;
  return `${(bytes / (1024 * 1024)).toFixed(bytes >= 1024 * 1024 * 1024 ? 0 : 1)} MB`;
}

function elapsedText(startedAt) {
  const elapsed = Math.max(0, Math.floor(Date.now() / 1000 - (Number(startedAt) || Date.now() / 1000)));
  const minutes = Math.floor(elapsed / 60);
  return `${String(minutes).padStart(2, "0")}:${String(elapsed % 60).padStart(2, "0")}`;
}

// Servers from 0.9.4b report the current step and its percentage. Older ones
// report neither, so show only that preparation is running.
const NOO_STEPS = ["download", "build", "check"];
// Any other model. A step already done earlier is skipped.
const MODEL_STEPS = ["download", "upload", "build"];

function progressText(steps, name, value, prefix) {
  const step = steps.indexOf(name);
  if (step < 0 || !Number.isFinite(value)) return { fraction: null, current: "" };
  const fraction = Math.min(1, Math.max(0, value));
  return { fraction, current: `${step + 1}/${steps.length} ${t(`${prefix}_step_${name}`)} ${Math.floor(fraction * 100)}%` };
}

function modelPreparation(host) {
  const item = host?.state === "loading" ? host.preparation : null;
  if (item?.stage !== "noo-v8") {
    // Server updates name their own step and have their own row.
    const { fraction, current } = item?.step ? {} : progressText(MODEL_STEPS, item?.stage, item?.fraction, "model");
    return current ? { title: t("model_preparing"), detail: `${current} · ${t("version_keep")}`, fraction } : null;
  }
  const { fraction, current } = progressText(NOO_STEPS, item.step, item.fraction, "noo");
  return {
    title: t("noo_preparing"),
    detail: [current, t(current ? "noo_keep" : "noo_steps")].filter(Boolean).join(" · "),
    fraction,
  };
}

function modelDisplayName(status) {
  const explicitName = String(status?.display_name || "").trim();
  if (explicitName) return explicitName;

  const modelId = String(status?.model_id || "").toLowerCase();
  if (modelId.includes("springbock")) return "Springbok";
  if (modelId.includes("light-speed-2")) return "Light speed 2";
  if (modelId.includes("light-speed")) return "Light speed";
  if (modelId.includes("flip-flop")) return "Flip Flop";
  if (modelId.includes("md-v3")) return "MD v3";
  if (modelId.includes("nav-n16")) return "N16 Nav (NOO)";
  if (modelId.includes("comma-nav-")) return "Nav Model (cf8f6120)";
  if (modelId.includes("pr39047") || modelId.includes("mdm-v1") || modelId.includes("6f4c0faf-256f2178") || modelId.includes("4bfb5340-e20cde17")) return "Mountain Dew";
  if (modelId.includes("pr38932") || modelId.includes("cinque-v3")) return "Cinque v3";
  if (modelId.includes("pr38823") || modelId.includes("cinque-v2")) return "Cinque v2";
  if (modelId.includes("pr38771") || modelId.includes("cinque-terre")) return "Cinque Terre";
  if (modelId.includes("bmrlanpv6")) return "BMRLNAP v6";
  if (modelId.includes("pr38739") || modelId.includes("tgc")) return "TGC";
  if (modelId.includes("pr38726") || modelId.includes("time-to-go")) return "Time to Go";
  return "";
}

function modelDisplayTitle(status, fallbackTitle = t("title")) {
  const name = modelDisplayName(status);
  return name ? `${name} · eGPU` : fallbackTitle;
}

function render(status = lastStatus) {
  renderStatus(status);
  renderLibrary(status?.library, false, status?.jetlink || null);
}

// The comma downloads the server package, then sends it over USB.
function serverUpdate(host) {
  const item = host?.state === "loading" ? host.preparation : null;
  const step = { "server-download": "version_downloading", "server-upload": "version_uploading" }[item?.step];
  if (!step) return null;
  const percent = Number.isFinite(item.fraction) ? Math.floor(Math.min(1, Math.max(0, item.fraction)) * 100 + 1e-6) : 0;
  return { label: `${t(step)} ${percent}%`, percent };
}

function renderServerVersion(server, update = null) {
  const row = document.getElementById("jetlinkVersion");
  row.hidden = !server;
  if (!server) return;
  const { state, version, target, checked } = server;
  const short = value => value.split("-ssikssik-").pop();
  const current = version ? short(version) : "—";
  const pending = state === "pending" || state === "confirming";
  const name = document.getElementById("jetlinkVersionName");
  name.textContent = `${t("version_server")} ${current}` + (pending ? ` → ${short(target)}` : "");
  name.title = version ? current : "";
  row.dataset.state = update ? "pending" : state;
  document.getElementById("jetlinkVersionState").textContent = update ? update.label : t(`version_${state}`);
  const progress = document.getElementById("jetlinkVersionProgress");
  progress.hidden = !update;
  progress.ariaValueNow = update ? String(update.percent) : null;
  document.getElementById("jetlinkVersionProgressBar").style.width = `${update?.percent || 0}%`;
  const date = new Date(checked * 1000);
  const pad = n => String(n).padStart(2, "0");
  document.getElementById("jetlinkVersionDetail").textContent = update ? t("version_keep") : checked
    ? `${t("version_checked")} ${date.getFullYear()}.${pad(date.getMonth() + 1)}.${pad(date.getDate())} ${pad(date.getHours())}:${pad(date.getMinutes())}`
    : t("version_hint");
}

const JETPACK_STEPS = ["check", "confirm", "download", "ready", "install", "reboot", "finish"];

function renderJetpack(jetpack) {
  const row = document.getElementById("jetpackVersion");
  row.hidden = !jetpack;
  if (!jetpack) return;
  const { state, version, target } = jetpack;
  const running = JETPACK_STEPS.includes(state);
  const measured = state === "download" || state === "install";
  const percent = Math.min(100, Math.max(0, Number(jetpack.percent) || 0));
  document.getElementById("jetpackVersionName").textContent =
    `JetPack ${version || "—"}` + (running || state === "requested" ? ` → ${target}` : "");
  row.dataset.state = running || state === "requested" ? "pending" : state;
  document.getElementById("jetpackVersionState").textContent = t(state === "confirm" ? "jetpack_confirm_state" : `jetpack_${state}`) + (measured ? ` ${percent}%` : "");
  const progress = document.getElementById("jetpackVersionProgress");
  progress.hidden = !measured;
  progress.ariaValueNow = measured ? String(percent) : null;
  document.getElementById("jetpackVersionProgressBar").style.width = measured ? `${percent}%` : "0%";
  const mb = Number(jetpack.mb) || 0;
  const size = mb >= 1000 ? `${(mb / 1000).toFixed(1)}GB` : `${mb}MB`;
  const reason = `jetpack_error_${jetpack.error || "internal"}`;
  document.getElementById("jetpackVersionDetail").textContent = {
    requested: t("jetpack_wait_hint"), check: t("jetpack_download_hint"),
    confirm: t("jetpack_confirm_hint").replace("{size}", size), download: t("jetpack_download_hint"),
    ready: t("version_keep"), install: t("jetpack_install_hint"), reboot: t("jetpack_install_hint"), finish: t("jetpack_install_hint"),
    lost: t("jetpack_lost_hint"), failed: t(Object.hasOwn(FALLBACK_STRINGS, reason) ? reason : "jetpack_error_internal"),
  }[state] || "";
  const button = document.getElementById("btnJetpackUpdate");
  button.hidden = !jetpack.can_start;
  button.disabled = jetpackPending;
  button.textContent = state === "confirm" ? t("jetpack_use_lte").replace("{size}", size) : t("jetpack_update").replace("{target}", target);
  const cancel = document.getElementById("btnJetpackCancel");
  cancel.hidden = !jetpack.can_cancel;
  cancel.disabled = jetpackPending;
  cancel.textContent = t("jetpack_cancel");
}

async function cancelJetpack() {
  const jetpack = lastStatus?.library?.orin_jetpack;
  if (jetpackPending || !jetpack?.can_cancel) return;
  jetpackPending = true;
  render();
  try {
    await postJson("/api/egpu/model/library", { action: "jetpack_cancel", model: jetpack.target });
  } catch (error) {
    if (typeof showAppToast === "function") showAppToast(`${t("error")}: ${error?.message || error}`, { tone: "error" });
  } finally {
    jetpackPending = false;
    await refresh();
  }
}

async function requestJetpack() {
  const target = lastStatus?.library?.orin_jetpack?.target;
  if (jetpackPending || !target) return;
  // The button for cellular data already names the size.
  if (lastStatus.library.orin_jetpack.state !== "confirm" && !await appConfirm(t("jetpack_confirm").replace("{target}", target), { title: t("jetpack_title") })) return;
  if (jetpackPending || !lastStatus?.library?.orin_jetpack?.can_start) return;
  jetpackPending = true;
  render();
  try {
    await postJson("/api/egpu/model/library", { action: "jetpack", model: target });
  } catch (error) {
    // The server refuses while driving. It has not sent anything to the Jetson.
    if (typeof showAppToast === "function") showAppToast(t("version_hint"), { tone: "error" });
  } finally {
    jetpackPending = false;
    await refresh();
  }
}

function renderStatus(status) {
  const card = document.getElementById("egpuModelCard");
  if (!card) return;
  lastStatus = status;
  if (!status?.available && !status?.jetlink) {
    card.hidden = true;
    return;
  }

  const state = String(status.state || "checking");
  const percent = Number(status.progress);
  const running = ["checking", "downloading", "verifying", "compiling", "waiting_for_network", "installing"].includes(state);
  const stateEl = document.getElementById("egpuModelState");
  const detailEl = document.getElementById("egpuModelDetail");
  const recoveryEl = document.getElementById("egpuModelRecovery");
  recoveryEl.hidden = true;
  recoveryEl.textContent = "";
  const progressEl = document.getElementById("egpuModelProgress");
  const progressBar = document.getElementById("egpuModelProgressBar");
  const amountEl = document.getElementById("egpuModelAmount");
  const action = document.getElementById("btnEgpuCompileRestart");
  const diagnostics = document.getElementById("egpuModelDiagnostics");
  let retryButton = document.getElementById("btnEgpuRetryVerification");
  if (!retryButton) {
    retryButton = document.createElement("button");
    retryButton.id = "btnEgpuRetryVerification";
    retryButton.className = action.className;
    retryButton.type = "button";
    retryButton.addEventListener("click", requestVerification);
    action.after(retryButton);
  }
  const blocked = !!status.rejection?.blocked && !status.active;
  let reconnect = document.getElementById("btnEgpuReconnect");
  if (!reconnect) {
    reconnect = document.createElement("button");
    reconnect.id = "btnEgpuReconnect";
    reconnect.className = action.className;
    reconnect.type = "button";
    reconnect.addEventListener("click", requestReconnect);
    action.after(reconnect);
  }
  reconnect.hidden = typeof status.can_reconnect !== "boolean" || !status.available || !status.compiled || status.active || blocked;
  reconnect.disabled = reconnectPending || !status.can_reconnect;
  reconnect.textContent = t(reconnectPending ? "checking" : "reconnect");
  retryButton.hidden = !status.available || !blocked;
  retryButton.textContent = t("retry_verification");
  retryButton.disabled = !status.rejection?.can_request || !!status.rejection?.retry_pending;
  if (diagnostics) {
    diagnostics.hidden = !status.available || state !== "error" || !!status.active;
    diagnostics.textContent = t("diagnostics");
  }

  const hostEl = document.getElementById("jetlinkHealth");
  const stats = document.getElementById("jetlinkStats");
  const host = status.jetlink;
  renderServerVersion(host && status.library?.orin_server, serverUpdate(host));
  renderJetpack(host && status.library?.orin_jetpack);
  const preparing = modelPreparation(host);
  const usbBlocked = String(host?.reason || "").includes("[adb-handoff:");
  const fresh = host && host.fresh !== false && !usbBlocked;
  hostEl.hidden = !host;
  stats.hidden = !fresh;
  for (const [id, key, value, digits, unit] of [
    ["Temp", "host_temp", host?.temp_c, 1, " °C"],
    ["Gpu", "host_gpu", host?.gpu_load_pct, 0, "%"],
    ["Power", "host_power", host?.power_w, 1, " W"],
    ["Fan", "host_fan", host?.fan_rpm, 0, " rpm"],
  ]) {
    document.getElementById("jetlink" + id + "Label").textContent = t(key);
    let text = fresh && Number.isFinite(value) ? value.toFixed(digits) + unit : "—";
    if (id === "Gpu" && fresh && Number.isFinite(host?.gpu_clock_mhz) && host.gpu_clock_mhz > 0) {
      const mhz = `${Math.round(host.gpu_clock_mhz)} MHz`;
      text = text === "—" ? mhz : `${text} · ${mhz}`;
    }
    document.getElementById("jetlink" + id).textContent = text;
  }
  if (host) {
    const severity = ["ok", "warning", "error", "unknown"].includes(host.severity) ? host.severity : "unknown";
    const connection = usbBlocked ? t("host_usb_error") : preparing ? preparing.title : t(`host_${severity}`);
    const name = host.state === "ready" && severity !== "error" && !usbBlocked
      ? hostModelName(status.library, host) : "";
    const title = name ? `${host.label} ${name}` : host.label;
    const parked = host.parked_ip === true && host.active === false && host.fresh === false && !usbBlocked;
    const label = parked && host.reports_ip === true ? t("host_last_ip") : t("host_ip");
    const ip = fresh || parked ? `${label}: ${hostAddress(host, status.library?.orin_server)}`
      : host.active && !host.reason ? t("host_wait") : "";
    hostEl.textContent = [
      !status.available ? "" : title,
      !status.available ? "" : connection,
      !status.available ? "" : preparing?.detail,
      ip,
      host.reason ? hostReason(host.reason) : "",
    ].filter(Boolean).join(" · ");
    if (!status.available) document.getElementById("egpuModelTitle").textContent = title;
    hostEl.style.color = severity === "error" ? "var(--md-danger)" : severity === "warning" ? "var(--md-warning)" : "";
  }
  if (!status.available) {
    card.hidden = false;
    card.dataset.state = host.severity === "error" ? "error" : "compiled";
    if (preparing && !usbBlocked) card.classList.add("is-running");
    else card.classList.remove("is-running");
    stateEl.textContent = usbBlocked ? t("host_usb_error") : preparing ? preparing.title : t(`host_${host.severity || "unknown"}`);
    detailEl.textContent = usbBlocked ? "" : preparing?.detail || "";
    progressEl.hidden = usbBlocked || !Number.isFinite(preparing?.fraction);
    progressBar.style.width = progressEl.hidden ? "0%" : `${preparing.fraction * 100}%`;
    amountEl.textContent = "";
    action.hidden = true;
    return;
  }

  card.hidden = false;
  card.dataset.state = state;
  card.classList.toggle("is-running", running);
  document.getElementById("egpuModelTitle").textContent = modelDisplayTitle(status);
  const active = status.active && ["compiled", "installed"].includes(state);
  const runtimeFailure = state === "error" && ["runtime", "pcie", "timeout", "usb"].includes(status.error_code);
  stateEl.textContent = t(active ? "active" : runtimeFailure ? "runtime_error" : state);
  const failureKey = `failure_${status.error_code}`;
  // Raw worker stages and exception messages remain in the API and saved logs.
  // The card explains the next user action, including a safe fallback for new error codes.
  detailEl.textContent = status.error_code
    ? t(Object.hasOwn(FALLBACK_STRINGS, failureKey) ? failureKey : "error_detail")
    : t(active ? "active_detail" : `${state}_detail`);
  recoveryEl.hidden = !runtimeFailure;
  recoveryEl.textContent = runtimeFailure ? t("recovery_restart") : "";
  if (!reconnect.hidden && (runtimeFailure || state === "recovery_stopped")) {
    if (runtimeFailure) recoveryEl.textContent = t("reconnect_hint");
    else detailEl.textContent = t("reconnect_hint");
  }
  if (blocked) {
    const rejection = status.rejection;
    detailEl.textContent = t(rejection.reason === "device_restart_required" ? "blocked_device"
      : rejection.reason === "diagnostics_missing" ? "blocked_missing" : "blocked_verify");
    if (rejection.error) detailEl.textContent += ` · ${rejection.phase || ""}: ${rejection.error}`;
    recoveryEl.hidden = rejection.reason === "diagnostics_missing";
    recoveryEl.textContent = t(rejection.retry_pending ? "retry_pending" : "retry_offroad");
  }

  const showProgress = state === "downloading" && Number.isFinite(percent);
  progressEl.hidden = !showProgress;
  progressBar.style.width = `${Math.min(100, Math.max(0, percent || 0))}%`;
  amountEl.textContent = showProgress
    ? `${formatBytes(status.downloaded_bytes)} / ${formatBytes(status.total_bytes)} · ${percent.toFixed(1)}%`
    : (state === "compiling" ? elapsedText(status.started_at) : "");

  action.textContent = restartPending ? t("checking") : t("restart");
  action.hidden = !["ready", "waiting_for_ignition", "error"].includes(state) || status.compiled || status.error_code === "rejected";
  action.disabled = restartPending || !status.can_restart;
}

async function refresh() {
  try {
    render(await getJson("/api/egpu/model"));
  } catch (_error) {
    if (lastStatus?.jetlink) render({ ...lastStatus, jetlink: {
      ...lastStatus.jetlink, state: "disconnected", active: false, sha256: null, severity: "unknown", addresses: [], temp_c: null, reason: "", fresh: false,
    } });
  } finally {
    window.clearTimeout(pollTimer);
    pollTimer = window.setTimeout(refresh, POLL_INTERVAL_MS);
  }
}

async function requestReconnect() {
  if (reconnectPending || !lastStatus?.can_reconnect) return;
  if (!await appConfirm(t("reconnect_confirm"), { title: t("reconnect") })) return;
  if (reconnectPending || !lastStatus?.can_reconnect) return;
  reconnectPending = true;
  document.getElementById("btnEgpuReconnect").disabled = true;
  try {
    await postJson("/api/egpu/model/reconnect", {});
    if (typeof showAppToast === "function") showAppToast(t("reconnect_requested"));
  } catch (error) {
    if (typeof showAppToast === "function") showAppToast(t("reconnect_hint"), { tone: "error" });
  } finally {
    reconnectPending = false;
    await refresh();
  }
}

async function requestCompileRestart() {
  document.getElementById("modelLibraryDialog")?.close();
  if (!await appConfirm(t("restart_confirm"), { title: t("restart") })) return;
  const button = document.getElementById("btnEgpuCompileRestart");
  restartPending = true;
  if (button) {
    button.disabled = true;
    button.textContent = t("checking");
  }
  try {
    await postJson("/api/egpu/model/compile-restart", {});
    if (typeof showAppToast === "function") showAppToast(t("restart_requested"));
    return;
  } catch (error) {
    restartPending = false;
    if (typeof showAppToast === "function") {
      showAppToast(`${t("error")}: ${error?.message || error}`, { tone: "error", duration: 5000 });
    }
    if (typeof showError === "function") showError("eGPU model", error);
    await refresh();
  }
}

async function requestVerification() {
  document.getElementById("modelLibraryDialog")?.close();
  const sha256 = lastStatus?.sha256;
  if (!await appConfirm(t("retry_confirm"), { title: t("retry_verification") })) return;
  const button = document.getElementById("btnEgpuRetryVerification");
  if (button) button.disabled = true;
  try {
    await postJson("/api/egpu/model/retry-verification", { sha256 });
    if (typeof showAppToast === "function") showAppToast(t("retry_pending"));
  } catch (error) {
    if (typeof showAppToast === "function") showAppToast(`${t("error")}: ${error?.message || error}`, { tone: "error" });
  }
  await refresh();
}

function init() {
  const button = document.getElementById("btnEgpuCompileRestart");
  if (button && button.dataset.bound !== "1") {
    button.dataset.bound = "1";
    button.addEventListener("click", requestCompileRestart);
  }
  const jetpack = document.getElementById("btnJetpackUpdate");
  if (jetpack && jetpack.dataset.bound !== "1") {
    jetpack.dataset.bound = "1";
    jetpack.addEventListener("click", requestJetpack);
    document.getElementById("btnJetpackCancel").addEventListener("click", cancelJetpack);
  }
  if (!pollTimer) refresh();
}

const SsikssikEgpuModel = Object.freeze({ init, refresh, render });
globalThis.SsikssikEgpuModel = SsikssikEgpuModel;

export { SsikssikEgpuModel, modelDisplayName, modelDisplayTitle };
