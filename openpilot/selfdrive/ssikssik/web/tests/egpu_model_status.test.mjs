import assert from "node:assert/strict";
import test from "node:test";
import { readFileSync } from "node:fs";
import vm from "node:vm";

import { SsikssikEgpuModel } from "../src/features/tools/egpu_model.js";

for (const language of ["ko", "en"]) {
  test(`blocked GPU shows cause, next-boot recovery and gated action (${language})`, (t) => {
    const savedDocument = globalThis.document;
    const savedTranslator = globalThis.getUIText;
    t.after(() => { globalThis.document = savedDocument; globalThis.getUIText = savedTranslator; });
    let strings;
    vm.runInNewContext(readFileSync(new URL(`../js/translations/${language}.js`, import.meta.url), "utf8"), {
      window: { SsikssikTranslations: { register(_language, translation) { strings = translation.strings; } } },
    });
    const elements = new Map();
    globalThis.document = { getElementById(id) {
      if (!elements.has(id)) elements.set(id, { dataset: {}, style: {}, classList: { toggle() {} } });
      return elements.get(id);
    } };
    globalThis.getUIText = (key, fallback) => strings[key] || fallback;
    const status = { available: true, state: "error", error_code: "rejected", rejection: {
      blocked: true, can_request: false, reason: "device_restart_required", phase: "boot_validation", error: "RuntimeError: Device hang detected",
    } };
    SsikssikEgpuModel.render(status);
    assert.ok(elements.get("egpuModelDetail").textContent.includes(strings.egpu_model_blocked_device));
    assert.match(elements.get("egpuModelDetail").textContent, /boot_validation: RuntimeError: Device hang detected/);
    assert.equal(elements.get("btnEgpuRetryVerification").hidden, false);
    assert.equal(elements.get("btnEgpuRetryVerification").disabled, true);
    assert.equal(elements.get("egpuModelDiagnostics").hidden, false);
    status.rejection.can_request = true;
    SsikssikEgpuModel.render(status);
    assert.equal(elements.get("btnEgpuRetryVerification").disabled, false);
    status.rejection.retry_pending = true;
    SsikssikEgpuModel.render(status);
    assert.equal(elements.get("btnEgpuRetryVerification").disabled, true);
    assert.equal(elements.get("egpuModelRecovery").textContent, strings.egpu_model_retry_pending);
    SsikssikEgpuModel.render({ ...status, active: true, state: "compiled", error_code: null });
    assert.equal(elements.get("btnEgpuRetryVerification").hidden, true);
    assert.equal(elements.get("btnEgpuReconnect").hidden, true);
    const stopped = { available: true, compiled: true, active: false, can_reconnect: false, state: "recovery_stopped" };
    SsikssikEgpuModel.render(stopped);
    const reconnect = elements.get("btnEgpuReconnect");
    assert.equal(reconnect.hidden, false);
    assert.equal(reconnect.disabled, true);
    assert.equal(reconnect.textContent, strings.egpu_model_reconnect);
    SsikssikEgpuModel.render({ ...stopped, can_reconnect: true });
    assert.equal(reconnect.disabled, false);
    SsikssikEgpuModel.render({ ...stopped, rejection: { blocked: true } });
    assert.equal(reconnect.hidden, true);
  });
}

for (const language of ["ko", "en"]) {
  test(`USB handoff reasons render localized text and retain diagnostic codes (${language})`, (t) => {
    const savedDocument = globalThis.document;
    const savedTranslator = globalThis.getUIText;
    t.after(() => {
      globalThis.document = savedDocument;
      if (savedTranslator === undefined) delete globalThis.getUIText;
      else globalThis.getUIText = savedTranslator;
    });
    let strings;
    vm.runInNewContext(readFileSync(new URL(`../js/translations/${language}.js`, import.meta.url), "utf8"), {
      window: { SsikssikTranslations: { register(_language, translation) { strings = translation.strings; } } },
    });
    const elements = new Map();
    globalThis.document = { getElementById(id) {
      if (!elements.has(id)) elements.set(id, { dataset: {}, style: {}, classList: { remove() {} } });
      return elements.get(id);
    } };
    globalThis.getUIText = (key, fallback) => strings[key] || fallback;
    const codes = ["opt_in_missing", "opt_in_invalid", "controller", "platform", "offroad", "usb_role",
      "gadget_identity", "gadget_functions", "gadget_tree", "controller_changed", "other_owner",
      "lock_invalid", "lock_busy", "udc_attribute", "write_failed", "still_bound", "io_error", "not_root", "helper_failed"];
    for (const code of codes) {
      const reason = `setup_gadget.sh failed: jetlink: [adb-handoff:${code}] observed state`;
      SsikssikEgpuModel.render({ available: false, jetlink: { label: "Jetlink", severity: "error", reason } });
      const shown = elements.get("jetlinkHealth").textContent;
      assert.ok(strings[`egpu_model_handoff_${code}`]);
      assert.ok(shown.includes(strings[`egpu_model_handoff_${code}`]));
      assert.ok(shown.includes(reason));
      assert.equal(elements.get("egpuModelState").textContent, strings.egpu_model_host_usb_error);
    }
    SsikssikEgpuModel.render({ available: false, jetlink: {
      label: "Jetlink", severity: "error", reason: "[adb-handoff:future_code] future detail",
    } });
    assert.match(elements.get("jetlinkHealth").textContent, /future_code.*future detail/);
  });
}

test("delivery failures explain automatic recovery and installed files do not imply active inference", (t) => {
  const saved = globalThis.document;
  t.after(() => { globalThis.document = saved; });
  const elements = new Map();
  globalThis.document = { getElementById(id) {
    if (!elements.has(id)) elements.set(id, { dataset: {}, style: {}, classList: { toggle() {} } });
    return elements.get(id);
  } };
  SsikssikEgpuModel.render({ available: true, state: "waiting_for_network", error_code: "dns",
    detail: "Temporary failure in name resolution", can_restart: false });
  assert.match(elements.get("egpuModelState").textContent, /automatic retry/);
  assert.match(elements.get("egpuModelDetail").textContent, /resolve.*retry is automatic/);
  assert.doesNotMatch(elements.get("egpuModelDetail").textContent, /Temporary failure/);
  assert.equal(elements.get("egpuModelRecovery").hidden, true);
  assert.equal(elements.get("btnEgpuCompileRestart").hidden, true);
  SsikssikEgpuModel.render({ available: true, state: "installed", compiled: true, active: false });
  assert.match(elements.get("egpuModelState").textContent, /next start/);
  assert.doesNotMatch(elements.get("egpuModelState").textContent, /running/);
  assert.equal(elements.get("btnEgpuCompileRestart").hidden, true);
  SsikssikEgpuModel.render({ available: true, state: "compiled", compiled: true, active: true });
  assert.equal(elements.get("egpuModelState").textContent, "eGPU running");
  SsikssikEgpuModel.render({ available: true, state: "error", error_code: "runtime", active: false });
  assert.match(elements.get("egpuModelDetail").textContent, /internal model is selected/);
  for (const [error_code, expected] of [["pcie", /connection could not start/], ["timeout", /too long to respond/], ["usb", /Communication.*interrupted/]]) {
    SsikssikEgpuModel.render({ available: true, state: "error", error_code, active: false, compiled: true,
      detail: "Last worker stage: load_model" });
    assert.match(elements.get("egpuModelDetail").textContent, expected);
    assert.match(elements.get("egpuModelDetail").textContent, /internal model is selected/);
    assert.doesNotMatch(elements.get("egpuModelDetail").textContent, /load_model|worker|contains the cause/);
    assert.equal(elements.get("egpuModelState").textContent, "eGPU unavailable");
    assert.equal(elements.get("egpuModelRecovery").hidden, false);
    assert.match(elements.get("egpuModelRecovery").textContent, /parked.*User \/ System.*Reboot once.*screenshot/);
    assert.equal(elements.get("btnEgpuCompileRestart").hidden, true);
  }
  SsikssikEgpuModel.render({ available: true, state: "compiled", compiled: true, active: true });
  assert.equal(elements.get("egpuModelRecovery").hidden, true);
  assert.equal(elements.get("egpuModelRecovery").textContent, "");
  SsikssikEgpuModel.render({ available: true, state: "recovering", compiled: true, active: false });
  assert.match(elements.get("egpuModelState").textContent, /reconnecting/);
  assert.match(elements.get("egpuModelDetail").textContent, /internal model.*three times/);
  assert.equal(elements.get("btnEgpuCompileRestart").hidden, true);
  SsikssikEgpuModel.render({ available: true, state: "recovery_ready", compiled: true, active: false });
  assert.equal(elements.get("egpuModelState").textContent, "eGPU READY");
  assert.match(elements.get("egpuModelDetail").textContent, /Test calculations passed.*internal model/);
  SsikssikEgpuModel.render({ available: true, state: "recovery_stopped", compiled: true, active: false });
  assert.match(elements.get("egpuModelDetail").textContent, /internal model.*parked/);
  SsikssikEgpuModel.render({ available: true, state: "error", error_code: "future_code", detail: "internal stack trace" });
  assert.match(elements.get("egpuModelDetail").textContent, /screenshot/);
  assert.doesNotMatch(elements.get("egpuModelDetail").textContent, /future_code|stack trace/);
  SsikssikEgpuModel.render({ available: true, state: "error", error_code: "rejected", compiled: false, can_restart: false });
  assert.equal(elements.get("btnEgpuCompileRestart").hidden, true);
  assert.equal(elements.get("egpuModelDiagnostics").hidden, false);
  assert.match(elements.get("egpuModelDetail").textContent, /download the diagnostics/);
  SsikssikEgpuModel.render({ available: true, state: "compiled", compiled: true, active: true });
  assert.equal(elements.get("egpuModelDiagnostics").hidden, true);
});

test("Korean timeout guidance names the actual reboot menu without exposing worker details", (t) => {
  const savedDocument = globalThis.document;
  const savedTranslator = globalThis.getUIText;
  t.after(() => {
    globalThis.document = savedDocument;
    if (savedTranslator === undefined) delete globalThis.getUIText;
    else globalThis.getUIText = savedTranslator;
  });
  let strings;
  vm.runInNewContext(readFileSync(new URL("../js/translations/ko.js", import.meta.url), "utf8"), {
    window: { SsikssikTranslations: { register(_language, translation) { strings = translation.strings; } } },
  });
  const elements = new Map();
  globalThis.document = { getElementById(id) {
    if (!elements.has(id)) elements.set(id, { dataset: {}, style: {}, classList: { toggle() {} } });
    return elements.get(id);
  } };
  globalThis.getUIText = (key, fallback) => strings[key] || fallback;
  SsikssikEgpuModel.render({ available: true, state: "error", compiled: true, error_code: "timeout",
    detail: "Last worker stage: load_model", can_restart: false });
  assert.equal(elements.get("egpuModelState").textContent, "eGPU 사용 중단");
  assert.equal(elements.get("egpuModelDetail").textContent, "eGPU 응답이 늦어 내부 모델을 선택했습니다.");
  const recovery = elements.get("egpuModelRecovery");
  assert.equal(recovery.hidden, false);
  assert.ok(recovery.textContent.includes(strings.user_system));
  assert.ok(recovery.textContent.includes(strings.reboot));
  assert.match(recovery.textContent, /주차 후.*한 번.*다시 발생하면/);
});

test("model update card shows download progress before compilation is available", (t) => {
  const elements = new Map();
  const previousDocument = Object.getOwnPropertyDescriptor(globalThis, "document");
  t.after(() => {
    if (previousDocument) Object.defineProperty(globalThis, "document", previousDocument);
    else delete globalThis.document;
  });
  globalThis.document = {
    getElementById(id) {
      if (!elements.has(id)) elements.set(id, { dataset: {}, style: {}, classList: { toggle() {} } });
      return elements.get(id);
    },
  };
  const status = {
    available: true, state: "downloading", model_id: "new-model", compiled: false, can_restart: false,
    downloaded_bytes: 50 * 1024 * 1024, total_bytes: 200 * 1024 * 1024, progress: 25,
  };
  SsikssikEgpuModel.render(status);
  assert.equal(elements.get("egpuModelState").textContent, "Downloading");
  assert.equal(elements.get("egpuModelProgress").hidden, false);
  assert.equal(elements.get("egpuModelProgressBar").style.width, "25%");
  assert.equal(elements.get("egpuModelAmount").textContent, "50.0 MB / 200.0 MB · 25.0%");
  assert.equal(elements.get("btnEgpuCompileRestart").hidden, true);

  SsikssikEgpuModel.render({ ...status, state: "verifying", progress: 100 });
  assert.equal(elements.get("egpuModelState").textContent, "Verifying download");
  assert.equal(elements.get("btnEgpuCompileRestart").hidden, true);

  SsikssikEgpuModel.render({ ...status, state: "ready", progress: 100, can_restart: true });
  assert.equal(elements.get("egpuModelState").textContent, "Ready to compile");
  assert.equal(elements.get("btnEgpuCompileRestart").hidden, false);
  assert.equal(elements.get("btnEgpuCompileRestart").disabled, false);
});

test("Jetson-only card shows IP and temperature, clears stale values and cannot compile eGPU", (t) => {
  const saved = globalThis.document;
  t.after(() => { globalThis.document = saved; });
  const elements = new Map();
  globalThis.document = { getElementById(id) {
    if (!elements.has(id)) elements.set(id, { dataset: {}, style: {}, classList: { toggle() {}, remove() {} } });
    return elements.get(id);
  } };
  const jetlink = { label: "jetSON", severity: "ok", addresses: ["192.168.0.199"], temp_c: 64.5, gpu_load_pct: 0, power_w: 12.29, fan_rpm: 2200, fresh: true };
  SsikssikEgpuModel.render({ available: false, jetlink });
  assert.equal(elements.get("egpuModelCard").hidden, false);
  assert.match(elements.get("jetlinkHealth").textContent, /192\.168\.0\.199/);
  assert.equal(elements.get("jetlinkTemp").textContent, "64.5 °C");
  assert.equal(elements.get("jetlinkGpu").textContent, "0%");
  assert.equal(elements.get("jetlinkPower").textContent, "12.3 W");
  assert.equal(elements.get("jetlinkFan").textContent, "2200 rpm");
  SsikssikEgpuModel.render({ available: false, jetlink: { ...jetlink, gpu_load_pct: 70, gpu_clock_mhz: 1173 } });
  assert.equal(elements.get("jetlinkGpu").textContent, "70% · 1173 MHz");
  SsikssikEgpuModel.render({ available: false, jetlink: { ...jetlink, gpu_load_pct: null, gpu_clock_mhz: 1020 } });
  assert.equal(elements.get("jetlinkGpu").textContent, "1020 MHz");
  for (const [reports_ip, message] of [[true, /No Wi-Fi or Ethernet IPv4/], [false, /Waiting for IP/]]) {
    SsikssikEgpuModel.render({ available: false, jetlink: { ...jetlink, addresses: [], reports_ip } });
    assert.match(elements.get("jetlinkHealth").textContent, message);
    assert.equal(elements.get("jetlinkTemp").textContent, "64.5 °C");
  }
  SsikssikEgpuModel.render({ available: false, jetlink: { ...jetlink, fresh: false } });
  assert.equal(elements.get("jetlinkStats").hidden, true);
  assert.equal(elements.get("jetlinkGpu").textContent, "—");
  assert.doesNotMatch(elements.get("jetlinkHealth").textContent, /192\.168/);
  assert.equal(elements.get("btnEgpuCompileRestart").hidden, true);
  SsikssikEgpuModel.render({ available: false, jetlink: { ...jetlink, severity: "error", addresses: [], temp_c: null } });
  assert.doesNotMatch(elements.get("jetlinkHealth").textContent, /192\.168|64\.5/);
  assert.equal(elements.get("egpuModelCard").dataset.state, "error");
});

test("Jetson IP distinguishes missing reports, empty LAN lists and servers before 0.6", (t) => {
  const saved = globalThis.document;
  t.after(() => { globalThis.document = saved; });
  const elements = new Map();
  globalThis.document = { getElementById(id) {
    if (!elements.has(id)) elements.set(id, { dataset: {}, style: {}, classList: { toggle() {}, remove() {} } });
    return elements.get(id);
  } };
  const target = "0.10.4-ssikssik-0.9.2";
  const render = (version, state, reports_ip = false, addresses = []) => {
    SsikssikEgpuModel.render({
      available: false,
      jetlink: { label: "jetSON", fresh: true, severity: "ok", state: "ready", reports_ip, addresses },
      library: { orin_server: { version, state, target } },
    });
    return elements.get("jetlinkHealth").textContent;
  };
  assert.equal(render(target, "updated"), "Host IP: Waiting for IP address");
  assert.equal(elements.get("jetlinkVersionState").textContent, "Auto-update confirmed");
  assert.equal(elements.get("egpuModelState").textContent, "Connected");
  assert.match(render(target, "updated", true), /No Wi-Fi or Ethernet IPv4/);
  assert.equal(render(target, "updated", true, ["192.0.2.4"]), "Host IP: 192.0.2.4");
  for (const [version, state] of [
    [undefined, "unknown"], ["0.10.4-ssikssik-0.6", "pending"], [target + "a", "newer"],
    ["0.10.4-ssikssik-0.10", "newer"], ["0.10.4-ssikssik-n16.9", "unsupported"],
  ]) assert.match(render(version, state), /Waiting for IP/);
  for (const version of ["0.10.4-ssikssik-n16.4", "0.10.4-ssikssik-0.5"]) {
    assert.match(render(version, "pending"), /Update the Jetson/);
    assert.match(render(version, "pending", true), /No Wi-Fi or Ethernet IPv4/);
  }
});

test("parked USB reports can show the last IP without reviving old sensor readings", (t) => {
  const saved = globalThis.document;
  t.after(() => { globalThis.document = saved; });
  const elements = new Map();
  globalThis.document = { getElementById(id) {
    if (!elements.has(id)) elements.set(id, { dataset: {}, style: {}, classList: { toggle() {}, remove() {} } });
    return elements.get(id);
  } };
  const target = "0.10.4-ssikssik-0.9.2a";
  const render = (overrides, version = target) => {
    SsikssikEgpuModel.render({
      available: false,
      jetlink: {
        label: "jetSON", severity: "unknown", state: "ready", active: false, fresh: false, temp_c: 52,
        parked_ip: true, reports_ip: true, addresses: ["192.0.2.17"], ...overrides,
      },
      library: { orin_server: { version, state: version === target ? "updated" : "pending", target } },
    });
    assert.equal(elements.get("jetlinkStats").hidden, true);
    assert.equal(elements.get("jetlinkTemp").textContent, "—");
    return elements.get("jetlinkHealth").textContent;
  };
  assert.equal(render({}), "Last confirmed IP: 192.0.2.17");
  assert.equal(elements.get("jetlinkVersionName").textContent, "Jetson server 0.9.2a");
  assert.equal(elements.get("jetlinkVersionName").title, "0.9.2a");
  assert.equal(render({ addresses: [] }), "Last confirmed IP: No Wi-Fi or Ethernet IPv4 address");
  assert.equal(render({ reports_ip: false }), "Host IP: Waiting for IP address");
  assert.match(render({ reports_ip: false }, "0.10.4-ssikssik-0.5"), /Update the Jetson/);
  for (const invalid of [{ active: true }, { parked_ip: false }, { reason: "[adb-handoff:failed]" }]) {
    assert.doesNotMatch(render(invalid), /IP:|192\.0\.2\.17/);
  }
});

test("host reasons use Korean translations while preserving unknown diagnostics", (t) => {
  const savedDocument = globalThis.document;
  const savedTranslator = globalThis.getUIText;
  t.after(() => {
    globalThis.document = savedDocument;
    if (savedTranslator === undefined) delete globalThis.getUIText;
    else globalThis.getUIText = savedTranslator;
  });
  const elements = new Map();
  globalThis.document = { getElementById(id) {
    if (!elements.has(id)) elements.set(id, { dataset: {}, style: {}, classList: { toggle() {}, remove() {} } });
    return elements.get(id);
  } };
  globalThis.getUIText = (key, fallback) => ({
    egpu_model_host_not_connected: "Jetson이 연결되지 않음",
    egpu_model_host_unavailable: "Jetson 연결을 사용할 수 없음",
    egpu_model_host_health_unavailable: "Jetson 상태 정보를 받을 수 없음",
  })[key] || fallback;
  for (const [reason, expected] of [
    ["Host not connected", "Jetson이 연결되지 않음"],
    ["Host connection unavailable", "Jetson 연결을 사용할 수 없음"],
    ["Host health unavailable", "Jetson 상태 정보를 받을 수 없음"],
    ["USB transport failed: EPIPE", "USB transport failed: EPIPE"],
  ]) {
    SsikssikEgpuModel.render({ available: false, jetlink: { label: "jetSON", severity: "unknown", reason } });
    assert.ok(elements.get("jetlinkHealth").textContent.endsWith(expected));
  }
});

test("Jetson server update shows download and USB transfer progress", (t) => {
  const saved = globalThis.document;
  t.after(() => { globalThis.document = saved; });
  const elements = new Map();
  globalThis.document = { getElementById(id) {
    if (!elements.has(id)) elements.set(id, { dataset: {}, style: {}, classList: { toggle() {}, add() {}, remove() {} } });
    return elements.get(id);
  } };
  const render = (available, state, preparation) => {
    SsikssikEgpuModel.render({ available, jetlink: { label: "jetSON", severity: "unknown", state, preparation },
      library: { orin_server: { version: "0.11.2-ssikssik-0.9.4a", target: "0.11.2-ssikssik-0.9.4b", state: "pending", checked: 1 } } });
    return [elements.get("jetlinkVersionState").textContent, elements.get("jetlinkVersionProgress").hidden,
      elements.get("jetlinkVersionProgressBar").style.width];
  };
  for (const available of [false, true]) {
    assert.deepEqual(render(available, "loading", { stage: "download", step: "server-download", fraction: 0 }), ["Downloading 0%", false, "0%"]);
    assert.deepEqual(render(available, "loading", { stage: "download", step: "server-download", fraction: 0.29 }), ["Downloading 29%", false, "29%"]);
    assert.match(elements.get("jetlinkVersionDetail").textContent, /Park/);
    assert.deepEqual(render(available, "loading", { stage: "upload", step: "server-upload", fraction: 1 }), ["Sending to Jetson 100%", false, "100%"]);
    // Model downloads and a lost link must not look like a server update.
    assert.deepEqual(render(available, "loading", { stage: "download", fraction: 0.5 }), ["Auto-update pending", true, "0%"]);
    assert.deepEqual(render(available, "disconnected", { step: "server-upload", fraction: 0.5 }), ["Auto-update pending", true, "0%"]);
  }
});

test("JetPack row offers the upgrade once and explains every step in each language", (t) => {
  const saved = { document: globalThis.document, translate: globalThis.getUIText };
  t.after(() => { globalThis.document = saved.document; globalThis.getUIText = saved.translate; });
  const elements = new Map();
  globalThis.document = { getElementById(id) {
    if (!elements.has(id)) elements.set(id, { dataset: {}, style: {}, classList: { toggle() {}, add() {}, remove() {} } });
    return elements.get(id);
  } };
  const text = id => elements.get(id).textContent;
  const render = (jetpack, jetlink = { label: "jetSON", severity: "ok", state: "ready" }) => {
    SsikssikEgpuModel.render({ available: false, jetlink, library: { orin_jetpack: jetpack && { version: "7.2.1", target: "7.2.2", can_start: false, ...jetpack } } });
    return elements.get("jetpackVersion");
  };
  const states = ["available", "current", "requested", "lost", "failed", "check", "confirm", "download", "ready", "install", "reboot", "finish"];
  const errors = ["board", "version", "space", "network", "data", "plan", "packages", "server", "install", "internal"];
  for (const language of ["ko", "en", "zh"]) {
    let strings;
    vm.runInNewContext(readFileSync(new URL(`../js/translations/${language}.js`, import.meta.url), "utf8"), {
      window: { SsikssikTranslations: { register(_language, translation) { strings = translation.strings; } } },
    });
    globalThis.getUIText = key => strings[key] || assert.fail(`${language}: ${key}`);
    for (const state of states) {
      assert.equal(render({ state, percent: 0 }).hidden, false);
      assert.equal(text("jetpackVersionDetail") === "", ["available", "current"].includes(state), state);
    }
    assert.equal(new Set(errors.map(error => (render({ state: "failed", error }), text("jetpackVersionDetail")))).size, errors.length);
    assert.match(strings.egpu_model_jetpack_confirm, /\{target\}/);
    render({ state: "confirm", mb: 2967, can_start: true });
    assert.match(text("jetpackVersionDetail"), /3\.0GB/);
    assert.match(text("btnJetpackUpdate"), /3\.0GB/);
  }
  delete globalThis.getUIText;
  assert.equal(render(null).hidden, true);
  render({ state: "available", can_start: true });
  assert.equal(text("jetpackVersionName"), "JetPack 7.2.1");
  assert.equal(elements.get("btnJetpackUpdate").hidden, false);
  assert.equal(text("btnJetpackUpdate"), "Update to 7.2.2");
  // Still shown while the restarting Jetson is disconnected.
  render({ state: "download", percent: 45 }, { label: "jetSON", severity: "error", state: "disconnected" });
  assert.equal(elements.get("btnJetpackUpdate").hidden, true);
  assert.equal(text("jetpackVersionName"), "JetPack 7.2.1 → 7.2.2");
  assert.equal(text("jetpackVersionState"), "Downloading 45%");
  assert.equal(elements.get("jetpackVersionProgressBar").style.width, "45%");
  render({ state: "confirm", mb: 127, can_start: true });
  assert.equal(text("btnJetpackUpdate"), "Download 127MB over LTE");
  assert.equal(elements.get("jetpackVersion").dataset.state, "pending");
  assert.equal(elements.get("btnJetpackCancel").hidden, true);
  render({ state: "confirm", mb: 127, can_start: true, can_cancel: true });
  assert.equal(elements.get("btnJetpackCancel").hidden, false);
  assert.equal(text("btnJetpackCancel"), "Don't download");
  render({ state: "confirm", mb: 127 });
  assert.equal(elements.get("btnJetpackUpdate").hidden, true);
  assert.equal(elements.get("btnJetpackCancel").hidden, true);
  render({ state: "reboot", percent: 100 });
  assert.equal(elements.get("jetpackVersionProgress").hidden, true);
  render({ state: "failed", error: "<unknown>", can_start: true });
  assert.match(text("jetpackVersionDetail"), /Try again/);
});

test("Jetson version shows the last reported release and keeps queued installs unconfirmed", (t) => {
  const saved = globalThis.document;
  t.after(() => { globalThis.document = saved; });
  const elements = new Map();
  globalThis.document = { getElementById(id) {
    if (!elements.has(id)) elements.set(id, { dataset: {}, style: {}, classList: { toggle() {}, remove() {} } });
    return elements.get(id);
  } };
  const target = "0.10.4-ssikssik-0.9.2";
  const previous = "0.10.4-ssikssik-0.9";
  const checked = new Date(2026, 11, 14, 17, 2).getTime() / 1000;
  const render = (state, version) => SsikssikEgpuModel.render({
    available: false, jetlink: { label: "jetSON", fresh: false, severity: "unknown" },
    library: { orin_server: { state, version, target, checked: version && checked } },
  });
  render("pending", previous);
  assert.equal(elements.get("jetlinkVersionName").textContent, "Jetson server 0.9 → 0.9.2");
  assert.equal(elements.get("jetlinkVersion").dataset.state, "pending");
  render("confirming", previous);
  assert.equal(elements.get("jetlinkVersionName").textContent, "Jetson server 0.9 → 0.9.2");
  assert.equal(elements.get("jetlinkVersionState").textContent, "Awaiting confirmation");
  assert.match(elements.get("jetlinkVersionDetail").textContent, /2026\.12\.14 17:02/);
  render("installed", target);
  assert.equal(elements.get("jetlinkVersionName").textContent, "Jetson server 0.9.2");
  assert.equal(elements.get("jetlinkVersionState").textContent, "Installed");
  render("updated", target);
  assert.equal(elements.get("jetlinkVersionState").textContent, "Auto-update confirmed");
  render("unknown");
  assert.equal(elements.get("jetlinkVersionName").textContent, "Jetson server —");
  assert.match(elements.get("jetlinkVersionDetail").textContent, /USB/);
  SsikssikEgpuModel.render({ available: true });
  assert.equal(elements.get("jetlinkVersion").hidden, true);
});

for (const language of ["ko", "en", "zh"]) {
  test(`NOO v8 preparation shows its stage without elapsed time (${language})`, (t) => {
    const savedDocument = globalThis.document;
    const savedTranslator = globalThis.getUIText;
    t.after(() => {
      globalThis.document = savedDocument;
      if (savedTranslator === undefined) delete globalThis.getUIText;
      else globalThis.getUIText = savedTranslator;
    });
    let strings;
    vm.runInNewContext(readFileSync(new URL(`../js/translations/${language}.js`, import.meta.url), "utf8"), {
      window: { SsikssikTranslations: { register(_language, translation) { strings = translation.strings; } } },
    });
    const elements = new Map();
    const running = [];
    globalThis.document = { getElementById(id) {
      if (!elements.has(id)) elements.set(id, { dataset: {}, style: {},
        classList: { toggle() {}, add() { running.push(true); }, remove() { running.push(false); } } });
      return elements.get(id);
    } };
    globalThis.getUIText = (key, fallback) => strings[key] || fallback;
    const preparation = { stage: "noo-v8", fraction: null, message: "raw", elapsed_s: 192, limit_s: 2400 };
    const jetlink = { label: "jetSON", state: "loading", severity: "unknown", reason: "", fresh: false, active: false, preparation };
    const text = id => elements.get(id).textContent;
    SsikssikEgpuModel.render({ available: false, jetlink });
    assert.equal(text("egpuModelState"), strings.egpu_model_noo_preparing);
    assert.equal(text("egpuModelDetail"), strings.egpu_model_noo_steps);
    assert.doesNotMatch(text("egpuModelDetail"), /%/);
    assert.equal(running.at(-1), true);
    assert.equal(elements.get("egpuModelProgress").hidden, true);
    // A 0.9.4b server also reports its step.
    for (const [step, fraction, expected] of [["download", 0.429, "1/3 {} 42%"], ["build", 0, "2/3 {} 0%"], ["check", 1, "3/3 {} 100%"]]) {
      SsikssikEgpuModel.render({ available: false, jetlink: { ...jetlink, preparation: { ...preparation, step, fraction } } });
      const label = strings[`egpu_model_noo_step_${step}`];
      assert.ok(label);
      assert.ok(text("egpuModelDetail").startsWith(expected.replace("{}", label)), text("egpuModelDetail"));
      assert.doesNotMatch(text("egpuModelDetail"), /\d\d:\d\d/);
      assert.ok(text("egpuModelDetail").endsWith(strings.egpu_model_noo_keep));
      assert.equal(elements.get("egpuModelProgress").hidden, false);
      assert.equal(elements.get("egpuModelProgressBar").style.width, `${fraction * 100}%`);
    }
    SsikssikEgpuModel.render({ available: false, jetlink: { ...jetlink, preparation: { ...preparation, step: "other", fraction: 0.5 } } });
    assert.doesNotMatch(text("egpuModelDetail"), /%/);
    assert.equal(elements.get("egpuModelProgress").hidden, true);
    SsikssikEgpuModel.render({ available: false, jetlink: { ...jetlink, preparation: { stage: "noo-v8", elapsed_s: null } } });
    assert.equal(text("egpuModelDetail"), strings.egpu_model_noo_steps);
    // With an eGPU attached the model card belongs to it, so the Jetson line carries the progress.
    SsikssikEgpuModel.render({ available: true, state: "compiled", jetlink });
    assert.ok(text("jetlinkHealth").includes(strings.egpu_model_noo_preparing));
    assert.doesNotMatch(text("jetlinkHealth"), /\d\d:\d\d/);
    // Stale or finished sessions must not keep showing progress.
    for (const state of ["disconnected", "retrying", "ready"]) {
      SsikssikEgpuModel.render({ available: false, jetlink: { ...jetlink, state } });
      assert.equal(text("egpuModelState"), strings.egpu_model_host_unknown);
      assert.equal(text("egpuModelDetail"), "");
      assert.equal(running.at(-1), false);
    }
    SsikssikEgpuModel.render({ available: false, jetlink: { ...jetlink, preparation: { stage: "download", elapsed_s: 5 } } });
    assert.equal(text("egpuModelState"), strings.egpu_model_host_unknown);
    // Every other model shows the same bar once a step reports its percentage.
    for (const [index, stage] of ["download", "upload", "build"].entries()) {
      const preparation = { stage, fraction: 0.429 };
      const line = `${index + 1}/3 ${strings[`egpu_model_model_step_${stage}`]} 42%`;
      SsikssikEgpuModel.render({ available: false, jetlink: { ...jetlink, preparation } });
      assert.equal(text("egpuModelState"), strings.egpu_model_model_preparing);
      assert.equal(text("egpuModelDetail"), `${line} · ${strings.egpu_model_version_keep}`);
      assert.equal(elements.get("egpuModelProgress").hidden, false);
      assert.equal(elements.get("egpuModelProgressBar").style.width, "42.9%");
      SsikssikEgpuModel.render({ available: true, state: "compiled", jetlink: { ...jetlink, preparation } });
      assert.ok(text("jetlinkHealth").includes(line));
    }
    // A server update has its own row.
    SsikssikEgpuModel.render({ available: false, jetlink: { ...jetlink, preparation: { stage: "upload", step: "server-upload", fraction: 0.5 } } });
    assert.equal(text("egpuModelState"), strings.egpu_model_host_unknown);
    assert.equal(elements.get("egpuModelProgress").hidden, true);
  });
}

test("model progress sits under the model text, above the Jetson server row", async () => {
  const { readFile } = await import("node:fs/promises");
  const html = await readFile(new URL("../index.html", import.meta.url), "utf8");
  const order = ["egpuModelDetail", "egpuModelProgress", "jetlinkVersion", "jetlinkVersionProgress"]
    .map((id) => html.indexOf(`id="${id}"`));
  assert.ok(order.every((at) => at >= 0));
  assert.deepEqual(order, [...order].sort((a, b) => a - b));
});
