import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import test from "node:test";
import vm from "node:vm";

const read = path => readFileSync(new URL(`../js/${path}`, import.meta.url), "utf8");

function page({ confirm = true, answers = [], reply = {}, error = null } = {}) {
  const calls = { posts: [], toasts: [], confirms: [], dialogs: [] };
  const context = vm.createContext({
    window: { location: { port: "7000" }, clearTimeout, setTimeout },
    console,
    deviceNetworkInfo: { tethering_ssid: "weedle-ba67", apn: "lte.example" },
    deviceParamValues: {},
    escapeHtml: String,
    getUIText: (key, fallback, vars = {}) => key === "network_error_unknown" ? fallback
      : Object.entries(vars).reduce((text, [name, value]) => `${text} ${name}=${value}`, key),
    appConfirm: async message => { calls.confirms.push(message); return confirm; },
    showAppToast: (message, { tone }) => calls.toasts.push([tone, message]),
    renderDeviceItems: async () => {},
    postJson: async (url, body) => {
      calls.posts.push([url, { ...body }]);
      if (error) throw new Error(error);
      return { network: reply };
    },
    openSettingFormDialog: async options => {
      calls.dialogs.push(options);
      if (!answers.length) return null;
      return options.onSave(answers.shift());
    },
  });
  vm.runInContext(read("pages/setting_device_render.js"), context);
  vm.runInContext(read("pages/setting_device_network.js"), context);
  const nodes = {};
  const node = selector => nodes[selector] ??= {
    checked: false, addEventListener(_type, handler) { this.fire = handler; },
  };
  context.bindDeviceNetworkControls({ querySelector: node });
  return { calls, context, node, tethering: node('[data-network-toggle="tethering"] .c-switch__input') };
}

test("every network row can be changed from the web", () => {
  const { context } = page();
  const html = context.renderNetworkPanel({
    tethering_enabled: true, tethering_ssid: "weedle-ba67", roaming_enabled: false, gsm_metered: true, apn: "",
  });
  assert.doesNotMatch(html, /data-device-disabled|disabled/);
  assert.match(html, /data-network-toggle="tethering"/);
  assert.match(html, /data-param="GsmRoaming"/);
  assert.match(html, /data-param="GsmMetered"/);
  for (const id of ["btnDeviceTetheringPassword", "btnDeviceApn", "btnDeviceHiddenNetwork"]) assert.ok(html.includes(`id="${id}"`), id);
  assert.match(context.renderNetworkPanel({ job: { action: "hidden", state: "running" } }), /network_changing/);
});

test("only Rust installers advertising split downloads have the shared opt-in toggle", async () => {
  const { context } = page();
  assert.doesNotMatch(context.renderNetworkPanel({}), /SsikssikSplitDownload/);
  const row = enabled => context.renderNetworkPanel({ rust_split_download: enabled })
    .split('data-param="SsikssikSplitDownload"')[1].split("</label>")[0];
  assert.match(row(false), /rust_split_download_desc/);
  assert.doesNotMatch(row(false), /checked/);
  assert.match(row(true), /checked/);

  vm.runInContext(read("pages/setting_device_actions.js"), context);
  const saved = [];
  context.setParam = async (...args) => { saved.push(args); };
  let change;
  const input = { closest: () => ({ dataset: { param: "SsikssikSplitDownload" } }),
    addEventListener: (_, handler) => { change = handler; } };
  context.bindDeviceToggleRows({ querySelectorAll: () => [input] });
  for (const checked of [true, false]) {
    input.checked = checked;
    await change({ target: input, currentTarget: input });
  }
  assert.deepEqual(saved, [["SsikssikSplitDownload", 1], ["SsikssikSplitDownload", 0]]);
});

test("cellular can be turned off only where the device supports it, after a confirmation", async () => {
  const { context } = page();
  assert.match(context.renderNetworkPanel({ cellular_enabled: false }), /data-param="GsmEnabled"[^>]*data-confirm-off-key="cellular_off_confirm"/);
  assert.doesNotMatch(context.renderNetworkPanel({ cellular_enabled: null }), /GsmEnabled/);

  vm.runInContext(read("pages/setting_device_actions.js"), context);
  const saved = [];
  let answer = false;
  Object.assign(context, { appConfirm: async () => answer, setParam: async (...args) => { saved.push(args); } });
  let change;
  const input = { checked: false, addEventListener: (_type, handler) => { change = handler; } };
  const toggle = { dataset: { param: "GsmEnabled", confirmOffKey: "cellular_off_confirm" } };
  input.closest = () => toggle;
  context.bindDeviceToggleRows({ querySelectorAll: () => [input] });
  await change({ target: input, currentTarget: input });
  assert.equal(input.checked, true);
  assert.deepEqual(saved, []);
  answer = true;
  input.checked = false;
  await change({ target: input, currentTarget: input });
  assert.deepEqual(saved, [["GsmEnabled", 0]]);
});

test("the monthly limit shows this month's usage and is saved in MB", async () => {
  const { context } = page();
  const row = network => context.renderNetworkPanel({ cellular_enabled: true, data_used: 1230000000, ...network });
  assert.match(row({ data_limit_mb: 0 }), /data_limit_none used=1\.23 limit=0/);
  assert.match(row({ data_limit_mb: 1500 }), /data_limit_usage used=1\.23 limit=1\.5/);
  assert.match(row({ data_limit_mb: 1331 }), /data_limit_usage/);
  assert.match(row({ data_limit_mb: 1330 }), /data_limit_reached used=1\.23 limit=1\.33/);
  assert.match(row({ data_limit_mb: 100, data_used: 0 }), /data_limit_usage/);
  assert.doesNotMatch(row({ cellular_enabled: null }), /btnDeviceDataLimit/);

  const saved = page({ answers: ["1.5"] });
  await saved.node("#btnDeviceDataLimit").fire();
  assert.deepEqual(saved.calls.posts, [["/api/device_network/control", { action: "data_limit", mb: 1500 }]]);
  assert.deepEqual(saved.calls.confirms, []);

  const removed = page({ answers: [""] });
  removed.context.deviceNetworkInfo.data_limit_mb = 1500;
  await removed.node("#btnDeviceDataLimit").fire();
  assert.equal(removed.calls.dialogs[0].defaultValue, "1.5");
  assert.equal(removed.calls.posts[0][1].mb, 0);

  const typo = page({ answers: ["5GB"] });
  await assert.rejects(typo.node("#btnDeviceDataLimit").fire(), /network_error_invalid_data_limit/);
  assert.deepEqual(typo.calls.posts, []);
});

test("a limit that is already used up asks before it cuts the connection", async () => {
  for (const [confirm, posts] of [[false, 0], [true, 1]]) {
    const { calls, context, node } = page({ answers: ["1"], confirm });
    context.deviceNetworkInfo.data_used = 1230000000;
    await node("#btnDeviceDataLimit").fire();
    assert.deepEqual(calls.confirms, ["data_limit_confirm"]);
    assert.equal(calls.posts.length, posts);
  }
});

test("tethering says where to reconnect and only starts after a confirmation", async () => {
  const refused = page({ confirm: false });
  refused.tethering.checked = true;
  await refused.tethering.fire();
  assert.equal(refused.tethering.checked, false);
  assert.deepEqual(refused.calls.posts, []);

  const accepted = page();
  accepted.tethering.checked = true;
  await accepted.tethering.fire();
  assert.match(accepted.calls.confirms[0], /weedle-ba67.*http:\/\/192\.168\.43\.1:7000/);
  assert.deepEqual(accepted.calls.posts, [["/api/device_network/control", { action: "tethering", enabled: true }]]);

  const busy = page({ error: "busy" });
  busy.tethering.checked = true;
  await busy.tethering.fire();
  assert.equal(busy.tethering.checked, false);
  assert.deepEqual(busy.calls.toasts, [["error", "network_error_busy"]]);
});

test("a hidden network asks for its name, then its password", async () => {
  const { calls, node } = page({ answers: ["우리집", ""] });
  await node("#btnDeviceHiddenNetwork").fire();
  assert.deepEqual(calls.posts, [["/api/device_network/control", { action: "hidden", ssid: "우리집", password: "" }]]);
  const cancelled = page();
  await cancelled.node("#btnDeviceHiddenNetwork").fire();
  assert.equal(cancelled.calls.dialogs.length, 1);
});

test("the APN dialog starts from the saved value and the password dialog does not", async () => {
  const { calls, node } = page({ answers: ["", "12345678"] });
  await node("#btnDeviceApn").fire();
  await node("#btnDeviceTetheringPassword").fire();
  assert.equal(calls.dialogs[0].defaultValue, "lte.example");
  assert.equal(calls.dialogs[1].defaultValue, undefined);
  assert.deepEqual(calls.posts.map(([, body]) => body), [
    { action: "apn", apn: "" }, { action: "tethering_password", password: "12345678" },
  ]);
});

test("the outcome of this browser's change is announced once", async () => {
  const { calls, context } = page({ reply: { job: { id: 4, action: "tethering", state: "running" } } });
  context.announceDeviceNetworkChange({ id: 3, state: "failed" });
  await context.changeDeviceNetwork({ action: "tethering", enabled: false });
  context.announceDeviceNetworkChange({ id: 4, state: "running" });
  assert.deepEqual(calls.toasts, []);
  context.announceDeviceNetworkChange({ id: 4, state: "failed" });
  context.announceDeviceNetworkChange({ id: 4, state: "failed" });
  assert.deepEqual(calls.toasts, [["error", "network_change_failed"]]);
});

test("network messages exist in every language", () => {
  const keys = [...read("pages/setting_device_network.js").matchAll(/getUIText\("([a-z_]+)"/g)].map(match => match[1]);
  keys.push("enable_cellular", "enable_cellular_desc", "cellular_off_confirm", "turn_off", "network_changing", "network_error_busy", "network_error_invalid_apn", "network_error_invalid_password");
  for (const language of ["ko", "en", "zh"]) {
    const strings = read(`translations/${language}.js`);
    for (const key of keys) assert.match(strings, new RegExp(`\\n    ${key}: "[^"]+"`), `${language} ${key}`);
  }
});
