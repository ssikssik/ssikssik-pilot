import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import test from "node:test";
import { renderGitTransfer } from "../src/features/tools/git_progress.js";
import { needsPublicUpdate } from "../src/features/tools/git_public.js";
import { renderPowerNotice } from "../src/features/tools/power_menu.js";

globalThis.window = globalThis;

const { WEB_SETTINGS_GROUPS } = await import("../src/features/tools/web_settings/schema.js");
const autoUpdateControllerSource = await readFile(
  new URL("../src/features/tools/web_settings/controller.js", import.meta.url),
  "utf8",
);
const toolsRuntimeSource = await readFile(
  new URL("../src/features/tools/runtime.js", import.meta.url),
  "utf8",
);

test("retired automatic download and reboot switches are not offered", () => {
  const ids = WEB_SETTINGS_GROUPS.flatMap(group => group.items.map(item => item.id));
  assert.ok(ids.includes("start_page"));
  assert.ok(!ids.includes("auto_update_git_pull") && !ids.includes("auto_update_reboot"));
});

test("persistent automatic update failures surface once in Web and override stale update counts", () => {
  assert.match(autoUpdateControllerSource, /\["error", "reboot_blocked"\]/);
  assert.match(autoUpdateControllerSource, /lastAutoUpdateErrorEventId/);
  assert.match(autoUpdateControllerSource, /showAppToast/);
  assert.match(toolsRuntimeSource, /status\.auto_update/);
});

test("a delayed public preview cannot replace a newer onroad status", async () => {
  const start = toolsRuntimeSource.indexOf("async function refreshGitPullStatus(");
  const end = toolsRuntimeSource.indexOf("function startGitPullStatusPolling(", start);
  const create = new Function("getJson", "needsPublicUpdate", "publicUpdate", "renderGitPullStatus", `
    let gitPullStatusPromise, gitPullStatusLoadedAt, lastGitStatus;
    ${toolsRuntimeSource.slice(start, end)}
    return refreshGitPullStatus;`);
  let finish;
  const pending = new Promise(resolve => { finish = resolve; });
  const responses = [{ state: "ok", counts_known: false }, { state: "onroad" }];
  const rendered = [];
  const refresh = create(async () => responses.shift(), needsPublicUpdate, () => pending, status => rendered.push(status));
  const first = refresh({ force: true });
  await Promise.resolve();
  await refresh({ force: true });
  finish({ state: "ok", counts_known: true, behind: 5 });
  assert.equal(await first, null);
  assert.deepEqual(rendered, [{ state: "onroad" }]);
});

test("a visible error polls the device cache quickly and resumes the preview on recovery", async () => {
  const start = toolsRuntimeSource.indexOf("async function refreshGitPullStatus(");
  const end = toolsRuntimeSource.indexOf("function getToolCommandPreview(", start);
  const create = new Function("document", "window", "getJson", "resumeGitPreview", "hasFreshPageData", "needsPublicUpdate", `
    let gitPullStatusPromise, gitPullStatusLoadedAt = 1, lastGitStatus = { state: "fetch_error" };
    let gitPullStatusTimer, gitPullStatusVisibilityBound;
    const GIT_PULL_STATUS_CLIENT_INTERVAL_MS = 10000;
    const renderGitPullStatus = () => {};
    ${toolsRuntimeSource.slice(start, end)}
    startGitPullStatusPolling();`);
  const document = { hidden: true, addEventListener() {} };
  let tick, resumes = 0;
  const urls = [];
  create(document, { setInterval(callback, delay) { tick = callback; assert.equal(delay, 2000); } },
    async url => { urls.push(url); return { state: "ok", behind: 0 }; },
    () => resumes++, (_, ttl) => ttl > 0, needsPublicUpdate);
  tick();
  assert.deepEqual(urls, []);
  document.hidden = false;
  tick();
  await new Promise(resolve => setImmediate(resolve));
  tick();
  assert.deepEqual(urls, ["/api/tools/git_status"]);
  assert.equal(resumes, 1);
});

test("Git contention shows waiting without a false error or up-to-date badge", () => {
  const elements = new Map();
  const document = {
    getElementById(id) {
      if (!elements.has(id)) elements.set(id, { classList: { toggle() {} }, dataset: {}, removeAttribute() {} });
      return elements.get(id);
    },
  };
  const start = toolsRuntimeSource.indexOf("function renderGitPullStatus(");
  const end = toolsRuntimeSource.indexOf("async function refreshGitPullStatus(", start);
  const render = new Function("document", "getUIText", "renderPowerNotice", `${toolsRuntimeSource.slice(start, end)}; return renderGitPullStatus;`)(
    document, (_, fallback) => fallback, renderPowerNotice);
  const power = document.getElementById("btnToolsPower");
  const notice = { hidden: true };
  power.querySelector = () => notice;
  power.setAttribute = () => {};
  render({ state: "ok", behind: 0, reboot_pending: true });
  assert.equal(notice.hidden, false);
  assert.equal(elements.get("btnGitPullAction").textContent, "Reboot");
  assert.equal(elements.get("btnGitPullAction").dataset.rebootOnly, "1");
  render({ state: "error" });
  assert.equal(notice.hidden, false);
  render({ state: "fetch_error", reboot_pending: false });
  assert.equal(notice.hidden, true);
  render({ state: "ok", head: "old", target_head: "new", counts_known: false, behind: 0, auto_update: { status: "error" } });
  assert.equal(elements.get("gitPullBadge").dataset.state, "changed");
  assert.equal(elements.get("gitPullBadge").textContent, "↑");
  assert.equal(elements.get("btnGitPullLabel").textContent, "New update available");
  render({ state: "onroad" });
  assert.equal(elements.get("gitPullBadge").dataset.state, "onroad");
  assert.equal(elements.get("btnGitPullAction").disabled, true);
  render({ state: "onroad", download_only: true });
  assert.equal(elements.get("gitPullBadge").dataset.state, "download");
  assert.equal(elements.get("btnGitPullAction").disabled, false);
  assert.equal(elements.get("btnGitPullAction").dataset.downloadOnly, "1");
  assert.equal(elements.get("btnGitPullLabel").textContent, "Manual update available while driving");
  render({ state: "ok", download_only: true, behind: 80, counts_known: true });
  assert.equal(elements.get("gitPullBadge").dataset.state, "updates");
  assert.equal(elements.get("gitPullBadge").textContent, "{count}");
  assert.equal(elements.get("btnGitPullLabel").textContent, "New commits");
  assert.equal(elements.get("btnTools").dataset.gitBehind, "80");
  assert.equal(elements.get("btnGitPullAction").disabled, false);
  assert.equal(elements.get("btnGitPullAction").dataset.downloadOnly, "1");
  const target = "a".repeat(40);
  render({ state: "ok", counts_known: true, behind: 0, downloaded_head: target, reboot_pending: false });
  assert.equal(elements.get("btnGitPullLabel").textContent, "Download complete");
  assert.equal(elements.get("btnGitPullAction").dataset.applyTarget, target);
  assert.equal(elements.get("btnGitPullAction").textContent, "Apply and reboot");
  assert.equal(notice.textContent, "Apply and reboot");
  render({ state: "ok", counts_known: true, behind: 1, reboot_pending: true });
  assert.equal(elements.get("btnGitPullAction").dataset.applyTarget, "");
  assert.equal(elements.get("btnGitPullAction").dataset.rebootOnly, "0");
  assert.equal(elements.get("btnTools").dataset.gitBehind, "1");
  assert.equal(notice.textContent, "Restart needed");
  render({ state: "busy", behind: 3 });
  assert.equal(elements.get("btnGitPullAction").disabled, false);
  assert.equal(elements.get("gitPullBadge").dataset.state, "waiting");
  assert.equal(elements.get("gitPullBadge").textContent, "…");
  render({ state: "busy", auto_update: { status: "error", error: "previous failure" } });
  assert.equal(elements.get("gitPullBadge").dataset.state, "error");
  render({ state: "ok", counts_known: true, behind: 0, build_pending_count: 5 });
  assert.equal(elements.get("gitPullBadge").dataset.state, "current");
  render({ state: "ok", behind: 0, auto_update: { status: "idle" } });
  assert.equal(elements.get("gitPullBadge").dataset.state, "current");
});

test("only the commit label previews updates, and both Get actions run the same pull", async () => {
  const html = await readFile(new URL("../index.html", import.meta.url), "utf8");
  assert.match(html, /<button id="btnGitPull"[^>]*aria-controls="gitPreview"[^>]*>[\s\S]*?<\/button>\s*<button id="btnGitPullAction"/);
  const buttons = new Map();
  const action = { disabled: false, dataset: {} };
  const calls = [];
  let confirmPull;
  const start = toolsRuntimeSource.indexOf("async function pullUpdate(");
  const end = toolsRuntimeSource.indexOf('bindOnce("btnGitSync"', start);
  const bind = new Function("document", "bindOnce", "openGitPreview", "runTool", "refreshToolsMetaInfo",
    "refreshGitPullStatus", "didGitPullUpdate", "showError", "renderPowerNotice", "getUIText", toolsRuntimeSource.slice(start, end));
  const notices = [];
  let changed = false;
  bind({ getElementById: id => id.startsWith("gitPullProgress") ? null : action }, (id, fn) => buttons.set(id, fn),
    (confirm) => { calls.push("preview"); confirmPull = confirm; },
    (name) => calls.push(name), () => {}, () => Promise.reject(new Error("offline")), () => changed,
    undefined, (_, pending) => notices.push(pending), (_, fallback) => fallback);

  await buttons.get("btnGitPullAction")();
  assert.deepEqual(calls, ["git_pull"]);
  await buttons.get("btnGitPull")();
  assert.deepEqual(calls, ["git_pull", "preview"]);
  assert.deepEqual(notices, []);
  changed = true;
  assert.equal(await confirmPull(), true);
  assert.deepEqual(notices, [true]);
  assert.deepEqual(calls, ["git_pull", "preview", "git_pull"]);
  assert.equal(action.disabled, false);
  action.dataset.rebootOnly = "1";
  action.click = () => calls.push("power menu");
  await buttons.get("btnGitPullAction")();
  assert.deepEqual(calls, ["git_pull", "preview", "git_pull", "power menu"]);

  // While a download/pull is running, the commit row still opens the preview
  // dialog, but keeps its action disabled.
  let previewArgs = null;
  const bindPulling = new Function("document", "bindOnce", "openGitPreview", "runTool", "refreshToolsMetaInfo",
    "refreshGitPullStatus", "didGitPullUpdate", "showError", "renderPowerNotice", "getUIText", toolsRuntimeSource.slice(start, end));
  const pullingButtons = new Map();
  const pullingAction = { disabled: true, dataset: { pulling: "1" } };
  bindPulling({ getElementById: () => pullingAction }, (id, fn) => pullingButtons.set(id, fn),
    (...args) => { previewArgs = args; },
    () => {}, () => {}, () => Promise.resolve(), () => false,
    undefined, () => {}, (_, fallback) => fallback);
  await pullingButtons.get("btnGitPull")();
  assert.ok(previewArgs, "preview should open while pulling");
  assert.equal(previewArgs[6](), true);

  // When disabled for another reason (e.g. onroad), preview stays blocked.
  previewArgs = null;
  pullingAction.dataset.pulling = "";
  await pullingButtons.get("btnGitPull")();
  assert.equal(previewArgs, null);
});

function previewElements(t) {
  const elements = new Map();
  const node = () => ({
    classList: { toggle() {}, remove() {}, add() {} },
    parentElement: {}, firstElementChild: { style: {} },
    children: [],
    get childElementCount() { return this.children.length; },
    set childElementCount(count) { this.children.length = count; },
    append(...nodes) { this.children.push(...nodes); },
    replaceChildren() { this.children = []; },
    focus() {},
    showModal() { this.open = true; }, close() { this.open = false; },
  });
  const get = name => {
    if (!elements.has(name)) elements.set(name, node());
    return elements.get(name);
  };
  const globals = {
    document: { createElement: node, getElementById: get },
    getUIText: (_, fallback, params) => fallback.replace("{count}", params?.count ?? "{count}"),
    getActionLabel: action => ({ running: action, done: action + " done", failed: action + " failed" }),
    getJson: async () => ({ state: "ok", behind: 1, commits: [{ hash: "abcd123", subject: "Update" }] }),
  };
  for (const [key, value] of Object.entries(globals)) {
    const old = globalThis[key];
    globalThis[key] = value;
    t.after(() => { if (old === undefined) delete globalThis[key]; else globalThis[key] = old; });
  }
  return get;
}

test("a recovered status refreshes an open failed preview once without forcing Git or downloading", async t => {
  const { openGitPreview, resumeGitPreview } = await import("../src/features/tools/git_preview.js");
  const get = previewElements(t);
  const urls = [];
  globalThis.getJson = async url => {
    urls.push(url);
    return urls.length === 2 ? { state: "ok", behind: 0 } : { state: "fetch_error" };
  };
  openGitPreview(assert.fail, assert.fail, assert.fail, assert.fail, assert.fail);
  await Promise.resolve();
  assert.equal(get("gitPreviewMore").textContent, "Retry");
  await resumeGitPreview();
  await resumeGitPreview();
  assert.equal(get("gitPreviewStatus").textContent, "Up to date");
  assert.equal(get("gitPreviewPull").textContent, "Check for updates");
  assert.ok(!get("gitPreviewPull").hidden && !get("gitPreviewPull").disabled);
  assert.deepEqual(urls, Array(2).fill("/api/tools/git_status?preview=1&offset=0"));

  get("gitPreview").close();
  openGitPreview(assert.fail, assert.fail, assert.fail, assert.fail, assert.fail);
  await Promise.resolve();
  get("gitPreview").close();
  await resumeGitPreview();
  assert.equal(urls.length, 3);
});

test("only Retry bypasses the preview cache and one response updates both the dialog and badge", async t => {
  const { openGitPreview } = await import("../src/features/tools/git_preview.js");
  const get = previewElements(t);
  const more = get("gitPreviewMore"), pull = get("gitPreviewPull");
  const urls = [], statuses = [];
  let finish;
  const update = { state: "ok", head: "old", target_head: "next", behind: 2, commits: [{ hash: "ab", subject: "First" }] };
  globalThis.getJson = async url => {
    urls.push(url);
    if (urls.length === 1) return { state: "fetch_error" };
    if (urls.length === 2) return new Promise(resolve => { finish = resolve; });
    return { ...update, commits: [{ hash: "cd", subject: "Second" }] };
  };
  openGitPreview(assert.fail, assert.fail, assert.fail, assert.fail, assert.fail, status => statuses.push(status));
  await Promise.resolve();
  assert.equal(more.textContent, "Retry");
  assert.ok(!more.disabled && pull.disabled);
  const pending = more.onclick();
  await more.onclick();
  assert.ok(more.disabled && pull.disabled);
  finish(update);
  await pending;
  assert.deepEqual(statuses, [update]);
  assert.ok(!pull.disabled && !more.disabled);
  assert.equal(more.textContent, "Show more");
  get("gitPreviewList").childElementCount = 1;
  await more.onclick();
  assert.deepEqual(urls, [
    "/api/tools/git_status?preview=1&offset=0",
    "/api/tools/git_status?preview=1&offset=0&retry=1",
    "/api/tools/git_status?preview=1&offset=1",
  ]);
  assert.equal(statuses.length, 1);
});

test("preview keeps progress, errors and reboot consent in the original dialog", async t => {
  const { openGitPreview } = await import("../src/features/tools/git_preview.js");
  const get = previewElements(t);
  const dialog = get("gitPreview"), pull = get("gitPreviewPull"), cancel = get("gitPreviewCancel");
  let pulls = 0, reboots = 0, finish;
  const errors = [];
  const open = async () => {
    openGitPreview(report => {
      pulls++;
      report({ runtime_transfer: { phase: "download", received: 40, total: 80 } });
      return new Promise(resolve => { finish = resolve; });
    }, async () => {
      if (++reboots === 1) throw new Error("offline");
    }, action => errors.push(action));
    await Promise.resolve();
  };

  await open();
  const pending = pull.onclick();
  await pull.onclick();
  assert.equal(pulls, 1);
  assert.ok(dialog.open && cancel.disabled && pull.disabled);
  assert.equal(get("gitPreviewProgress").firstElementChild.style.width, "50%");
  finish(true);
  await pending;
  assert.equal(reboots, 0);
  assert.equal(pull.textContent, "Reboot");
  assert.equal(cancel.textContent, "Later");
  cancel.onclick();
  assert.ok(!dialog.open);
  assert.equal(reboots, 0);

  await open();
  const second = pull.onclick();
  finish(true);
  await second;
  await pull.onclick();
  assert.deepEqual(errors, ["reboot"]);
  assert.equal(get("gitPreviewDetail").textContent, "offline");
  assert.equal(pull.textContent, "Reboot");
  await pull.onclick();
  assert.equal(pulls, 2);
  assert.equal(reboots, 2);
  assert.ok(dialog.open && pull.hidden);
  cancel.onclick();

  await open();
  const current = pull.onclick();
  finish(false);
  await current;
  assert.equal(get("gitPreviewMessage").textContent, "Up to date");
  assert.ok(dialog.open && pull.hidden);
  assert.equal(reboots, 2);
  cancel.onclick();

  globalThis.getJson = async () => ({ state: "onroad" });
  await open();
  await pull.onclick();
  assert.equal(pulls, 3);
  assert.ok(pull.disabled);
  cancel.onclick();

  globalThis.getJson = async () => ({ state: "ok", head: "old", target_head: "abcdef123456", counts_known: false, behind: 0 });
  await open();
  assert.match(get("gitPreviewStatus").textContent, /abcdef1234.*Select Get/);
  assert.equal(pulls, 3);
  assert.ok(!pull.disabled && get("gitPreviewMore").hidden);
  const requested = pull.onclick();
  assert.equal(pulls, 4);
  finish(false);
  await requested;
  cancel.onclick();

  const target = "b".repeat(40);
  let downloaded = 0;
  const applied = [];
  let failApply = true;
  globalThis.getJson = async url => url.includes("preview=downloaded")
    ? { downloaded_head: target, behind: 1, commits: [{ hash: "abcd123", subject: "Downloaded update", body: "Changed a setting" }] }
    : { state: "ok", download_only: true, behind: 1, commits: [{ hash: "fedc123", subject: "Previous preview" }] };
  openGitPreview(
    () => { pulls++; return Promise.resolve(false); },
    async () => {},
    action => errors.push(action),
    async report => {
      downloaded++;
      report({ message: "Downloading Git files" });
      return { downloaded_head: target, behind: 1 };
    },
    async sha => {
      applied.push(sha);
      if (failApply) { failApply = false; throw new Error("prebuilt pending"); }
    },
  );
  await Promise.resolve();
  assert.match(get("gitPreviewStatus").textContent, /commits/);
  assert.ok(!pull.disabled);
  await pull.onclick();
  assert.equal(downloaded, 1);
  assert.equal(pulls, 4);
  assert.ok(dialog.open);
  assert.equal(pull.textContent, "Apply and reboot");
  assert.equal(cancel.textContent, "Later");
  assert.match(get("gitPreviewDetail").textContent, /immediately disengage/);
  assert.deepEqual(get("gitPreviewList").children[0].children.slice(0, 2).map(node => node.textContent),
    ["Downloaded update", "Changed a setting"]);
  await pull.onclick();
  assert.deepEqual(applied, [target]);
  assert.deepEqual(errors, ["reboot", "git_apply_reboot"]);
  assert.ok(dialog.open);
  assert.equal(pull.textContent, "Apply and reboot");
  await pull.onclick();
  assert.deepEqual(applied, [target, target]);
  assert.ok(dialog.open && pull.hidden);
  assert.equal(cancel.textContent, "Close");
  cancel.onclick();

  globalThis.getJson = async () => ({ state: "ok", download_only: true, behind: 1, commits: [{ hash: "abcd123", subject: "Update" }] });
  openGitPreview(
    () => Promise.resolve(false),
    async () => {},
    action => errors.push(action),
    async () => ({ downloaded_head: target, behind: 0, prebuilt_pending: true }),
    async () => { applied.push("unexpected"); },
  );
  await Promise.resolve();
  await pull.onclick();
  assert.ok(dialog.open && pull.hidden);
  assert.match(get("gitPreviewMessage").textContent, /still being built/);
  assert.equal(applied.length, 2);
});

test("onroad Get only downloads, and a separate confirmation pins apply and reboot", async () => {
  const action = { disabled: false, dataset: { downloadOnly: "1", state: "download" } };
  const buttons = new Map();
  const start = toolsRuntimeSource.indexOf("async function pullUpdate(");
  const end = toolsRuntimeSource.indexOf('bindOnce("btnGitSync"', start);
  const bind = new Function("document", "bindOnce", "runTool", "getUIText", "openGitPreview",
    "appAlert", "showError", "renderGitPullStatus", "refreshGitPullStatus",
    "let lastGitStatus, gitPullStatusPromise; " + toolsRuntimeSource.slice(start, end));
  const target = "a".repeat(40);
  const calls = [];
  let preview, behind = 3, alerts = 0;
  bind({ getElementById: id => id.startsWith("gitPullProgress") ? null : action }, (id, fn) => buttons.set(id, fn),
    async (name, data) => {
      calls.push([name, data]);
      return { downloaded_head: target, behind };
    }, (_, fallback) => fallback, (...args) => {
      preview = args;
      assert.equal(args[6](), false);
      assert.equal(args[7].downloaded_head, target);
    }, () => { alerts++; }, (_action, error) => { throw error; }, status => {
      assert.equal(status.behind, 0);
      assert.equal(status.downloaded_head, target);
      action.dataset.applyTarget = status.downloaded_head;
    }, async options => { assert.deepEqual(options, { ttlMs: 0 }); });
  const press = buttons.get("btnGitPullAction");
  await Promise.all([press(), press()]);
  assert.deepEqual(calls, [["git_download", {}]]);
  assert.equal(action.disabled, false);
  await press();
  await preview[4](preview[7].downloaded_head);
  assert.deepEqual(calls.slice(1), [["git_apply_reboot", { target }]]);
  action.dataset.applyTarget = "";
  behind = 0;
  await press();
  assert.equal(alerts, 1);
  assert.equal(calls.length, 3);
  assert.equal(calls[2][0], "git_download");
});

test("reopening a completed download after Later restores the warning and applies only on confirmation", async t => {
  const { openGitPreview } = await import("../src/features/tools/git_preview.js");
  const get = previewElements(t);
  const target = "d".repeat(40), applied = [];
  const pageUrl = `/api/tools/git_status?preview=downloaded&target=${target}&offset=`;
  let pageFails = true;
  globalThis.getJson = async url => {
    if (url === pageUrl + "0") return { downloaded_head: target, behind: 2, commits: [{ hash: "def1234", subject: "Newest" }] };
    if (url === pageUrl + "1") {
      if (pageFails) throw new Error("busy");
      return { downloaded_head: target, behind: 2, commits: [{ hash: "abc1234", subject: "Earlier" }] };
    }
    return { state: "ok", downloaded_head: target, behind: 0, counts_known: true };
  };
  const open = async () => {
    openGitPreview(assert.fail, assert.fail, assert.fail, assert.fail, async sha => applied.push(sha));
    await new Promise(resolve => setImmediate(resolve));
  };
  await open();
  assert.equal(get("gitPreviewPull").textContent, "Apply and reboot");
  assert.match(get("gitPreviewDetail").textContent, /immediately disengage/);
  assert.match(get("gitPreviewMessage").textContent, /dddddddddd/);
  get("gitPreviewCancel").onclick();
  await open();
  assert.deepEqual(applied, []);
  const list = get("gitPreviewList"), more = get("gitPreviewMore");
  assert.equal(list.children[0].children[0].textContent, "Newest");
  await more.onclick();
  assert.match(get("gitPreviewStatus").textContent, /Couldn't load downloaded commits/);
  assert.equal(list.childElementCount, 1);
  assert.equal(more.textContent, "Retry");
  pageFails = false;
  await more.onclick();
  assert.deepEqual(list.children.map(row => row.children[0].textContent), ["Newest", "Earlier"]);
  assert.equal(more.hidden, true);
  await get("gitPreviewPull").onclick();
  assert.deepEqual(applied, [target]);
});

test("preview opened during an active download shows commits with Get disabled", async t => {
  const { openGitPreview } = await import("../src/features/tools/git_preview.js");
  const get = previewElements(t);
  let calls = 0;
  openGitPreview(
    () => { calls++; return Promise.resolve(false); },
    () => { calls++; return Promise.resolve(); },
    assert.fail,
    () => { calls++; return Promise.resolve({}); },
    () => { calls++; return Promise.resolve(); },
    undefined,
    () => true,
  );
  await Promise.resolve();
  assert.ok(get("gitPreview").open);
  assert.match(get("gitPreviewStatus").textContent, /commits/);
  assert.equal(get("gitPreviewPull").disabled, true);
  await get("gitPreviewPull").onclick();
  assert.equal(calls, 0);
});

test("up-to-date preview shows Check for updates and reloads with retry=1", async t => {
  const { openGitPreview } = await import("../src/features/tools/git_preview.js");
  const get = previewElements(t);
  const urls = [], statuses = [];
  const next = { state: "ok", head: "old", target_head: "new", behind: 1, commits: [{ hash: "ef12345", subject: "New fix" }] };
  globalThis.getJson = async url => {
    urls.push(url);
    return urls.length === 1 ? { state: "ok", behind: 0 } : next;
  };
  openGitPreview(assert.fail, assert.fail, assert.fail, assert.fail, assert.fail, status => statuses.push(status));
  await Promise.resolve();
  assert.equal(get("gitPreviewStatus").textContent, "Up to date");
  assert.equal(get("gitPreviewPull").textContent, "Check for updates");
  assert.equal(get("gitPreviewCancel").textContent, "Close");
  assert.ok(!get("gitPreviewPull").hidden && !get("gitPreviewPull").disabled);

  await get("gitPreviewPull").onclick();
  assert.deepEqual(urls, [
    "/api/tools/git_status?preview=1&offset=0",
    "/api/tools/git_status?preview=1&offset=0&retry=1",
  ]);
  assert.deepEqual(statuses, [next]);
  assert.match(get("gitPreviewStatus").textContent, /commits/);
  assert.equal(get("gitPreviewPull").textContent, "Get");
  assert.equal(get("gitPreviewCancel").textContent, "Cancel");
  assert.ok(!get("gitPreviewPull").hidden && !get("gitPreviewPull").disabled);
});

test("Rust preview separates and collapses waiting builds without losing the next page", async t => {
  const { openGitPreview } = await import("../src/features/tools/git_preview.js");
  const get = previewElements(t);
  const urls = [];
  const info = { state: "ok", branch: "ssikssik-rust", head: "old", target_head: "ready",
    behind: 1, build_pending_count: 2 };
  globalThis.getJson = async url => {
    urls.push(url);
    const commits = urls.length === 1
      ? [{ hash: "a1", subject: "Ready" }, { hash: "b2", subject: "Waiting", building: true }]
      : [{ hash: "c3", subject: "Next waiting", building: true }];
    return { ...info, commits };
  };
  openGitPreview(assert.fail, assert.fail, assert.fail);
  await Promise.resolve();
  const ready = get("gitPreviewList"), waiting = get("gitPreviewWaitingList");
  const disclosure = get("gitPreviewWaiting"), more = get("gitPreviewMore");
  assert.deepEqual(ready.children.map(row => row.children[0].textContent), ["Ready"]);
  assert.deepEqual(waiting.children.map(row => row.children[0].textContent), ["Waiting"]);
  assert.equal(disclosure.open, false);
  assert.equal(disclosure.hidden, false);
  assert.equal(get("gitPreviewWaitingLabel").textContent, "Build pending · 2");
  assert.equal(get("gitPreviewPull").textContent, "Get 1");
  assert.equal(more.hidden, false);
  disclosure.open = true;
  await more.onclick();
  assert.match(urls[1], /offset=2$/);
  assert.equal(waiting.childElementCount, 2);
  assert.equal(disclosure.open, true);
  assert.equal(more.hidden, true);
});

test("Rust preview shows a check action and collapsed list when every commit is waiting", async t => {
  const { openGitPreview } = await import("../src/features/tools/git_preview.js");
  const get = previewElements(t);
  globalThis.getJson = async () => ({ state: "ok", branch: "ssikssik-rust", behind: 0, build_pending_count: 1,
    commits: [{ hash: "b2", subject: "Waiting", building: true }] });
  openGitPreview(assert.fail, assert.fail, assert.fail);
  await Promise.resolve();
  assert.equal(get("gitPreviewReady").hidden, true);
  assert.equal(get("gitPreviewWaiting").open, false);
  assert.equal(get("gitPreviewWaiting").hidden, false);
  assert.equal(get("gitPreviewWaitingList").childElementCount, 1);
  assert.equal(get("gitPreviewPull").textContent, "Check for updates");
});

test("outside tap during Get dismisses the preview and hands the same result to the tool page", async t => {
  const { openGitPreview } = await import("../src/features/tools/git_preview.js");
  const get = previewElements(t);
  const dialog = get("gitPreview");
  dialog.getBoundingClientRect = () => ({ left: 20, right: 180, top: 20, bottom: 180 });
  let finish;
  const background = [];
  openGitPreview(() => new Promise(resolve => { finish = resolve; }),
    assert.fail, assert.fail, undefined, undefined, undefined, () => false, undefined,
    (...result) => background.push(result));
  await Promise.resolve();
  const job = get("gitPreviewPull").onclick();
  const inside = { target: dialog, clientX: 100, clientY: 100 };
  const outside = { target: dialog, clientX: 10, clientY: 10 };
  dialog.onpointerdown(inside);
  dialog.onclick(outside);
  assert.equal(dialog.open, true);
  dialog.onpointerdown(outside);
  dialog.onclick(outside);
  assert.equal(dialog.open, false);
  assert.deepEqual(background, []);
  finish(true);
  await job;
  assert.deepEqual(background, [["git_pull", true]]);
});

test("direct Get renders one measured card progress bar and blocks a second Get", async () => {
  const buttons = new Map(), nodes = new Map(), calls = [], timers = [];
  const get = id => {
    if (!nodes.has(id)) nodes.set(id, { dataset: {}, style: {}, setAttribute(name, value) { this[name] = value; } });
    return nodes.get(id);
  };
  const start = toolsRuntimeSource.indexOf("async function pullUpdate(");
  const end = toolsRuntimeSource.indexOf('bindOnce("btnGitSync"', start);
  const bind = new Function("document", "window", "bindOnce", "runTool", "getUIText", "getActionLabel", "showError",
    "refreshToolsMetaInfo", "refreshGitPullStatus", "didGitPullUpdate", "renderGitTransfer", toolsRuntimeSource.slice(start, end));
  let step, finish;
  bind({ getElementById: get }, { setTimeout: callback => timers.push(callback) },
    (id, fn) => buttons.set(id, fn), (name, _payload, report) => {
      calls.push(name);
      step = report;
      return new Promise(resolve => { finish = resolve; });
    }, (_, fallback) => fallback, () => ({ running: "Getting update…" }),
    assert.fail, () => {}, () => {}, () => false, renderGitTransfer);
  const press = buttons.get("btnGitPullAction");
  const job = press();
  await press();
  assert.deepEqual(calls, ["git_pull"]);
  assert.equal(get("gitPullProgress").hidden, false);
  step({ progress: 100, step_current: 1 });
  assert.equal(get("gitPullProgressTrack").hidden, true);
  step({ message: "git:receive 32 1.24 MiB | 12.00 KiB/s" });
  assert.equal(get("gitPullProgressPercent").textContent, "32%");
  assert.equal(get("gitPullProgressBar").style.width, "32%");
  assert.equal(get("gitPullProgressBytes").textContent, "1.24 MiB | 12.00 KiB/s");
  step({ message: "git:retry 1" });
  assert.match(get("gitPullProgressLabel").textContent, /1\/2/);
  assert.equal(get("gitPullProgressTrack").hidden, true);
  assert.equal(get("gitPullProgressBytes").hidden, true);
  step({ runtime_transfer: { phase: "download", received: 42_000_000, total: 120_000_000 } });
  assert.equal(get("gitPullProgressLabel").textContent, "Downloading runtime file…");
  assert.equal(get("gitPullProgressTrack").hidden, false);
  assert.equal(get("gitPullProgressTrack")["aria-valuenow"], "35");
  assert.equal(get("gitPullProgressBar").style.width, "35%");
  assert.equal(get("gitPullProgressPercent").textContent, "35%");
  assert.equal(get("gitPullProgressBytes").textContent, "42.0 MB / 120.0 MB");
  step({ runtime_transfer: { phase: "download", received: 120_000_000, total: 120_000_000 } });
  assert.equal(get("gitPullProgressPercent").textContent, "100%");
  step({ progress: 100, runtime_transfer: { phase: "applying" } });
  assert.equal(get("gitPullProgressLabel").textContent, "Applying update…");
  assert.equal(get("gitPullProgressTrack").hidden, true);
  assert.equal(get("gitPullProgressPercent").hidden, true);
  assert.equal(get("gitPullProgressBytes").hidden, true);
  finish({});
  await job;
  assert.equal(get("gitPullProgressTrack").hidden, true);
  timers[0]();
  assert.equal(get("gitPullProgress").hidden, true);
});

test("download progress lines up with the other rows in the update card", async () => {
  const styles = new URL("../src/features/tools/styles/", import.meta.url);
  const [progress, rows] = await Promise.all(["git_preview.css", "redesign.css"].map(name => readFile(new URL(name, styles), "utf8")));
  const row = rows.match(/#pageTools \.tools-list > \.tools-row\.btn \{[^}]*?padding: 0 (\d+px);/)?.[1];
  assert.ok(row);
  assert.match(progress, new RegExp(`\\.git-pull-progress \\{[^}]*?padding: 0 ${row} `));
});

test("Get explains a pending build instead of claiming the device is up to date", async t => {
  const { openGitPreview } = await import("../src/features/tools/git_preview.js");
  for (const [result, text] of [[null, /still being built/], [false, /Up to date/]]) {
    const get = previewElements(t);
    openGitPreview(async () => result, assert.fail, assert.fail);
    await new Promise(resolve => setImmediate(resolve));
    await get("gitPreviewPull").onclick();
    assert.match(get("gitPreviewMessage").textContent, text);
    assert.equal(get("gitPreviewPull").hidden, true);
  }
});

test("direct Get reports a server reply without a staged build as pending", async () => {
  const start = toolsRuntimeSource.indexOf("async function pullUpdate(");
  const end = toolsRuntimeSource.indexOf('bindOnce("btnGitSync"', start);
  const bind = new Function("document", "window", "bindOnce", "runTool", "getUIText", "getActionLabel", "showError",
    "refreshToolsMetaInfo", "refreshGitPullStatus", "didGitPullUpdate", "renderGitTransfer", "appAlert", toolsRuntimeSource.slice(start, end));
  for (const [staged, expected] of [[false, 1], [true, 0]]) {
    const buttons = new Map(), alerts = [];
    const action = { dataset: {} };
    bind({ getElementById: id => id.startsWith("gitPullProgress") ? null : action }, {}, (id, fn) => buttons.set(id, fn),
      async () => ({ ok: true, staged, reboot_required: false }), (_, fallback) => fallback, () => ({}),
      assert.fail, () => {}, () => {}, result => result.reboot_required, () => {}, async text => alerts.push(text));
    await buttons.get("btnGitPullAction")();
    assert.equal(alerts.length, expected);
    if (expected) assert.match(alerts[0], /still being built/);
  }
});

test("outside tap during Apply and reboot closes the preview while the update continues", async t => {
  const { openGitPreview } = await import("../src/features/tools/git_preview.js");
  const target = "a".repeat(40);
  for (const failure of [null, new Error("apply failed")]) {
    const get = previewElements(t);
    globalThis.getJson = async () => ({ downloaded_head: target, behind: 1, commits: [{ hash: "a1", subject: "Update" }] });
    const dialog = get("gitPreview");
    dialog.getBoundingClientRect = () => ({ left: 20, right: 180, top: 20, bottom: 180 });
    let settle;
    const calls = [], errors = [];
    openGitPreview(assert.fail, assert.fail, (...error) => errors.push(error), assert.fail,
      applied => { calls.push(applied); return new Promise((resolve, reject) => { settle = failure ? reject : resolve; }); },
      undefined, () => false, { downloaded_head: target, behind: 1 }, assert.fail);
    await new Promise(resolve => setImmediate(resolve));
    const job = get("gitPreviewPull").onclick();
    const outside = { target: dialog, clientX: 10, clientY: 10 };
    dialog.onpointerdown(outside);
    dialog.onclick(outside);
    assert.equal(dialog.open, false);
    settle(failure);
    await job;
    assert.deepEqual(calls, [target]);
    assert.deepEqual(errors, failure ? [["git_apply_reboot", failure]] : []);
  }
});

test("update preview shows live Git progress, clears it on retry and explains a download timeout", async t => {
  const { openGitPreview } = await import("../src/features/tools/git_preview.js");
  const get = previewElements(t);
  let report, reject;
  openGitPreview(next => {
    report = next;
    return new Promise((_, fail) => { reject = fail; });
  }, assert.fail, () => {});
  await Promise.resolve();
  const pending = get("gitPreviewPull").onclick();
  report({ message: "git:receive 32 1.24 MiB | 12.00 KiB/s" });
  assert.equal(get("gitPreviewProgress").firstElementChild.style.width, "32%");
  report({ message: "git:retry 1" });
  assert.match(get("gitPreviewMessage").textContent, /1\/2/);
  reject(new Error("Checking Git configuration for origin.\nGit configuration repair failed: Git 다운로드가 10분을 초과했습니다."));
  await pending;
  assert.equal(get("gitPreviewDetail").textContent, "Git 다운로드가 10분을 초과했습니다.");
  assert.equal(get("gitPreviewPull").textContent, "Retry");
});
