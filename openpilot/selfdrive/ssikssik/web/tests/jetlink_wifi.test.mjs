import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import test from "node:test";
import vm from "node:vm";
import { wifiActions } from "../src/features/settings/jetlink_wifi.js";

const peer = "a012".repeat(16);
const view = (state, extra = {}) => ({ enabled: true, editable: true, trusted: false, state, peer: null, ...extra });
const confirm = view("confirm", { peer });
const trusted = state => view(state, { trusted: true, peer });
const outcomes = ["pending", "denied", "cancelled", "expired", "disconnected"];

test("actions match Python search, confirmation, trusted retry and stop", () => {
  assert.deepEqual(wifiActions(view("off")), ["find"]);
  for (const state of ["upgrade", "failed"]) {
    assert.deepEqual(wifiActions(view(state)), ["find", "stop"]);
  }
  assert.deepEqual(wifiActions(confirm), ["trust", "stop"]);
  for (const state of ["search", "paired", "sent", "missing", "unsupported", "upgrade", "busy", "failed"]) {
    assert.deepEqual(wifiActions(trusted(state)), ["sync", "stop"]);
  }
  assert.deepEqual(wifiActions(trusted("different")), ["stop"]);
});

test("search keeps only stop untrusted and the sync retry trusted", () => {
  // Rust rejects find while searching; Python search never expires, so trusted sync stays.
  assert.deepEqual(wifiActions(view("search")), ["stop"]);
  assert.deepEqual(wifiActions(trusted("search")), ["sync", "stop"]);
});

test("no actions without exact booleans, matching state and a valid public fingerprint", () => {
  for (const data of [view("off"), confirm, trusted("sent")]) {
    for (const flag of ["enabled", "editable", "trusted"]) {
      for (const value of [undefined, null, "true", "false", 0, 1, []]) {
        assert.deepEqual(wifiActions({ ...data, [flag]: value }), []);
      }
    }
    assert.deepEqual(wifiActions({ ...data, enabled: false }), []);
    assert.deepEqual(wifiActions({ ...data, editable: false }), []);
  }
  for (const bad of [null, undefined, 0, [peer], {}, "a12", peer.slice(1), peer + "a", peer + "\n",
    peer.toUpperCase(), "x".repeat(64)]) {
    assert.deepEqual(wifiActions({ ...confirm, peer: bad }), []);
    assert.deepEqual(wifiActions({ ...trusted("paired"), peer: bad }), []);
  }
  for (const invalid of [null, [], "sent", {}, trusted("confirm"), trusted("off"), view("sent"),
    view("different"), view("search", { peer }), view(["search"]), view("unknown"), trusted("unknown")]) {
    assert.deepEqual(wifiActions(invalid), []);
  }
});

test("mock approval outcomes never inherit trust or actions, and are localized in all web languages", () => {
  for (const state of outcomes) {
    assert.deepEqual(wifiActions(view(state)), []);
    assert.deepEqual(wifiActions(trusted(state)), []);
  }
  for (const lang of ["ko", "en", "zh"]) {
    let labels;
    const source = readFileSync(new URL(`../js/translations/${lang}.js`, import.meta.url), "utf8");
    const register = (_, pack) => { labels = pack.strings; };
    vm.runInNewContext(source, { window: { SsikssikTranslations: { register } } });
    for (const state of [...outcomes, "changed", "unavailable"]) assert.ok(labels["jetlink_wifi_" + state], state);
  }
});

class Element {
  children = [];
  dataset = {};
  append(child) { this.children.push(child); }
  replaceChildren(...children) { this.children = children; }
  setAttribute(name, value) { this[name] = value; }
  getClientRects() { return [1]; }
  contains(node) { return this === node || this.children.some(child => child.contains(node)); }
  querySelectorAll(tag) {
    return this.children.flatMap(child => child.tag === tag ? [child] : child.querySelectorAll(tag));
  }
}

// Load the real custom element against a local DOM and a controllable request
// queue. A mock can still resolve after abort to exercise stale callbacks.
test("approval buttons belong to a single visible card and its latest public response", async t => {
  t.mock.timers.enable({ apis: ["setTimeout"] });
  const calls = [], toasts = [];
  const secret = "MOCK_PRIVATE_DATA";
  let Card, intersect;
  const document = Object.assign(new EventTarget(), {
    createElement: tag => Object.assign(new Element(), { tag }),
  });
  const globals = {
    document, HTMLElement: Element,
    customElements: { define: (_, type) => { Card = type; } },
    IntersectionObserver: class {
      constructor(callback) { intersect = visible => callback([{ isIntersecting: visible }]); }
      observe() {}
      disconnect() {}
    },
    getUIText: key => key,
    showAppToast: text => toasts.push(text),
    requestJson: (url, options) => new Promise((resolve, reject) => {
      assert.equal(url, "/api/jetlink/wifi");
      calls.push({ ...options, resolve, reject });
    }),
  };
  const prior = new Map(Object.keys(globals).map(key => [key, Object.getOwnPropertyDescriptor(globalThis, key)]));
  t.after(() => {
    for (const [key, prop] of prior) {
      if (prop) Object.defineProperty(globalThis, key, prop);
      else delete globalThis[key];
    }
  });
  Object.assign(globalThis, globals);
  await import("../src/features/settings/jetlink_wifi.js?card");
  const card = new Card();
  const button = name => card.querySelectorAll("button").find(b => b.dataset.action === name);
  const posts = () => calls.filter(c => c.method === "POST").map(c => JSON.parse(c.body));
  const checkStatus = state => {
    assert.equal(card.dataset.state, state);
    assert.equal(card.querySelectorAll("span")[0].textContent, "jetlink_wifi_" + state);
    assert.equal(card.querySelectorAll("button").length, 0);
    assert.ok(!JSON.stringify([card, toasts]).includes(secret));
    assert.ok(!JSON.stringify(card).includes(peer.slice(0, 12)));
  };

  card.isConnected = true;
  card.connectedCallback();
  intersect(true);
  calls.at(-1).resolve({ ...confirm, extra: secret });
  await Promise.resolve();
  assert.ok(!JSON.stringify(card).includes(secret));
  const trust = button("trust");
  t.mock.timers.tick(2500);
  assert.equal(trust.disabled, true);
  await trust.onclick();
  calls.at(-1).resolve(confirm);
  await Promise.resolve();
  assert.equal(button("trust"), trust);
  assert.equal(trust.disabled, false);
  assert.deepEqual(posts(), []);

  const pending = trust.onclick();
  await trust.onclick();
  assert.deepEqual(posts(), [{ action: "trust", peer }]);
  const previous = calls.at(-1);
  document.hidden = true;
  document.dispatchEvent(new Event("visibilitychange"));
  assert.ok(previous.signal.aborted);
  assert.equal(card.children.length, 0);
  document.hidden = false;
  document.dispatchEvent(new Event("visibilitychange"));
  calls.at(-1).resolve(view("off"));
  await Promise.resolve();
  previous.resolve(trusted("paired"));
  await pending;
  assert.equal(card.dataset.state, "off");
  await trust.onclick();
  assert.equal(posts().length, 1);

  const failed = button("find").onclick();
  calls.at(-1).reject(Object.assign(new Error(secret), { status: 409, payload: secret }));
  await failed;
  checkStatus("changed");
  assert.deepEqual(toasts, ["jetlink_wifi_changed"]);
  for (const [status, state] of [[403, "denied"], [410, "expired"], [undefined, "unavailable"]]) {
    t.mock.timers.tick(2500);
    calls.at(-1).reject(Object.assign(new Error(secret), { status }));
    await Promise.resolve();
    checkStatus(state);
  }
  for (const state of [...outcomes, secret]) {
    t.mock.timers.tick(2500);
    calls.at(-1).resolve({ ...trusted(state), extra: secret });
    await Promise.resolve();
    checkStatus(state === secret ? "unavailable" : state);
  }
  assert.deepEqual(posts(), [{ action: "trust", peer }, { action: "find", peer: null }]);

  t.mock.timers.tick(2500);
  const stale = calls.at(-1);
  const oldObserver = intersect;
  card.disconnectedCallback();
  card.connectedCallback();
  intersect(true);
  calls.at(-1).resolve(trusted("sent"));
  await Promise.resolve();
  oldObserver(false);
  stale.resolve(confirm);
  await Promise.resolve();
  assert.ok(stale.signal.aborted);
  assert.ok(button("sync"));
  assert.equal(button("trust"), undefined);

  const sync = button("sync").onclick();
  t.mock.timers.tick(8000);
  assert.ok(calls.at(-1).signal.aborted);
  calls.at(-1).resolve(trusted("sent"));
  await sync;
  checkStatus("unavailable");
  t.mock.timers.tick(2500);
  calls.at(-1).resolve(trusted("different"));
  await Promise.resolve();
  const stop = button("stop").onclick();
  calls.at(-1).resolve(view("off"));
  await stop;
  assert.deepEqual(posts().slice(2), [{ action: "sync", peer }, { action: "stop", peer }]);

  for (const status of [404, 405]) {
    intersect(false);
    intersect(true);
    const count = calls.length;
    calls.at(-1).reject(Object.assign(new Error(secret), { status }));
    await Promise.resolve();
    checkStatus("unavailable");
    t.mock.timers.tick(5000);
    assert.equal(calls.length, count);
  }
  card.disconnectedCallback();
});
