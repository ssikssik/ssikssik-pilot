import assert from "node:assert/strict";
import test from "node:test";
import { openInbox } from "../src/features/tools/sms.js";
import { decodeInbox } from "../src/features/tools/sms_pdu.js";

const deliver = "00000b811010325476f800";
const stamp = "62216230201063"; // 2026-12-26 03:02:01 +09:00
const text = (body, time = stamp) => deliver + "08" + time + "02" + body;
const part = (n, chars) => "0040" + deliver.slice(4) + "08" + stamp + "0805000322020" + n + chars;

test("Korean SMS, sender, service centre timezone and newest first", () => {
  const { messages, skipped } = decodeInbox([text("AC00"), text("B098", "62216230202063")]);
  assert.equal(skipped, 0);
  assert.deepEqual(messages.map(m => m.body), ["나", "가"]);
  assert.equal(messages[1].sender,"01012345678");
  assert.equal(new Date(messages[1].time).toISOString(), "2026-12-25T18:02:01.000Z");
});

test("multipart messages can arrive out of order or incomplete", () => {
  const { messages } = decodeInbox([part(2, "B098"), part(1, "AC00")]);
  assert.equal(messages.length, 1);
  assert.equal(messages[0].body, "가나");
  assert.equal(messages[0].incomplete, false);
  assert.equal(decodeInbox([part(2,"B098")]).messages[0].body, "…나");
});

test("GSM 7-bit text survives unrelated malformed and binary messages", () => {
  const { messages, skipped } = decodeInbox([null, "00", "001122XY", deliver + "04" + stamp + "01FF", deliver + "00" + stamp + "05E8329BFD06"]);
  assert.equal(skipped, 4);
  assert.equal(messages[0].body, "hello");
});

test("inbox stays readable across ignition changes and only parked users get controls", async t => {
  class Element {
    constructor(tag) { this.tag = tag; this.children = []; }
    append(...children) { this.children.push(...children); }
    replaceChildren() { this.children = []; }
    querySelectorAll(tag) {
      return this.children.flatMap(child => [...(child.tag === tag ? [child] : []), ...child.querySelectorAll(tag)]);
    }
    setAttribute() {}
    showModal() {}
    focus() {}
  }
  const body = new Element("body");
  const window = new EventTarget();
  window.top = window.self = window;
  const document = Object.assign(new EventTarget(), { body, querySelector: () => null, createElement: tag => new Element(tag) });
  let poll, readOnly = true, busy = false;
  const calls = [];
  t.mock.method(globalThis, "setTimeout", (fn, ms) => { if (ms === 2000) poll = fn; });
  t.mock.method(globalThis, "fetch", async url => {
    calls.push(url);
    if (url === "/api/sms/status") return { ok: true, json: () => ({ readOnly, forward: {} }) };
    assert.equal(url, "/api/sms/inbox");
    return busy ? { ok: false, status: 423 } : { ok: true, json: () => ({ pdus: [text("AC00")] }) };
  });
  Object.assign(globalThis, { window, document, getUIText: key => key });
  t.after(() => {
    delete globalThis.window;
    delete globalThis.document;
    delete globalThis.getUIText;
  });
  openInbox();
  await new Promise(resolve => setImmediate(resolve));
  const [nav] = body.querySelectorAll("nav");
  const [refresh, compose, relay, sim] = nav.children;
  const [reply] = body.querySelectorAll("article")[0].querySelectorAll("button");
  const [form] = body.querySelectorAll("form");
  const [draft] = body.querySelectorAll("textarea");
  const checkReadOnly = () => {
    assert.ok(!nav.hidden && !refresh.hidden && form.hidden);
    assert.ok([compose, relay, sim, reply].every(button => button.hidden));
    assert.equal(body.querySelectorAll("article")[0].querySelectorAll("p")[0].textContent, "가");
  };
  checkReadOnly();
  busy = true;
  await refresh.onclick();
  checkReadOnly();
  readOnly = false;
  await poll();
  assert.ok([compose, relay, sim, reply].every(button => !button.hidden));
  reply.onclick();
  assert.equal(form.hidden, false);
  draft.value = "답장";
  readOnly = true;
  await poll();
  checkReadOnly();
  assert.equal(draft.value, "");
  compose.onclick();
  await sim.onclick();
  assert.ok(form.hidden);
  assert.ok(calls.every(url => ["/api/sms/status", "/api/sms/inbox"].includes(url)));
});
