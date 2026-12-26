import assert from "node:assert/strict";
import test from "node:test";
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
