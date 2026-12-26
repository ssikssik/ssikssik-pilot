// Decode only SMS-DELIVER. Never treat sender text or message contents as markup.
const alphabet = "@£$¥èéùìòÇ\nØø\rÅåΔ_ΦΓΛΩΠΨΣΘΞ\u001bÆæßÉ !\"#¤%&'()*+,-./0123456789:;<=>?¡ABCDEFGHIJKLMNOPQRSTUVWXYZÄÖÑÜ§¿abcdefghijklmnopqrstuvwxyzäöñüà";
const extension = { 10: "\f", 20: "^", 40: "{", 41: "}", 47: "\\", 60: "[", 61: "~", 62: "]", 64: "|", 101: "€" };

function gsm(data, start, count) {
  let out = "", escape = false;
  for (let i = start; i < count; i++) {
    const offset = Math.floor(i * 7 / 8);
    const value = ((data[offset] | (data[offset + 1] << 8)) >> (i * 7 % 8)) & 127;
    if (!escape && value === 27) {
      escape = true;
      continue;
    }
    out += escape ? (extension[value] ?? "�") : alphabet[value];
    escape = false;
  }
  return out;
}

function check(ok) {
  if (!ok) throw new Error("Invalid SMS");
}

function swapped(byte) {
  check((byte & 15) <= 9 && byte >> 4 <= 9);
  return 10 * (byte & 15) + (byte >> 4);
}

function decode(hex) {
  check(typeof hex === "string" && /^(?:[0-9a-f]{2}){12,256}$/i.test(hex));
  const bytes = Uint8Array.from(hex.match(/../g), x => parseInt(x, 16));
  let pos = 1 + bytes[0]; // skip SMSC
  const first = bytes[pos++], digits = bytes[pos++], type = bytes[pos++];
  check((first & 3) === 0 && digits > 0 && digits <= 20);
  const addr = bytes.slice(pos, pos += Math.ceil(digits / 2));
  const ton = (type >> 4) & 7;
  const sender = ton === 5 ? gsm(addr, 0, Math.floor(digits * 4 / 7))
    : (ton === 1 ? "+" : "") + Array.from(addr, v => (v & 15).toString(16) + (v >> 4).toString(16)).join("").slice(0, digits);
  pos++; // protocol identifier
  const dcs = bytes[pos++];
  const [yy, month, day, hour, minute, second] = Array.from(bytes.slice(pos, pos + 6), swapped);
  pos += 6;
  const tz = bytes[pos++];
  const offset = swapped(tz & 0xf7) * (tz & 8 ? -15 : 15);
  check(month >= 1 && month <= 12 && day >= 1 && day <= 31 && hour < 24 && minute < 60 && second < 60);
  const time = Date.UTC(2000 + yy, month - 1, day, hour, minute - offset, second);
  const length = bytes[pos++];
  const data = bytes.slice(pos);
  const coding = dcs < 0x80 && !(dcs & 32) ? (dcs >> 2) & 3
    : (dcs >> 4) === 14 ? 2 : (dcs >> 4) === 15 && !(dcs & 4) ? 0 : -1;
  check(data.length === (coding === 0 ? Math.ceil(length * 7 / 8) : length) && data.length <= 140);
  const header = first & 64 ? data[0] + 1 : 0;
  check(header <= data.length);
  let segment = null;
  for (let i = 1; i < header;) {
    const tag = data[i++], size = data[i++];
    check(i + size <= header);
    if ((tag === 0 && size === 3) || (tag === 8 && size === 4)) {
      const ref = size === 3 ? data[i] : data[i] * 256 + data[i + 1];
      const total = data[i + size - 2], part = data[i + size - 1];
      check(part > 0 && part <= total);
      segment = { ref, total, part };
    }
    check(tag !== 4 && tag !== 5); // binary application ports, including WAP push
    i += size;
  }
  check(coding === 0 || coding === 2);
  const body = coding === 0 ? gsm(data, Math.ceil(header * 8 / 7), length)
    : new TextDecoder("utf-16be", { fatal: true }).decode(data.slice(header));
  return { sender, time, body, segment };
}

export function decodeInbox(pdus) {
  const messages = [], groups = new Map();
  let skipped = 0;
  for (const pdu of pdus) {
    let m;
    try { m = decode(pdu); } catch { skipped++; continue; }
    if (!m.segment) { messages.push(m); continue; }
    const { ref, total, part } = m.segment;
    const key = JSON.stringify([m.sender, ref, total]);
    let group = groups.get(key);
    if (!group || group.parts.has(part) || Math.abs(m.time - group.time) > 86400000) {
      group = { sender: m.sender, time: m.time, total, parts: new Map() };
      messages.push(group);
      groups.set(key, group);
    }
    group.time = Math.max(group.time, m.time);
    group.parts.set(part, m.body);
  }
  for (const group of messages) {
    if (!group.parts) continue;
    group.incomplete = group.parts.size !== group.total;
    group.body = Array.from({ length: group.total }, (_, i) => group.parts.get(i + 1) ?? "…").join("");
    delete group.parts;
  }
  return { messages: messages.reverse().sort((a, b) => b.time - a.time), skipped };
}
