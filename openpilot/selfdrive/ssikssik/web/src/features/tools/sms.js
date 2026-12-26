import { decodeInbox } from "./sms_pdu.js";

function el(tag, text, className) {
  const node = document.createElement(tag);
  if (text) node.textContent = text;
  if (className) node.className = className;
  return node;
}

// Decimal network units. Only device counters are used, never message contents.
export function formatLteBytes(bytes) {
  if (!Number.isSafeInteger(bytes) || bytes < 0) return "—";
  const units = ["B", "KB", "MB", "GB", "TB", "PB"];
  let i = 0;
  while (bytes >= 999.995 && i < units.length - 1) {
    bytes /= 1000;
    i++;
  }
  return bytes.toLocaleString(undefined, { maximumFractionDigits: 2 }) + " " + units[i];
}

export function openInbox() {
  if (document.querySelector(".sms-inbox")) return;
  if (window.top !== window.self) {
    window.alert(getUIText("sms_denied", "Open directly in the device web settings."));
    return;
  }
  const t = key => getUIText("sms_" + key, key);
  const dialog = el("dialog", "", "sms-inbox");
  const title = el("h2", t("title"));
  title.id = "smsTitle";
  dialog.setAttribute("aria-labelledby", title.id);
  const header = el("header");
  const close = el("button", getUIText("tools_preview_close", "Close"), "btn");
  header.append(title, close);
  const usage = el("aside", "", "sms-usage");
  const total = el("strong"), breakdown = el("div"), period = el("small");
  usage.append(el("span", t("usage")), total, breakdown, period);
  usage.hidden = true;
  function showUsage(data) {
    if (!data || !Number.isSafeInteger(data.rxBytes) || data.rxBytes < 0 ||
        !Number.isSafeInteger(data.txBytes) || data.txBytes < 0 || !/^\d{4}-\d{2}-\d{2}$/.test(data.since)) {
      total.textContent = "—";
      breakdown.textContent = "";
      period.textContent = t("usage_wait");
      return;
    }
    total.textContent = formatLteBytes(data.rxBytes + data.txBytes);
    breakdown.textContent = t("usage_parts").replace("{rx}", formatLteBytes(data.rxBytes)).replace("{tx}", formatLteBytes(data.txBytes));
    const [, month, day] = data.since.split("-");
    const since = t("usage_since").replace("{month}", Number(month)).replace("{day}", Number(day)).replace("{date}", data.since);
    period.textContent = since + (data.saveFailed ? " · " + t("usage_unsaved") : data.active ? "" : " · " + t("usage_offline"));
  }
  const nav = el("nav");
  const inbox = el("button", t("refresh"), "btn");
  const compose = el("button", t("compose"), "btn");
  const relay = el("button", "", "btn sms-relay");
  const sim = el("button", t("sim_show"), "btn sms-sim");
  sim.type = "button";
  sim.setAttribute("aria-live", "polite");
  compose.hidden = relay.hidden = sim.hidden = true;
  nav.append(inbox, compose, relay, sim);
  const readOnlyNote = el("small", t("read_only"));
  readOnlyNote.hidden = true;
  const status = el("p");
  status.setAttribute("role", "status");
  const list = el("section");
  const form = el("form");
  const number = el("input"), body = el("textarea"), counter = el("small");
  number.type = "tel";
  number.autocomplete = "off";
  number.maxLength = 24;
  number.placeholder = "010-0000-0000";
  body.rows = 4;
  body.maxLength = 70;
  body.autocomplete = "off";
  body.spellcheck = false;
  for (const [field, key] of [[number, "number"], [body, "body"]]) {
    const label = el("label", t(key));
    field.required = true;
    label.append(field);
    form.append(label);
  }
  const submit = el("button", t("send"), "btn");
  submit.type = "submit";
  const cancel = el("button", t("cancel"), "btn");
  cancel.type = "button";
  form.append(counter, el("small", t("cost")), cancel, submit);
  form.hidden = true;
  dialog.append(header, usage, nav, readOnlyNote, status, list, form, el("small", t("notice")));
  const controller = new AbortController();
  const { signal } = controller;
  let timer, expiry, hideNumber, fetching = false, sending = false;
  let canWrite = false, retryInbox = false, pendingStatus, closeRule;
  function dismiss() {
    if (signal.aborted) return;
    controller.abort();
    closeRule?.();
    clearSim();
    clearTimeout(timer);
    clearTimeout(expiry);
    number.value = body.value = "";
    list.replaceChildren();
    dialog.close();
    dialog.remove();
  }
  close.onclick = dismiss;
  dialog.oncancel = e => { e.preventDefault(); dismiss(); };
  dialog.onclose = dismiss;
  window.addEventListener("pagehide", dismiss, { signal });
  window.addEventListener("popstate", dismiss, { signal });
  document.addEventListener("visibilitychange", () => { if (document.hidden) dismiss(); }, { signal });

  async function request(action, data = {}) {
    const cancel = new AbortController();
    const abort = () => cancel.abort();
    signal.addEventListener("abort", abort, { once: true });
    const timeout = setTimeout(abort, { number: 5000, status: 4000, inbox: 40000, forward: 50000, send: 132000 }[action]);
    try {
      const res = await fetch("/api/sms/" + action, {
        method: "POST", cache: "no-store", mode: "same-origin", redirect: "error",
        headers: { "X-Ssikssik-SMS": "1", "Content-Type": "application/json" },
        body: JSON.stringify(data), signal: cancel.signal,
      });
      if (!res.ok) throw new Error(({ 400: "invalid", 403: "denied", 409: "park", 423: "busy",
        429: "duplicate", 502: "rejected", 503: "failed" })[res.status] || "unknown");
      return await res.json();
    } finally {
      clearTimeout(timeout);
      signal.removeEventListener("abort", abort);
    }
  }
  function setAccess(result) {
    const writable = result?.readOnly === false;
    showUsage(result?.lteUsage);
    readOnlyNote.hidden = result?.readOnly !== true;
    if (canWrite !== writable) {
      canWrite = writable;
      if (!canWrite) {
        clearSim();
        closeRule?.();
        if (!form.hidden) returnToList();
        if (status.textContent === relay.textContent) status.textContent = "";
        showRule({});
      }
      compose.hidden = relay.hidden = sim.hidden = !canWrite;
      for (const reply of list.querySelectorAll("button")) reply.hidden = !canWrite;
    }
    usage.hidden = !result || !form.hidden || !!closeRule;
    if (canWrite && !sending) showRule(result.forward);
  }
  async function syncAccess() {
    // A refresh and the periodic check must not apply out-of-order status replies.
    pendingStatus ??= request("status").finally(() => { pendingStatus = undefined; });
    const result = await pendingStatus;
    if (!signal.aborted) setAccess(result);
  }
  function failure(error, sent = false) {
    if (error.message === "park") {
      setAccess(null);
      list.replaceChildren();
      retryInbox = true;
    }
    const known = ["invalid", "denied", "park", "busy", "duplicate", "rejected", "failed"];
    status.textContent = t(known.includes(error.message) ? error.message : sent ? "unknown" : "failed");
  }
  async function monitor() {
    try {
      if (retryInbox && !fetching && !sending) await load();
      else await syncAccess();
    } catch (error) {
      if (signal.aborted) return;
      if (error.message === "park") failure(error);
      else return dismiss();
    }
    if (!signal.aborted) timer = setTimeout(monitor, 2000);
  }
  function resetExpiry() {
    clearTimeout(expiry);
    expiry = setTimeout(dismiss, 120000);
  }
  function clearSim() {
    clearTimeout(hideNumber);
    hideNumber = undefined;
    sim.textContent = t("sim_show");
  }
  sim.onclick = async () => {
    if (hideNumber !== undefined) return clearSim();
    if (!canWrite || fetching || sending || signal.aborted) return;
    fetching = inbox.disabled = compose.disabled = relay.disabled = sim.disabled = true;
    sim.textContent = t("loading");
    resetExpiry();
    try {
      const result = await request("number");
      if (signal.aborted || !canWrite || nav.hidden) return;
      const local = result.number.replace(/^\+8210([0-9]{8})$/, "010$1");
      const display = local.replace(/^(010)([0-9]{4})([0-9]{4})$/, "$1-$2-$3");
      sim.textContent = display ? t("sim_label") + " · " + display : t("sim_missing");
      hideNumber = setTimeout(clearSim, 15000);
    } catch (error) {
      clearSim();
      if (!signal.aborted) failure(error);
    } finally {
      fetching = inbox.disabled = compose.disabled = relay.disabled = sim.disabled = false;
    }
  };
  let rule = {};
  function showRule(value) {
    rule = value || {};
    const label = rule.ending ? rule.sender + " → 010‑****‑" + rule.ending : t(rule.result === "error" ? "relay_error" : "relay_off");
    relay.textContent = t("relay") + " · " + label;
  }
  showRule({});
  function editRule() {
    if (!canWrite || fetching || sending || closeRule) return;
    const settings = el("form");
    const info = el("small", relay.textContent);
    info.setAttribute("role", "status");
    settings.append(info);
    if (rule.ending) settings.append(el("small", t("relay_" + rule.result)));
    const field = (label, value, hint) => {
      const input = el("input");
      input.type = "tel";
      input.autocomplete = "off";
      input.maxLength = 20;
      input.placeholder = hint;
      input.value = value;
      input.required = true;
      const row = el("label", t(label));
      row.append(input);
      settings.append(row);
      return input;
    };
    const from = field("relay_from", rule.sender || "114", "114");
    const to = field("relay_to", "", "010-0000-0000");
    const back = el("button", t("cancel"), "btn");
    back.type = "button";
    const enable = el("button", t("relay_save"), "btn");
    enable.type = "submit";
    const disable = el("button", t("relay_stop"), "btn");
    disable.type = "button";
    disable.hidden = !rule.result;
    settings.append(el("small", t("relay_help")), back, enable, disable);
    function leave() {
      to.value = from.value = "";
      settings.remove();
      closeRule = undefined;
      usage.hidden = inbox.hidden = compose.hidden = relay.hidden = sim.hidden = list.hidden = false;
      status.textContent = "";
    }
    closeRule = leave;
    async function apply(stop) {
      if (!canWrite || sending || signal.aborted || !settings.isConnected) return;
      const number = stop ? "" : to.value.replace(/[\s()-]/g, "");
      const sender = stop ? "" : from.value.replace(/[\s()-]/g, "");
      if (!stop && (!/^010[0-9]{8}$/.test(number) || !/^(?!01)[0-9]{3,12}$/.test(sender))) {
        info.textContent = t("relay_invalid");
        return;
      }
      if (!window.confirm(stop ? t("relay_stop_confirm") : [t("relay_confirm"), sender + " → " + number, t("relay_help")].join("\n\n"))) return;
      sending = enable.disabled = disable.disabled = back.disabled = from.disabled = to.disabled = true;
      info.textContent = t("loading");
      resetExpiry();
      try {
        const result = await request("forward", { number, sender });
        if (signal.aborted || !canWrite || !settings.isConnected) return;
        showRule(result.forward);
        leave();
        status.textContent = relay.textContent;
      } catch (error) {
        if (signal.aborted || !settings.isConnected) return;
        failure(error);
        if (settings.isConnected) {
          info.textContent = status.textContent;
          status.textContent = "";
        }
      } finally {
        sending = enable.disabled = disable.disabled = back.disabled = from.disabled = to.disabled = false;
      }
    }
    settings.onsubmit = e => { e.preventDefault(); apply(false); };
    disable.onclick = () => apply(true);
    back.onclick = leave;
    settings.oninput = resetExpiry;
    usage.hidden = inbox.hidden = compose.hidden = relay.hidden = sim.hidden = list.hidden = true;
    status.textContent = "";
    clearSim();
    nav.append(settings);
    dialog.scrollTop = 0;
    resetExpiry();
  }
  relay.onclick = editRule;
  function edit(recipient = "") {
    if (!canWrite || sending || fetching) return;
    clearSim();
    form.hidden = false;
    dialog.scrollTop = 0;
    usage.hidden = list.hidden = nav.hidden = true;
    number.value = recipient;
    body.value = "";
    counter.textContent = "0 / 70";
    status.textContent = "";
    resetExpiry();
    (recipient ? body : number).focus();
  }
  function returnToList() {
    number.value = body.value = "";
    form.hidden = true;
    usage.hidden = nav.hidden = list.hidden = false;
    status.textContent = "";
  }
  async function load() {
    if (fetching || sending) return;
    retryInbox = false;
    clearSim();
    fetching = inbox.disabled = compose.disabled = relay.disabled = sim.disabled = true;
    status.textContent = t("loading");
    try {
      await syncAccess();
      if (signal.aborted || retryInbox) return;
      const { pdus } = await request("inbox");
      if (signal.aborted || retryInbox) return;
      const { messages, skipped } = decodeInbox(pdus);
      list.replaceChildren();
      const date = new Intl.DateTimeFormat(undefined, { dateStyle: "medium", timeStyle: "short" });
      for (const m of messages) {
        const row = el("article");
        row.append(el("bdi", m.sender), el("time", date.format(m.time)), el("p", m.body));
        if (m.incomplete) row.append(el("small", t("partial")));
        if (/^\+?[0-9]{3,15}$/.test(m.sender)) {
          const reply = el("button", t("reply"));
          reply.hidden = !canWrite;
          reply.onclick = () => edit(m.sender);
          row.append(reply);
        }
        list.append(row);
      }
      status.textContent = (messages.length ? t("count").replace("{n}", messages.length) : t("empty"))
        + (skipped ? " · " + t("skipped").replace("{n}", skipped) : "");
      resetExpiry();
    } catch (error) {
      // A saved forwarding rule can briefly own the modem during refresh.
      if (error.message !== "busy") list.replaceChildren();
      if (!signal.aborted) failure(error);
    } finally {
      fetching = inbox.disabled = compose.disabled = relay.disabled = sim.disabled = false;
    }
  }
  inbox.onclick = load;
  compose.onclick = () => edit();
  cancel.onclick = returnToList;
  form.oninput = () => { counter.textContent = body.value.length + " / 70"; resetExpiry(); };
  form.onsubmit = async event => {
    event.preventDefault();
    if (!canWrite || sending || signal.aborted) return;
    const destination = number.value.replace(/[\s()-]/g, "");
    const text = body.value;
    if (!/^\+?[0-9]{3,15}$/.test(destination) || !text.trim() || text.length > 70) {
      status.textContent = t("invalid");
      return;
    }
    if (!window.confirm([t("confirm"), destination, "", text, "", t("cost")].join("\n"))) return;
    sending = submit.disabled = cancel.disabled = number.disabled = body.disabled = true;
    clearTimeout(expiry);
    status.textContent = t("sending");
    try {
      await request("send", { number: destination, text });
      if (signal.aborted || retryInbox) return;
      returnToList();
      status.textContent = t("sent");
    } catch (error) {
      if (!signal.aborted) failure(error, true);
    } finally {
      sending = submit.disabled = cancel.disabled = number.disabled = body.disabled = false;
      if (!signal.aborted) resetExpiry();
    }
  };
  document.body.append(dialog);
  dialog.showModal();
  timer = setTimeout(monitor, 2000);
  resetExpiry();
  load();
}
