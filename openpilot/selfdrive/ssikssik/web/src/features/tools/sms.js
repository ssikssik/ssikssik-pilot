import { decodeInbox } from "./sms_pdu.js";

function el(tag, text, className) {
  const node = document.createElement(tag);
  if (text) node.textContent = text;
  if (className) node.className = className;
  return node;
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
  const nav = el("nav");
  const inbox = el("button", t("refresh"), "btn");
  const compose = el("button", t("compose"), "btn");
  const relay = el("button", "", "btn sms-relay");
  const sim = el("button", t("sim_show"), "btn sms-sim");
  sim.type = "button";
  sim.setAttribute("aria-live", "polite");
  nav.append(inbox, compose, relay, sim);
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
  dialog.append(header, nav, status, list, form, el("small", t("notice")));
  const controller = new AbortController();
  const { signal } = controller;
  let timer, expiry, hideNumber, fetching = false, sending = false;
  function dismiss() {
    if (signal.aborted) return;
    controller.abort();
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
  function failure(error, sent = false) {
    if (error.message === "park") {
      list.replaceChildren();
      clearSim();
      nav.hidden = form.hidden = true;
      nav.querySelector("form")?.remove();
      showRule({});
      number.value = body.value = "";
    }
    const known = ["invalid", "denied", "park", "busy", "duplicate", "rejected", "failed"];
    status.textContent = t(known.includes(error.message) ? error.message : sent ? "unknown" : "failed");
  }
  async function monitor() {
    try {
      const result = await request("status");
      if (!signal.aborted && !sending) showRule(result.forward);
      if (!signal.aborted) timer = setTimeout(monitor, 2000);
    } catch (error) {
      if (signal.aborted) return;
      if (error.message === "park") {
        failure(error);
        clearTimeout(expiry);
        expiry = setTimeout(dismiss, 5000);
      } else dismiss();
    }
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
    if (fetching || sending || signal.aborted) return;
    fetching = inbox.disabled = compose.disabled = relay.disabled = sim.disabled = true;
    sim.textContent = t("loading");
    resetExpiry();
    try {
      const result = await request("number");
      if (signal.aborted || nav.hidden) return;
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
    if (fetching || sending || nav.querySelector("form")) return;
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
      inbox.hidden = compose.hidden = relay.hidden = sim.hidden = list.hidden = false;
      status.textContent = "";
    }
    async function apply(stop) {
      if (sending || signal.aborted || nav.hidden) return;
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
        if (signal.aborted || nav.hidden) return;
        showRule(result.forward);
        leave();
        status.textContent = relay.textContent;
      } catch (error) {
        if (signal.aborted) return;
        failure(error);
        info.textContent = status.textContent;
        if (!nav.hidden) status.textContent = "";
      } finally {
        sending = enable.disabled = disable.disabled = back.disabled = from.disabled = to.disabled = false;
      }
    }
    settings.onsubmit = e => { e.preventDefault(); apply(false); };
    disable.onclick = () => apply(true);
    back.onclick = leave;
    settings.oninput = resetExpiry;
    inbox.hidden = compose.hidden = relay.hidden = sim.hidden = list.hidden = true;
    status.textContent = "";
    clearSim();
    nav.append(settings);
    dialog.scrollTop = 0;
    resetExpiry();
  }
  relay.onclick = editRule;
  function edit(recipient = "") {
    if (sending || fetching) return;
    clearSim();
    form.hidden = false;
    dialog.scrollTop = 0;
    list.hidden = nav.hidden = true;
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
    nav.hidden = list.hidden = false;
    status.textContent = "";
  }
  async function load() {
    if (fetching || sending) return;
    clearSim();
    fetching = inbox.disabled = compose.disabled = relay.disabled = sim.disabled = true;
    list.replaceChildren();
    status.textContent = t("loading");
    try {
      const result = await request("status");
      if (signal.aborted || nav.hidden) return;
      showRule(result.forward);
      const { pdus } = await request("inbox");
      if (signal.aborted || (form.hidden && nav.hidden)) return;
      const { messages, skipped } = decodeInbox(pdus);
      const date = new Intl.DateTimeFormat(undefined, { dateStyle: "medium", timeStyle: "short" });
      for (const m of messages) {
        const row = el("article");
        row.append(el("bdi", m.sender), el("time", date.format(m.time)), el("p", m.body));
        if (m.incomplete) row.append(el("small", t("partial")));
        if (/^\+?[0-9]{3,15}$/.test(m.sender)) {
          const reply = el("button", t("reply"));
          reply.onclick = () => edit(m.sender);
          row.append(reply);
        }
        list.append(row);
      }
      status.textContent = (messages.length ? t("count").replace("{n}", messages.length) : t("empty"))
        + (skipped ? " · " + t("skipped").replace("{n}", skipped) : "");
      resetExpiry();
    } catch (error) {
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
    if (sending || signal.aborted) return;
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
      if (signal.aborted || (form.hidden && nav.hidden)) return;
      returnToList();
      status.textContent = t("sent");
    } catch (error) {
      if (!signal.aborted) failure(error, true);
    } finally {
      sending = submit.disabled = cancel.disabled = number.disabled = body.disabled = false;
      if (!signal.aborted && !(form.hidden && nav.hidden)) resetExpiry();
    }
  };
  document.body.append(dialog);
  dialog.showModal();
  timer = setTimeout(monitor, 2000);
  resetExpiry();
  load();
}
