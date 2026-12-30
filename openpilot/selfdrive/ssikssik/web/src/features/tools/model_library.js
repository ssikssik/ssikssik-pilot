const V8_ID = "springbock-noo-v8";
"use strict";
const EN = {
  title: "Driving models", internal: "Internal model",
  pick: "Change", guide: "Model guide", egpu: "eGPU model", boot: "This boot",
  after_boot: "Next boot", help: "eGPU changes apply after a restart. Jetson model selection requires Jetlink USB.",
  internal_failed: "The selected internal model could not start. Using CD210 for this boot.",
  internal_saved: "Saved. Park, turn ignition off and reboot comma to apply the internal model.",
  internal_missing: "not in this version",
  internal_ready: "Saved. It changes shortly while stopped in Park, otherwise at the next ignition-on. No reboot needed. While Jetson or eGPU is driving, it waits for the next ignition-on.",
  internal_preparing: "Saved. comma compiles the model while the ignition is off, which can take a while. It then applies without a reboot.",
  internal_waiting: "Waiting",
  internal_next: "Internal model", internal_help: "Internal model changes need no reboot. A prepared model changes while stopped in Park, or at the next ignition-on. A new model may be compiled first while the ignition is off. External Jetson/eGPU selection is independent.",
  change: "Change model", close: "Close", pending_apply: "Apply after restart",
  current: "This boot", next: "eGPU models · next boot", saved: "Saved. Reboot comma and Jetson to apply.",
  host_running: "Jetlink host running", app_pick: "Sent to Jetlink host",
  noo: "NOO supported", no_noo: "NOO not supported", shared: "N16 models, LS2 Nav and the internal K-model Nav accept navigation inputs. LS2 Nav requires a Jetson server with N16 support. NOO v8 needs a signed JetLink V2 host. V3 keeps the Orin selection. eGPU runs standard Springbok.",
  px_changes: "Training changes",
  px_summary: "Trained on 143 drives through 2026-12-28 plus two rounds of simulator practice (1,287 drives at 598 places and 657 drives at 587 places), then continued for 500 more steps (1,904 total) on the same practice. JetLink V3 reads a wider view of the road without using driver camera images. ssikssik runs Parallax without a map. NOO v8 keeps its separate route input. Steering and speed predictions may change. Signed JetLink V2 packages keep V4.2.14.",
  px_watch: "Watch for · The model may start early at red lights and may not change lanes with the blinker on. Exits and U-turns still fail. It can still run wide in fast bends, may turn by itself, may drift on highways and does not reliably stop for pedestrians.",
  v8_warning: "⚠ Caution", v8_confirm: "Experimental Jetson choice for signed JetLink V2 hosts. For V3, choose Springbok in Jetson models and enable the V3 option under ssikssik Cruise. eGPU runs standard Springbok. Steering and speed changes are unverified on the road. Change only while parked.",
  orin_v8_active: "NOO v8 running",
  orin_v8_requested: "NOO v8 requested",
  orin_v8_off: "NOO v8 off",
  caution: "Precautions",
  orin_v8_help: "Experimental.\n1. Choose Springbok and enable Springbok NOO v8 under Cruise & Gap → ssikssik Cruise.\n2. Park, turn the ignition off and keep both devices powered, online and connected by USB.\n3. Check the current step and percentage on this card.\nIf it fails, ordinary V3 is restored.\nA server update alone also works in Park with the ignition on.",
  orin_label: "Jetson models", orin_default: "Existing connection",
  orin_usb_off: "Stop in Park or turn off the ignition, then enable Jetlink USB in Setting → Device → Jetson.",
  orin_locked: "Stop in Park or turn off the ignition to select a Jetson model.",
  orin_schedule_help: "Your choice is saved for the next drive. Select the current model to cancel.",
  orin_next: "Next drive", orin_queued: "Model saved for the next drive.",
  orin_saved: "Jetson model selection saved.",
  orin_trial: "trial", orin_pending: "waiting for reconnect",

};
const ORIN_CHOICES = [
  ["default", null],
  ["n16", "N16 Nav", "01effc679eb46d6036ce0302673a87fe2dcfcc95a679daeeb929679e53c3647a"],
  ["n16-kr-v8", "N16 KR v8", "82c9330e32bee3909aff9bd34461c51c2b2b4f5434ec06721b2b3b6332a4392e"],
];
const CINQUE_V2 = "09d080f36965bb2a0790500452bd328aa03c484d0222aa79d1ad9f021a522aec";
function t(key) { return typeof getUIText === "function" ? getUIText(`model_library_${key}`, EN[key]) : EN[key]; }
// "": nothing pending. Older servers only report reboot_required.
function internalChange(internal) {
  return internal?.change ?? (internal?.reboot_required ? "reboot" : "");
}
const INTERNAL_CHANGE = { ready: "internal_ready", preparing: "internal_preparing", reboot: "internal_saved" };
function text(tag, value) { const e = document.createElement(tag); e.textContent = value; return e; }
function part(tag, className, value = "") {
  const el = text(tag, value);
  el.className = className;
  return el;
}

// Keep the native picker for long lists and keyboard navigation. The visible
// name is the saved selection, independent of which model is running.
function modelCard(title, select, name, { badge = "", pending = false } = {}) {
  const card = part("section", "model-choice");
  const label = part("label", "model-choice__row");
  const info = part("span", "model-choice__info");
  const heading = part("span", "model-choice__title", title);
  heading.append(part("span", "model-choice__count", String(select.children.length)));
  if (pending) heading.append(part("span", "model-choice__pending", pending === true ? t("after_boot") : pending));
  const line = part("span", "model-choice__line");
  line.append(text("strong", name));
  if (badge) line.append(part("span", "model-choice__badge", badge));
  info.append(heading, line);
  const change = part("span", "model-choice__change", t("pick"));
  change.append(select);
  label.append(info, change);
  card.append(label);
  return card;
}

function note(card, message, tone = "") {
  const el = part("p", "model-choice__note", message);
  if (tone) el.dataset.tone = tone;
  card.append(el);
}

export function hostModelName(library, host) {
  const sha = String(host?.sha256 || "").toLowerCase();
  if (!/^[0-9a-f]{64}$/.test(sha)) return "";
  return (library?.orin_models || ORIN_CHOICES).find(([, , hash]) => hash === sha)?.[1]
    || library?.models?.find(model => model.jetson_sha256 === sha)?.name
    || (sha === CINQUE_V2 ? "Cinque v2" : sha.slice(0, 12));
}
// Both choices can use the same camera graph. Its SHA cannot confirm v8 is running.
const SPRINGBOK = new Set([
  "833d8f965c5db6dcfdf4ef6a5ac29e1470283b3e10bb6c0fd9094c3cca5b6432",
  "74830595ed4276e9b897b3a38bb214f93fa58e684e1d1ccd3ee47241813e8be9",
]);
function v8Choice(library, sha) {
  return typeof library.orin_noo_v8 === "boolean" && SPRINGBOK.has(sha);
}
function jetsonBadge(library, sha, listed = true) {
  if (!sha) return "";
  if (listed && Array.isArray(library.orin_noo)) {
    return t(library.orin_noo.includes(sha) ? "noo" : "no_noo");
  }
  // Legacy servers only identify the original Jetson choices and shared engines.
  if (ORIN_CHOICES.some(([, , hash]) => hash === sha)) return t("noo");
  const known = library.models.find(model => model.jetson_sha256 === sha);
  return known ? t(known.noo ? "noo" : "no_noo") : "";
}

function hostModel(library, host) {
  const name = hostModelName(library, host);
  if (!name) return "";
  const sha = host.sha256.toLowerCase();
  const listed = library.orin_models?.some(([, , hash]) => hash === sha) ?? false;
  if (v8Choice(library, sha)) return name;
  const badge = jetsonBadge(library, sha, listed);
  return badge ? `${name} · ${badge}` : name;
}
export function renderLibrary(library, force = false, host = null) {
  if (!library?.models) return;
  const root = document.getElementById("externalModelLibrary");
  if (!root) return;
  root.hidden = false;
  const dialog = document.getElementById("modelLibraryDialog");
  const editor = document.getElementById("modelLibraryEditor");
  // Keep the submitted choice stable until its response arrives.
  if (editor.dataset.busy) return;
  const effective = library.models.find(m => m.id === library.effective);
  const selected = library.models.find(m => m.id === library.selected);
  const effectiveName = effective?.name || library.effective_name || library.effective;
  if (!root.querySelector("button")) {
    const summary = text("div", "");
    summary.className = "model-library__summary";
    summary.append(text("strong", ""), text("p", ""));
    const button = text("button", "");
    button.id = "btnChangeModel";
    button.type = "button";
    button.className = "btn";
    button.setAttribute("aria-haspopup", "dialog");
    button.setAttribute("aria-controls", "modelLibraryDialog");
    button.addEventListener("click", () => dialog.showModal());
    root.append(summary, button);
    document.getElementById("btnCloseModelLibrary").addEventListener("click", () => dialog.close());
  }
  const choices = library.orin_models || ORIN_CHOICES;
  const orinChoice = choices.find(([id]) => id === library.orin_model);
  const chosen = selected?.id === V8_ID ? `${t("v8_warning")} · ${selected.name}` : selected?.name || library.selected;
  root.querySelector("strong").textContent = library.orin_enabled && orinChoice?.[1]
    ? `Jetson · ${orinChoice[1]}` : chosen;
  const card = document.getElementById("egpuModelCard");
  const internalName = library.internal || "Cheddar";
  const hostReady = host?.state === "ready" && host.severity !== "error" && !String(host.reason || "").includes("[adb-handoff:");
  // The option and the model SHA cannot tell. Only the live session says v8 is on.
  const v8Running = sha => hostReady && host.noo_v8 === true && String(host.sha256 || "").toLowerCase() === sha;
  const runningHost = hostReady ? hostModel(library, host) : "";
  const hostText = runningHost ? `${t("host_running")}: ${runningHost}` : "";
  const state = card && !card.hidden ? document.getElementById("egpuModelState").textContent : `${t("internal")}: ${internalName}`;
  const amount = card && !card.hidden ? document.getElementById("egpuModelAmount").textContent : "";
  root.querySelector("p").textContent = library.reboot_required
    ? `${t("pending_apply")} · ${t("current")} ${effectiveName} · ${[state, hostText].filter(Boolean).join(" · ")}`
    : [state, amount, hostText].filter(Boolean).join(" · ");
  root.dataset.state = card?.dataset.state || "";
  root.querySelector("button").textContent = t("change");
  document.getElementById("modelLibraryTitle").textContent = t("title");
  document.getElementById("btnCloseModelLibrary").setAttribute("aria-label", t("close"));
  const signature = JSON.stringify([library.models, library.selected, library.effective,
    library.effective_name, library.effective_noo, library.reboot_required, internalName, library.internal_selection, library.internal_noo, library.internal_failed,
    library.orin_models, library.orin_noo, library.orin_noo_v8, library.orin_model, library.orin_next_model, library.orin_can_schedule, library.orin_enabled, library.orin_editable, library.orin_progress, host?.sha256, host?.noo_v8, hostReady, host?.severity, t("title")]);
  if (!force && editor.dataset.signature === signature) return;
  editor.dataset.signature = signature;
  // Polls rebuild the editor. Keep whatever the user has expanded.
  const opened = new Set(Array.from(editor.querySelectorAll("details")).filter(el => el.open).map(el => el.className));
  editor.replaceChildren();

  async function save(kind, model) {
    if (editor.dataset.busy) return;
    editor.dataset.busy = "1";
    for (const input of editor.querySelectorAll("select")) input.disabled = true;
    let nextLibrary = library;
    try {
      const response = await postJson("/api/egpu/model/library", { action: kind, model });
      nextLibrary = response.library;
      const message = { select: "saved", select_internal: INTERNAL_CHANGE[internalChange(nextLibrary.internal_selection)], orin: nextLibrary.orin_next_model && !nextLibrary.orin_editable ? "orin_queued" : "orin_saved" }[kind];
      if (message && typeof showAppToast === "function") showAppToast(t(message));
    } catch (error) {
      if (typeof showAppToast === "function") showAppToast(error?.message || String(error), { tone: "error" });
    } finally {
      delete editor.dataset.busy;
      renderLibrary(nextLibrary, true, host);
      globalThis.SsikssikEgpuModel?.refresh();
    }
  }

  let jetsonCard;
  let showV8Guide = typeof library.orin_noo_v8 === "boolean";
  if (orinChoice) {
    const title = `${t("orin_label")} (${choices.length})`;
    const nextChoice = choices.find(([id]) => id === library.orin_next_model);
    const displayChoice = nextChoice || orinChoice;
    let choiceName, choiceBadge;
    const orin = document.createElement("select");
    orin.setAttribute("aria-label", title);
    for (const [id, name, sha] of choices) {
      const label = id === "default" ? t("orin_default") : id === "n16-kr-v8" ? `${name} (${t("orin_trial")})` : name;
      const badge = v8Choice(library, sha)
        ? (id === displayChoice[0] && library.orin_enabled ? t(!library.orin_noo_v8 ? "orin_v8_off" : v8Running(sha) ? "orin_v8_active" : "orin_v8_requested") : "")
        : jetsonBadge(library, sha);
      const option = text("option", badge ? `${label} · ${badge}` : label);
      option.value = id;
      if (id === displayChoice[0]) {
        choiceName = label;
        choiceBadge = badge;
      }
      orin.append(option);
    }
    orin.value = displayChoice[0];
    if (library.orin_models) orin.disabled = !(library.orin_can_schedule ?? library.orin_editable) || !library.orin_enabled;
    orin.addEventListener("change", () => save("orin", orin.value));
    jetsonCard = modelCard(t("orin_label"), orin, choiceName, { badge: choiceBadge });
    if (v8Choice(library, displayChoice[2])) {
      const caution = part("details", "model-guide model-caution");
      caution.open = opened.has(caution.className);
      caution.append(text("summary", t("caution")), text("p", t("orin_v8_help")));
      jetsonCard.append(caution);
      showV8Guide = false;
    }
    if (orin.disabled) note(jetsonCard, t(library.orin_enabled ? "orin_locked" : "orin_usb_off"));
    else if (library.orin_can_schedule && !library.orin_editable) note(jetsonCard, t("orin_schedule_help"));
    if (library.orin_progress) note(jetsonCard, library.orin_progress, "pending");
    else if (nextChoice && !library.orin_editable) note(jetsonCard, `${t("orin_next")}: ${choiceName}`, "pending");
    const [, name, sha] = orinChoice;
    if (sha && library.orin_enabled) {
      const connected = hostReady && String(host.sha256 || "").toLowerCase() === sha;
      if (nextChoice) note(jetsonCard, `${t("app_pick")}: ${name}`);
      if (!connected) note(jetsonCard, t("orin_pending"), "pending");
    }
  }
  jetsonCard ??= part("section", "model-choice");
  if (hostText) note(jetsonCard, hostText, host.severity === "ok" ? "ready" : "");
  if (jetsonCard.children.length) editor.append(jetsonCard);
  const egpuTitle = `${t("next")} (${library.models.length})`;
  const select = document.createElement("select");
  select.setAttribute("aria-label", egpuTitle);
  for (const model of library.models) {
    const option = text("option", `${model.name} · ${t(model.noo ? "noo" : "no_noo")}`);
    if (model.id === V8_ID) option.textContent = `${t("v8_warning")} · ${model.name} · ${t("no_noo")}`;
    option.value = model.id;
    select.append(option);
  }
  select.value = library.selected;
  select.addEventListener("change", () => {
    if (select.value === V8_ID && library.selected !== V8_ID && !window.confirm(`${t("v8_warning")}\n${t("v8_confirm")}`)) {
      select.value = library.selected;
      return;
    }
    return save("select", select.value);
  });
  const egpuPending = library.selected !== library.effective;
  const egpuCard = modelCard(t("egpu"), select, chosen, {
    badge: selected ? t(selected.id !== V8_ID && selected.noo ? "noo" : "no_noo") : "",
    pending: egpuPending,
  });
  if (egpuPending) {
    const support = t(library.effective !== V8_ID && (effective?.noo ?? library.effective_noo) ? "noo" : "no_noo");
    note(egpuCard, `${t("boot")}: ${effectiveName} · ${support}`);
    note(egpuCard, t("saved"), "pending");
  }
  if (library.selected === V8_ID || library.effective === V8_ID) note(egpuCard, t("v8_confirm"));
  editor.append(egpuCard);

  const internal = library.internal_selection;
  if (internal?.models) {
    const internalSelect = document.createElement("select");
    internalSelect.setAttribute("aria-label", t("internal_next"));
    for (const model of internal.models) {
      const missing = model.available === false;
      const label = library.internal_noo?.includes(model.id) ? `${model.name} · ${t("noo")}` : model.name;
      const option = text("option", missing ? `${model.name} (${t("internal_missing")})` : label);
      option.value = model.id;
      option.disabled = missing && model.id !== internal.selected;
      internalSelect.append(option);
    }
    internalSelect.value = internal.selected;
    internalSelect.addEventListener("change", () => save("select_internal", internalSelect.value));
    const next = internal.models.find(m => m.id === internal.selected);
    const nextName = next ? (next.available === false ? `${next.name} (${t("internal_missing")})` : next.name) : internal.selected;
    const change = internalChange(internal);
    const internalCard = modelCard(t("internal"), internalSelect, nextName, {
      pending: change === "reboot" || (change && t("internal_waiting")),
    });
    if (library.internal_failed || internal.failed) note(internalCard, t("internal_failed"));
    if (change) {
      note(internalCard, `${t("boot")}: ${internalName}`);
      note(internalCard, t(INTERNAL_CHANGE[change]), "pending");
    }
    editor.append(internalCard);
  } else {
    note(egpuCard, `${t("internal")}: ${internalName}`);
  }

  const guide = part("details", "model-guide");
  guide.open = opened.has(guide.className);
  guide.append(text("summary", t("guide")), text("p", t("help")), text("p", t("shared")));
  if (showV8Guide) {
    guide.append(text("p", t("orin_v8_help")));
  }
  if (internal?.models) guide.append(text("p", t("internal_help")));
  editor.append(guide);
  const orinParallax = library.orin_enabled && [library.orin_model, library.orin_next_model].some(id =>
    choices.some(([key, name]) => key === id && /Springboc?k|Parallax/i.test(name)));
  if (orinParallax || [library.selected, library.effective].some(id => id === V8_ID || id === "springbock")) {
    const card = part("details", "model-parallax");
    card.open = opened.has(card.className);
    card.append(text("summary", "Jetson Parallax V4.4.6 · b339df9b9a14 · " + t("px_changes")),
      text("p", t("px_summary")));
    editor.append(card, text("p", t("px_watch")));
  }
}
