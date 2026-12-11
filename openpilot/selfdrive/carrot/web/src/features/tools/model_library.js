"use strict";
const EN = {
  title: "Driving models", internal: "Internal model",
  internal_saved: "Saved. Park, turn ignition off and reboot comma to apply the internal model.",
  internal_next: "Internal model after restart", internal_help: "Internal model changes apply after reboot. Park, turn ignition off and reboot comma. First use compiles the selected model. External Jetson/eGPU selection is independent.",
  change: "Change model", close: "Close", pending_apply: "Apply after restart",
  current: "This boot", next: "eGPU models · next boot", saved: "Saved. Reboot comma and Jetson to apply.",
  host_running: "Jetlink host running", app_pick: "Sent to Jetlink host",
  noo: "NOO supported", no_noo: "NOO not supported", shared: "N16 supports navigation inputs. Flip Flop, Light speed and Light speed 2 do not.",
  orin_label: "Jetson models", orin_default: "Existing connection",
  orin_locked: "To change the Jetson model, turn off the ignition and enable Jetlink USB.",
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
function text(tag, value) { const e = document.createElement(tag); e.textContent = value; return e; }
export function hostModelName(library, host) {
  const sha = String(host?.sha256 || "").toLowerCase();
  if (!/^[0-9a-f]{64}$/.test(sha)) return "";
  return (library?.orin_models || ORIN_CHOICES).find(([, , hash]) => hash === sha)?.[1]
    || library?.models?.find(model => model.jetson_sha256 === sha)?.name
    || (sha === CINQUE_V2 ? "Cinque v2" : sha.slice(0, 12));
}
function hostModel(library, host) {
  const name = hostModelName(library, host);
  if (!name) return "";
  const sha = host.sha256.toLowerCase();
  const known = library?.models?.find(model => model.jetson_sha256 === sha);
  const noo = ORIN_CHOICES.some(([, , hash]) => hash === sha) || known?.noo;
  return noo || known ? `${name} · ${t(noo ? "noo" : "no_noo")}` : name;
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
  root.querySelector("strong").textContent = library.orin_enabled && orinChoice?.[1]
    ? `Jetson · ${orinChoice[1]}` : selected?.name || library.selected;
  const card = document.getElementById("egpuModelCard");
  const internalName = library.internal || "Cheddar";
  const runningHost = host?.state === "ready" && host.severity !== "error" ? hostModel(library, host) : "";
  const hostText = runningHost ? `${t("host_running")}: ${runningHost}` : "";
  const state = card && !card.hidden ? document.getElementById("egpuModelState").textContent : `${t("internal")}: ${internalName}`;
  const amount = card && !card.hidden ? document.getElementById("egpuModelAmount").textContent : "";
  root.querySelector("p").textContent = library.reboot_required
    ? `${t("pending_apply")} · ${t("current")} ${effectiveName} · ${[state, hostText].filter(Boolean).join(" · ")}`
    : [state, amount, hostText].filter(Boolean).join(" · ");
  root.dataset.state = card?.dataset.state || "";
  root.querySelector("button").textContent = t("change");
  document.getElementById("modelLibraryTitle").textContent = t("title");
  document.getElementById("btnCloseModelLibrary").textContent = t("close");
  const signature = JSON.stringify([library.models, library.selected, library.effective,
    library.effective_name, library.effective_noo, library.reboot_required, library.internal_selection,
    library.orin_models, library.orin_model, library.orin_next_model, library.orin_can_schedule, library.orin_enabled, library.orin_editable, host?.sha256, host?.state, host?.severity, t("title")]);
  if (!force && editor.dataset.signature === signature) return;
  editor.dataset.signature = signature;
  editor.replaceChildren();

  async function save(kind, model) {
    if (editor.dataset.busy) return;
    editor.dataset.busy = "1";
    for (const input of editor.querySelectorAll("select, button")) input.disabled = true;
    let nextLibrary = library;
    try {
      const response = await postJson("/api/egpu/model/library", { action: kind, model });
      nextLibrary = response.library;
      const message = { select: "saved", select_internal: "internal_saved", orin: nextLibrary.orin_next_model ? "orin_queued" : "orin_saved" }[kind];
      if (message && typeof showAppToast === "function") showAppToast(t(message));
    } catch (error) {
      if (typeof showAppToast === "function") showAppToast(error?.message || String(error), { tone: "error" });
    } finally {
      delete editor.dataset.busy;
      renderLibrary(nextLibrary, true, host);
      globalThis.CarrotEgpuModel?.refresh();
    }
  }

  if (orinChoice) {
    const title = `${t("orin_label")} (${choices.length})`;
    const orinLabel = text("label", title);
    const orin = document.createElement("select");
    orin.setAttribute("aria-label", title);
    for (const [id, name] of choices) {
      const option = text("option", id === "default" ? t("orin_default") : id === "n16-kr-v8" ? `${name} (${t("orin_trial")})` : name);
      option.value = id;
      orin.append(option);
    }
    const nextChoice = choices.find(([id]) => id === library.orin_next_model);
    orin.value = nextChoice?.[0] || orinChoice[0];
    if (library.orin_models) orin.disabled = !(library.orin_can_schedule ?? library.orin_editable) || !library.orin_enabled;
    orin.addEventListener("change", () => save("orin", orin.value));
    orinLabel.append(orin);
    editor.append(orinLabel);
    if (orin.disabled) editor.append(text("p", t("orin_locked")));
    else if (library.orin_can_schedule && !library.orin_editable) editor.append(text("p", t("orin_schedule_help")));
    if (nextChoice) editor.append(text("p", `${t("orin_next")}: ${nextChoice[1]}`));
    const [, name, sha] = orinChoice;
    if (sha) {
      const connected = host?.state === "ready" && host.severity !== "error" && String(host.sha256 || "").toLowerCase() === sha;
      const pending = connected ? "" : ` · ${t("orin_pending")}`;
      editor.append(text("p", `${t("app_pick")}: ${name}${pending}`));
    }
  }
  if (library.orin_models) {
    const usb = document.createElement("button");
    usb.type = "button";
    usb.textContent = `Jetlink USB · ${library.orin_enabled ? "ON" : "OFF"}`;
    usb.disabled = !library.orin_editable;
    usb.addEventListener("click", () => save("orin_usb", !library.orin_enabled));
    editor.append(usb);
  }
  if (hostText) editor.append(text("p", hostText));
  editor.append(text("p", `${t("current")} ${effectiveName} · ${t((effective?.noo ?? library.effective_noo) ? "noo" : "no_noo")}`));
  const egpuTitle = `${t("next")} (${library.models.length})`;
  const label = text("label", egpuTitle);
  const select = document.createElement("select");
  select.setAttribute("aria-label", egpuTitle);
  for (const model of library.models) {
    const option = text("option", `${model.name} · ${t(model.noo ? "noo" : "no_noo")}`);
    option.value = model.id;
    select.append(option);
  }
  select.value = library.selected;
  label.append(select);
  select.addEventListener("change", () => save("select", select.value));
  editor.append(label);
  editor.append(text("p", t("shared")));
  editor.append(text("p", `${t("internal")}: ${internalName}`));
  const internal = library.internal_selection;
  if (internal?.models) {
    const internalLabel = text("label", t("internal_next"));
    const internalSelect = document.createElement("select");
    internalSelect.setAttribute("aria-label", t("internal_next"));
    for (const model of internal.models) {
      const option = text("option", model.name);
      option.value = model.id;
      internalSelect.append(option);
    }
    internalSelect.value = internal.selected;
    internalLabel.append(internalSelect);
    internalSelect.addEventListener("change", () => save("select_internal", internalSelect.value));
    editor.append(internalLabel, text("p", t("internal_help")));
    if (internal.reboot_required) editor.append(text("p", `${t("pending_apply")} · ${t("internal")}: ${internalName} → ${internal.models.find(m => m.id === internal.selected)?.name || internal.selected}`));
  }
  if (library.selected !== library.effective) editor.append(text("p", t("saved")));
  if (internal?.reboot_required) editor.append(text("p", t("internal_saved")));
}
