"use strict";

function renderDeviceInfoRow(title, value) {
  return `
    <div class="setting device-setting">
      <div class="settingTop">
        <div>
          <div class="title">${escapeHtml(title)}</div>
        </div>
        <div class="ctrl">
          <div class="title muted device-value">${escapeHtml(String(value))}</div>
        </div>
      </div>
    </div>`;
}

function renderDeviceVersionRow(title, value) {
  const parts = String(value || "-")
    .split(/\s+\/\s+/)
    .map((part) => part.trim())
    .filter(Boolean);
  const lines = parts.length ? parts : ["-"];
  return `
    <div class="setting device-setting">
      <div class="settingTop">
        <div>
          <div class="title">${escapeHtml(title)}</div>
        </div>
        <div class="ctrl">
          <div class="title muted device-value device-version-value">
            ${lines.map((line) => `<span>${escapeHtml(line)}</span>`).join("")}
          </div>
        </div>
      </div>
    </div>`;
}

function renderDeviceActionRow(title, descr, buttonText, buttonId, buttonClass = "smallBtn", disabled = false) {
  const disabledAttrs = disabled ? "data-device-disabled=\"true\"" : "";
  const disabledClass = disabled ? " device-setting--disabled" : "";
  const buttonAttrs = disabled ? "aria-disabled=\"true\" class=\"" + buttonClass + " is-device-disabled\"" : "class=\"" + buttonClass + "\"";
  return `
    <div class="setting device-setting${disabledClass}" ${disabledAttrs}>
      <div class="settingTop">
        <div>
          <div class="title">${escapeHtml(title)}</div>
          ${descr ? `<div class="descr">${escapeHtml(descr)}</div>` : ""}
        </div>
        <div class="ctrl">
          <button type="button" ${buttonAttrs} id="${buttonId}">${escapeHtml(buttonText)}</button>
        </div>
      </div>
    </div>`;
}

function renderSshKeysRow(statusOrUsername, fallbackHasKeys) {
  const status = (statusOrUsername && typeof statusOrUsername === "object")
    ? statusOrUsername
    : { username: statusOrUsername || "", has_keys: Boolean(fallbackHasKeys) };
  const displayName = String(status.username || "").trim();
  const hasKeys = Boolean(status.has_keys || status.hasKeys);
  const fingerprints = Array.isArray(status.fingerprints) ? status.fingerprints : [];
  const accountText = hasKeys ? (displayName || "-") : getUIText("not_configured", "Not configured");
  const control = renderSettingFormControl({
    label: getUIText("ssh_github_username", "GitHub username"),
    value: accountText,
    placeholder: getUIText("ssh_github_username_prompt", "Enter your GitHub username"),
    configured: hasKeys,
    editAction: "edit",
    actionAttribute: "data-ssh-action",
    actions: [
      { action: "remove", label: getUIText("remove_upper", "REMOVE"), disabled: !hasKeys },
      ...(fingerprints.length ? [{ action: "view", label: getUIText("ssh_keys_view", "View keys") }] : []),
    ],
  });
  return `
    <div class="setting device-setting device-setting--ssh">
      <div class="settingTop">
        <div>
          <div class="title">${escapeHtml(getUIText("ssh_keys", "SSH Keys"))}</div>
        </div>
        <div class="ctrl device-ssh-control">
          <div class="device-ssh-form">${control}</div>
        </div>
      </div>
    </div>`;
}

function renderDeviceLanguageRow(info) {
  const currentLang = info.language || "en";
  return `
    <div class="setting device-setting">
      <div class="settingTop">
        <div>
          <div class="title">${escapeHtml(getUIText("change_language", "Change Language"))}</div>
          <div class="descr">${escapeHtml(getUIText("language_note", "Requires reboot"))}</div>
        </div>
        <div class="ctrl">
          <select id="deviceLanguageSelect" class="input-text device-select">
            ${(info.languages || []).map((lang) => `
              <option value="${escapeHtml(lang.code)}" ${lang.code === currentLang ? "selected" : ""}>${escapeHtml(lang.name)}</option>
            `).join("")}
          </select>
        </div>
      </div>
    </div>`;
}

function wifiSignalLabel(signal) {
  if (signal === null || signal === undefined || signal === "") return "-";
  return `${signal}%`;
}

// The same early stop as limit_reached in lte_usage.py
function dataLimitReached(limit, used) {
  return limit > 0 && used >= (limit - Math.min(100, limit / 2)) * 1e6;
}

function dataLimitText({ data_limit_mb: limit = 0, data_used: used = 0 }) {
  const vars = { used: (used / 1e9).toFixed(2), limit: limit / 1000 };
  if (!limit) return getUIText("data_limit_none", "{used} GB this month, no limit", vars);
  if (!dataLimitReached(limit, used)) return getUIText("data_limit_usage", "{used} / {limit} GB this month", vars);
  return getUIText("data_limit_reached", "{used} / {limit} GB this month. SIM data is off until next month", vars);
}

function renderNetworkPanel(network) {
  const changing = network.job?.state === "running" ? network.job.action : "";
  const progress = (action, text = "") => changing === action ? getUIText("network_changing", "Changing...") : text;
  let html = renderWifiList(network.wifi || []);
  html += renderDeviceToggleRow("", getUIText("enable_tethering", "Enable Tethering"), Boolean(network.tethering_enabled), {
    descr: progress("tethering", network.tethering_ssid || ""),
    network: "tethering",
  });
  html += renderDeviceActionRow(getUIText("tethering_password", "Tethering Password"), progress("tethering_password"), getUIText("edit_upper", "EDIT"), "btnDeviceTetheringPassword");
  html += renderDeviceInfoRow(getUIText("ip_address", "IP Address"), network.ip_address || "-");
  if (typeof network.cellular_enabled === "boolean") {
    html += renderDeviceToggleRow("GsmEnabled", getUIText("enable_cellular", "Enable Cellular"), network.cellular_enabled, {
      descr: getUIText("enable_cellular_desc", "Use the SIM for data"),
      confirmOffKey: "cellular_off_confirm",
    });
    html += renderDeviceActionRow(getUIText("data_limit", "Monthly Cellular Limit"), dataLimitText(network), getUIText("edit_upper", "EDIT"), "btnDeviceDataLimit");
  }
  html += renderDeviceToggleRow("GsmRoaming", getUIText("enable_roaming", "Enable Roaming"), Boolean(network.roaming_enabled));
  html += renderDeviceActionRow(getUIText("apn_setting", "APN Setting"), network.apn || getUIText("automatic", "automatic"), getUIText("edit_upper", "EDIT"), "btnDeviceApn");
  html += renderDeviceToggleRow("GsmMetered", getUIText("cellular_metered", "Cellular Metered"), Boolean(network.gsm_metered), {
    descr: getUIText("cellular_metered_desc", "Prevent large data uploads when on a metered connection"),
  });
  if (typeof network.rust_split_download === "boolean") {
    html += renderDeviceToggleRow("SsikssikSplitDownload", getUIText("rust_split_download", "Wi-Fi + LTE updates"), network.rust_split_download, {
      descr: getUIText("rust_split_download_desc", "Use cellular data alongside Wi-Fi for large Rust update files."),
    });
  }
  html += renderDeviceActionRow(getUIText("hidden_network", "Hidden Network"), progress("hidden"), getUIText("connect_upper", "CONNECT"), "btnDeviceHiddenNetwork");
  return html;
}

function renderWifiList(networks) {
  if (!Array.isArray(networks) || networks.length === 0) {
    return `
      <div class="setting device-setting">
        <div class="settingTop">
          <div>
            <div class="title">${escapeHtml(getUIText("scanning_networks", "Scanning for networks..."))}</div>
            <div class="descr">${escapeHtml(getUIText("wifi_viewer_only", "Viewer only"))}</div>
          </div>
          <div class="ctrl">
            <div class="title muted device-value">-</div>
          </div>
        </div>
      </div>`;
  }

  return networks.map((network) => {
    const ssid = network.ssid || "-";
    const meta = [
      network.connected ? getUIText("connected", "Connected") : getUIText("not_connected", "Not connected"),
      network.secure ? getUIText("secured", "Secured") : getUIText("open_network", "Open"),
      wifiSignalLabel(network.signal),
    ].filter(Boolean).join(" · ");
    return `
      <div class="setting device-setting wifi-view-row">
        <div class="settingTop">
          <div>
            <div class="title">${escapeHtml(ssid)}</div>
            <div class="descr">${escapeHtml(meta)}</div>
          </div>
          <div class="ctrl">
            <div class="wifi-view-status ${network.connected ? "is-connected" : ""}">
              ${escapeHtml(network.connected ? getUIText("connected", "Connected") : wifiSignalLabel(network.signal))}
            </div>
          </div>
        </div>
      </div>`;
  }).join("");
}

function renderDeviceToggleRow(param, title, checked, options = {}) {
  const disabled = options.disabled === true;
  const disabledAttrs = disabled ? "data-device-disabled=\"true\"" : "";
  const disabledClass = disabled ? " device-setting--disabled" : "";
  const confirmKey = options.confirmKey || "";
  const confirmedParam = options.confirmedParam || "";
  const confirmed = options.confirmed === true ? "1" : "0";
  return `
    <div class="setting device-setting${disabledClass}" ${disabledAttrs}>
      <div class="settingTop">
        <label class="device-toggle" data-param="${escapeHtml(param)}" data-confirm-key="${escapeHtml(confirmKey)}" data-confirm-off-key="${escapeHtml(options.confirmOffKey || "")}" data-confirmed-param="${escapeHtml(confirmedParam)}" data-confirmed="${confirmed}" ${options.network ? `data-network-toggle="${escapeHtml(options.network)}"` : ""}>
          <span class="device-toggle__text">
            <span class="title">${escapeHtml(title)}</span>
            ${options.descr ? `<span class="descr">${escapeHtml(options.descr)}</span>` : ""}
          </span>
          <span class="ctrl">
            <span class="c-switch">
              <input type="checkbox" class="c-switch__input" ${checked ? "checked" : ""} ${disabled ? "disabled" : ""} />
              <span class="c-switch__track" aria-hidden="true"></span>
            </span>
          </span>
        </label>
      </div>
    </div>`;
}
