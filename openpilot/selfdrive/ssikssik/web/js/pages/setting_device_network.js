"use strict";

let deviceNetworkRefreshTimer = null;
let deviceNetworkRefreshInFlight = false;

function shouldRefreshDeviceNetwork() {
  const deviceItems = document.getElementById("deviceItems");
  return (
    CURRENT_PAGE === "setting" &&
    CURRENT_SETTING_TAB === "device" &&
    CURRENT_DEVICE_GROUP === "Network" &&
    !document.hidden &&
    deviceItems &&
    !deviceItems.hidden &&
    deviceItems.style.display !== "none"
  );
}

function stopDeviceNetworkRefresh() {
  if (!deviceNetworkRefreshTimer) return;
  window.clearTimeout(deviceNetworkRefreshTimer);
  deviceNetworkRefreshTimer = null;
}

function scheduleDeviceNetworkRefresh(delay = DEVICE_NETWORK_REFRESH_MS) {
  stopDeviceNetworkRefresh();
  if (!shouldRefreshDeviceNetwork()) return;
  deviceNetworkRefreshTimer = window.setTimeout(() => {
    deviceNetworkRefreshTimer = null;
    refreshDeviceNetworkPanel().catch((err) => console.error("[DeviceTab]", err));
  }, delay);
}

function syncDeviceNetworkRefresh() {
  if (shouldRefreshDeviceNetwork()) scheduleDeviceNetworkRefresh();
  else stopDeviceNetworkRefresh();
}

async function refreshDeviceNetworkPanel() {
  if (!shouldRefreshDeviceNetwork() || deviceNetworkRefreshInFlight) {
    syncDeviceNetworkRefresh();
    return;
  }

  deviceNetworkRefreshInFlight = true;
  try {
    await renderDeviceItems("Network", false, { silentRefresh: true });
  } finally {
    deviceNetworkRefreshInFlight = false;
    syncDeviceNetworkRefresh();
  }
}

let deviceNetworkPendingChange = null;

async function changeDeviceNetwork(change) {
  let payload;
  try {
    payload = await postJson("/api/device_network/control", change);
  } catch (err) {
    throw new Error(getUIText(`network_error_${err.message}`, "") || err.message || getUIText("failed", "Failed"));
  }
  deviceNetworkInfo = payload.network || deviceNetworkInfo;
  const job = deviceNetworkInfo?.job;
  if (!["apn", "data_limit"].includes(change.action) && job) deviceNetworkPendingChange = job.id;
  await renderDeviceItems("Network", false, { preparedValues: deviceParamValues, silentRefresh: true });
}

// The change may cut this browser off; the outcome is read once it is back.
function announceDeviceNetworkChange(job) {
  if (!job || job.id !== deviceNetworkPendingChange || job.state === "running") return;
  deviceNetworkPendingChange = null;
  if (job.state === "done") {
    showAppToast(getUIText("network_change_done", "Network changed."), { tone: "info" });
  } else {
    showAppToast(getUIText("network_change_failed", "Could not change the network. The previous connection is being restored."), { tone: "error" });
  }
}

function bindDeviceNetworkControls(container) {
  const tethering = container.querySelector('[data-network-toggle="tethering"] .c-switch__input');
  tethering?.addEventListener("change", async () => {
    const enabled = tethering.checked;
    const message = enabled
      ? getUIText("tethering_on_confirm", "The current Wi-Fi will disconnect. Connect this phone to {ssid}, then open {url}.", {
        ssid: deviceNetworkInfo?.tethering_ssid || "",
        url: `http://192.168.43.1:${window.location.port || 7000}`,
      })
      : getUIText("tethering_off_confirm", "The hotspot will turn off and the device will rejoin a saved Wi-Fi network. Connect this phone to the same network to reopen this page.");
    try {
      const ok = await appConfirm(message, {
        title: getUIText("enable_tethering", "Enable Tethering"),
        confirmLabel: getUIText("ok", "OK"),
        cancelLabel: getUIText("cancel", "Cancel"),
      });
      if (!ok) {
        tethering.checked = !enabled;
        return;
      }
      await changeDeviceNetwork({ action: "tethering", enabled });
    } catch (err) {
      tethering.checked = !enabled;
      showAppToast(err.message, { tone: "error" });
    }
  });

  container.querySelector("#btnDeviceTetheringPassword")?.addEventListener("click", () => openSettingFormDialog({
    title: getUIText("tethering_password_new", "New tethering password"),
    placeholder: getUIText("wifi_password_hint", "8 to 63 letters, numbers or symbols"),
    onSave: (password) => changeDeviceNetwork({ action: "tethering_password", password: String(password || "") }),
  }));

  container.querySelector("#btnDeviceApn")?.addEventListener("click", () => openSettingFormDialog({
    title: getUIText("apn_setting", "APN Setting"),
    defaultValue: deviceNetworkInfo?.apn || "",
    placeholder: getUIText("apn_hint", "Leave blank for automatic"),
    onSave: (apn) => changeDeviceNetwork({ action: "apn", apn: String(apn || "") }),
  }));

  container.querySelector("#btnDeviceDataLimit")?.addEventListener("click", async () => {
    const current = deviceNetworkInfo?.data_limit_mb || 0;
    let mb = null;
    await openSettingFormDialog({
      title: getUIText("data_limit_gb", "Monthly limit (GB)"),
      defaultValue: current ? String(current / 1000) : "",
      placeholder: getUIText("data_limit_hint", "Leave blank for no limit"),
      onSave: (value) => {
        const text = String(value || "").trim();
        if (text && (!/^\d{1,4}(\.\d{1,3})?$/.test(text) || Number(text) > 1000)) {
          throw new Error(getUIText("network_error_invalid_data_limit", "Enter up to 1000 GB, such as 5 or 1.5."));
        }
        mb = Math.round(Number(text) * 1000);
      },
    });
    if (mb === null || mb === current) return;
    try {
      if (dataLimitReached(mb, deviceNetworkInfo?.data_used || 0)) {
        const ok = await appConfirm(getUIText("data_limit_confirm", "This month's usage is already over this limit, so SIM data stops now. Without Wi-Fi, the comma loses internet and remote access. If you are connected over cellular now, this page disconnects too."), {
          title: getUIText("data_limit", "Monthly Cellular Limit"),
          confirmLabel: getUIText("ok", "OK"),
          cancelLabel: getUIText("cancel", "Cancel"),
        });
        if (!ok) return;
      }
      await changeDeviceNetwork({ action: "data_limit", mb });
    } catch (err) {
      showAppToast(err.message, { tone: "error" });
    }
  });

  container.querySelector("#btnDeviceHiddenNetwork")?.addEventListener("click", async () => {
    let ssid = "";
    await openSettingFormDialog({
      title: getUIText("hidden_network_name", "Hidden network name"),
      placeholder: "SSID",
      saveLabel: getUIText("next", "Next"),
      onSave: (value) => {
        if (!value) throw new Error(getUIText("network_error_invalid_ssid", "Enter a network name of up to 32 bytes."));
        ssid = String(value);
      },
    });
    if (!ssid) return;
    await openSettingFormDialog({
      title: getUIText("hidden_network_password", "Password for {ssid}", { ssid }),
      placeholder: getUIText("hidden_network_password_hint", "Leave blank if there is none"),
      saveLabel: getUIText("connect_upper", "CONNECT"),
      onSave: (password) => changeDeviceNetwork({ action: "hidden", ssid, password: String(password || "") }),
    });
  });
}
