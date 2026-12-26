import { gitTransferError, gitTransferSample } from "./git_transfer.js";
import { publicUpdate } from "./git_public.js";
import { translatePreview } from "./git_translation.js";

function commitRow(commit) {
  const row = document.createElement("li");
  const subject = document.createElement("strong");
  subject.textContent = commit.subject || commit.hash;
  row.append(subject);
  if (commit.body) {
    const body = document.createElement("p");
    body.textContent = commit.body;
    if (commit.body.length > 180 || commit.body.split("\n").length > 4) {
      const details = document.createElement("details");
      const summary = document.createElement("summary");
      summary.textContent = getUIText("tools_preview_body", "View message");
      details.append(summary, body);
      row.append(details);
    } else {
      row.append(body);
    }
  }
  const meta = document.createElement("small");
  meta.textContent = [commit.hash, commit.date,
    commit.building && getUIText("tools_build_pending", "Build pending")].filter(Boolean).join(" · ");
  row.append(meta);
  const translated = {};
  const toggle = document.createElement("button");
  toggle.type = "button";
  toggle.className = "git-preview__translation";
  let original = false;
  function renderText() {
    subject.textContent = (!original && translated.subject) || commit.subject || commit.hash;
    const body = row.querySelector("p");
    if (body) body.textContent = (!original && translated.body) || commit.body;
    toggle.textContent = original ? getUIText("tools_preview_korean", "View Korean translation")
      : getUIText("tools_preview_original", "Auto-translated · View original");
  }
  toggle.onclick = () => {
    original = !original;
    renderText();
  };
  return {
    row,
    translate(field, value) {
      translated[field] = value;
      if (!toggle.parentNode) meta.append(toggle);
      renderText();
    },
  };
}

let failedPreview = null;

export function resumeGitPreview() {
  const resume = failedPreview;
  failedPreview = null;
  return resume?.();
}

export function openGitPreview(pullUpdate, reboot, showError, downloadOnly, applyReboot, onRetryStatus, isPulling = () => false, downloaded) {
  const dialog = document.getElementById("gitPreview");
  if (dialog.open && !downloaded) return;
  const status = document.getElementById("gitPreviewStatus");
  const list = document.getElementById("gitPreviewList");
  const more = document.getElementById("gitPreviewMore");
  const cancel = document.getElementById("gitPreviewCancel");
  const pull = document.getElementById("gitPreviewPull");
  let revision;
  let isDownloadOnly = false;
  let retry = false;

  function appendPage(data) {
    if (!data.commits?.length) throw new Error("Missing commit list");
    const entries = data.commits.map(commitRow);
    list.append(...entries.map(entry => entry.row));
    more.textContent = getUIText("tools_preview_more", "Show more");
    more.hidden = list.childElementCount >= data.behind;
    more.disabled = false;
    return entries;
  }

  async function load() {
    if (more.disabled) return;
    failedPreview = null;
    more.disabled = true;
    pull.disabled = true;
    const retrying = retry;
    retry = false;
    status.textContent = getUIText("tools_update_checking", "Checking for updates");
    try {
      const offset = list.childElementCount || 0;
      const url = `/api/tools/git_status?preview=1&offset=${offset}`;
      let data = await getJson(retrying ? url + "&retry=1" : url);
      if (data.state === "ok" && data.counts_known === false && dialog.open && more.onclick === load) {
        data = await publicUpdate(data, offset, retrying);
      }
      // Ignore responses left over from a previous opening of this dialog.
      if (!dialog.open || more.onclick !== load) return;
      if (retrying) onRetryStatus?.(data);
      if (data.state === "onroad") {
        list.replaceChildren();
        if (data.download_only === true && downloadOnly) {
          isDownloadOnly = true;
          status.textContent = getUIText("tools_download_only", "Manual update available while driving");
          pull.hidden = false;
          pull.textContent = getUIText("tools_pull_action", "Get");
          pull.onclick = defaultPull;
          pull.disabled = Boolean(isPulling());
        } else {
          status.textContent = getUIText("tools_update_onroad", "Turn off the ignition to update");
        }
        more.hidden = true;
        return;
      }
      if (data.state === "fetch_error") {
        failedPreview = () => {
          if (!dialog.open || more.onclick !== load || busy || more.disabled) return;
          // The server already recovered. Read its cached preview, without
          // issuing another manual retry or starting a download.
          retry = false;
          return load();
        };
      }
      if (data.state !== "ok") throw new Error("Git status unavailable");
      isDownloadOnly = data.download_only === true;
      const next = [data.branch, data.head, data.target_head].join(":");
      if (offset && revision !== next) {
        list.replaceChildren();
        more.disabled = false;
        return load();
      }
      revision = next;
      if (data.counts_known === false && data.target_head && data.head !== data.target_head) {
        list.replaceChildren();
        status.textContent = [data.branch, data.target_head.slice(0, 10),
          getUIText("tools_remote_preview", "Select Get to download and apply this version.")].filter(Boolean).join(" · ");
        more.hidden = true;
        cancel.textContent = getUIText("cancel", "Cancel");
        pull.hidden = false;
        pull.textContent = getUIText("tools_pull_action", "Get");
        pull.onclick = defaultPull;
        pull.disabled = Boolean(isPulling());
        return;
      }
      if (!data.behind) {
        more.hidden = true;
        if (applyReboot && /^[0-9a-f]{40}$/.test(data.downloaded_head)) {
          return showDownloaded(data.downloaded_head);
        } else {
          status.textContent = data.reboot_pending ? getUIText("tools_power_pending", "Restart needed")
            : getUIText("tools_update_current", "Up to date");
          pull.hidden = false;
          pull.textContent = getUIText("tools_preview_check", "Check for updates");
          pull.onclick = checkUpdate;
          pull.disabled = false;
          cancel.textContent = getUIText("tools_preview_close", "Close");
        }
        return;
      }
      const entries = appendPage(data);
      if (typeof LANG !== "undefined" && LANG === "ko") {
        const active = () => dialog.open && more.onclick === load && revision === next && LANG === "ko";
        void translatePreview(data, offset, active, (i, field, value) => entries[i].translate(field, value));
      }
      const count = getUIText("git_update_commit_count", "{count} commits", { count: data.behind });
      status.textContent = [data.branch, count].filter(Boolean).join(" · ");
      cancel.textContent = getUIText("cancel", "Cancel");
      pull.hidden = false;
      pull.textContent = getUIText("tools_pull_action", "Get");
      pull.onclick = defaultPull;
      pull.disabled = Boolean(isPulling());
    } catch {
      if (!dialog.open || more.onclick !== load) return;
      retry = true;
      status.textContent = getUIText("tools_update_error", "Update check failed");
      more.textContent = getUIText("tools_preview_retry", "Retry");
      more.disabled = more.hidden = false;
    }
  }

  document.getElementById("gitPreviewTitle").textContent = getUIText("tools_update_notes_title", "What's in this update");
  list.replaceChildren();
  more.hidden = true;
  more.disabled = false;
  more.onclick = load;
  const update = document.getElementById("gitPreviewUpdate");
  const message = document.getElementById("gitPreviewMessage");
  const detail = document.getElementById("gitPreviewDetail");
  const progress = document.getElementById("gitPreviewProgress");
  let busy = false;
  update.hidden = true;
  cancel.disabled = false;
  cancel.textContent = getUIText("cancel", "Cancel");
  cancel.onclick = () => dialog.close();
  dialog.oncancel = event => { if (busy) event.preventDefault(); };
  const defaultPull = () => run(isDownloadOnly && downloadOnly ? "git_download" : "git_pull");
  const checkUpdate = () => {
    if (busy || pull.disabled) return;
    retry = true;
    list.replaceChildren();
    more.disabled = false;
    return load();
  };
  pull.hidden = false;
  pull.textContent = getUIText("tools_pull_action", "Get");
  pull.onclick = defaultPull;
  if (!dialog.open) dialog.showModal();
  list.parentElement.scrollTop = 0;
  if (downloaded) showDownloaded(downloaded.downloaded_head, downloaded.behind);
  else load();

  function showDownloaded(target, behind) {
    const count = behind && getUIText("git_update_commit_count", "{count} commits", { count: behind });
    list.replaceChildren();
    status.textContent = "";
    update.classList.remove("is-error");
    update.hidden = detail.hidden = false;
    progress.hidden = true;
    message.textContent = [getActionLabel("git_download").done, count, target.slice(0, 10)].filter(Boolean).join(" · ");
    detail.textContent = getUIText("tools_park_to_apply", "Applying and rebooting while driving will immediately disengage steering and longitudinal assistance. Apply and reboot now?");
    cancel.textContent = getUIText("tools_preview_later", "Later");
    pull.hidden = false;
    pull.textContent = getUIText("tools_apply_reboot", "Apply and reboot");
    pull.onclick = () => run("git_apply_reboot", target);
    pull.disabled = Boolean(isPulling());

    async function loadDownloaded() {
      if (more.disabled) return;
      more.disabled = true;
      const offset = list.childElementCount;
      const active = () => dialog.open && more.onclick === loadDownloaded;
      status.textContent = getUIText("tools_preview_commits_loading", "Loading commits…");
      try {
        const data = await getJson(`/api/tools/git_status?preview=downloaded&target=${target}&offset=${offset}`);
        if (!active()) return;
        if (data.downloaded_head !== target) throw new Error("Downloaded version changed");
        appendPage(data);
        status.textContent = "";
      } catch {
        if (!active()) return;
        status.textContent = getUIText("tools_preview_commits_error", "Couldn't load downloaded commits");
        more.textContent = getUIText("tools_preview_retry", "Retry");
        more.disabled = more.hidden = false;
      }
    }
    more.hidden = true;
    more.disabled = false;
    more.onclick = loadDownloaded;
    return loadDownloaded();
  }

  async function run(action, target) {
    if (busy || pull.disabled || isPulling()) return;
    busy = true;
    const pulling = action === "git_pull";
    const downloading = action === "git_download";
    const applying = action === "git_apply_reboot";
    const labels = getActionLabel(action);
    cancel.disabled = pull.disabled = true;
    detail.hidden = true;
    if (!applying) more.hidden = true;
    update.hidden = progress.hidden = false;
    update.classList.remove("is-error");
    const report = (snapshot = {}) => {
      const git = gitTransferSample(snapshot.message, getUIText);
      const percent = git ? git.percent : Number(snapshot.progress);
      const measured = git ? Number.isFinite(percent) : percent > 0 && percent < 100;
      const phase = pulling && snapshot.step_current ? getUIText("tools_pull_applying", "Applying update…") : labels.running;
      message.textContent = (git?.label || phase) + (measured ? " " + Math.round(percent) + "%" : "")
        + (git?.details ? " · " + git.details : "");
      progress.classList.toggle("is-indeterminate", !measured);
      progress.firstElementChild.style.width = measured ? percent + "%" : "";
    };
    report();
    try {
      if (downloading) {
        const result = await downloadOnly(report);
        const downloaded = result?.downloaded_head;
        if (!/^[0-9a-f]{40}$/.test(downloaded) || !Number.isInteger(result?.behind) || result.behind < 0) {
          throw new Error(getUIText("tools_update_error", "Update check failed"));
        }
        if (!result.behind) {
          message.textContent = result.prebuilt_pending
            ? getUIText("tools_prebuilt_pending", "The latest commit's prebuilt runtime is still building. Please retry after the build completes.")
            : getUIText("tools_update_current", "Up to date");
          cancel.textContent = getUIText("tools_preview_close", "Close");
          pull.hidden = true;
        } else {
          void showDownloaded(downloaded, result.behind);
        }
      } else if (applying) {
        await applyReboot(target, report);
        more.hidden = true;
        more.onclick = null;
        message.textContent = labels.done;
        cancel.textContent = getUIText("tools_preview_close", "Close");
        pull.hidden = true;
      } else {
        const updated = pulling ? await pullUpdate(report) : await reboot(report);
        if (pulling && updated) {
          message.textContent = labels.done;
          detail.textContent = getUIText("confirm_reboot", "Reboot now?");
          detail.hidden = false;
          cancel.textContent = getUIText("tools_preview_later", "Later");
          pull.textContent = getUIText("reboot", "Reboot");
          pull.onclick = () => run("reboot");
          pull.disabled = Boolean(isPulling());
        } else {
          message.textContent = pulling ? getUIText("tools_update_current", "Up to date") : labels.done;
          cancel.textContent = getUIText("tools_preview_close", "Close");
          pull.hidden = true;
        }
      }
    } catch (error) {
      update.classList.add("is-error");
      message.textContent = labels.failed;
      detail.textContent = gitTransferError(error.message || String(error));
      detail.hidden = false;
      cancel.textContent = getUIText("tools_preview_close", "Close");
      pull.textContent = (pulling || downloading) ? getUIText("tools_preview_retry", "Retry")
        : applying ? getUIText("tools_apply_reboot", "Apply and reboot")
        : getUIText("reboot", "Reboot");
      pull.disabled = false;
      showError(action, error);
    } finally {
      progress.hidden = true;
      busy = false;
      cancel.disabled = false;
      cancel.focus({ preventScroll: true });
    }
  }
}
