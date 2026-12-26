import { gitTransferSample } from "./git_transfer.js";

function amount(bytes, total) {
  if (total < 1000) return bytes + " B";
  const [unit, scale] = total < 1_000_000 ? ["KB", 1000] : ["MB", 1_000_000];
  return (bytes / scale).toFixed(1) + " " + unit;
}

export function renderGitTransfer(ui, transfer, fallback, text, message) {
  const { label, percent, track, bar, bytes } = ui;
  const git = !transfer && gitTransferSample(message, text);
  if (git) {
    const measured = Number.isFinite(git.percent);
    if (label) label.textContent = git.label;
    if (track) track.hidden = !measured;
    if (percent) percent.hidden = !measured;
    if (bytes) {
      bytes.hidden = !git.details;
      bytes.textContent = git.details || "";
    }
    if (measured) {
      if (percent) percent.textContent = git.percent + "%";
      track?.setAttribute?.("aria-valuenow", String(git.percent));
      if (bar?.style) bar.style.width = git.percent + "%";
    }
    return;
  }
  const received = transfer?.received, total = transfer?.total;
  const downloading = transfer?.phase === "download" && Number.isSafeInteger(received)
    && Number.isSafeInteger(total) && total > 0 && received >= 0 && received <= total;
  if (label) label.textContent = downloading
    ? received === total ? text("tools_runtime_file_downloaded", "Runtime file downloaded")
      : text("tools_runtime_downloading", "Downloading runtime file…")
    : transfer?.phase === "applying" ? text("tools_pull_applying", "Applying update…") : fallback;

  for (const node of [track, percent, bytes]) {
    if (node) node.hidden = !downloading;
  }
  if (!downloading) return;

  const value = received === total ? 100 : Math.min(99, Math.floor(received / total * 100));
  if (percent) percent.textContent = value + "%";
  track?.setAttribute?.("aria-valuenow", String(value));
  if (bar?.style) bar.style.width = received / total * 100 + "%";
  if (bytes) bytes.textContent = amount(received, total) + " / " + amount(total, total);
}
