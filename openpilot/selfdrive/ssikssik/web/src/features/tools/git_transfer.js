// Git counts objects, not bytes. Only show a rate when Git measured one.
export function gitTransferSample(message, text) {
  if (message === "git:check") return { label: text("tools_git_check", "Checking repository…") };
  if (message === "git:connect") return { label: text("tools_git_connect", "Starting Git download…") };
  const retry = /^git:retry ([12])$/.exec(message);
  if (retry) return { label: text("tools_git_retry", "Connection interrupted. Retrying…") + " " + retry[1] + "/2" };
  const sample = /^git:(receive|unpack) (\d{1,3})(?: (\d+(?:\.\d+)? (?:[KMGT]iB|bytes) \| \d+(?:\.\d+)? (?:[KMGT]iB|bytes)\/s))?$/.exec(message);
  if (!sample || Number(sample[2]) > 100) return null;
  return {
    label: sample[1] === "receive" ? text("tools_git_receive", "Downloading Git objects…")
      : text("tools_git_unpack", "Unpacking Git objects…"),
    percent: Number(sample[2]),
    details: (sample[3] || "").replace(/([KMGT])iB/g, "$1B"),
  };
}

export function gitTransferError(message) {
  // Keep the full repair log in Tools, but present the actionable transfer failure in the preview.
  const cause = /Git configuration repair failed: (.*[가-힣].*)$/.exec(message);
  return cause ? cause[1] : message;
}
