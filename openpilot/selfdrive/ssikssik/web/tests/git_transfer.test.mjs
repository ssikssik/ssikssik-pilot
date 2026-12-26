import assert from "node:assert/strict";
import test from "node:test";
import { gitTransferSample, gitTransferError } from "../src/features/tools/git_transfer.js";

const sample = message => gitTransferSample(message, (_, fallback) => fallback);
test("Git transfer shows measured values and keeps retry and unpack separate", () => {
  assert.deepEqual(sample("git:receive 32 1.24 MiB | 12.00 KiB/s"),
    { label: "Downloading Git objects…", percent: 32, details: "1.24 MiB | 12.00 KiB/s" });
  assert.equal(sample("git:receive 0").details, "");
  assert.equal(sample("git:unpack 100").percent, 100);
  assert.match(sample("git:retry 2").label, /2\/2/);
  for (const invalid of ["git:receive 101", "git:receive 20 https://example.org", "git:retry 3", undefined]) {
    assert.equal(sample(invalid), null);
  }
});
test("preview surfaces transfer cause and leaves unrelated errors intact", () => {
  assert.equal(gitTransferError("Checking Git configuration for origin.\nGit configuration repair failed: Git 다운로드가 10분을 초과했습니다."), "Git 다운로드가 10분을 초과했습니다.");
  assert.equal(gitTransferError("Git lock busy"), "Git lock busy");
});
