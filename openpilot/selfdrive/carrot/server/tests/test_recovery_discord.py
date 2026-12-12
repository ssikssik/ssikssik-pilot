from openpilot.selfdrive.carrot.recovery import server as recovery


def test_server_tmux_log_reports_nas_failure(monkeypatch):
  calls = []
  monkeypatch.setattr(recovery, "_capture_tmux_log", lambda: (0, ""))
  monkeypatch.setattr(recovery, "_send_tmux_destinations", lambda reason: calls.append(reason) or {
    "ok": False,
    "partial": False,
    "destinations": {},
    "error": "all destinations failed",
  })

  result = recovery._tool_action("server_tmux_log", {})

  assert calls == ["tmux_send"]
  assert result == {
    "ok": False,
    "partial": False,
    "destinations": {},
    "error": "all destinations failed",
    "file": "/download/tmux.log",
  }


def test_recovery_tmux_sends_only_to_nas(monkeypatch, tmp_path):
  tmux_log = tmp_path / "tmux.log"
  tmux_log.write_bytes(b"tmux-data")
  calls = []
  payload = {"tmux_why": "tmux_send", "dongle_id": "device-id"}

  monkeypatch.setattr(recovery, "TMUX_LOG_PATH", str(tmux_log))
  monkeypatch.setattr(recovery, "_tmux_upload_payload", lambda reason: payload)
  monkeypatch.setattr(recovery, "_send_tmux_dsm", lambda sent_payload, raw: calls.append(("dsm", sent_payload, raw)) or {"ok": True, "status": 200})

  result = recovery._send_tmux_destinations("tmux_send")

  assert result["ok"] is True
  assert result["partial"] is False
  assert list(result["destinations"]) == ["dsm"]
  assert calls == [("dsm", payload, b"tmux-data")]


def test_recovery_dsm_upload_uses_automatic_session(monkeypatch):
  calls = []
  payload = {"tmux_why": "tmux_send", "dongle_id": "device-id", "car_name": "TEST"}

  monkeypatch.delenv("CARROT_WEB_UPLOAD_TOKEN", raising=False)
  monkeypatch.setenv("CARROT_WEB_UPLOAD_URL", "https://legacy.example")
  monkeypatch.setattr(recovery, "_post_json", lambda url, body: calls.append(("session", url, body)) or {
    "ok": True,
    "status": 200,
    "body": {"ok": True, "token": "session-token"},
  })
  monkeypatch.setattr(recovery, "_post_tmux_upload", lambda url, headers, body, raw: calls.append(("upload", url, headers, body, raw)) or {
    "ok": True,
    "status": 200,
  })

  result = recovery._send_tmux_dsm(payload, b"tmux-data")

  assert result == {"ok": True, "status": 200}
  assert calls[0] == ("session", "https://logs.ssikssik.synology.me/api/v1/session", {
    "tmux_why": "tmux_send",
    "dongle_id": "device-id",
    "car_name": "TEST",
    "deviceId": "device-id",
    "purpose": "tmux",
  })
  assert calls[1] == (
    "upload",
    "https://logs.ssikssik.synology.me/api/v1/tmux/upload",
    {"Authorization": "Bearer session-token"},
    payload,
    b"tmux-data",
  )
