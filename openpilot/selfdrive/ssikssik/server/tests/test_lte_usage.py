import json
from unittest.mock import patch

import pytest

from openpilot.selfdrive.ssikssik.server.services import lte_usage as usage


def sample(rx, tx, identity="boot:7", name="ppp0"):
  return {name: {"id": identity, "rx": rx, "tx": tx}}


def test_month_reconnect_and_restart(tmp_path):
  path = tmp_path / "lte_usage.json"
  meter = usage.Meter(path)
  meter.update("2026-12-27", {}, 0)
  assert meter.summary is None and not path.exists()
  meter.update("2026-12-27", sample(800, 120), 1)
  assert meter.summary == {"since": "2026-12-27", "rxBytes": 0, "txBytes": 0, "active": True, "saveFailed": False}
  first = path.read_bytes()
  meter.update("2026-12-28", sample(1000, 150), 10)
  assert meter.summary["rxBytes"] == 200 and path.read_bytes() == first
  # A server restart on the same boot recovers bytes after the last checkpoint.
  meter = usage.Meter(path)
  meter.update("2026-12-28", sample(1100, 160), 20)
  meter.update("2026-12-28", {}, 25)
  assert not meter.summary["active"] and json.loads(path.read_bytes())["rx"] == 300
  meter.update("2026-12-28", sample(1200, 180), 30)
  meter.update("2026-12-28", sample(1500, 5, "boot:13"), 35)
  meter = usage.Meter(path)
  meter.update("2026-12-29", sample(30, 9, "next:13"), 40)
  meter.update("2026-12-30", sample(7, 10, "next:13"), 45)
  assert meter.summary["rxBytes"] == 1937 and meter.summary["txBytes"] == 75
  meter.update("2027-01-01", sample(70, 77, "next:13"), 50)
  assert meter.summary["since"] == "2027-01-01" and meter.summary["rxBytes"] == 0
  meter.update("2026-12-31", sample(88, 88, "next:13"), 55)
  assert meter.summary["since"] == "2026-12-27" and meter.summary["rxBytes"] == 1955
  meter.update("2026-10-31", sample(88, 88, "next:13"), 56)
  assert meter.summary is None
  meter.update("2027-01-01", sample(120, 100, "next:13"), 61)
  assert meter.summary["rxBytes"] == 32 and meter.summary["txBytes"] == 12
  meter.update("2027-02-01", {}, 65)
  assert meter.summary is None


def test_counters_exclude_non_modem_and_incomplete_samples(tmp_path, monkeypatch):
  monkeypatch.setattr(usage, "NETWORK", tmp_path)
  monkeypatch.setattr(usage, "BOOT_ID", tmp_path / "boot")
  usage.BOOT_ID.write_text("run\n")
  for i, name in enumerate(("ppp0", "wwan0", "wlan0", "usb0", "eth0"), 1):
    path = tmp_path / name
    (path / "statistics").mkdir(parents=True)
    (path / "ifindex").write_text(str(i))
    (path / "statistics/rx_bytes").write_text("100")
    (path / "statistics/tx_bytes").write_text("20")
  assert usage.counters() == {**sample(100, 20, "run:1"), **sample(100, 20, "run:2", "wwan0")}
  (tmp_path / "ppp0/statistics/tx_bytes").write_text("-1")
  (tmp_path / "wwan0/statistics/rx_bytes").unlink()
  assert usage.counters() == {}


def test_shared_checkpoint_and_storage_retry(tmp_path):
  path = tmp_path / "lte_usage.json"
  path.write_text('{"since":"2026-12-01","rx":123,"tx":20,"links":{"wwan0":{"id":"boot:7","rx":800,"tx":120}}}')
  meter = usage.Meter(path)
  with patch.object(usage, "_save", side_effect=OSError):
    meter.update("2026-12-25", sample(1000, 140, name="wwan0"), 120)
    assert meter.summary["saveFailed"] and meter.summary["rxBytes"] == 323
  meter.update("2026-12-25", sample(1010, 150, name="wwan0"), 125)
  assert not meter.summary["saveFailed"] and json.loads(path.read_bytes())["tx"] == 50
  with patch.object(usage, "_save", side_effect=AssertionError):
    meter.update("2026-12-25", sample(1010, 150, name="wwan0"), 250)
  path.write_text("{")
  meter = usage.Meter(path)
  meter.update("2026-12-25", sample(99, 99), 0)
  assert meter.summary["rxBytes"] == 0


def test_wrong_future_date_keeps_the_real_month(tmp_path):
  path = tmp_path / "lte_usage.json"
  meter = usage.Meter(path)
  meter.update("2026-12-01", sample(0, 0), 0)
  meter.update("2026-12-27", sample(4000, 400), 100)
  for wrong in ("2027-01-02", "2031-05-05"):
    meter.update(wrong, sample(4100, 410), 200)
    assert meter.summary["rxBytes"] == 0
    meter = usage.Meter(path)  # also across a restart
    meter.update("2026-12-27", sample(4100, 410), 210)
    assert meter.summary["since"] == "2026-12-01" and meter.summary["rxBytes"] == 4000
    meter.update("2026-12-27", {}, 220)
    assert meter.summary["rxBytes"] == 4000
  meter.update("2027-01-01", sample(4300, 430), 300)
  assert meter.summary["since"] == "2027-01-01" and meter.summary["rxBytes"] == 0
  meter.update("2027-01-01", sample(4350, 430), 400)
  assert meter.summary["rxBytes"] == 50
  assert json.loads(path.read_bytes())["before"] == {"since": "2026-12-01", "rx": 4000, "tx": 400}


def test_link_missing_at_month_change_keeps_its_baseline(tmp_path):
  meter = usage.Meter(tmp_path / "lte_usage.json")
  both = {**sample(100, 10), **sample(3000, 300, "boot:9", "wwan0")}
  meter.update("2026-12-31", both, 0)
  meter.update("2027-01-01", sample(100, 10), 100)
  meter.update("2027-01-01", both, 105)
  assert meter.summary["rxBytes"] == 0 and meter.summary["txBytes"] == 0
  meter.update("2027-01-01", {**both, **sample(3007, 300, "boot:9", "wwan0")}, 110)
  assert meter.summary["rxBytes"] == 7


def test_damaged_previous_month_does_not_lose_the_current_one(tmp_path):
  path = tmp_path / "lte_usage.json"
  for before in ("null", "[]", '{"since":"bad","rx":1,"tx":1}', '{"since":"2026-11-01","rx":-1,"tx":1}'):
    path.write_text('{"since":"2026-12-01","rx":5,"tx":6,"links":{"ppp0":{"id":"boot:7","rx":1,"tx":1}},"before":%s}' % before)
    meter = usage.Meter(path)
    meter.update("2026-12-25", sample(1, 1), 0)
    assert meter.summary["rxBytes"] == 5


def test_bytes_counted_on_a_wrong_future_date_do_not_open_the_real_month(tmp_path):
  meter = usage.Meter(tmp_path / "lte_usage.json")
  meter.update("2026-12-01", sample(0, 0), 0)
  meter.update("2027-01-15", sample(0, 0), 100)
  meter.update("2027-01-15", sample(200, 20), 200)
  meter.update("2026-12-27", sample(200, 20), 300)
  assert meter.summary["since"] == "2026-12-01"
  meter.update("2027-01-01", sample(200, 20), 400)
  assert meter.summary["since"] == "2027-01-01" and meter.summary["rxBytes"] == 0


class Settings(dict):
  get_bool = dict.get

  def put_bool(self, key, value):
    self[key] = value


@pytest.fixture
def limited(tmp_path, monkeypatch):
  """A meter with a 1 GB limit, driven by a fake clock and modem link."""
  world = {"day": "2026-12-27", "links": sample(0, 0)}
  monkeypatch.setattr(usage, "today", lambda: world["day"])
  monkeypatch.setattr(usage, "counters", lambda: world["links"])
  meter, params = usage.Meter(tmp_path / "lte_usage.json"), Settings(GsmDataLimit=1000, GsmDataBlocked=False)

  def poll(day=None, links=None):
    world.update({k: v for k, v in (("day", day), ("links", links)) if v is not None})
    meter.poll(params=params)
    return params["GsmDataBlocked"]

  poll.meter, poll.params = meter, params
  return poll


def test_the_limit_stops_data_until_it_is_raised_or_the_month_changes(limited):
  assert not limited()
  assert not limited(links=sample(800_000_000, 99_999_999))
  assert limited(links=sample(800_000_000, 100_000_000))
  assert usage.month_used(limited.meter.path) == 900_000_000  # saved at once
  assert limited(links={})  # hung up
  limited.params["GsmDataLimit"] = 2000
  assert not limited()
  limited.params["GsmDataLimit"] = 500
  assert limited()
  limited.params["GsmDataLimit"] = 0
  assert not limited()
  limited.params["GsmDataLimit"] = 1000
  assert limited()
  # No link can open the new month while data is off, yet it must come back.
  assert not limited(day="2027-01-01")
  assert usage.month_used(limited.meter.path) == 0
  assert not limited(links=sample(5, 5, "boot:8"))


def test_a_clock_rollback_or_unreadable_storage_keeps_the_last_decision(limited):
  limited()
  assert limited(links=sample(1_000_000_000, 0))
  assert limited(day="2026-10-01")
  limited.meter.state = None
  with patch.object(usage, "_read", side_effect=PermissionError):
    assert limited(day="2026-12-27")
  assert limited()


def test_a_lost_checkpoint_does_not_keep_data_off(limited):
  limited.params["GsmDataBlocked"] = True
  assert not limited(links={})


@pytest.mark.parametrize("text, limit", [
  ("", 0), (" 0 ", 0), ("5", 5000), ("1.5", 1500), ("0.001", 1), ("1000", 1_000_000),
  ("1001", None), ("-1", None), ("5GB", None), ("1.2345", None), (".", None), ("nan", None),
])
def test_limit_typed_on_the_device(text, limit):
  assert usage.parse_limit(text) == limit
  if limit:
    assert usage.parse_limit(usage.limit_text(limit)) == limit


@pytest.mark.parametrize("limit, stop", [(20_000, 19_900_000_000), (200, 100_000_000), (100, 50_000_000), (1, 500_000)])
def test_data_stops_a_little_before_the_limit(limit, stop):
  assert not usage.limit_reached(limit, stop - 1) and usage.limit_reached(limit, stop)
  assert not usage.limit_reached(0, stop)


def test_usage_text():
  assert usage.usage_text(0, 1_234_000_000) == "1.23 GB"
  assert usage.usage_text(1500, 0) == "0.00 / 1.5 GB"
