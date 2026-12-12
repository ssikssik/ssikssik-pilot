"""Exercise the real picker, downloader, and upload frames without a car or Jetson."""
import hashlib
import io
import json
import os
from types import SimpleNamespace
from unittest.mock import Mock, patch

import pytest

from jetlink import protocol as P
from jetlink.client import JetlinkClient
from jetlink.openpilot.parts import Parts
from jetlink.openpilot.provision import ProvisioningRun
from jetlink.spec import ModelSpec
from openpilot import jetlink_adapter as bridge, jetlink_catalog as catalog, jetlink_models as models
from openpilot.common.params import Params

DATA = b"offline test model"
SHA = hashlib.sha256(DATA).hexdigest()
ROW = {"sha": SHA, "name": "New export", "size": len(DATA), "jetlink": "standard-v1",
       "export": "3f1a78e6-9a79-4d85-b796-1cd573bd5a3a/999"}
BASE = [{"sha": sha, "size": row[1]} for sha, row in models.MODELS.items()]


def feed(*rows):
  return json.dumps(BASE + list(rows)).encode()


@pytest.fixture
def parked(monkeypatch, tmp_path):
  monkeypatch.setenv("CARROT_BIG_MODEL_DIR", str(tmp_path))
  monkeypatch.setenv("PARAMS_ROOT", str(tmp_path))
  monkeypatch.setenv("OPENPILOT_PREFIX", "d")
  monkeypatch.setattr(catalog, "_next_check", 0)
  params = Params()
  params.put_bool(bridge.USB_KEY, True)
  params.put_bool("IsOffroad", True)
  return params


def test_sync_offroad_only_and_last_good_snapshot(parked):
  assert SHA not in models.available_models()
  with patch("urllib.request.urlopen", return_value=io.BytesIO(feed(ROW))) as get:
    parked.put_bool(bridge.USB_KEY, False)
    catalog.refresh(parked)
    parked.put_bool(bridge.USB_KEY, True)
    parked.put_bool("IsOffroad", False)
    catalog.refresh(parked)
    get.assert_not_called()
    parked.put_bool("IsOffroad", True)
    catalog.refresh(parked)
    catalog.refresh(parked)
    get.assert_called_once_with(catalog.URL, timeout=10)
  assert models.model_groups()["신규 모델"][SHA][0] == ROW["name"]
  assert models.selected_sha(parked) == models.FAIRY
  assert not models.choose_model(parked, "a" * 64)
  for result in [OSError("offline"), io.BytesIO(b"bad"), io.BytesIO(feed())]:
    catalog._next_check = 0
    os.utime(catalog.cache_path(), (1, 1))
    with patch("urllib.request.urlopen", side_effect=[result]):
      catalog.refresh(parked)
    assert catalog.cache_path().read_bytes() == feed(ROW)
    assert models.lookup(SHA)[0] == ROW["name"]


@pytest.mark.parametrize("changes", [
  {"sha": models.FAIRY[:16] + "0"*48}, {"size": -1}, {"export": "../bad"}, {"name": "N16 unsupported"},
  {"url": "https://example.com"}, {"name": "<script>"}, {"sha": models.FAIRY}, {"sha": "invalid"},
])
def test_invalid_additions(changes):
  with pytest.raises(ValueError):
    catalog.parse(feed({**ROW, **changes}))


def test_unknown_profile_and_missing_base():
  assert not catalog.parse(feed({**ROW, "jetlink": "future"}))
  with pytest.raises(ValueError):
    catalog.parse(json.dumps([ROW]).encode())


def test_parked_download_usb_and_engine_ready(parked, tmp_path):
  catalog.cache_path().write_bytes(feed(ROW))
  session = bridge.DriveModelSelection()
  parked.put_bool("IsOffroad", False)
  parked.put_bool("IsOnroad", True)
  session.update(parked, True)
  assert models.choose_model(parked, SHA)
  session.update(parked, True)
  assert models.selected_sha(parked) == models.FAIRY
  parked.put_bool("IsOnroad", False)
  parked.put_bool("IsOffroad", True)
  session.update(parked, False)
  assert models.selected_sha(parked) == SHA
  parts = Parts(bridge.adapter())
  parts.progress = Mock()
  parts.spec = Mock()
  run = ProvisioningRun(parts)
  run.hello = Mock(return_value={"protocol": 3})
  transport = Mock(datagrams=False)
  run.client = JetlinkClient(transport, want_hidden=False)
  spec = ModelSpec(SHA, len(DATA), 4, {"new_img": (2, 6, 2, 2)}, {"outputs": (1, 18452)}, {}, None)
  replies = [{"state": "need_upload", "chunk": 4}] * 3 + [{"state": "ready", "spec": spec.to_dict()}]
  run.client._expect = Mock(side_effect=[SimpleNamespace(payload=json.dumps(r).encode()) for r in replies])
  with patch.object(parts.models, "model_dir", return_value=tmp_path), \
       patch("urllib.request.urlopen", return_value=io.BytesIO(DATA)) as download:
    assert run.provision()
    assert parts.models.shipped_model_path().read_bytes() == DATA
    assert download.call_count == 1
    assert ROW["export"] in download.call_args.args[0]
  assert all("fetch" not in call.args[2] for call in transport.send_json.call_args_list)
  assert transport.send_json.call_args.args[0] == P.Msg.UPLOAD_DONE
  assert b"".join(call.args[2][1] for call in transport.send.call_args_list) == DATA
  assert parts.spec.store.call_args.args[0].sha256 == SHA
  assert parts.progress.report.call_args.kwargs["code"] == "engine_ready"


def test_offline_jetson_prefetch_and_bad_bytes(parked, tmp_path):
  catalog.cache_path().write_bytes(feed(ROW))
  parked.put(bridge.MODEL_KEY, {"sha256": SHA})
  parts = Parts(bridge.adapter())
  parts.progress = Mock()
  run = ProvisioningRun(parts)
  with patch.object(parts.models, "model_dir", return_value=tmp_path), \
       patch("jetlink.openpilot.provision.server_fetches", return_value=True), \
       patch("urllib.request.urlopen", return_value=io.BytesIO(b"x" * len(DATA))), \
       patch("jetlink.openpilot.models.Models._fetch_once", side_effect=models.VerifyError("bad mirror")):
    run.without_jetson()
    assert run.fetch_failed
    assert not parts.models.model_path(parts.models.selected_model()).exists()
    assert not parts.spec.engine_ready_for(SHA)
