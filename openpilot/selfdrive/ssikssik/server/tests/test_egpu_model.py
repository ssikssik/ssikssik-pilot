import asyncio
import importlib.util
import json
from pathlib import Path
from types import SimpleNamespace

import pytest

from openpilot.selfdrive.modeld.big_model_status import write_big_model_status


@pytest.fixture
def feature(monkeypatch, tmp_path):
  spec = importlib.util.spec_from_file_location(
    "openpilot.selfdrive.ssikssik.server.features.egpu_model_test",
    Path(__file__).parents[1] / "features/egpu_model.py",
  )
  module = importlib.util.module_from_spec(spec)
  spec.loader.exec_module(module)
  monkeypatch.setattr(module, "model_cache_dir", lambda: tmp_path)
  monkeypatch.setattr(module, "active_manifest", lambda: SimpleNamespace(model_id="old-model", sha256="a" * 64, size=100))
  monkeypatch.setattr(module, "active_model_compiled", lambda: True)
  return module


def payload(feature, engaged=False):
  return feature.build_status_payload(SimpleNamespace(get_bool=lambda key: key == "UsbGpuHardwareSeen" or (key == "IsEngaged" and engaged)))


@pytest.mark.parametrize('state,expected', [('waiting', 'recovering'), ('recovering', 'recovering'),
                                         ('ready', 'recovery_ready'), ('stopped', 'recovery_stopped')])
def test_live_recovery_status_overrides_old_failure_without_offering_reboot(feature, monkeypatch, state, expected):
  monkeypatch.setattr(feature, 'read_egpu_recovery', lambda: {'state': state, 'attempts': 1})
  params = SimpleNamespace(get_bool=lambda key: key in ('UsbGpuHardwareSeen', 'UsbGpuStartupFailed'))
  result = feature.build_status_payload(params)
  assert result['state'] == expected and result['error_code'] is None
  assert not result['can_restart'] and not result['active']


def test_active_gpu_wins_over_recovery_status(feature, monkeypatch):
  monkeypatch.setattr(feature, 'read_egpu_recovery', lambda: {'state': 'ready'})
  params = SimpleNamespace(get_bool=lambda key: key in ('UsbGpuHardwareSeen', 'UsbGpuActive'))
  result = feature.build_status_payload(params)
  assert result['active'] and result['recovery'] == {}


@pytest.mark.parametrize("state", ["checking", "downloading", "verifying", "compiling", "error"])
@pytest.mark.parametrize("sha", ["a" * 64, "b" * 64])
def test_update_phase_is_not_hidden_by_compiled_model(feature, tmp_path, state, sha):
  write_big_model_status(tmp_path, state, model_id="updating-model", sha256=sha,
                         downloaded_bytes=0, total_bytes=200, detail="current update")
  result = payload(feature)
  assert result["state"] == state
  assert result["model_id"] == "updating-model"
  assert result["sha256"] == sha
  assert result["compiled"] is False
  assert result["downloaded_bytes"] == 0
  assert result["total_bytes"] == 200
  assert result["progress"] == 0
  assert result["detail"] == "current update"
  assert result["can_restart"] is (state == "error" and sha == "a" * 64)


def test_downloading_model_becomes_ready_then_compiled(feature, monkeypatch, tmp_path):
  new = SimpleNamespace(model_id="new-model", sha256="b" * 64, size=200)
  write_big_model_status(tmp_path, "downloading", model_id=new.model_id, sha256=new.sha256,
                         downloaded_bytes=50, total_bytes=200)
  result = payload(feature)
  assert (result["state"], result["progress"], result["compiled"], result["can_restart"]) == ("downloading", 25, False, False)

  # Verification finishes before the downloader replaces its status record.
  monkeypatch.setattr(feature, "active_manifest", lambda: new)
  monkeypatch.setattr(feature, "active_model_compiled", lambda: False)
  write_big_model_status(tmp_path, "verifying", model_id=new.model_id, sha256=new.sha256,
                         downloaded_bytes=200, total_bytes=200)
  assert payload(feature)["state"] == "verifying"
  write_big_model_status(tmp_path, "ready", model_id=new.model_id, sha256=new.sha256,
                         downloaded_bytes=200, total_bytes=200)
  result = payload(feature)
  assert (result["state"], result["progress"], result["compiled"], result["can_restart"]) == ("ready", 100, False, True)
  assert payload(feature, engaged=True)["can_restart"] is False
  write_big_model_status(tmp_path, "waiting_for_ignition", model_id=new.model_id, sha256=new.sha256)
  assert payload(feature)["state"] == "waiting_for_ignition"
  write_big_model_status(tmp_path, "compiling", model_id=new.model_id, sha256=new.sha256)
  assert payload(feature)["can_restart"] is False
  monkeypatch.setattr(feature, "active_model_compiled", lambda: True)
  assert payload(feature)["state"] == "compiling"
  write_big_model_status(tmp_path, "compiled", model_id=new.model_id, sha256=new.sha256)
  result = payload(feature)
  assert (result["state"], result["compiled"], result["can_restart"]) == ("compiled", True, False)


@pytest.mark.parametrize("state", ["ready", "waiting_for_ignition", "compiled"])
def test_other_models_status_cannot_offer_compilation(feature, tmp_path, state):
  write_big_model_status(tmp_path, state, model_id="new-model", sha256="b" * 64)
  result = payload(feature)
  assert result["state"] == "checking"
  assert result["compiled"] is False
  assert result["can_restart"] is False
  assert result["downloaded_bytes"] == 0
  assert result["total_bytes"] == 0


def test_missing_compiled_artifact_downgrades_saved_compiled_status(feature, monkeypatch, tmp_path):
  write_big_model_status(tmp_path, "compiled", model_id="old-model", sha256="a" * 64)
  monkeypatch.setattr(feature, "active_model_compiled", lambda: False)
  result = payload(feature)
  assert (result["state"], result["compiled"], result["can_restart"]) == ("ready", False, True)


def test_unidentified_update_does_not_borrow_old_model_details(feature, tmp_path):
  write_big_model_status(tmp_path, "checking")
  result = payload(feature)
  assert result["state"] == "checking"
  assert result["model_id"] is None
  assert result["sha256"] is None
  assert result["total_bytes"] == 0
  assert result["compiled"] is False


def test_no_status_uses_verified_active_model(feature):
  result = payload(feature)
  assert result["model_id"] == "old-model"
  assert result["state"] == "compiled"
  assert result["compiled"] is True
  assert result["progress"] == 100


def test_card_hidden_without_egpu_history(feature):
  assert feature.build_status_payload(SimpleNamespace(get_bool=lambda _key: False)) == {"ok": True, "available": False}


@pytest.mark.parametrize('state', ['waiting_for_network', 'installing'])
def test_auto_delivery_explains_failure_without_requesting_reboot(feature, tmp_path, state):
  write_big_model_status(tmp_path, state, sha256='a' * 64, error_code='dns', detail='resolver unavailable',
                         retry_count=2, retry_in_seconds=30)
  result = payload(feature)
  assert result['state'] == state
  assert result['error_code'] == 'dns' and result['retry_in_seconds'] == 30
  assert not result['can_restart']


def test_installed_runtime_is_not_claimed_to_be_running(feature, tmp_path):
  write_big_model_status(tmp_path, 'installed', sha256='a' * 64)
  result = payload(feature)
  assert result['state'] == 'installed' and result['compiled']
  assert not result['active'] and not result['can_restart']


def test_runtime_failure_overrides_stale_successful_installation(feature, tmp_path):
  write_big_model_status(tmp_path, 'compiled', sha256='a' * 64)
  result = feature.build_status_payload(SimpleNamespace(get_bool=lambda k: k in {'UsbGpuHardwareSeen', 'UsbGpuStartupFailed'}))
  assert result['state'] == 'error' and result['error_code'] == 'runtime'


def test_current_failure_explained_but_never_overrides_active_gpu(feature, monkeypatch):
  monkeypatch.setattr(feature, 'current_failure', lambda *args: {'error_code': 'timeout', 'worker': {'stage': 'output_read'}})
  flags = {'UsbGpuHardwareSeen', 'UsbGpuStartupFailed'}
  params = SimpleNamespace(get_bool=lambda key: key in flags)
  result = feature.build_status_payload(params)
  assert result['error_code'] == 'timeout' and result['detail'] == 'Last worker stage: output_read'
  flags.add('UsbGpuActive')
  result = feature.build_status_payload(params)
  assert result['active'] and result['error_code'] != 'timeout'


@pytest.mark.parametrize('marker', [False, True])
def test_rejected_model_never_offers_ineffective_compile_restart(feature, tmp_path, marker):
  write_big_model_status(tmp_path, 'error', sha256='a' * 64, error_code='rejected' if not marker else 'runtime')
  if marker:
    folder = tmp_path / 'precompiled' / ('a' * 64)
    folder.mkdir(parents=True)
    (folder / 'rejected').write_text('a' * 64)
  assert not payload(feature)['can_restart']


def test_compile_restart_rejects_blocked_model_without_reboot(feature, monkeypatch, tmp_path):
  writes = []
  params = SimpleNamespace(get_bool=lambda key: key == 'UsbGpuHardwareSeen', put_bool=lambda *args: writes.append(args))
  monkeypatch.setattr(feature, 'HAS_PARAMS', True)
  monkeypatch.setattr(feature, 'Params', lambda: params)
  write_big_model_status(tmp_path, 'error', sha256='a' * 64, error_code='rejected')
  assert asyncio.run(feature.api_compile_restart(None)).status == 409
  assert not writes


def test_diagnostic_download_preserves_original_failure_after_reboot(feature, tmp_path):
  folder = tmp_path / 'precompiled' / ('a' * 64)
  folder.mkdir(parents=True)
  (folder / 'installed.json').write_text(json.dumps({'pickle': {'sha256': 'b' * 64}}))
  failure = {'pickle_sha256': 'b' * 64, 'boot_id': 'yesterday', 'rejected': True,
             'phase': 'inference', 'error': 'ValueError: invalid precompiled model output'}
  (folder / 'last_failure.json').write_text(json.dumps(failure | {'unrelated_private_data': 'do not export'}))
  response = asyncio.run(feature.api_diagnostics(None))
  assert response.status == 200 and response.headers['Cache-Control'] == 'no-store'
  assert 'attachment' in response.headers['Content-Disposition']
  assert json.loads(response.text)['failure'] == failure
  (folder / 'installed.json').write_text(json.dumps({'pickle': {'sha256': 'c' * 64}}))
  assert asyncio.run(feature.api_diagnostics(None)).status == 404


@pytest.mark.parametrize('flag', [None, 'IsOnroad', 'IsEngaged', 'UsbGpuActive', 'UsbGpuLoading', 'no_offroad'])
def test_retry_api_schedules_only_offroad_without_deleting_evidence_or_rebooting(feature, monkeypatch, tmp_path, flag):
  from openpilot.selfdrive.modeld import egpu_rejection
  from openpilot.selfdrive.modeld.egpu_usb_wait import LIGHT_SPEED_RUNTIME_SHA
  monkeypatch.setattr(egpu_rejection, 'boot_identity', lambda: 'boot-now')
  folder = tmp_path / 'precompiled' / ('a' * 64)
  folder.mkdir(parents=True)
  (folder / 'installed.json').write_text(json.dumps({'pickle': {'sha256': 'a' * 64}, 'runtime': {'sha256': LIGHT_SPEED_RUNTIME_SHA}}))
  (folder / 'rejected').write_text('a' * 64)
  failure = {'pickle_sha256': 'a' * 64, 'rejected': True, 'boot_id': 'old', 'phase': 'boot_validation',
             'error': 'RuntimeError: AMD failed with -7\nRuntimeError: Device hang detected'}
  (folder / 'last_failure.json').write_text(json.dumps(failure))
  original = {p.name: p.read_bytes() for p in folder.iterdir()}
  flags = {'UsbGpuHardwareSeen', 'IsOffroad'}
  if flag == 'no_offroad':
    flags.remove('IsOffroad')
  elif flag:
    flags.add(flag)
  writes = []
  params = SimpleNamespace(get_bool=lambda key: key in flags, put_bool=lambda *args: writes.append(args))
  monkeypatch.setattr(feature, 'HAS_PARAMS', True)
  monkeypatch.setattr(feature, 'Params', lambda: params)
  class Request:
    async def json(self): return {'sha256': 'a' * 64}
  status = feature.build_status_payload(params)
  assert status['rejection']['reason'] == 'device_restart_required'
  assert status['rejection']['can_request'] == (flag is None)
  response = asyncio.run(feature.api_retry_verification(Request()))
  assert response.status == (200 if flag is None else 409)
  assert not writes
  assert all((folder / name).read_bytes() == data for name, data in original.items())
  assert (folder / egpu_rejection.REQUEST).exists() == (flag is None)
  if flag is None:
    assert feature.build_status_payload(params)['rejection']['retry_pending']


@pytest.mark.parametrize('body', [{'sha256': 'b' * 64}, {'sha256': '../../test'}, {}, [], {'sha256': 'a' * 64, 'force': True}])
def test_retry_api_rejects_stale_model_and_unexpected_payload(feature, monkeypatch, body):
  monkeypatch.setattr(feature, 'HAS_PARAMS', True)
  monkeypatch.setattr(feature, 'Params', lambda: None)
  class Request:
    async def json(self): return body
  assert asyncio.run(feature.api_retry_verification(Request())).status == 409


def test_rejection_cannot_be_attributed_to_another_downloading_model(feature, tmp_path):
  folder = tmp_path / 'precompiled' / ('a' * 64)
  folder.mkdir(parents=True)
  (folder / 'rejected').write_text('a' * 64)
  write_big_model_status(tmp_path, 'downloading', sha256='b' * 64)
  result = payload(feature)
  assert result['state'] == 'downloading' and not result['rejection']['blocked']

def test_library_only_allows_curated_selection_even_offroad(feature, monkeypatch, tmp_path):
  from openpilot.common import big_model_catalog as C
  monkeypatch.setenv('CARROT_BIG_MODEL_DIR', str(tmp_path))
  monkeypatch.setattr(C, 'boot_id', lambda: 'same-boot')
  C.freeze_boot()
  monkeypatch.setattr(feature, 'HAS_PARAMS', True)
  monkeypatch.setattr(feature, 'Params', lambda: SimpleNamespace(get=lambda key: None, get_bool=lambda key: key == 'IsOnroad'))
  class Request:
    def __init__(self, action, model): self.body = {'action': action, 'model': model}
    async def json(self): return self.body
  response = asyncio.run(feature.api_library(Request('select', 'flip-flop')))
  assert response.status == 200
  value = json.loads(response.body)['library']
  assert value['selected'] == 'flip-flop' and value['effective'] == 'n16' and value['reboot_required']
  assert asyncio.run(feature.api_library(Request('delete', 'md-v3'))).status == 409
  monkeypatch.setattr(feature, 'Params', lambda: SimpleNamespace(get=lambda key: None, get_bool=lambda key: key == 'IsOffroad'))
  assert asyncio.run(feature.api_library(Request('delete', 'n16'))).status == 409
  assert asyncio.run(feature.api_library(Request('delete', 'md-v3'))).status == 409
  assert asyncio.run(feature.api_library(Request('restore', 'md-v3'))).status == 409
  assert asyncio.run(feature.api_library(Request('select', '../../anything'))).status == 409


def test_library_maintenance_runs_off_request_thread_and_stops(feature, monkeypatch):
  from aiohttp import web
  calls = []
  monkeypatch.setattr(feature, 'maintain_library_once', lambda: calls.append('run'))
  app = web.Application()
  feature.register(app)
  assert feature.library_maintenance in app.cleanup_ctx
  async def run():
    context = feature.library_maintenance(app)
    await anext(context)
    for _ in range(100):
      if calls:
        break
      await asyncio.sleep(.01)
    assert calls == ['run']
    await context.aclose()
    await asyncio.sleep(.01)
    assert calls == ['run']
  asyncio.run(run())


def test_library_retired_entry_cannot_be_selected(feature, monkeypatch, tmp_path):
  from openpilot.common import big_model_catalog as C
  monkeypatch.setenv('CARROT_BIG_MODEL_DIR', str(tmp_path))
  models = C.catalog()
  models['md-v3']['retired'] = True
  monkeypatch.setattr(C, 'catalog', lambda: models)
  class Request:
    async def json(self): return {'action': 'select', 'model': 'md-v3'}
  assert asyncio.run(feature.api_library(Request())).status == 409
  assert not (tmp_path / 'selection.json').exists()


@pytest.mark.parametrize('key', ['cd210', 'cheddar', 'scarab', 'dtr6'])
def test_internal_choice_api_saves_pending_without_live_switch(feature, monkeypatch, tmp_path, key):
  from openpilot.common import big_model_catalog as C, internal_model_catalog as I
  monkeypatch.setenv('CARROT_BIG_MODEL_DIR', str(tmp_path))
  monkeypatch.setattr(C, 'boot_id', lambda: 'boot-test')
  I.freeze_boot()
  class Request:
    async def json(self): return {'action': 'select_internal', 'model': key}
  result = asyncio.run(feature.api_library(Request()))
  assert result.status == 200
  assert I.selected() == key
  assert I.effective_id() == 'scarab'


def test_jetlink_web_selection_matches_the_device_store(feature, monkeypatch, tmp_path):
  from jetlink.spec import NAV_SHAS
  from openpilot.common.params import Params
  from jetlink.spec import NAV_SHAS
  from openpilot.jetlink_adapter import DriveModelSelection
  from openpilot.jetlink_models import FAIRY, MODELS, N16_SHAS, USB_KEY, selected_sha
  params = Params(str(tmp_path))
  monkeypatch.setenv('CARROT_BIG_MODEL_DIR', str(tmp_path / 'models'))
  monkeypatch.setattr(feature, 'Params', lambda: params)
  monkeypatch.setattr(feature, 'HAS_PARAMS', True)

  def request(action, key):
    async def body():
      return {'action': action, 'model': key}
    return asyncio.run(feature.api_library(SimpleNamespace(json=body)))

  assert selected_sha(params) == FAIRY
  assert request('orin_usb', True).status == 409
  params.put_bool('IsOffroad', True)
  assert request('orin', next(iter(N16_SHAS))).status == 409
  assert request('orin_usb', True).status == 200
  assert params.get_bool(USB_KEY)
  session = DriveModelSelection()
  for sha in MODELS:
    active = selected_sha(params)
    response = request('orin', sha)
    assert response.status == 200
    data = json.loads(response.body)['library']
    assert [row[0] for row in data['orin_models']] == list(MODELS)
    assert set(data['orin_noo']) == NAV_SHAS
    assert data['orin_model'] == active
    assert (data['orin_next_model'] or active) == sha
    session.update(params, False)
    assert selected_sha(params) == sha
  assert len(N16_SHAS) == 4
  assert request('orin', 'unknown-model').status == 409
  params.put_bool('IsOffroad', False)
  assert request('orin', FAIRY).status == 409  # no known session
  params.put_bool('IsOnroad', True)
  session.update(params, True)
  active = selected_sha(params)
  assert active != FAIRY
  for requested in (FAIRY, active, FAIRY):
    data = json.loads(request('orin', requested).body)['library']
    assert data['orin_can_schedule'] and not data['orin_editable']
    assert data['orin_next_model'] == (requested if requested != active else None)
    session.update(params, True)
    assert data['orin_model'] == selected_sha(params) == active
  assert request('orin_usb', False).status == 409
  assert request('orin', 'unknown-model').status == 409
  session.update(params, False)
  assert selected_sha(params) == FAIRY


def test_offroad_maintenance_exposes_new_jetlink_choice(feature, monkeypatch, tmp_path):
  import io
  from openpilot import jetlink_catalog, jetlink_models
  from openpilot.common.params import Params
  params = Params(str(tmp_path))
  params.put_bool('IsOffroad', True)
  params.put_bool(jetlink_models.USB_KEY, True)
  monkeypatch.setenv('CARROT_BIG_MODEL_DIR', str(tmp_path / 'models'))
  monkeypatch.setattr(feature, 'Params', lambda: params)
  monkeypatch.setattr(feature, 'HAS_PARAMS', True)
  monkeypatch.setattr(jetlink_catalog, '_next_check', 0)
  sha = 'a' * 64
  rows = [{'sha': key, 'size': row[1]} for key, row in jetlink_models.MODELS.items()]
  rows.append({'sha': sha, 'name': 'Extra', 'size': 123, 'jetlink': 'standard-v1'})
  monkeypatch.setattr('urllib.request.urlopen', lambda *a, **kw: io.BytesIO(json.dumps(rows).encode()))
  feature.maintain_library_once()
  library = feature.jetson_library()
  assert [sha, 'Extra', sha] in library['orin_models']
  assert sha not in library['orin_noo']

  async def body():
    return {'action': 'orin', 'model': sha}

  result = asyncio.run(feature.api_library(SimpleNamespace(json=body)))
  assert result.status == 200
  assert json.loads(result.body)['library']['orin_next_model'] == sha


def test_jetlink_web_usb_in_park_and_after_shift(feature, monkeypatch, tmp_path):
  from openpilot import jetlink_park
  from openpilot.common.params import Params
  from openpilot.jetlink_adapter import USB_KEY

  params = Params(str(tmp_path))
  params.put_bool('IsOnroad', True)
  monkeypatch.setenv('CARROT_BIG_MODEL_DIR', str(tmp_path / 'models'))
  monkeypatch.setattr(feature, 'Params', lambda: params)
  monkeypatch.setattr(feature, 'HAS_PARAMS', True)
  for name in ('PARK', 'REQUEST', 'DONE'):
    monkeypatch.setattr(jetlink_park, name, tmp_path / name)
  monkeypatch.setattr(jetlink_park, 'in_park', lambda: True)

  def toggle(key):
    async def body():
      return {'action': 'orin_usb', 'model': key}
    return asyncio.run(feature.api_library(SimpleNamespace(json=body)))

  assert feature.jetson_library()['orin_editable']
  assert toggle(True).status == 200
  assert params.get_bool(USB_KEY) and jetlink_park.servicing()
  params.put('SsikssikJetlinkProgress', {'stage': 'build', 'frac': .65})
  assert feature.jetson_library()['orin_progress'] == 'build 65%'
  assert toggle(False).status == 200
  assert not params.get_bool(USB_KEY)
  monkeypatch.setattr(jetlink_park, 'in_park', lambda: False)
  assert not feature.jetson_library()['orin_editable']
  assert toggle(True).status == 409
  assert not params.get_bool(USB_KEY)


def test_jetlink_wifi_web_pairing(feature, monkeypatch):
  from aiohttp.test_utils import TestClient, TestServer
  from openpilot.jetlink_adapter import USB_KEY, WIFI_KEY, WIFI_STATUS
  from openpilot.selfdrive.ssikssik.server.services.params import filter_param_backup_values, set_param_value

  class Store(dict):
    def put(self, key, value, block=False):
      self[key] = value

    def remove(self, key):
      self.pop(key, None)

  store = Store(IsOffroad=True)
  peer = "a" * 64
  monkeypatch.setattr(feature, "HAS_PARAMS", True)
  monkeypatch.setattr(feature, "adapter", lambda: store)
  monkeypatch.setattr(feature.jetlink_park, "in_park", lambda: False)
  monkeypatch.setattr(feature.jetlink_park, "request", lambda: None)
  monkeypatch.setattr(feature.jetlink_wifi, "active_profile", lambda: pytest.fail("web must not access the Wi-Fi profile"))

  async def run():
    app = feature.web.Application()
    feature.register(app)
    # This test exercises HTTP only, without starting model maintenance.
    app.cleanup_ctx.clear()
    path = "/api/jetlink/wifi"
    async with TestClient(TestServer(app)) as client:
      origin = str(client.make_url("/").origin())

      async def post(action, fingerprint=None, expected=200, **extra):
        response = await client.post(path, headers={"Origin": origin}, json={"action": action, "peer": fingerprint, **extra})
        assert response.status == expected
        if expected == 200:
          return await response.json()

      assert (await client.post(path, json={"action": "find", "peer": None})).status == 403
      assert (await client.post(path, headers={"Origin": "https://example.invalid"}, json={"action": "find", "peer": None})).status == 403
      await post("find", expected=409)
      store[USB_KEY] = True
      await post("trust", peer, 409)
      await post("find", expected=400, ssid="unexpected")
      await post("invalid", expected=400)
      assert WIFI_KEY not in store
      assert (await post("find"))["state"] == "search"
      assert store[WIFI_KEY] == {"pair": True}
      store[WIFI_STATUS] = {"state": "confirm", "peer": peer, "extra": "must not be sent"}
      response = await client.get(path)
      assert response.headers["Cache-Control"] == "no-store"
      assert await response.json() == dict(enabled=True, editable=True, trusted=False, state="confirm", peer=peer)
      await post("trust", "b" * 64, 409)
      store["IsOnroad"] = True
      await post("trust", peer, 409)
      store["IsOffroad"] = False
      await post("trust", peer, 409)
      monkeypatch.setattr(feature.jetlink_park, "in_park", lambda: True)
      assert (await post("trust", peer))["trusted"]
      await post("trust", peer, 409)
      await post("find", expected=409)
      await post("sync", "b" * 64, 409)
      assert (await post("sync", peer))["state"] == "search"
      assert store[WIFI_KEY] == {"peer": peer, "retry": True}
      store[USB_KEY] = False
      await post("sync", peer, 409)
      store[USB_KEY] = True
      await post("stop", "b" * 64, 409)
      assert (await post("stop", peer))["state"] == "off"
      assert WIFI_KEY not in store and WIFI_STATUS not in store

  asyncio.run(run())
  assert filter_param_backup_values({WIFI_KEY: {}, WIFI_STATUS: {}}) == {}
  for key in (WIFI_KEY, WIFI_STATUS):
    with pytest.raises(ValueError, match="controlled internally"):
      set_param_value(key, {"peer": peer})


def test_model_popup_returns_last_usb_version_without_a_live_probe(feature, monkeypatch, tmp_path):
  from openpilot import jetlink_update as update
  from openpilot.jetlink_adapter import USB_KEY
  from openpilot.common.params import Params
  params = Params(str(tmp_path))
  params.put_bool(USB_KEY, True)
  op = SimpleNamespace(model_root=lambda: tmp_path)
  update.observe_version(op, update.TARGET)
  monkeypatch.setattr(feature, "adapter", lambda: op)
  monkeypatch.setattr(feature, "Params", lambda: params)
  monkeypatch.setattr(feature, "HAS_PARAMS", True)
  monkeypatch.setattr(feature, "jetlink_diagnostics", lambda: {"label": "jetSON"})
  result = json.loads(asyncio.run(feature.api_status(None)).text)
  assert result["library"]["orin_server"]["version"] == update.TARGET
  assert result["library"]["orin_server"]["state"] == "installed"
  params.put_bool(USB_KEY, False)
  assert "orin_server" not in feature.jetson_library()


@pytest.mark.parametrize('outcome', ['success', 'moving', 'failed'])
def test_manual_reconnect_one_shot_after_exhaustion(feature, monkeypatch, tmp_path, outcome, request):
  import tempfile
  import threading
  from openpilot.selfdrive.modeld.egpu_recovery import EgpuRecovery

  class Messages(dict):
    pass

  now = 101.
  sm = Messages(carState=SimpleNamespace(standstill=True, vEgo=0., steeringPressed=False),
                selfdriveState=SimpleNamespace(enabled=False, active=False),
                carControl=SimpleNamespace(enabled=False, latActive=False, longActive=False))
  sm.valid = sm.alive = dict.fromkeys(sm, True)
  sm.recv_time = dict.fromkeys(sm, now)
  model = object()
  task = SimpleNamespace(cancel=threading.Event(), done=threading.Event(), ready_at=None, take=lambda: model)
  (tmp_path / 'installed.json').write_text(json.dumps({'format': 'comma-generic-onnx'}))
  # UNIX socket names are limited to 104 bytes on macOS.
  directory = tempfile.TemporaryDirectory(dir='/tmp')
  request.addfinalizer(directory.cleanup)
  status = Path(directory.name) / 'r.json'
  budget = tmp_path / 'budget.json'
  budget.write_text('{"attempts":3,"stopped":true}')
  manager = EgpuRecovery(tmp_path / 'model.pkl', 1344, 760, clock=lambda: now, task_factory=lambda *_: task,
                         status_path=status, budget_path=budget)
  manager.stop('attempts_exhausted')
  monkeypatch.setattr(feature, 'STATUS', status)
  monkeypatch.setattr(feature, 'HAS_PARAMS', True)
  monkeypatch.setattr(feature, 'Params', lambda: SimpleNamespace(get_bool=lambda key: key == 'UsbGpuHardwareSeen'))
  monkeypatch.setattr(feature, 'read_egpu_recovery', lambda: {})

  def click():
    return asyncio.run(feature.api_reconnect(None)).status

  assert click() == 409
  manager.healthy_since, manager.last_publication = now - 4, now
  manager.tick(sm, True)
  assert click() == 202
  manager.tick(sm, True)
  assert manager.task is task and manager.manual and manager.attempts == 3
  assert click() == 409
  if outcome == 'failed':
    task.error = RuntimeError('bad probe')
    task.done.set()
    assert manager.tick(sm, True) is None and manager.state == 'stopped'
  elif outcome == 'moving':
    sm['carState'].standstill = False
    task.ready_at = now
    assert manager.tick(sm, True) is None and task.cancel.is_set()
  else:
    task.ready_at = now
    assert manager.tick(sm, True) is model
  assert json.loads(budget.read_text()) == {'attempts': 3, 'waits': 0, 'stopped': True}
