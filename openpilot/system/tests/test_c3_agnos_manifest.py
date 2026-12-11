import hashlib
import json
import subprocess

import pytest
from pathlib import Path

from openpilot.common.basedir import BASEDIR


TICI_DIR = Path(BASEDIR) / "openpilot/system/hardware/tici"


def _load_manifest(name: str) -> list[dict]:
  return json.loads((TICI_DIR / name).read_text(encoding="utf-8"))


def test_legacy_boards_keep_carrot_agnos_19_8_bluetooth_images() -> None:
  c3 = {partition["name"]: partition for partition in _load_manifest("agnos-tici.json")}
  legacy = {partition["name"]: partition for partition in _load_manifest("agnos-carrot.json")}

  assert c3["boot"]["hash_raw"] == "9d1c81ef890edf349e0919260a850ab5d1f95162fbd4b262cfcd52d92c0ac0b8"
  assert legacy["boot"]["hash_raw"] == "dccd7965346b0a87a9f64cb6be257f6bb5d3d0f368c8655085efc1e460527f5a"
  assert c3["boot"] != legacy["boot"]
  assert c3["system"] == legacy["system"]
  assert c3["system"]["hash_raw"] == "375c5d22335770ac08750660bb5b29a3331c550d6a9875b35f36b88af792ea44"
  assert "agnos-19.8-carrot-bt1" in c3["boot"]["url"]
  assert "agnos-19.8-carrot-bt1" in legacy["boot"]["url"]
  assert "agnos-19.8-carrot-bt1" in c3["system"]["url"]
  assert "alt" not in c3["system"]


def test_c3_manifest_preserves_proven_legacy_firmware() -> None:
  c3 = {partition["name"]: partition for partition in _load_manifest("agnos-tici.json")}
  expected_hashes = {
    "xbl": "6710967ca9701f205d7ab19c3a9b0dd2f547e65b3d96048b7c2b03755aafa0f1",
    "xbl_config": "63922cfbfdf4ab87986c4ba8f3a4df5bf28414b3f71a29ec5947336722215535",
    "abl": "32a2174b5f764e95dfc54cf358ba01752943b1b3b90e626149c3da7d5f1830b6",
    "aop": "21370172e590bd4ea907a558bcd6df20dc7a6c7d38b8e62fdde18f4a512ba9e9",
    "devcfg": "d7d7e52963bbedbbf8a7e66847579ca106a0a729ce2cf60f4b8d8ea4b535d620",
  }

  assert {name: c3[name]["hash_raw"] for name in expected_hashes} == expected_hashes


def test_comma_four_manifest_is_the_official_20_8_release():
  assert hashlib.sha256((TICI_DIR / "agnos.json").read_bytes()).hexdigest() == "71cdcf57409d967fa585c29ad9448483255b821e9cf85170dfc1c25fa49bc806"
  assert {part["name"] for part in _load_manifest("agnos.json")} == {"xbl", "xbl_config", "abl", "aop", "devcfg", "boot", "system"}


@pytest.mark.parametrize(("model", "version", "manifest"), [
  ("comma mici", "20.8", "agnos.json"), ("mici", "20.8", "agnos.json"),
  ("comma tici", "19.8-carrot-bt1", "agnos-tici.json"), ("c3", "19.8-carrot-bt1", "agnos-tici.json"),
  ("comma tizi", "19.8-carrot-bt1", "agnos-carrot.json"), ("", "19.8-carrot-bt1", "agnos-carrot.json"),
])
def test_boot_target(model, version, manifest):
  command = 'source ./launch_env.sh && agnos_for_board "$1" && echo "$AGNOS_VERSION $AGNOS_MANIFEST"'
  result = subprocess.check_output(["bash", "-c", command, "--", model], cwd=BASEDIR, text=True)
  assert result.split() == [version, manifest]
