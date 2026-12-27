"""Built-in Jetlink choices plus validated local snapshots of compatible additions."""
from jetlink.openpilot.models import Models
from jetlink.registry.index import NetworkError, Pointer, RegistryError, VerifyError
from jetlink.registry.lfs import lfs_download
from jetlink.spec import (LS2_A0_SHA, LS2_BYTES, LS2_L10B_SHA, LS2_SHAS, N16_BYTES, N16_KR5_SHA, N16_KR8_SHA, N16_SHA,
                          N16_SHAS, N16_T6W5_BYTES, N16_T6W5_SHA, PARALLAX_BYTES, PARALLAX_SHA)
from openpilot.jetlink_catalog import additions
from openpilot.common import model_policy
from openpilot.jetlink_adapter import MODEL_KEY, NEXT_MODEL_KEY, USB_KEY, park

FAIRY = "be6030a8b0c6a5a0d8b77675c6f1bd652ccfc32c818fbb914b2bc4a8799345b7"
SPRINGBOCK = "833d8f965c5db6dcfdf4ef6a5ac29e1470283b3e10bb6c0fd9094c3cca5b6432"
# V4.2.25 runs on the comma. The V3 camera graph and its cached engine stay on the v3.5 pin.
PARALLAX_URL = "https://upload.shind0.synology.me/models/carrot-parallax-v35-74830595ed4276e9/big_driving_supercombo.onnx"
PARALLAX_ENTRY = ("Springbok + Parallax V4.2.25", PARALLAX_BYTES, PARALLAX_URL)
ETCW = "613f7910e59f3053c98a8656da8fe65b0a82d203f744e9926f2033b31c662d4a"
ETCW_URL = ("https://huggingface.co/datasets/sunnypilot/sunnypilot_models_v1/resolve/main/models/onnx/"
            "ETCW%20Driving%20%28November%2021%2C%202026%29/big_driving_supercombo.onnx")
BEHAVIOR_SOURCE = "ef60867c007aae2da342f84fb5689e2801a1ff9affacecb32acd9f0a89614332"
_BEHAVIOR_OFFSET = 767_063_594
BEHAVIOR = "8850f52401a6a70d0e4666dc0f2040d25fb1c331c87971bd7d659569406b9061"


def _kr_export(share: str) -> str:
  # Model links published in Jetlink carrot .71, .87 and .94. The cache verifies the full SHA-256.
  return f"https://lunabox.myqnapcloud.com/share.cgi?ssid={share}&fid={share}&open=normal&ep="


# zoompilot/jetlink-model-index index/v1.json, 2026-12-11. Key by the actual engine SHA.
# A missing export means the original is served by content hash from comma LFS.
MODEL_GROUPS: dict[str, dict[str, tuple[str, int, str | None]]] = {
  "Nov - Dec": {
    FAIRY: ("Fairy Tale v1.1", 766137036, "3f1a78e6-9a79-4d85-b796-1cd573bd5a3a/32768"),
    "d2523a08c8228028358d260368f28c69afbf2b9210a32df4e9afcacb9b528737": ("Fairy Tale 2 (PR)", 749774001, "2e54b310-8aec-4921-940d-050e97d73506/24576"),
    "bc125a9af33033ded89ac1886e27dbbe296da285275b2eb8fc0b5edb35b56c41": ("Fairy Tale", 766137036, "e0623b24-06b0-46e7-9f2b-79d38cfea203/32768"),
    "4372a461bf5f28e4b85d9e9c9606f7c4d20430e195e4bba87b3db7d76c1f776d": ("Impala", 766137036, "c5a2b4de-7dd6-407d-bb01-051c67e1716e/24576"),
    "833d8f965c5db6dcfdf4ef6a5ac29e1470283b3e10bb6c0fd9094c3cca5b6432": ("Springbok", 766137036, "96459b27-133d-440c-9c50-3eb0f95bcb58/32768"),
    "4eca9a8288968bf0a7d2e0d783b2d4cf02438ed189b06d25380872f06ec7c772": ("Warthog", 766224136, "f835f455-7196-4230-b07e-b2108db6ffb5/24576"),
    ETCW: ("ETCW Driving", 768748828, ETCW_URL),
    BEHAVIOR: ("Behavior Conditioning", 767337190, "2830994e-d7c2-4b46-83df-48d01d2efcd3/24576"),
    "909a140019050a9d7f00db22dd4f4085928d2af9474a82244672ddab964f95a8": ("Light Speed 2", 768749892, "ea2f516f-f758-42be-a245-913bb818a64f/32768"),
  },
  "N16": {
    N16_SHA: ("N16 Nav", N16_BYTES, "96244b1f-6c4e-4adc-848d-eccd0b44b182/12800"),
    N16_KR5_SHA: ("N16 KR v5", N16_BYTES, _kr_export("ec8b9abb6b5d427b9989c723c326d71e")),
    N16_KR8_SHA: ("N16 KR v8", N16_BYTES, _kr_export("457bbc977e3342c3bb6688927c638312")),
    N16_T6W5_SHA: ("N16 KR T6w5 (v9)", N16_T6W5_BYTES, _kr_export("a23dac96ecbe45f5b3a3d7dbb420dd3f")),
  },
  "LS2 Nav": {
    LS2_A0_SHA: ("LS2 Nav v2 A0", LS2_BYTES, _kr_export("4548806a63b5447f9674e6365772b5b2")),
    LS2_L10B_SHA: ("LS2 Nav L10B", LS2_BYTES, _kr_export("bee3c7ad1c6a4db595ee257c8c4dadcb")),
  },
  "Sep - Oct": {
    "6274eb4a3f3eb7ad1ab341d222bbba2ba709b06645dbbd15ac4971d6cb22ab21": ("Light Speed v1.1", 792305602, "f22b8b34-0983-4185-a453-a87b73798d61/16384"),
    "35976b11be3904eb78e32f7dc55a6abf8e9433ac5aa391a1998f1e9ce001b199": ("Flip Flop", 768750198, "1365126a-e71e-4778-be00-8ab92dc82c09/12864"),
    "ceb38c593005b3338aee4ca057d5ad9ee64c58f8fdba0b41641a9d4cc6c36e36": ("Train Track", 792467570, "6b5b705f-4a05-4f30-9c37-9c51b8dc5ffc/12800"),
    "87fe86ca0813c099efddf9173ba503be2e40ea4c5362c36812a44141f4cb07d4": ("Mountain Dew", 792430559, "8d736683-fed4-4e48-96fd-eae5d9d5bc56/12864"),
    "404a18cfd86d29637d20c697dfde245bb47c666ae016730ab674c65f4d1e1aa4": ("Cinque Terre v3", 766354845, "f78ed37d-afad-4dbc-8050-40ea885eedde/12864"),
    "09d080f36965bb2a0790500452bd328aa03c484d0222aa79d1ad9f021a522aec": ("Cinque Terre v2", 766040736, None),
    "e8d821733be15ebe9e27498bc27ad8bbbd741980ece37d77f377294010b8ff28": ("Cinque Terre", 765950064, None),
  },
  "BMRLNAP": {
    "f3669cb7c8a9a8a13fcd6a8575958dd09a9ec76d9c9072ccdc76fad7cfa3a28d": ("BMRLNAP v6", 765955335, None),
    "a086d5249fc308bb73993d1e64630c669d4c7df5bde85f42ad61902543648525": ("BMRLNAP v4", 765953504, None),
    "9ef28165590af9be949230a36336e6d578bc656798e3d17c86656a2105460bea": ("BMRLNAP v3", 1757861459, None),
    "6afb28d58bfa7d7639832db8a61ff9209ef704ce1a9de2cdc20dd9004ec42bec": ("BMRLNAP v2", 1757861459, None),
    "57a3bf0c312dbf14c054b8f7f9282d1bc9216b44476f2c842c18bb9bca0a41f8": ("BMRLNAP", 1764417969, None),
  },
  "Jul - Aug": {
    "3913109713cc782bdb001550a519f1fc6b36dbc7ade1cf6126622f044ff6adfb": ("Sad", 766082665, None),
    "ae90227c1ba51d325a006e95c7c231c988198864a7b59fd1b62b2cc485d176f3": ("Happy Birthday", 1757855836, None),
    "dcd96339cae7ca50a04377be1edd9574d9cba1cbec5ab91b142d77bd5248d6b9": ("I Desire", 1757087312, None),
    "1c90cac0bb2b8f25940b3cca3be41704b90a42857fc9e735b7df1d6983ae2554": ("TTTTFBRLM", 1757101084, None),
    "62345fa8406e318599cb62a8dccc3eb4f7e4cd6750638f2dcf7075c42798cf34": ("Tee Time", 1757103461, None),
    "a501760a9d1d5fef0eab2b8c5d122d06124fc26dc8e0782e0aa94b82a208f0ff": ("Lebowski", 1757355221, None),
  },
  "Archive": {
    "1563b85f6bd00d9e2edf50bdb69646f0d95d5ac0f218d5abe3fe54a13427d71b": ("ResAction", 792485215, None),
    "1791d5940b2c048d0639813426dd2cf1d6f2a6727ed51e17c8bcea8bbe754123": ("TGC", 765950064, None),
    "10926f2c0911821ca0e72439c1c3bf3ec11f0a08789aa14b7ee8f25379b2afa4": ("Be Right Here", 1753235978, None),
    "6fee5937923c74848df4a63f6239eb6331c6274dd4bdb7a5d6ec0388a8b543d5": ("Queue 6fee5937", 766018462, None),
    "471f372751d5931e939320c211e35b7255f8fa8015125b3b3fd48ef43020257e": ("Combined 471f3727", 195490097, None),
  },
  "Exports": {
    # The first two export paths now serve newer bytes. Fetch the original by SHA.
    "1855f69bc25badbae458dc557b1887bb14499eb04bfd1f2d8636a48af7cb3ed0": ("Export 1855f69b", 749637338, None),
    "1cfd2c45353d876b5b257b24d77537de58ab90a44ae595f15b1f64b6ea3fd770": ("Export 1cfd2c45", 792542056, None),
    "c392ba1aa1b4b89e850366024fa6c1beac1f1fdc3a7182e3c3b0234c55e08eeb": ("Export c392ba1a", 792487890, "870a4823-d2ec-4b9a-8015-b947e9901fc7/12864"),
    "c7b300083b8dd6ce17545ef52edb6b577e3a805e6372f9f9343090604690242f": ("Export c7b30008", 766320181, "1a421175-db71-4e3d-9d62-e2166421b02b/12864"),
    "350a47ea36e554fb71634c7361b2c2a2a3da07ecb211a4c6cff3d2c3013d1d82": ("Export 350a47ea", 69671018, "26ada517-d522-4c97-b358-c91c34bf40b1/16384"),
  },
}
MODELS = {sha: entry for group in MODEL_GROUPS.values() for sha, entry in group.items()}
# Exports only on a private share: the comma downloads and uploads them over USB.
COMMA_UPLOADS = frozenset((BEHAVIOR, ETCW, N16_T6W5_SHA, *LS2_SHAS))


def _bind_behavior(source, dest, should_stop):
  """Bind openpilot cb734f8b17's default once, without an ONNX runtime on the comma."""
  import hashlib

  # In this exact, verified export, replace GraphProto.input (11) with an equal-size
  # GraphProto.initializer (5). TensorProto FLOAT[1,1] = 1.0, padded only in doc_string.
  # No weights, graph lengths, frame layout or server changes. Pin the result separately.
  initializer = (b'*\xd8\x01\x08\x01\x08\x01\x10\x01"\x04\x00\x00\x80?B\rbehavior_condb\xba\x01'
                 + b'ssikssik-pilot: behavior_cond fixed at the upstream default 1.0 for Jetlink.'.ljust(186))
  with source.open("r+b") as f:
    f.seek(_BEHAVIOR_OFFSET)
    if f.read(18) != b'Z\xd8\x01\n\rbehavior_cond':
      raise VerifyError("unexpected behavior_cond input")
    f.seek(_BEHAVIOR_OFFSET)
    f.write(initializer)
    f.seek(0)
    digest = hashlib.sha256()
    while chunk := f.read(4 << 20):
      if should_stop and should_stop():
        raise RegistryError("download stopped")
      digest.update(chunk)
    if digest.hexdigest() != BEHAVIOR:
      raise VerifyError("unexpected behavior model hash")
  return source.replace(dest)


def model_groups():
  extra = additions()
  return {"신규 모델": extra, **MODEL_GROUPS} if extra else MODEL_GROUPS


def available_models():
  return {**MODELS, **additions()}


def parallax_requested(params) -> bool:
  try:
    return int(params.get_int("SsikssikCruiseMode")) in (1, 2, 3)
  except Exception:
    return False


def base_sha(sha: str | None) -> str | None:
  return SPRINGBOCK if sha == PARALLAX_SHA else sha


def effective_sha(params, sha: str) -> str:
  base = base_sha(sha)
  if base == SPRINGBOCK and (parallax_requested(params) or params.get("JetlinkOrinNooV8") is True):
    return PARALLAX_SHA
  return base


def lookup(sha):
  if sha == PARALLAX_SHA:
    return PARALLAX_ENTRY
  if isinstance(sha, str):
    return MODELS.get(sha) or additions().get(sha)
  return None


def selected_sha(params) -> str:
  slot = params.get(MODEL_KEY)
  sha = slot.get("sha256") if isinstance(slot, dict) else None
  if sha == PARALLAX_SHA:
    return PARALLAX_SHA
  return model_policy.jetlink_sha(slot, MODELS, additions, FAIRY)


def n16_selected(params) -> bool:
  return selected_sha(params) in N16_SHAS


def requested_sha(params) -> str | None:
  request = params.get(NEXT_MODEL_KEY)
  sha = request.get("sha256") if isinstance(request, dict) else None
  if sha == PARALLAX_SHA:
    return PARALLAX_SHA
  return model_policy.jetlink_sha(request, MODELS, additions)


def choose_model(params, sha: str) -> bool:
  from openpilot.common.big_model_catalog import boot_id
  if not model_policy.may_schedule(bool(lookup(sha)), params, USB_KEY):
    return False
  current = selected_sha(params)
  params.put(NEXT_MODEL_KEY, {"sha256": sha, "boot": boot_id()})
  if effective_sha(params, sha) == current:
    # Re-selecting an unprepared model must wake the worker even without a slot change.
    park.request()
  return True


class DrivingModels(Models):
  local_selection = True

  # The local selector owns this slot. Never overwrite it with another host's last pick.
  def orin_noo_s2b(self):
    return self.op.get("JetlinkOrinNooS2b") is True

  def orin_noo_v8(self):
    return selected_sha(self.op) == PARALLAX_SHA and self.op.get("JetlinkOrinNooV8") is True

  def selected_model(self):
    sha = selected_sha(self.op)
    name, size, _ = lookup(sha)
    # The comma supplies new exports by USB even if the Jetson has internet but lacks their catalog.
    return {"oid": sha, "name": name, "size": size, "ref": None, "server_fetch": sha in MODELS and sha not in COMMA_UPLOADS}

  def adopt(self):
    pass

  def hello_pick(self):
    # ENGINE_REQ carries the exact hash, including for a server without a catalog.
    return None

  def name_for(self, oid):
    return row[0] if (row := lookup(oid)) else super().name_for(oid)

  def _fetch_once(self, pointer, dest, progress, should_stop):
    export = lookup(pointer.oid)[2]
    if pointer.oid == BEHAVIOR:
      # Only publish the bound file. Interrupted network transfers keep their .part.
      source = dest.with_suffix(".source")
      try:
        self._download(Pointer(BEHAVIOR_SOURCE, pointer.size), source, export, progress, should_stop)
        return _bind_behavior(source, dest, should_stop)
      finally:
        source.unlink(missing_ok=True)
    return self._download(pointer, dest, export, progress, should_stop)

  def _download(self, pointer, dest, export, progress, should_stop):
    if export is None:
      return super()._fetch_once(pointer, dest, progress, should_stop)
    if export.startswith("https://"):
      return lfs_download(export, pointer, dest, progress=progress, should_stop=should_stop)
    url = f"https://huggingface.co/commaai/openpilot_driving_models/resolve/main/{export}/big_driving_supercombo.onnx"
    try:
      return lfs_download(url, pointer, dest, progress=progress, should_stop=should_stop)
    except (NetworkError, VerifyError):
      if pointer.oid != N16_SHA:
        return super()._fetch_once(pointer, dest, progress, should_stop)
      url = "https://upload.shind0.synology.me/models/comma4-big-nav-n16-96244b1f/big_driving_supercombo.onnx"
      return lfs_download(url, pointer, dest, progress=progress, should_stop=should_stop)
