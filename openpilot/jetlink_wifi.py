"""One active Wi-Fi profile, sent only by the parked USB provisioning worker."""
import base64
import hashlib
import json
import re

from openpilot.jetlink_adapter import USB_KEY, WIFI_KEY, WIFI_STATUS

LABELS = {"search": "finding Jetson", "confirm": "confirm Jetson", "paired": "paired", "sent": "sent",
          "missing": "connect Wi-Fi", "unsupported": "WPA2/3 only", "different": "different Jetson",
          "upgrade": "update server", "failed": "retry", "busy": "Jetson busy"}


def permitted(op):
  return op.get(USB_KEY) is True and op.get("IsOffroad") is True


def state(op):
  config, status = op.get(WIFI_KEY), op.get(WIFI_STATUS)
  if not isinstance(config, dict) or not (config.get("pair") is True or re.fullmatch("[0-9a-f]{64}", str(config.get("peer")))):
    config = {}
  if not isinstance(status, dict) or not isinstance(status.get("state"), str):
    status = {}
  return config, status


def select(op, peer=None):
  """None requests a public fingerprint, an empty string disables sharing."""
  if not permitted(op):
    return False
  if peer == "":
    op.remove(WIFI_KEY)
    op.remove(WIFI_STATUS)
    return True
  if peer:
    config, status = state(op)
    if config.get("pair") is not True:
      return False
    if not (re.fullmatch("[0-9a-f]{64}", peer) and isinstance(status, dict) and status.get("peer") == peer and status.get("state") == "confirm"):
      return False
  op.put(WIFI_STATUS, {"state": "paired" if peer else "search"}, block=True)
  config = {"pair": True} if peer is None else {"peer": peer}
  op.put(WIFI_KEY, config, block=True)
  return True


def active_profile():
  # Use D-Bus directly. Never put a PSK in a command line, file, log or Params.
  from jeepney import DBusAddress, new_method_call
  from jeepney.io.blocking import open_dbus_connection
  from jeepney.low_level import MessageType
  from jeepney.wrappers import Properties

  nm = "org.freedesktop.NetworkManager"
  wifi = "802-11-wireless"
  security = wifi + "-security"
  with open_dbus_connection(bus="SYSTEM") as bus:
    def request(msg):
      reply = bus.send_and_get_reply(msg, timeout=2)
      if reply.header.message_type != MessageType.method_return:
        raise RuntimeError("NetworkManager request failed")
      return reply.body[0]

    def prop(address, key):
      return request(Properties(address).get(key))[1]

    manager = DBusAddress("/org/freedesktop/NetworkManager", bus_name=nm, interface=nm)
    for path in prop(manager, "ActiveConnections"):
      active = DBusAddress(path, bus_name=nm, interface=nm + ".Connection.Active")
      if prop(active, "Type") != wifi or prop(active, "State") != 2:
        continue
      conn = DBusAddress(prop(active, "Connection"), bus_name=nm, interface=nm + ".Settings.Connection")
      settings = request(new_method_call(conn, "GetSettings"))
      wireless = settings[wifi]
      if wireless.get("mode", ("s", "infrastructure"))[1] != "infrastructure":
        continue
      kind = settings.get(security, {}).get("key-mgmt", ("s", ""))[1]
      if kind not in ("wpa-psk", "sae"):
        return "unsupported"
      ssid = bytes(wireless["ssid"][1])
      if not 1 <= len(ssid) <= 32:
        return "unsupported"
      secret = request(new_method_call(conn, "GetSecrets", "s", (security,)))[security]["psk"][1]
      if prop(active, "State") != 2 or not secret:
        return "missing"
      return {"ssid": ssid.hex(), "security": kind, "psk": secret, "hidden": wireless.get("hidden", ("b", False))[1]}
  return "missing"


def seal(public, challenge, profile):
  from cryptography.hazmat.primitives import hashes, serialization
  from cryptography.hazmat.primitives.asymmetric.x25519 import X25519PrivateKey, X25519PublicKey
  from cryptography.hazmat.primitives.ciphers.aead import ChaCha20Poly1305
  from cryptography.hazmat.primitives.kdf.hkdf import HKDF

  sender = X25519PrivateKey.generate()
  header = sender.public_key().public_bytes(serialization.Encoding.Raw, serialization.PublicFormat.Raw)
  shared = sender.exchange(X25519PublicKey.from_public_bytes(public))
  key = HKDF(hashes.SHA256(), 32, challenge, b"ssikssik-wifi-v1").derive(shared)
  data = json.dumps(profile, ensure_ascii=False, separators=(",", ":")).encode()
  sealed = ChaCha20Poly1305(key).encrypt(challenge[:12], data, header + public)
  return base64.b64encode(header + sealed).decode("ascii")


def sync(op, client, hello, stopped):
  # No Wi-Fi or crypto imports on the inference path or for an unpaired host.
  config, _ = state(op)
  if not config or not permitted(op) or stopped():
    return

  def current():
    return not stopped() and permitted(op) and config == op.get(WIFI_KEY)

  def report(state, **kwargs):
    if current():
      op.put(WIFI_STATUS, {"state": state, **kwargs}, block=True)

  try:
    if hello.get("ssikssik_wifi") != 1:
      return report("upgrade")
    offer = client.wifi_exchange("offer")
    public = base64.b64decode(offer["key"], validate=True)
    challenge = bytes.fromhex(offer["challenge"])
    if len(public) != 32 or len(challenge) != 16:
      return report("failed")
    peer = hashlib.sha256(public).hexdigest()
    if config.get("pair") is True:
      return report("confirm", peer=peer)
    if config.get("peer") != peer:
      return report("different")
    if not current():
      return
    profile = active_profile()
    if isinstance(profile, str):
      return report(profile)
    packet = seal(public, challenge, profile)
    if current():
      reply = client.wifi_exchange(packet)
      report("sent" if reply.get("queued") is True else "busy")
  except Exception:
    # Library errors can include D-Bus arguments. Never log them or break model preparation.
    report("failed")
