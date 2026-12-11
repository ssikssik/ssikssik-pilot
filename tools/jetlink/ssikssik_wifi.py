"""USB-only Jetlink helper. Only ciphertext on stdin, never a passphrase in argv."""
import base64
import fcntl
import hashlib
import json
import os
import re
import resource
import sys
import time
from pathlib import Path

from cryptography.hazmat.primitives import hashes, serialization
from cryptography.hazmat.primitives.asymmetric.x25519 import X25519PrivateKey, X25519PublicKey
from cryptography.hazmat.primitives.ciphers.aead import ChaCha20Poly1305
from cryptography.hazmat.primitives.kdf.hkdf import HKDF

STATE = Path("/var/lib/ssikssik-jetlink-wifi")
NM = "org.freedesktop.NetworkManager"
ROOT = "/org/freedesktop/NetworkManager"
PROFILE = "ssikssik Jetlink Wi-Fi"
WIFI = "802-11-wireless"


def identity():
  path = STATE / "identity"
  if not path.exists():
    key = X25519PrivateKey.generate()
    data = key.private_bytes(serialization.Encoding.Raw, serialization.PrivateFormat.Raw, serialization.NoEncryption())
    tmp = STATE / "identity.new"
    tmp.write_bytes(data)
    tmp.replace(path)
  return X25519PrivateKey.from_private_bytes(path.read_bytes())


def raw_public(key):
  return key.public_key().public_bytes(serialization.Encoding.Raw, serialization.PublicFormat.Raw)


def unseal(key, data):
  if not 96 <= len(data) <= 1056:
    raise ValueError
  challenge = bytes.fromhex(data[:32].decode("ascii"))
  packet = base64.b64decode(data[32:], validate=True)
  if len(challenge) != 16:
    raise ValueError
  header = packet[:32]
  shared = key.exchange(X25519PublicKey.from_public_bytes(header))
  secret = HKDF(hashes.SHA256(), 32, challenge, b"ssikssik-wifi-v1").derive(shared)
  profile = json.loads(ChaCha20Poly1305(secret).decrypt(challenge[:12], packet[32:], header + raw_public(key)))
  ssid = bytes.fromhex(profile["ssid"])
  kind, psk, hidden = profile["security"], profile["psk"], profile["hidden"]
  if not 1 <= len(ssid) <= 32 or kind not in ("wpa-psk", "sae") or not isinstance(hidden, bool):
    raise ValueError
  if not isinstance(psk, str) or "\0" in psk:
    raise ValueError
  if not (8 if kind == "wpa-psk" else 1) <= len(psk.encode()) <= 63:
    if kind != "wpa-psk" or not re.fullmatch("[0-9A-Fa-f]{64}", psk):
      raise ValueError
  return ssid, kind, psk, hidden


class Network:
  def __init__(self):
    import dbus
    self.dbus = dbus
    self.bus = dbus.SystemBus()
    self.manager = self.interface(ROOT, "")
    self.device = next(p for p in self.manager.GetDevices(timeout=3)
                       if self.prop(p, ".Device", "DeviceType") == 2 and self.prop(p, ".Device", "Managed"))

  def interface(self, path, suffix):
    return self.dbus.Interface(self.bus.get_object(NM, path, introspect=False), NM + suffix)

  def prop(self, path, suffix, name):
    proxy = self.bus.get_object(NM, path, introspect=False)
    return self.dbus.Interface(proxy, "org.freedesktop.DBus.Properties").Get(NM + suffix, name, signature="ss", timeout=3)

  def current(self):
    return self.prop(self.device, ".Device", "ActiveConnection")

  def connected(self, active, ssid):
    if active == "/" or self.prop(active, ".Connection.Active", "State") != 2:
      return False
    ap = self.prop(self.device, ".Device.Wireless", "ActiveAccessPoint")
    return ap != "/" and bytes(self.prop(ap, ".AccessPoint", "Ssid")) == ssid

  def saved_path(self, active):
    return self.prop(active, ".Connection.Active", "Connection") if active != "/" else "/"

  def begin(self, ssid, kind, psk, hidden):
    dbus = self.dbus
    profile = {
      "connection": {"id": PROFILE, "type": WIFI, "autoconnect": dbus.Boolean(True)},
      WIFI: {"mode": "infrastructure", "ssid": dbus.ByteArray(ssid), "hidden": dbus.Boolean(hidden)},
      WIFI + "-security": {"key-mgmt": kind, "psk": psk},
      "ipv4": {"method": "auto"}, "ipv6": {"method": "auto"},
    }
    path, active, _ = self.manager.AddAndActivateConnection2(
      profile, self.device, "/", {"persist": "memory"}, signature="a{sa{sv}}ooa{sv}", timeout=6)
    return path, active

  def settings(self, path):
    return self.interface(path, ".Settings.Connection")

  def wait(self, active, ssid):
    deadline = time.monotonic() + 18
    while time.monotonic() < deadline:
      if self.connected(active, ssid) and self.current() == active:
        return True
      if self.prop(active, ".Connection.Active", "State") >= 3:
        break
      time.sleep(0.4)
    return False

  def save(self, path):
    connection = self.settings(path)
    uuid = connection.GetSettings(timeout=3)["connection"]["uuid"]
    connection.Save(timeout=4)
    return str(uuid)

  def retire(self, uuid):
    path = self.interface(ROOT + "/Settings", ".Settings").GetConnectionByUuid(uuid, signature="s", timeout=3)
    info = self.settings(path).GetSettings(timeout=3)["connection"]
    if info["id"] == PROFILE and info["uuid"] == uuid and info["type"] == WIFI and path != self.saved_path(self.current()):
      self.settings(path).Delete(timeout=3)

  def rollback(self, path, active, previous):
    try:
      self.settings(path).Delete(timeout=3)
    finally:
      if previous != "/" and self.current() in ("/", active):
        self.manager.ActivateConnection(previous, self.device, "/", signature="ooo", timeout=4)


def apply(net, profile):
  old = net.current()
  if net.connected(old, profile[0]):
    return True
  previous = net.saved_path(old)
  marker = STATE / "managed"
  prior = marker.read_text() if marker.exists() else ""
  path, active = net.begin(*profile)
  saved = False
  try:
    if not net.wait(active, profile[0]):
      return False
    uuid = net.save(path)
    saved = True
  finally:
    if not saved:
      net.rollback(path, active, previous)
  tmp = STATE / "managed.new"
  tmp.write_text(uuid)
  tmp.replace(marker)
  if prior and prior != uuid:
    try:
      net.retire(prior)
    except Exception:
      pass  # The previous profile may have already been removed manually.
  return True


def main(command):
  resource.setrlimit(resource.RLIMIT_CORE, (0, 0))
  os.umask(0o077)
  STATE.mkdir(mode=0o700, exist_ok=True)
  with (STATE / "lock").open("a") as lock:
    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    key = identity()
    if command == "offer":
      sys.stdout.buffer.write(raw_public(key))
    elif command == "fingerprint":
      print(hashlib.sha256(raw_public(key)).hexdigest()[:12])
    elif command == "apply":
      profile = unseal(key, sys.stdin.buffer.read(1057))
      return 0 if apply(Network(), profile) else 1
    else:
      return 1
  return 0


if __name__ == "__main__":
  try:
    sys.exit(main(sys.argv[1]))
  except Exception:
    sys.exit(1)
