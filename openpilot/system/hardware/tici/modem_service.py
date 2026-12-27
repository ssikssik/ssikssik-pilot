"""Turn cellular data off for the modem daemon AGNOS runs as a system service.

That daemon has no switch and lives on the read-only system partition. A
runtime drop-in runs the same daemon without dialing, so SIM information and
the modem ports stay available. /run is cleared on boot, so this is applied
again after each start while GsmEnabled is off or the monthly data limit
(GsmDataBlocked) is reached.
"""
import os
import subprocess

SERVICE = "/usr/lib/systemd/system/modem.service"
DROP_IN = "/run/systemd/system/modem.service.d/ssikssik-cellular-off.conf"
PARAM = "/data/params/d/GsmEnabled"
BLOCKED_PARAM = "/data/params/d/GsmDataBlocked"

HOLD = """[Service]
ExecStart=
ExecStart=/usr/bin/python3 -u -c "import sys; sys.path.insert(0, '/usr/comma'); import modem as m; m.Modem._do_searching = m.Modem._searching_idle; m.main()"
"""
RESTART = "systemctl daemon-reload && systemctl restart --no-block modem"


def _param_is(path: str, value: str) -> bool:
  try:
    with open(path) as f:
      return f.read().strip() == value
  except FileNotFoundError:
    return False


class ModemService:
  def __init__(self):
    # None: unknown, so the switch is applied again. A leftover drop-in does not
    # prove that the running daemon was restarted with it.
    self._held: bool | None = None if os.path.isfile(DROP_IN) else False

  def update(self) -> bool:
    """Match the service to the settings. Returns True when it was changed."""
    if not os.path.isfile(SERVICE):
      return False
    hold = _param_is(PARAM, "0") or _param_is(BLOCKED_PARAM, "1")
    if hold == self._held:
      return False

    self._held = None
    if hold:
      script = f'mkdir -p {os.path.dirname(DROP_IN)} && printf %s "$1" > {DROP_IN} && {RESTART}'
    else:
      script = f"rm -f {DROP_IN} && {RESTART}"
    subprocess.run(["sudo", "-n", "sh", "-c", script, "sh", HOLD], timeout=20, check=True)
    self._held = hold
    return True
