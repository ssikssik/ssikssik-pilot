"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of jetlink and is licensed under the MIT License.
See the LICENSE file in the root directory for more details.

One provisioning run: `python -m jetlink.openpilot.provision --adapter MODULE`.

The heavy half of jetlink, numpy and the client, which is why it is a run and
not a daemon. The owner (jetlink.openpilot.owner, as jetlinkd) holds the gadget
for the whole time the link is enabled and starts a run when something
changes; the run borrows the endpoint files from it exactly as modeld does
(jetlink.comma.lending), so the gadget never leaves the bus and a parked car
keeps one resident jetlink process of about 13 MB instead of a run's 47. Only
the owner ever holds ep0: a run that gets no loan logs it and exits, and the
owner starts another.

The result is cached on the Jetson, recorded in the spec record and left
loaded on the server. The owner stops a run at the onroad transition with
SIGTERM, so every long wait polls `stop`; the server's build thread carries on
regardless and modeld picks the engine up over its own link.

What the owner cannot learn for itself it hears from the run: the server's
hello, passed on over the loan (lending.Loan.note_server), and whether the
round left work undone, which is the exit status: 0 when nothing is left,
anything else to be tried again once the owner's backoff has passed.
"""
from __future__ import annotations

import argparse
import signal
import time

from jetlink import protocol as P
from jetlink.comma import gadget, lending
from jetlink.openpilot import link

# how long to wait for the Jetson to enumerate before giving up on this run.
# The owner presented the gadget; a box that is asleep answers the bind in
# about 8 s, one that is off never does and the next run will find it
WAKE_TIMEOUT = 20.0


class ProvisioningRun:
  def __init__(self, parts):
    self.parts = parts
    self.log = parts.log
    self.client = None
    self.loan = None
    self._stop = False
    self.allowed = None
    self.fetch_failed = False
    self.restarting = False
    self.update_only = False
    self.ip_peer = False

  # -- lifecycle ------------------------------------------------------------

  @property
  def stop(self):
    if not self._stop and self.allowed is not None and not self.allowed():
      self._stop = True
    return self._stop

  def request_stop(self, *_) -> None:
    self._stop = True

  def close_link(self) -> None:
    """Always go through this: a FunctionFS owner that exits without closing
    can wedge the driver until a reboot."""
    client, self.client = self.client, None
    if client is not None:
      try:
        client.leave(P.LEAVE_PROVISIONED)
        client.close()
      except Exception:
        self.log.exception("jetlink: error closing the link")

  def open_link(self) -> bool:
    """Borrow the link from the owner that started this run. Without a loan
    there is nothing to open: only the owner ever holds ep0."""
    if self.client is not None:
      return True
    try:
      self.loan = lending.borrow('provision')
      if self.loan is None:
        self.log.error("jetlink: the owner lent no link, nothing to provision over")
        return False
      self.client = link.connect(self.log, self.loan, deadline=5.0, name='provision')
      return True
    except Exception:
      self.log.exception("jetlink: could not open the link")
      return False

  # -- provisioning ---------------------------------------------------------

  def fetch_model(self):
    """Download the picked large model, if the comma has not got it whole.

    Minutes on a slow link, so it reports progress and stops when the owner
    stops the run; it is the one call in a run that blocks for long. A stall is
    retried within the run and resumed from where it stopped, by this run or
    the next (Models.fetch_shipped_model); a run gives up only once those
    retries are spent, and the .part waits for the next one.
    """
    if self.fetch_failed:
      return None
    parts = self.parts
    model = parts.models.selected_model() or {}
    size = model.get('size') or 0
    got = 0.0

    def progress(frac: float) -> None:
      nonlocal got
      got = frac
      got_mb, total_mb = int(frac * size) >> 20, size >> 20
      parts.progress.report('download', frac, f"downloading {got_mb} of {total_mb} MB" if size else 'downloading',
                            code='downloading', args={'got_mb': got_mb, 'total_mb': total_mb} if size else None)

    def retrying(error, delay: float) -> None:
      parts.progress.report('download', got, f"download stalled, retrying in {delay:.0f} s",
                            code='download_stalled', args={'retry_s': round(delay)})

    try:
      path = parts.models.fetch_shipped_model(progress=progress, should_stop=lambda: self.stop, retrying=retrying)
    except Exception:
      if self.stop:
        self.log.warning("jetlink: download stopped, the next run carries on from where it got to")
      else:
        # the owner starts another run after its backoff, which resumes the .part
        self.log.exception("jetlink: could not fetch the large model")
        parts.progress.report('failed', 1.0, 'download failed, retrying later', code='download_failed')
      self.fetch_failed = True
      return None
    if path is not None and model.get('oid'):
      if link.local_selection(parts) and path != parts.models.model_path(model):
        return None  # another choice won the race before the download opened
      link.remember_hash(path, model['oid'])   # the download proved it; the upload need not read it again
    return path

  def needs_download(self) -> bool:
    """Could the Jetson need the picked model from the comma? Only while its
    engine is not known to be built and the file is not here."""
    parts = self.parts
    entry = parts.models.selected_model()
    if entry is None:
      return False
    sha256, _ = link.identity(parts, entry)
    if parts.spec.engine_ready_for(sha256):
      return False
    return parts.models.shipped_model_path() is None

  def provision(self) -> bool:
    """Make the Jetson ready for the picked model; a host is attached. The
    hello settles which pick that is, the comma's or a newer one made on the
    server. A server without the model downloads it itself; only one that
    cannot (no internet, or too old) gets the bytes from the comma, fetched
    here then."""
    from jetlink.client import EngineMissing
    parts = self.parts
    parts.progress.report('connect', 0.0, 'connecting', code='connecting')
    update = getattr(type(getattr(parts, 'op', None)), 'update_server', None)
    offroad = parts.settings.offroad()
    service = getattr(getattr(parts.settings, 'keys', None), 'park_service', None)
    # With the ignition on, only a fresh stationary Park sample opens the window.
    parked_update = (update is not None and self.loan is not None and not self.loan.cable
                     and parts.settings.mode() == 'usb'
                     and (offroad or (service is not None and service() is True)))
    # A server that needs upgrading cannot acknowledge NOO v8 yet. Negotiate
    # model capabilities after the parked update and Wi-Fi HELLO exchanges.
    hello = self.hello(update_probe=parked_update)
    if parked_update:
      try:
        if update(parts.op, self.client, hello, lambda: self.stop, parts.progress):
          self.restarting = True
          return False
      except Exception:
        self.log.exception("jetlink: USB server upgrade deferred")
        if self.stop:
          return False
        hello = self.hello(update_probe=True)
    sync = getattr(type(getattr(parts, 'op', None)), 'sync_wifi', None)
    if not self.update_only and sync and self.loan is not None and not self.loan.cable and parts.settings.mode() == 'usb':
      try:
        sync(parts.op, self.client, hello, lambda: self.stop)
      except Exception:
        self.log.warning("jetlink: Wi-Fi sync unavailable")
    if parked_update and getattr(parts.models, 'orin_noo_v8', lambda: False)() is True:
      # Building the integrated model takes minutes. Leave it for ignition off.
      helper = getattr(type(parts.op), 'provision_noo', None) if offroad else None
      if helper:
        hello = helper(parts.op, self.client, hello, lambda: self.stop or self.loan.closed, parts.progress, self.hello)
        if hello is None:
          # Release the loan before the manager publishes the regular V3 model.
          self.restarting = True
          return False
      elif not self.update_only:
        hello = self.hello()
    if self.update_only:
      parts.progress.clear()
      return True
    self.log.warning("jetlink: server %s trt %s", hello.get('device'), hello.get('trt_version'))
    parts.models.adopt()
    entry = parts.models.selected_model()
    if entry is None:
      # no catalog yet; not an error
      parts.spec.clear_ready()
      parts.progress.clear()
      return False
    sha256, nbytes = link.identity(parts, entry)

    from jetlink.spec import NAV_SHAS
    if sha256 in NAV_SHAS and not P.supports_n16(hello):
      parts.spec.clear_ready(sha256)
      parts.progress.report('failed', 1., 'N16 server needed', code='n16_upgrade')
      return True  # wait for a new host or choice instead of keeping an older Jetson awake

    # only needed if the server turns out not to have this model and cannot
    # get it; None is a legitimate state here, see EngineMissing below
    model_path = parts.models.shipped_model_path()

    self.log.warning("jetlink: provisioning %s (%d MB, sha %s)",
                     entry.get('name', sha256[:16]), nbytes >> 20, sha256[:16])

    def ensure(path):
      if self.stop:
        raise InterruptedError("Jetlink provisioning window closed")
      return link.ensure(parts, self.client, sha256, nbytes, path, progress=parts.progress.report_with_eta,
                         should_stop=lambda: self.stop, ref=entry.get('ref'), fetch=entry.get('server_fetch', True))

    try:
      spec = ensure(model_path)
    except EngineMissing:
      # the server has nothing to build from and could not download it, and
      # neither have we: fetch the model and hand it over in this run. The
      # owner lends the link for the whole run; leaving after the download
      # would put the build a WORKER_BACKOFF later
      if model_path is not None or (model_path := self.fetch_model()) is None:
        raise
      if link.local_selection(parts) and (parts.models.selected_model() or {}).get('oid') != sha256:
        return False
      # a download of minutes can outlast the session; a hello starts a new one
      self.hello()
      spec = ensure(model_path)

    parts.progress.report('ready', 1.0, 'engine ready', code='engine_ready')
    self.log.warning("jetlink: engine ready for %s", spec.sha256[:16])
    return True

  def can_read_ip(self) -> bool:
    allowed = getattr(type(getattr(self.parts, 'op', None)), 'parked_ip_allowed', None)
    return bool(allowed and self.loan is not None and not self.loan.cable and not self.loan.closed
                and not self.stop and allowed(self.parts.op) and gadget.host_attached() and gadget.pending_shutdown() is None)

  def note_parked_ip(self) -> None:
    """Use only the outgoing worker's existing USB loan. No polls from the
    resident owner: opening its endpoints would force a rebind before modeld."""
    from jetlink.openpilot.health import host_addresses
    if not self.ip_peer or not self.can_read_ip():
      return
    data = self.client.parked_state()
    # A long build can leave the server's sensor sample expired. The first
    # request schedules a fresh one. Allow one sample period before retrying.
    if data is not None and 'addresses' not in data and 'temp_c' not in data:
      for _ in range(5):
        if not self.can_read_ip():
          return
        time.sleep(.025)
      if not self.can_read_ip():
        return
      data = self.client.parked_state()
    if data is not None and self.can_read_ip():
      self.loan.note_parked_ip(host_addresses(data.get('addresses')))

  def hello(self, *, update_probe: bool = False) -> dict:
    """Say hello with our pick, and pass the answer on to the owner, which
    needs its sleep_after to decide whether letting go of the gadget is worth
    what it costs, never speaks the protocol to learn it, and keeps the
    server's pick and whether it downloads for the comma (Models.heard)."""
    models = self.parts.models
    self.client.request_noo_v8 = not update_probe and getattr(models, 'orin_noo_v8', lambda: False)() is True
    self.client.request_noo_s2b = getattr(models, 'orin_noo_s2b', lambda: False)() is True
    self.client.request_host_ip = self.loan is not None and self.can_read_ip()
    sent = models.hello_pick()
    hello = models.heard(self.client.hello(timeout=10.0, pick=sent), sent)
    self.ip_peer = (self.client.request_host_ip and hello.get('protocol') == 3
                    and hello.get('backend') == 'trt' and hello.get('device') == 'Orin-sm87')
    if self.loan is not None:
      self.loan.note_server(hello)
      observe = getattr(type(getattr(self.parts, 'op', None)), 'observe_server', None)
      if observe and not self.loan.cable:
        try:
          observe(self.parts.op, hello)
        except Exception:
          self.log.exception("jetlink: could not record server version")
    return hello

  # -- the parked car -------------------------------------------------------

  def without_jetson(self) -> None:
    """No Jetson came to the bind: a car whose Jetson is switched with the
    ignition has none while parked. Only the Jetson needs the model, and one
    that can download it gets it itself when it is on; the comma fetches it
    now only for a Jetson that cannot (no internet when it was last here, or
    too old to say), so the build can start the moment it is."""
    if not self.has_work():
      return
    if self.needs_download():
      if link.local_selection(self.parts):
        from jetlink.spec import NAV_SHAS
        if self.parts.models.selected_model()['oid'] in NAV_SHAS and not P.supports_n16(gadget.read_record(gadget.SERVER) or {}):
          self.parts.progress.report('waiting', 0., 'waiting for N16 server', code='waiting_for_host')
          return  # do not prefetch 815 MB for a missing or incompatible host
      if server_fetches() and (self.parts.models.selected_model() or {}).get("server_fetch", True):
        self.parts.progress.report('waiting', 0.0, 'the jetson downloads it when it is on', code='waiting_for_host')
        return
      if self.fetch_model() is None:
        return
    self.parts.progress.report('waiting', 0.0, 'downloaded, builds when the jetson is on',
                               code='downloaded_waiting_host')

  def has_work(self) -> bool:
    """Is there a reason to wake the Jetson? Only things the link can fix count."""
    spec = self.parts.spec.load()
    if spec is None or not self.parts.spec.engine_ready_for(spec.sha256):
      return True
    selected = self.parts.models.selected_model()
    return selected is not None and selected.get('oid') != spec.sha256

  def shutdown_jetson(self, reason: str) -> None:
    """hardwared is shutting the comma down and wants the Jetson off too.
    The request file is removed whatever happens: hardwared is waiting on it."""
    self.log.warning("jetlink: shutting the jetson down: %s", reason)
    try:
      if not self.open_link():
        raise RuntimeError("could not open the link")
      if not self.wait_for_jetson():
        raise TimeoutError(f"no jetson attached within {WAKE_TIMEOUT:.0f} s")
      # a hello first: the gadget can have stayed bound since the last
      # borrower, and the server's session with it. This client's seqs start
      # at 1 again, and the session drops anything at or below the last seq
      # it saw as a replay; only a hello starts it over
      self.hello()
      resp = self.client.shutdown(reason, timeout=5.0)
      self.log.warning("jetlink: jetson answered the shutdown request: %s", resp)
    except Exception:
      self.log.exception("jetlink: could not shut the jetson down")
    finally:
      gadget.finish_shutdown()

  # -- one run --------------------------------------------------------------

  def wait_for_jetson(self) -> bool:
    """Has a host enumerated within WAKE_TIMEOUT? A sleeping Jetson wakes to the bind."""
    return gadget.wait_for_host(WAKE_TIMEOUT, bounce=self.bounce, should_stop=lambda: self.stop,
                                mode=self.parts.settings.mode())

  def bounce(self) -> bool:
    """Ask the owner to bounce the gadget, over the lease. On a phone's cable
    the client's rebind is a no-op: nothing is stuck in an endpoint file."""
    try:
      return bool(self.client.rebind()) if self.client is not None else False
    except Exception:
      self.log.exception("jetlink: could not bounce the gadget")
      return False

  def run(self) -> bool:
    """One provisioning round. True when there is nothing left to do, which
    main() makes the exit status the owner reads."""
    # the setting alone, as the owner that started this run reads it
    if self.parts.settings.mode() == 'off':
      return True

    reason = gadget.pending_shutdown()
    if reason is not None:
      self.shutdown_jetson(reason)
      return True

    # without a warp for this camera the engine would never run; the offroad
    # alert says so, and waking the Jetson to build one would not change it
    if not self.parts.warps.built():
      settings = self.parts.settings
      if not (getattr(settings.keys, 'usb_updates', False) and settings.offroad()
              and settings.mode() == 'usb' and gadget.host_attached()):
        self.log.warning("jetlink: no warp built for this camera, nothing to provision for")
        return True
      self.update_only = True

    # Nothing to build, unless a model was picked on the server since: a
    # Jetson awake on the bus is asked, which costs a hello and no wake. Not
    # a phone's cable, which is there only once the app dials in
    settings = self.parts.settings
    wifi_key = getattr(getattr(settings, 'keys', None), 'wifi_sync', None)
    wifi = wifi_key and settings.mode() == 'usb' and self.parts.op.get(wifi_key)
    noo = settings.mode() == 'usb' and getattr(self.parts.models, 'orin_noo_v8', lambda: False)() is True
    if not self.update_only and not wifi and not noo and not self.has_work() and not (gadget.host_attached() and gadget.link_kind(settings.mode()) == 'usb'):
      self.log.warning("jetlink: nothing to provision")
      return True

    finished = False
    try:
      if not self.open_link():
        return False
      if not self.wait_for_jetson():
        self.log.warning("jetlink: no jetson within %.0f s, leaving it for the next run", WAKE_TIMEOUT)
        self.close_link()
        if not self.update_only:
          self.without_jetson()
        return False
      finished = self.provision()
      if finished:
        try:
          self.note_parked_ip()
        except Exception:
          # No peer data in logs. Missing status never fails a successful handover.
          self.log.debug("jetlink: parked address unavailable")
    except Exception:
      self.log.exception("jetlink: provisioning failed")
      self.parts.progress.report('failed', 1.0, 'see the log', code='failed')
    finally:
      self.close_link()
    return finished


def server_fetches() -> bool:
  """Did the server the comma last spoke to say it downloads a model itself
  (its hello's `fetches`, as the owner keeps it)? No for one too old to say."""
  return (gadget.read_record(gadget.SERVER) or {}).get('fetches') is True


def main(argv: list[str] | None = None) -> None:
  """One provisioning round over the fork's adapter, as the owner starts it.
  Exits 0 when nothing is left to do, and 1 when the owner should try again."""
  from jetlink.openpilot.interface import load_adapter
  from jetlink.openpilot.parts import for_this_process
  p = argparse.ArgumentParser(prog='python -m jetlink.openpilot.provision', description=main.__doc__)
  p.add_argument('--adapter', required=True, help="the fork's adapter module")
  args = p.parse_args(argv)
  d = ProvisioningRun(for_this_process(load_adapter(args.adapter)))
  # the owner stops this at the onroad transition; closing the link properly is
  # what keeps the driver healthy for modeld
  signal.signal(signal.SIGTERM, d.request_stop)
  signal.signal(signal.SIGINT, d.request_stop)
  settings = d.parts.settings
  service = getattr(settings.keys, 'park_service', None)
  token = settings.keys.park_request() if service else 0
  if service and not gadget.pending_shutdown():
    d.allowed = lambda: settings.offroad() or service()
  success = not d.stop and d.run() and not d.stop
  if success and token:
    settings.keys.park_done(token)
  raise SystemExit(2 if d.restarting else (0 if success else 1))


if __name__ == "__main__":
  main()
