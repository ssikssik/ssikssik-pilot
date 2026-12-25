"""Bounded background eGPU recovery while the internal model keeps publishing.

No model load, USB wait, probe, or worker join runs on the frame thread.
The sole candidate uses AMD only, never the internal QCOM GPU. A local health
watchdog cancels the attempt if internal publications stop or become late.
"""
import json
from pathlib import Path
import socket
import threading
import time
from types import SimpleNamespace

from openpilot.common.egpu_recovery_status import BUDGET, STATUS, write_status
from openpilot.selfdrive.modeld.egpu_events import error_summary, log_event
from openpilot.selfdrive.modeld.model_join import may_join
from openpilot.selfdrive.modeld.precompiled_model import (device_open_failure_detail, gpu_bootloader_timeout, gpu_mapping_timeout,
                                                        gpu_pcie_link_down, gpu_transport_failure, gpu_usb_link_failure,
                                                        gpu_worker_busy)

DELAYS = (10., 30., 60.)
# A cold GPU can need minutes before its PCIe link trains, and a load that yields
# to the internal model says nothing about the eGPU. These retries do not use the
# three failure attempts above: ten attempts in all, about ten minutes.
PATIENT_ATTEMPTS = 7
MAX_DELAYED = 3  # loads that may yield to the internal model before giving up
HEALTH_SECONDS = 3.
MAX_PUBLICATION_GAP = .1
MAX_INTERNAL_WORK = .05
READY_SECONDS = 30.
TASK_SECONDS = 150.


class RecoveryMemoryLow(RuntimeError):
  pass


class ReadyExpired(RuntimeError):
  pass


class InternalDelayed(RuntimeError):
  pass


def background_scheduling():
  import os
  if hasattr(os, 'sched_setscheduler'):
    os.sched_setscheduler(0, os.SCHED_OTHER, os.sched_param(0))
    os.sched_setaffinity(0, {0, 1, 2, 3})
    os.setpriority(os.PRIO_PROCESS, threading.get_native_id(), 10)


def retryable(error, manifest):
  # Integrity, contract, numerical and unknown driver errors remain rejected.
  return (gpu_transport_failure(str(error)) or gpu_usb_link_failure(str(error), manifest) or
          (isinstance(error, TimeoutError) and str(error) == 'precompiled eGPU worker timed out'))


def retryable_preparation(error, manifest):
  detail = device_open_failure_detail(str(error))
  return (retryable(error, manifest) or isinstance(error, (ReadyExpired, RecoveryMemoryLow, InternalDelayed)) or
          gpu_transport_failure(detail) or gpu_usb_link_failure(detail, manifest) or gpu_worker_busy(detail) or
          gpu_bootloader_timeout(detail, 'load') or gpu_mapping_timeout(detail, 'load') or gpu_pcie_link_down(detail))


def patient(error):
  return isinstance(error, InternalDelayed) or gpu_pcie_link_down(device_open_failure_detail(str(error)))


# Loaders read from their pinned source: weights reach the eGPU in bounded pieces
# (file mapping, or separate blocks of at most 72 MiB) and never sit in RAM whole.
CINQUE_V3_RUNTIME_SHA = 'a25b81e90d5259c27bc49b3a93ab499c1909a33e133cba974cf023cd94727eeb'
STREAMED_MEMORY = 1280 * 1024**2  # headroom for the live internal model plus the worker


def required_memory(path, manifest):
  from openpilot.selfdrive.modeld.egpu_usb_wait import VERIFIED_USB_RUNTIMES
  runtime = manifest.get('runtime', {}).get('sha256')
  serialization = manifest.get('serialization', 'oob-v1')
  if ((serialization in ('persistent-buffer-v1', 'SPTGPLN1') and runtime in VERIFIED_USB_RUNTIMES) or
      (serialization == 'oob-v1' and runtime == CINQUE_V3_RUNTIME_SHA)):
    return STREAMED_MEMORY
  return max(2 * 1024**3, 2 * path.stat().st_size + 512 * 1024**2)


def prepare_candidate(path, width, height, cancel, manifest):
  import numpy as np
  from openpilot.selfdrive.modeld.precompiled_runner import PrecompiledModelState
  if json.loads((path.parent / 'installed.json').read_text()) != manifest or (path.parent / 'rejected').exists():
    raise ValueError('eGPU recovery artifact changed or rejected')
  available = next(int(line.split()[1]) * 1024 for line in Path('/proc/meminfo').read_text().splitlines()
                   if line.startswith('MemAvailable:'))
  required = required_memory(path, manifest)
  if available < required:
    raise RecoveryMemoryLow(f'insufficient memory for background eGPU recovery: available={available} required={required}')
  model = PrecompiledModelState(width, height, path, recovery_cancel=cancel)
  try:
    frames = {name: SimpleNamespace(data=np.zeros(model.frame_size, np.uint8)) for name in ('img', 'big_img')}
    transforms = {name: np.eye(3, dtype=np.float32) for name in frames}
    inputs = {'desire_pulse': np.zeros(8, np.float32), 'traffic_convention': np.array([1., 0.], np.float32),
              'action_t': np.array([.2, .2], np.float32)}
    for index in range(5):
      if cancel.is_set():
        raise InterruptedError('eGPU recovery cancelled')
      started = time.monotonic()
      output = model.run(frames, transforms, inputs, False)
      if output is None or (index >= 2 and time.monotonic() - started > .05):
        raise RuntimeError('eGPU recovery probe was missing or late')
      cancel.wait(.05)
    # Synthetic probes must not become the live model's recurrent history.
    model.reset_after_probe()
    return model
  except BaseException:
    model.close()
    raise


class RecoveryTask:
  def __init__(self, prepare, healthy, clock=time.monotonic):
    self.clock, self.healthy = clock, healthy
    self.started_at = clock()
    self.cancel = threading.Event()
    self.done = threading.Event()
    self.lock = threading.Lock()
    self.model = None
    self.error = None
    self.claimed = False
    self.ready_at = None
    self.thread = threading.Thread(target=self._work, args=(prepare,), name='egpu-recovery', daemon=True)
    self.thread.start()

  def _watch(self):
    while not self.done.wait(.02):
      if self.claimed:
        return
      if not self.healthy():
        with self.lock:
          if self.error is None:  # keep an earlier failure of the worker itself
            self.error = InternalDelayed('internal model publication delayed')
        self.cancel.set()
        return

  def _work(self, prepare):
    model = None
    try:
      # Threads inherit modeld's realtime scheduling/affinity. Drop that BEFORE
      # spawning the GPU worker; keep the preparation off control/model cores.
      background_scheduling()
      threading.Thread(target=self._watch, name='egpu-recovery-health', daemon=True).start()
      model = prepare(self.cancel)
      with self.lock:
        if not self.cancel.is_set():
          self.model, self.ready_at = model, self.clock()
      while not self.cancel.wait(.05):
        if self.claimed:
          model = None  # ownership transferred to modeld
          return
        if self.ready_at is None or self.clock() - self.ready_at >= READY_SECONDS:
          self.error = ReadyExpired('eGPU ready wait expired')
          break
        if model.process.poll() is not None:
          self.error = RuntimeError('eGPU prepared worker exited')
          break
    except Exception as exc:
      # A cancellation only echoes the late internal model. Any other failure wins.
      with self.lock:
        if not (isinstance(self.error, InternalDelayed) and isinstance(exc, InterruptedError)):
          self.error = exc
    finally:
      with self.lock:
        self.model = None
        if self.claimed:
          model = None
      try:
        if model is not None:
          model.close()
      except Exception as exc:
        self.error = exc
      finally:
        self.done.set()

  def take(self):
    with self.lock:
      if (self.model is None or self.cancel.is_set() or not self.healthy() or
          self.clock() - self.ready_at >= READY_SECONDS or self.model.process.poll() is not None):
        return None
      model, self.model = self.model, None
      self.claimed = True
      # After transfer only live modeld owns cancellation and shared buffers.
      model.recovery_cancel = None
      return model


class EgpuRecovery:
  def __init__(self, path, width, height, *, clock=time.monotonic, prepare=None,
               task_factory=RecoveryTask, status_path=STATUS, budget_path=BUDGET):
    self.path, self.clock = Path(path), clock
    self.manifest = json.loads((self.path.parent / 'installed.json').read_text())
    self.prepare = prepare or (lambda cancel: prepare_candidate(self.path, width, height, cancel, self.manifest))
    self.task_factory, self.status_path, self.budget_path = task_factory, status_path, budget_path
    self.listener = None
    self.manual = False
    self.task = None
    self.state, self.reason = 'idle', ''
    self.healthy_since = self.last_publication = None
    self.next_attempt = 0.
    self.next_status = 0.
    self.attempts = 0  # failures, at most len(DELAYS)
    self.waits = 0  # patient retries, at most PATIENT_ATTEMPTS
    self.delayed = 0
    self.interrupted = False
    self.exhausted = False
    self.last_wait_reason, self.next_wait_log = None, 0.
    try:
      value = json.loads(budget_path.read_text())
      self.attempts, self.exhausted = int(value['attempts']), bool(value['stopped'])
      self.waits = int(value.get('waits', 0))
      if (not 0 <= self.attempts <= len(DELAYS) or not 0 <= self.waits <= PATIENT_ATTEMPTS or
          not isinstance(value['stopped'], bool)):
        self.exhausted = True
    except FileNotFoundError:
      pass
    except (OSError, ValueError, TypeError, KeyError):
      self.exhausted = True  # Never reset a damaged boot budget permissively.

  def _save_budget(self):
    write_status({'attempts': self.attempts, 'waits': self.waits, 'stopped': self.exhausted}, self.budget_path)

  @property
  def limit(self):
    return len(DELAYS) + (PATIENT_ATTEMPTS if self.waits else 0)

  def _delay(self):
    return DELAYS[min(self.attempts + self.waits, len(DELAYS) - 1)]

  def _event(self, event, **fields):
    log_event(event, model=self.path.parent.name, **{'attempt': self.attempts + self.waits, 'limit': self.limit, **fields})

  def _scheduled(self):
    self._event('retry_scheduled', attempt=self.attempts + self.waits + 1,
                delay_s=self._delay(), requires='USB present and healthy internal output for 3s',
                active_model='internal')

  def failed(self, error):
    self._event('fallback', error=error_summary(error), active_model='internal',
                retryable=retryable(error, self.manifest),
                artifact_blocked=(self.path.parent / 'rejected').exists())
    self.healthy_since = self.last_publication = None
    if self.exhausted or self.attempts >= len(DELAYS) or not retryable(error, self.manifest):
      self.stop('not_retryable' if not retryable(error, self.manifest) else 'attempts_exhausted')
    elif (self.path.parent / 'rejected').exists() or self.manifest.get('format') != 'comma-generic-onnx':
      self.stop('not_retryable')
    else:
      self.state, self.reason = 'waiting', ''
      self.next_attempt = self.clock() + self._delay()
      self._scheduled()

  def startup_failed(self, error):
    """Continue a temporary startup failure in the background.

    The internal model has not published yet, so attempts still wait for the
    ordinary health window. The budget is shared with runtime failures and is
    not refilled by another ignition cycle.
    """
    automatic = (retryable_preparation(error, self.manifest) and not (self.path.parent / 'rejected').exists() and
                 self.manifest.get('format') == 'comma-generic-onnx')
    self._event('startup_failed', error=error_summary(error), active_model='internal', retryable=automatic)
    if not automatic:
      return  # Integrity and unknown errors: manual reconnect only, as before.
    if self.exhausted or self.attempts >= len(DELAYS):
      self.stop('attempts_exhausted')
      return
    self.state, self.reason = 'waiting', ''
    self.next_attempt = self.clock() + self._delay()
    self._scheduled()

  def stop(self, reason):
    if self.state == 'stopped':
      return
    self.state, self.reason, self.exhausted = 'stopped', reason, True
    if self.task is not None:
      self.task.cancel.set()
    self._save_budget()
    self._event('retry_stopped', reason=reason, active_model='internal', retry=False)

  def healthy(self):
    return self.last_publication is not None and 0 <= self.clock() - self.last_publication <= MAX_PUBLICATION_GAP

  def observe(self, published, work_seconds, frame_dropped):
    now = self.clock()
    good = (published and 0 <= work_seconds <= MAX_INTERNAL_WORK and not frame_dropped and
            (self.last_publication is None or 0 <= now - self.last_publication <= MAX_PUBLICATION_GAP))
    self.last_publication = now if published else None
    if not good:
      self.healthy_since = None
      if self.task is not None:
        # The load yields at once. Only a manual request ends here.
        if self.manual:
          self.stop('internal_delayed')
        elif not self.task.cancel.is_set():
          self.task.cancel.set()
          self.interrupted = True
          self._event('retry_cancelled', reason='internal_delayed', active_model='internal')
    elif self.healthy_since is None:
      self.healthy_since = now

  def _requested(self, eligible):
    # A short-lived socket discards queued duplicates and never survives modeld.
    path = self.status_path.with_suffix('.sock')
    try:
      if eligible:
        if self.listener is None:
          path.unlink(missing_ok=True)
          with_socket = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
          try:
            with_socket.setblocking(False)
            with_socket.bind(str(path))
          except OSError:
            with_socket.close()
            raise
          self.listener = with_socket
        if self.listener.recv(2) != b'1':
          return False
      if self.listener is not None:
        self.listener.close()
        self.listener = None
        path.unlink(missing_ok=True)
      return eligible
    except OSError:
      return False

  def tick(self, sm, present):
    now = self.clock()
    parked = False
    if self.manual or (self.task is None and self.state in ('idle', 'stopped') and present and
                       self.manifest.get('format') == 'comma-generic-onnx' and self.healthy() and
                       self.healthy_since is not None and now - self.healthy_since >= HEALTH_SECONDS):
      valid = {k: sm.valid[k] and sm.alive[k] for k in ('carState', 'selfdriveState', 'carControl')}
      cs, sd, cc = sm['carState'], sm['selfdriveState'], sm['carControl']
      parked = (may_join(now, sm, valid, sm.recv_time) and cs.standstill and abs(cs.vEgo) < .01 and
                not (sd.enabled or sd.active or cc.enabled or cc.latActive or cc.longActive))
    request = self._requested(parked and self.task is None)
    if self.manual and not parked:
      self.stop('manual_cancelled')
    if self.task is not None:
      if now - self.task.started_at >= TASK_SECONDS:
        self.stop('cleanup_timeout')
      if not present and not self.task.cancel.is_set():
        self._event('retry_cancelled', reason='USB absent', active_model='internal')
        self.task.cancel.set()
      if self.task.done.is_set():
        error, self.task = self.task.error, None
        if self.interrupted and (error is None or isinstance(error, InterruptedError)):
          error = InternalDelayed('internal model publication delayed')
        self.interrupted = False
        self._event('retry_failed', error=error_summary(error) if error is not None else 'worker ended without handover',
                    active_model='internal')
        if self.manual:
          self.manual = False
          self.stop('manual_failed')
        elif self.state != 'stopped':
          if isinstance(error, InternalDelayed):
            self.delayed += 1
          if patient(error) and self.waits < PATIENT_ATTEMPTS:
            self.attempts, self.waits = self.attempts - 1, self.waits + 1
            self._save_budget()
          if self.delayed >= MAX_DELAYED:
            self.stop('internal_delayed')
          elif self.attempts >= len(DELAYS) or (error is not None and not retryable_preparation(error, self.manifest)):
            self.stop('attempts_exhausted' if self.attempts >= len(DELAYS) else 'probe_failed')
          else:
            self.state = 'waiting'
            self.next_attempt = now + self._delay()
            self._scheduled()
      elif self.task.cancel.is_set():
        self.state = 'stopped' if self.exhausted else 'recovering'
      elif self.task.ready_at is not None:
        if self.state != 'ready':
          self._event('retry_ready', result='probe passed; waiting for handover permission', active_model='internal')
        self.state = 'ready'
        valid = {k: sm.valid[k] and sm.alive[k] for k in ('carState', 'selfdriveState', 'carControl')}
        if present and (not self.manual or parked) and may_join(now, sm, valid, sm.recv_time):
          model = self.task.take()
          if model is not None:
            self.manual = False
            self.task, self.state = None, 'idle'
            self._event('retry_selected', result='prepared worker handed to modeld')
            self.publish(force=True)
            return model
    if request or (self.state == 'waiting' and self.task is None and present and self.healthy() and
        self.healthy_since is not None and now - self.healthy_since >= HEALTH_SECONDS and now >= self.next_attempt):
      # Persist before launching. modeld restarts cannot create an infinite loop.
      self.manual = request
      if request:
        self.reason = ''
        self._event('manual_reconnect')
      else:
        self.attempts += 1
        self._save_budget()
      self.state = 'recovering'
      self._event('retry_started', active_model='internal')
      self.task = self.task_factory(self.prepare, self.healthy)
      self.task.started_at = now
    if self.state == 'waiting':
      reason = ('USB absent' if not present else 'internal output not yet healthy for 3s'
                if not self.healthy() or self.healthy_since is None or now - self.healthy_since < HEALTH_SECONDS
                else 'backoff delay')
      if reason != self.last_wait_reason and now >= self.next_wait_log:
        self._event('retry_waiting', reason=reason, retry_in_s=max(0, round(self.next_attempt - now)))
        self.last_wait_reason, self.next_wait_log = reason, now + 5.
    self.publish()
    return None

  def publish(self, force=False):
    now = self.clock()
    if force or now >= self.next_status:
      write_status({'state': self.state, 'reason': self.reason, 'attempts': self.attempts + self.waits,
                    'limit': self.limit, 'updated': now,
                    'retry_in_seconds': max(0, round(self.next_attempt - now))}, self.status_path)
      self.next_status = now + 1
