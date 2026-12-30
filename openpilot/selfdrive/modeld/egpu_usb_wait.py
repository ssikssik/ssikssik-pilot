"""Cooperative completion waits for the verified isolated USB runtime.

The pinned runtime calls USBIface.sleep after its spin window, but implements
it as a no-op. Keep device completion/error/timeout checks intact and yield the
CPU while the external GPU is working, without slowing modeld's dispatch.
"""
import time

RUNTIME_SHA = '90970e01f2ba70d553294c0f9d5c6fe1678827f750705cab679a7b19b7bcb0b2'
MD_V3_RUNTIME_SHA = 'c7c58622652231359ecea1a4253b63e157d002242bf596ede1b853f941f937ac'
LIGHT_SPEED_RUNTIME_SHA = 'cb9bf2cfa14746485f75b1dd89d8b7ab65011c10c8fc6c4aea4d41b45a47dc51'
LIGHT_SPEED_2_RUNTIME_SHA = '96c6ecc92fe5085096cddb4a0683e10d5ed5c8693184af301cd5f21753acf2dd'
SPRINGBOCK_RUNTIME_SHA = 'f0660608e381557aa51103b8cc4c3058826caac87da707f9c830a2bd6e3cd5bf'
VERIFIED_USB_RUNTIMES = frozenset((RUNTIME_SHA, MD_V3_RUNTIME_SHA, LIGHT_SPEED_RUNTIME_SHA, LIGHT_SPEED_2_RUNTIME_SHA, SPRINGBOCK_RUNTIME_SHA))
SPIN_MS = 1
SLEEP_SECONDS = .0002


def usb_sleep(self, timeout):
  time.sleep(SLEEP_SECONDS)


def configure_usb_wait(manifest):
  if manifest.get('runtime', {}).get('sha256') not in VERIFIED_USB_RUNTIMES:
    return False
  from tinygrad.runtime.ops_amd import AMDDevice, USBIface
  # This interpreter explicitly selects USB+AMD. Do not modify an installed
  # runtime file, the compiled graph, synchronization deadlines or model state.
  AMDDevice.sleep_timeout_ms = SPIN_MS
  USBIface.sleep = usb_sleep
  return True


# These isolated runtimes check LTSSM only once after F3. Keep their own
# constructor and final readiness check, including all transport failures.
PCIE_POLL_RUNTIMES = frozenset((LIGHT_SPEED_2_RUNTIME_SHA, SPRINGBOCK_RUNTIME_SHA, RUNTIME_SHA))
PCIE_TRAIN_SECONDS = 2.


def configure_pcie_wait(manifest):
  runtime = manifest.get('runtime')
  if not isinstance(runtime, dict) or runtime.get('sha256') not in PCIE_POLL_RUNTIMES:
    return False
  from tinygrad.runtime.support.usb import CustomASM24Controller
  if getattr(CustomASM24Controller, '_ssikssik_pcie_wait', False):
    return True
  power = CustomASM24Controller.set_pcie_power

  def wait_after_power(self, enabled, timeout=10000):
    power(self, enabled, timeout)
    if enabled:
      deadline = time.monotonic() + PCIE_TRAIN_SECONDS
      while self.read(0xB450, 1)[0] != 0x78:
        remaining = deadline - time.monotonic()
        if remaining <= 0:
          break
        time.sleep(min(.05, remaining))

  CustomASM24Controller.set_pcie_power = wait_after_power
  CustomASM24Controller._ssikssik_pcie_wait = True
  return True
