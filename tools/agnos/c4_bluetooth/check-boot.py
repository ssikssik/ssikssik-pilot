#!/usr/bin/env python3
"""Check AGNOS's Qualcomm Android boot envelope and the embedded comma four kernel."""
import argparse
import hashlib
import lzma
from pathlib import Path
import struct
import subprocess
import tempfile
import zlib


def check(condition, reason):
  if not condition:
    raise ValueError(reason)


def unpack(path, public_key, directory):
  data = lzma.open(path, 'rb').read()
  check(data[:8] == b'ANDROID!', 'Android boot magic')
  length, _, ramdisk_size, _, second_size, _, _, page_size = struct.unpack_from('<8I', data, 8)
  check(page_size == 4096 and ramdisk_size == second_size == 0, 'AGNOS boot geometry')
  check(len(data) == page_size + ((length + page_size - 1) // page_size) * page_size + 2048, 'boot length')
  check(data[-1792:] == bytes(1792), 'signature padding')
  signature = directory / 'signature'
  signature.write_bytes(data[-2048:-1792])
  subprocess.run(['openssl', 'dgst', '-sha256', '-verify', str(public_key), '-signature', str(signature)],
                 input=data[:-2048], check=True)
  kernel = data[page_size:page_size + length]
  check(kernel[:16] == b'UNCOMPRESSED_IMG' and kernel[76:80] == b'ARM\x64', 'Qualcomm ARM64 image')
  header = data[:8] + data[12:576] + data[608:page_size]  # only size and mkbootimg digest may change
  return data, header, kernel


def main():
  arg = argparse.ArgumentParser()
  for name in ('stock', 'image', 'public_key'):
    arg.add_argument(name, type=Path)
  args = arg.parse_args()
  with tempfile.TemporaryDirectory() as td:
    work = Path(td)
    stock, header, _ = unpack(args.stock, args.public_key, work)
    check(hashlib.sha256(stock).hexdigest() == 'fcf2f84d9eac25c34262f34abea4415c3d6947f4537b3b7d3f2e2b7e47c785c3', 'official boot hash')
    _, candidate_header, kernel = unpack(args.image, args.public_key, work)
    check(header == candidate_header, 'stock boot parameters')
    pos = kernel.index(b'IKCFG_ST') + 8
    config = zlib.decompress(kernel[pos:], wbits=31).decode().splitlines()
    for feature in ('BT', 'BT_BREDR', 'BT_LE', 'BT_HIDP', 'BT_HCIUART', 'BT_HCIUART_H4', 'BT_HCIUART_QCA',
                    'MSM_BT_POWER', 'BTFM_SLIM_WCN3990', 'UHID', 'HIDRAW', 'INPUT_EVDEV', 'CRYPTO_ECDH', 'CRYPTO_CCM'):
      check('CONFIG_' + feature + '=y' in config, feature)
    for feature in ('BT_BNEP', 'BT_RFCOMM'):
      check('# CONFIG_' + feature + ' is not set' in config, feature)
    path = work / 'board.dtb'

    def prop(node, name):
      return subprocess.check_output(['fdtget', str(path), node, name], text=True).strip()

    matches = 0
    offset = 0
    while True:
      offset = kernel.find(b'\xd0\x0d\xfe\xed', offset)
      if offset < 0:
        break
      length = struct.unpack_from('>I', kernel, offset + 4)[0]
      dtb = kernel[offset:offset + length]
      offset += 4
      if not 40 <= length <= 1024 * 1024 or len(dtb) != length or b'comma mici\0' not in dtb:
        continue
      path.write_bytes(dtb)
      if prop('/', 'model') != 'comma mici':
        continue
      gps, radio = (prop('/aliases', 'hsuart' + n) for n in ('0', '1'))
      check(gps != radio and all(prop(dev, 'status') in ('ok', 'okay') for dev in (gps, radio)), 'GPS/Bluetooth UART')
      print('comma mici GPS ttyHS0', gps, 'Bluetooth ttyHS1', radio)
      matches += 1
    check(matches >= 1, 'no comma four DTB')
  print('Official and rebuilt boot signatures, stock boot parameters, embedded kernel config and device tree verified.')


if __name__ == '__main__':
  main()
