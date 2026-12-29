# cython: language_level=3
# distutils: language=c++
"""CAN integer loops. Keep Python arbitrary-width integers and rounding semantics."""
import math
from array import array
from functools import cache
from cpython.long cimport PyLong_AsUnsignedLongLongMask
from libc.math cimport floor
from libcpp.vector cimport vector
from cpython.bytes cimport PyBytes_CheckExact, PyBytes_AS_STRING, PyBytes_GET_SIZE
from cpython.bytearray cimport PyByteArray_CheckExact, PyByteArray_AS_STRING, PyByteArray_GET_SIZE
from libc.stdint cimport uint64_t, int64_t, int32_t
from libc.string cimport memcpy
from opendbc.car.carlog import carlog
from opendbc.can.dbc import SignalType

cdef enum:
  # Fields per signal in a compiled layout: lsb, msb, size, little endian, signed.
  LAYOUT_FIELDS = 5
  # Widest signal decoded with C integers; the sign step needs 1 << size to fit in int64.
  LAYOUT_MAX_SIZE = 62


def publish(list names, list values, list history, dict latest, dict timestamps, nanos):
  """Commit one validated sample, keeping Python values and nanoseconds intact."""
  cdef Py_ssize_t i
  cdef list samples
  for i in range(len(names)):
    name = names[i]
    value = values[i]
    samples = history[i]
    samples.append(value)
    latest[name] = value
    timestamps[name] = nanos


cdef struct Slice:
  int index, right, mask, left

cdef struct Field:
  int end
  int64_t sign
  double factor, offset
  bint check


cdef class Decoder:
  """Compile fixed DBC bit locations once, preserving short-frame traversal order."""
  cdef vector[Slice] slices
  cdef vector[Field] fields
  cdef list signals

  def __init__(self, list signals):
    cdef int i, width, lo, hi, msb, lsb
    self.signals = signals
    for sig in signals:
      msb, lsb, width = sig.msb, sig.lsb, sig.size
      if not 1 <= width <= 53:
        raise ValueError("signal not exactly representable as a double")
      i = msb // 8
      while width:
        lo = lsb % 8 if i == lsb // 8 else 0
        hi = msb % 8 if i == msb // 8 else 7
        if not (0 <= i < 64 and 0 < hi - lo + 1 <= width):
          raise ValueError("invalid signal layout")
        width -= hi - lo + 1
        self.slices.push_back(Slice(i, lo, (1 << (hi - lo + 1)) - 1, width))
        i += -1 if sig.is_little_endian else 1
      sign = 1 << (sig.size - 1) if sig.is_signed else 0
      self.fields.push_back(Field(self.slices.size(), sign, sig.factor, sig.offset,
                                  sig.calc_checksum is not None or sig.type == SignalType.COUNTER))

  def decode(self, bytes data not None):
    cdef size_t i
    cdef int j = 0
    cdef int64_t value
    cdef Field f
    cdef Slice part
    cdef list values = [], checks = []
    for i in range(self.fields.size()):
      f = self.fields[i]
      value = 0
      while j < f.end:
        part = self.slices[j]
        if part.index >= len(data):
          break
        value |= (<int64_t>((data[part.index] >> part.right) & part.mask)) << part.left
        j += 1
      j = f.end
      value = (value ^ f.sign) - f.sign
      if f.check:
        checks.append((self.signals[i], value))
      values.append(value * f.factor + f.offset)
    return values, checks


cdef object raw_value(object dat, object sig):
  cdef int i, bits, lsb, msb, size
  cdef int sig_lsb = sig.lsb, sig_msb = sig.msb
  cdef bint little = sig.is_little_endian
  cdef object ret, d
  ret = 0
  i = sig_msb // 8
  bits = sig.size
  while 0 <= i < len(dat) and bits > 0:
    lsb = sig_lsb if (sig_lsb // 8) == i else i * 8
    msb = sig_msb if (sig_msb // 8) == i else (i + 1) * 8 - 1
    size = msb - lsb + 1
    d = (dat[i] >> (lsb - (i * 8))) & (((<object>1) << size) - 1)
    ret |= d << (bits - size)
    bits -= size
    i = i - 1 if little else i + 1
  return ret


def compile_layout(signals):
  """Pack each signal's bit layout for raw_values_layout, or None if any signal needs Python integers.

  Signals wider than LAYOUT_MAX_SIZE bits, or with negative bit positions, stay on raw_values.
  """
  cdef list fields = []
  for sig in signals:
    size = sig.size
    if not 0 < size <= LAYOUT_MAX_SIZE or sig.lsb < 0 or sig.msb < 0:
      return None
    fields.extend((sig.lsb, sig.msb, size, 1 if sig.is_little_endian else 0, 1 if sig.is_signed else 0))
  return array('i', fields).tobytes()


def raw_values_layout(dat, bytes layout not None):
  """raw_values() for a compile_layout() layout, with the same results.

  Returns None, so the caller uses raw_values(), when dat is not exactly bytes/bytearray (a subclass
  may override __getitem__), a signal size is outside 1..62, or a signal's bit walk leaves the
  0..8 bits-per-byte range where raw_value would raise or need Python integers.
  """
  cdef const unsigned char* buf
  cdef Py_ssize_t n, k, count, i
  cdef int lsb, msb, size, bits, lo, hi, width
  cdef bint little
  cdef uint64_t ret, d
  cdef int64_t value
  cdef list result = []
  cdef const char* fields = PyBytes_AS_STRING(layout)
  cdef int32_t f[LAYOUT_FIELDS]
  if PyBytes_CheckExact(dat):
    buf = <const unsigned char*>PyBytes_AS_STRING(dat)
    n = PyBytes_GET_SIZE(dat)
  elif PyByteArray_CheckExact(dat):
    buf = <const unsigned char*>PyByteArray_AS_STRING(dat)
    n = PyByteArray_GET_SIZE(dat)
  else:
    return None
  count = PyBytes_GET_SIZE(layout) // (LAYOUT_FIELDS * sizeof(int32_t))
  for k in range(count):
    memcpy(f, fields + k * LAYOUT_FIELDS * sizeof(int32_t), LAYOUT_FIELDS * sizeof(int32_t))
    lsb = f[0]
    msb = f[1]
    size = f[2]
    little = f[3] != 0
    if size <= 0 or size > LAYOUT_MAX_SIZE:
      return None
    ret = 0
    i = msb // 8
    bits = size
    while 0 <= i < n and bits > 0:
      lo = lsb if (lsb // 8) == i else i * 8
      hi = msb if (msb // 8) == i else (i + 1) * 8 - 1
      width = hi - lo + 1
      if width < 0 or width > 8 or width > bits or lo - i * 8 < 0:
        return None
      d = (buf[i] >> (lo - i * 8)) & ((1 << width) - 1)
      ret |= d << (bits - width)
      bits -= width
      i = i - 1 if little else i + 1
    if f[4] and (ret >> (size - 1)) & 1:
      value = <int64_t>ret - ((<int64_t>1) << size)
      result.append(value)
    else:
      result.append(ret)
  return result


def raw_values(dat, signals):
  cdef object sig, value
  cdef list result = []
  for sig in signals:
    value = raw_value(dat, sig)
    if sig.is_signed:
      value -= ((value >> (sig.size - 1)) & 1) * (1 << sig.size)
    result.append(value)
  return result


cpdef set_value(bytearray msg, object sig, object ival):
  cdef int i, bits, shift, size, mask, lsb = sig.lsb
  cdef bint little = sig.is_little_endian
  i = lsb // 8
  bits = sig.size
  if sig.size < 64:
    ival &= (1 << sig.size) - 1
  while 0 <= i < len(msg) and bits > 0:
    shift = lsb % 8 if (lsb // 8) == i else 0
    size = min(bits, 8 - shift)
    mask = (((<object>1) << size) - 1) << shift
    msg[i] &= ~mask
    msg[i] |= (ival & (((<object>1) << size) - 1)) << shift
    bits -= size
    ival >>= size
    i = i + 1 if little else i - 1


cdef class WriteField:
  """Immutable DBC slices, in the same LSB-first order as set_value."""
  cdef object signal
  cdef double offset, factor
  cdef bint counter
  cdef vector[Slice] slices

  def __init__(self, sig, int length):
    cdef int i, shift, width, used = 0
    self.signal = sig
    self.offset, self.factor = sig.offset, sig.factor
    self.counter = sig.type == SignalType.COUNTER or sig.name == "COUNTER"
    if not 0 < sig.size <= 64:
      return
    i, shift = divmod(sig.lsb, 8)
    while 0 <= i < length and used < sig.size:
      width = min(sig.size - used, 8 - shift)
      self.slices.push_back(Slice(i, used, ((1 << width) - 1) << shift, shift))
      used += width
      shift = 0
      i += 1 if sig.is_little_endian else -1

  cdef void write_bits(self, bytearray data, uint64_t raw) except *:
    cdef size_t j
    cdef Slice part
    for j in range(self.slices.size()):
      part = self.slices[j]
      data[part.index] = (data[part.index] & ~part.mask) | (((raw >> part.right) << part.left) & part.mask)

  cdef void write_raw(self, bytearray data, object value) except *:
    if not self.slices.empty() and type(value) is int:
      self.write_bits(data, PyLong_AsUnsignedLongLongMask(value))
    else:
      set_value(data, self.signal, value)

  cdef void write(self, bytearray data, object value) except *:
    cdef double number, rounded
    if (type(value) is float or type(value) is int or type(value) is bool) and not self.slices.empty():
      number = value
      rounded = floor((number - self.offset) / self.factor + 0.5)
      if -9223372036854775808.0 <= rounded < 9223372036854775808.0:
        self.write_bits(data, <uint64_t><int64_t>rounded)
        return

    # Preserve arbitrary precision, non-builtin numeric types and Python exceptions.
    sig = self.signal
    ival = int(math.floor((value - sig.offset) / sig.factor + 0.5))
    if ival < 0:
      ival = (1 << sig.size) + ival
    set_value(data, sig, ival)


@cache
def prepare(dbc):
  # Only transmit DBCs need these plans. No values or sender state are shared.
  return {addr: {name: WriteField(sig, msg.size) for name, sig in msg.sigs.items()}
          for addr, msg in dbc.addr_to_msg.items()}


def pack(dbc, dict counters, address, dict values, rx_counter=None):
  msg = dbc.addr_to_msg.get(address)
  if msg is None:
    carlog.error(f"msg not found for {address=}")
    return bytearray()
  cdef WriteField field
  cdef dict fields = prepare(dbc)[address]
  dat = bytearray(msg.size)
  counter_set = False
  for name, value in values.items():
    field = fields.get(name)
    if field is None:
      carlog.error(f"unknown signal {name=} in {msg.name}")
      continue
    field.write(dat, value)
    if field.counter:
      counters[address] = int(value)
      counter_set = True
  sig_counter = msg.counter
  if sig_counter and not counter_set:
    if address not in counters:
      counters[address] = 0 if rx_counter is None else (int(rx_counter) + 1) % (1 << sig_counter.size)
    field = fields[sig_counter.name]
    field.write_raw(dat, counters[address])
    counters[address] = (counters[address] + 1) % (1 << sig_counter.size)
  sig_checksum = msg.checksum
  if sig_checksum and sig_checksum.calc_checksum:
    checksum = sig_checksum.calc_checksum(address, sig_checksum, dat)
    field = fields[sig_checksum.name]
    field.write_raw(dat, checksum)
  return dat
