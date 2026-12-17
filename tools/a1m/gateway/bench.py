"""Cortex-M7 driver regression bench. No boot image, CAN adapter or device access."""
import argparse
import csv
import json
import operator
import shutil
import struct
import subprocess
import tempfile
from functools import reduce
from pathlib import Path

from elftools.elf.elffile import ELFFile
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_MCLASS, UC_MODE_THUMB
from unicorn.arm_const import UC_ARM_REG_LR, UC_ARM_REG_PC, UC_ARM_REG_R0, UC_ARM_REG_SP, UC_CPU_ARM_CORTEX_M7

HERE = Path(__file__).resolve().parent
PANDA = HERE.parents[2] / "panda"
PIN = "2ac5253ddb7f7533b7f082796cb7016ef71fdd1e"
DLC = (*range(9), 12, 16, 20, 24, 32, 48, 64)
SCRATCH, STOP, RAM = 0x200e0000, 0x10f000, 0x4000ac00
IR, RXF0C, TXBC, TXFQS, TXBRP, TXBAR, TXBTIE = 0x50, 0xa0, 0xc0, 0xc4, 0xcc, 0xd0, 0xe0
TC, TFE, FULL = 1 << 9, 1 << 11, 1 << 21


def build(root, candidate):
  if subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=PANDA, text=True).strip() != PIN:
    raise RuntimeError("Review overlay against the new Panda revision before updating PIN")
  subprocess.run(["git", "diff", "--quiet", "HEAD", "--", "board"], cwd=PANDA, check=True)
  linker = shutil.which("ld.lld")
  if not linker:
    sysroot = subprocess.check_output(["rustc", "--print", "sysroot"], text=True).strip()
    linker = next(Path(sysroot).glob("lib/rustlib/*/bin/gcc-ld/ld.lld"))
  extra = []
  if candidate:
    for name in ("board/drivers/fdcan.h", "board/stm32h7/llfdcan.h"):
      (root / name).parent.mkdir(parents=True, exist_ok=True)
      shutil.copyfile(PANDA / name, root / name)
    subprocess.run(["git", "apply", "--no-index", HERE / "panda.patch"], cwd=root, check=True)
    shutil.copyfile(HERE / "gateway_slot.h", root / "board/drivers/gateway_slot.h")
    extra = ["-DA1M_GATEWAY_BENCH", "-I", root]
  obj = root / "driver.o"
  subprocess.run(["clang", "-target", "arm-none-eabi", "-mcpu=cortex-m7", "-mthumb", "-mfloat-abi=hard", "-mfpu=fpv5-d16",
                  "-std=gnu11", "-ffreestanding", "-fno-builtin", "-ffunction-sections", "-fdata-sections", "-Os",
                  "-DSTM32H7", "-DSTM32H725xx", "-DALLOW_DEBUG", "-DHEALTH_PACKET_VERSION=0", "-DCAN_PACKET_VERSION_HASH=0",
                  '-DGITVERSION="bench"', *extra, "-I.", "-Iboard/stm32h7/inc", "-Iboard/stm32h7", "-I../opendbc_repo",
                  "-c", "board/main.c", "-o", obj], check=True, cwd=PANDA)
  elf = root / ("candidate.elf" if candidate else "stock.elf")
  subprocess.run([linker, "-T", HERE / "bench.ld", "--gc-sections", "-u", "memcpy", "--defsym=__aeabi_memcpy4=memcpy",
                  "-u", "can_set_orientation", "-u", "llcan_init", "-u", "can_push", "-u", "can_pop", obj, "-o", elf], check=True)
  return elf


def header(addr):
  return (1 << 30) | addr if addr > 0x7ff else addr << 18


def packet(addr, data=bytes(8), src=0, fd=True, flags=0, corrupt=False):
  head = struct.pack("<BI", int(fd) | (src << 1) | (DLC.index(len(data)) << 4), (addr << 3) | ((addr > 0x7ff) << 2) | flags)
  crc = reduce(operator.xor, head + data) ^ int(corrupt)
  return (head + bytes([crc]) + data).ljust(72, b"\0")


class Driver:
  """Execute the actual driver against scripted register inputs. MMIO writes are observations, not bus acknowledgements."""
  def __init__(self, path, bus=2, flipped=False):
    self.u = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
    self.u.ctl_set_cpu_model(UC_CPU_ARM_CORTEX_M7)
    for start, size in [(0x100000, 0x10000), (0x20000000, 0x100000), (0x40000000, 0x100000), (0xe000e000, 0x2000)]:
      self.u.mem_map(start, size)
    with path.open("rb") as f:
      elf = ELFFile(f)
      self.sym = {s.name: s["st_value"] for s in elf.get_section_by_name(".symtab").iter_symbols()}
      for section in elf.iter_sections():
        if section["sh_flags"] & 2 and section["sh_type"] != "SHT_NOBITS":
          self.u.mem_write(section["sh_addr"], section.data())
    self.bus = bus
    self.core = 2 - bus if flipped else bus
    self.base = self.read(self.sym["cans"] + 4 * self.core)
    self.queue = self.read(self.sym["can_queues"] + 4 * bus)
    self.call("can_set_orientation", int(flipped))
    self.init()

  def init(self):
    assert self.call("llcan_init", self.base) == 1
    tx = self.read(self.base + TXBC)
    self.slot = (tx >> 16) & 63
    self.tx = RAM + (tx & 0xfffc)
    assert (tx >> 24) == 1
    assert (self.read(self.base + RXF0C) >> 16) & 127 == 46 - self.slot
    assert self.tx + 72 * (1 + self.slot) == RAM + (self.core + 1) * 3384
    assert self.read(self.base + TXBTIE) == self.slot

  def read(self, addr):
    return int.from_bytes(self.u.mem_read(addr, 4), "little")

  def write(self, addr, value):
    self.u.mem_write(addr, struct.pack("<I", value))

  def call(self, name, *args):
    self.u.reg_write(UC_ARM_REG_SP, 0x200ff000)
    self.u.reg_write(UC_ARM_REG_LR, STOP | 1)
    for i, value in enumerate(args):
      self.u.reg_write(UC_ARM_REG_R0 + i, value)
    self.u.emu_start(self.sym[name], STOP, count=100000)
    assert self.u.reg_read(UC_ARM_REG_PC) == STOP, name
    return self.u.reg_read(UC_ARM_REG_R0)

  def push(self, msg):
    self.u.mem_write(SCRATCH, msg)
    return self.call("can_push", self.queue, SCRATCH)

  def pop(self, echo=False):
    if self.call("can_pop", self.sym["can_rx_q"] if echo else self.queue, SCRATCH):
      raw = self.u.mem_read(SCRATCH, 72)
      return bytes(raw[:6 + DLC[raw[0] >> 4]])
    return None

  def run(self, busy=None, irq=0, pending=False):
    if busy is not None:
      self.write(self.tx + self.slot * 72, header(busy))
    self.write(self.base + TXFQS, (self.slot << 16) | (FULL if busy is not None else 1))
    self.write(self.base + TXBRP, int(pending))
    self.write(self.base + IR, irq)
    self.write(self.base + TXBAR, 0)
    self.call("process_can", self.core)
    return self.read(self.base + TXBAR)

  def check_tx(self, index, addr, data):
    offset = self.tx + 72 * index
    assert self.read(offset) == header(addr)
    assert (self.read(offset + 4) >> 16) & 0x2f == 0x20 | DLC.index(len(data))
    assert self.u.mem_read(offset + 8, len(data)) == data
    assert self.pop(echo=True) == packet(addr, data, self.bus, flags=2)[:6 + len(data)]
    assert self.pop(echo=True) is None


CLOCK = 0xa5
SYNC = bytes([0x20, *range(1, 16)])
FOLLOW = bytes([0x28, *range(1, 16)])


def regression(stock, candidate):
  for flipped in (False, True):
    for path in (stock, candidate):
      for bus in (0, 1, 2):
        a = Driver(path, bus, flipped)
        assert a.slot == int(bus == 2 and path == candidate)
        assert a.push(packet(CLOCK, SYNC))
        # A TX acknowledgement must preserve a concurrent receive and protocol error IRQ.
        other = 1 | (1 << 27)
        assert a.run(0x301, irq=other | TFE) == a.slot
        assert a.read(a.base + IR) == (TFE if path == candidate else other | TFE)
        if not a.slot:
          assert a.run(irq=TFE) == 1
        a.check_tx(0, CLOCK, SYNC)
        assert a.pop() is None

    # A busy dedicated slot must not be overwritten. Keep SYNC before its follow-up.
    a = Driver(candidate, flipped=flipped)
    assert a.push(packet(CLOCK, SYNC)) and a.run(0x301, pending=True) == 0
    assert a.run(0x301) == 1
    assert a.push(packet(CLOCK, FOLLOW))
    assert a.run(0x301) == 0 and a.run(irq=TFE) == 0
    a.check_tx(0, CLOCK, SYNC)
    assert a.run(irq=TC) == 2
    a.check_tx(1, CLOCK, FOLLOW)
    assert a.run(irq=TFE | TC) == 0
    assert a.push(packet(CLOCK, FOLLOW)) and a.run(CLOCK << 18) == 1
    a.check_tx(0, CLOCK, FOLLOW)
    a.init()
    assert a.push(packet(CLOCK, SYNC)) and a.run(0x301) == 1
    a.check_tx(0, CLOCK, SYNC)

  for msg in (packet(CLOCK, SYNC, src=2), packet(CLOCK, SYNC, src=1), packet(CLOCK, SYNC, fd=False),
              packet(CLOCK, SYNC, flags=1), packet(CLOCK, SYNC, flags=2), packet(CLOCK, SYNC, flags=4),
              packet(CLOCK, SYNC[:8]), packet(CLOCK, bytes(16)), packet(CLOCK + 1, SYNC)):
    a = Driver(candidate)
    assert a.push(msg) and a.run(0x301) == 0
    assert a.pop() == msg[:6 + DLC[msg[0] >> 4]] and a.pop(echo=True) is None

  a = Driver(candidate)
  assert a.push(packet(CLOCK, SYNC, corrupt=True)) and a.run(0x301) == 0
  assert a.pop() is None and a.pop(echo=True) is None
  for addr in [0x40, CLOCK, (CLOCK << 18) - 1]:
    a = Driver(candidate)
    assert a.push(packet(CLOCK, SYNC)) and a.run(addr) == 0
    assert a.pop() == packet(CLOCK, SYNC)[:22]
    assert a.push(packet(addr)) and a.push(packet(CLOCK, SYNC)) and a.run(0x301) == 0
    assert a.pop() == packet(addr)[:14] and a.pop() == packet(CLOCK, SYNC)[:22]

  # Wrap at both the last clock and inside the older prefix. Never scan an unbounded queue.
  for ahead in [0, 1, 8, 9, 414]:
    a = Driver(candidate)
    size = a.read(a.queue + 8)
    for offset in (0, 4):
      a.write(a.queue + offset, size - 1 - min(ahead, 2))
    for k in range(ahead):
      assert a.push(packet(0x200 + k))
    assert a.push(packet(CLOCK, SYNC))
    assert a.run(0x301) == int(ahead <= 8)
    for k in range(ahead):
      assert a.pop() == packet(0x200 + k)[:14]
    if ahead > 8:
      assert a.pop() == packet(CLOCK, SYNC)[:22]
    else:
      a.check_tx(0, CLOCK, SYNC)
    assert a.pop() is None
  print("PASS  ARM register, queue, priority, order, checksum and echo tests")


def replay(stock, candidate, fixtures, output):
  """Condition on a full hardware FIFO. The recording cannot tell us whether it actually was full."""
  rows = []
  for event in json.loads(fixtures.read_text()):
    prev = event["prev"][0]
    queue = [(addr, bytes.fromhex(payload)) for addr, payload in event["queue"]]
    data = bytes.fromhex(event["payload"])
    assert len(data) == 16 and data[0] == 0x20
    deferral = [addr for addr in [prev, *(a for a, _ in queue)] if (addr <= CLOCK if addr <= 0x7ff else addr >> 18 < CLOCK)]
    possible = not deferral and len(queue) <= 8
    for path in (stock, candidate):
      a = Driver(path, flipped=event["flipped"])
      for addr, payload in queue:
        assert a.push(packet(addr, payload))
      assert a.push(packet(CLOCK, data))
      result = a.run(prev)
      assert result == int(possible and path == candidate)
      if result:
        a.check_tx(0, CLOCK, data)
      # Release the modeled hardware FIFO, then drain the remaining frames in order.
      for addr, payload in queue + ([] if result else [(CLOCK, data)]):
        assert a.run(irq=TFE) == 1 << a.slot
        a.check_tx(a.slot, addr, payload)
      assert a.pop() is None and a.run(irq=TC | TFE) == 0
    rows.append([event["drive"], event["EE_s"], event["sync_s"], event["span"], hex(prev), len(queue),
                 " ".join(map(hex, deferral)), 0, result])
  with output.open("w", newline="") as f:
    csv.writer(f).writerows([["drive", "event_s", "sync_s", "span_bytes", "assumed_fifo", "assumed_ahead", "priority_wait",
                             "stock_busy_submit", "bench_busy_submit"], *rows])
  print(f"PASS  {len(rows)} queue scenarios, {sum(row[-1] for row in rows)} new submissions under the busy FIFO assumption")


def main():
  if not __debug__:
    raise RuntimeError("Run with Python assertions enabled")
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("--fixtures", type=Path)
  parser.add_argument("--output", type=Path)
  args = parser.parse_args()
  if bool(args.fixtures) != bool(args.output):
    parser.error("Supply --fixtures and --output together")
  with tempfile.TemporaryDirectory() as tmp:
    stock = build(Path(tmp), False)
    candidate = build(Path(tmp), True)
    regression(stock, candidate)
    if args.fixtures:
      replay(stock, candidate, args.fixtures, args.output)


if __name__ == "__main__":
  main()
