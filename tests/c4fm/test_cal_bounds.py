#!/usr/bin/env python3
"""MD-UV380 5 W calibration regression on a linked ARM ELF. No donor, radio or flash writes."""
import argparse
from hashlib import sha256
from pathlib import Path
import struct

from test_codec import Target
from test_rx import FW


DEFAULT = FW / 'build-c4fm-dn8rc1/OpenMDUV380-C4FM-DN-v8-RC1.elf'
LOCAL = 0x10000
MARK = bytes.fromhex('00 25 00 40 00 45 01 40')
PAGE = 256
N = 512
GUARD = b'\xa5'


def table(seed, marked=False):
    raw = bytearray((i * 7 + seed) % 121 for i in range(N))
    if marked:
        raw[0x1b0:0x1b8] = MARK
    return bytes(raw)


def converted(raw, scaled):
    """Original 5 W coefficients. Compare every byte, including untouched fields."""
    buf = bytearray(raw)
    buf[0x1b0:0x1b8] = MARK
    def f32(value):
        return struct.unpack('<f', struct.pack('<f', value))[0]
    def multiply(value, coefficient):
        return int(f32(value * f32(coefficient)))
    for off, count, verylow, middle, high in ((0, 9, .72, 1.05, 1.25), (9, 5, .63, 1., 1.10)):
        for i in range(off, off + count):
            buf[0x1a0 + i] = multiply(raw[0x20 + i], verylow)
            if scaled:
                buf[0x190 + i] = multiply(raw[0x190 + i], middle)
                buf[0x10 + i] = multiply(raw[0x10 + i], high)
    return bytes(buf)


class Radio:
    """Model only the flash bus, persistence sink, scheduler lock and USB transport."""
    def __init__(self, path):
        self.t = Target(path)
        self.local = b'\xff' * N
        self.factory = table(3) + bytes((i + 1) % 256 for i in range(PAGE))
        self.cs = False
        self.address = None
        self.events = []
        self.writes = []
        self.fail = set()  # (operation, byte address); HAL can fail after delivering a prefix
        self.persist = True
        self.replies = []
        self.live = self.t.call('calibrationGetLocalDataPointer')
        self.t.cpu.mem_write(self.live, b'\xa7' * N)  # CCM is not cleared by reset
        self.t.hook('HAL_GPIO_WritePin', self.select)
        self.t.hook('HAL_SPI_Transmit', self.tx)
        self.t.hook('HAL_SPI_Receive', self.rx)
        self.t.hook('SPI_Flash_write', self.save)
        for name in ('vPortEnterCritical', 'vPortExitCritical'):
            self.t.hook(name, lambda *_: 0)
        self.t.hook('ysfRadioRelease', lambda *_: 1)  # no active RF owner in this test
        self.t.hook('CDC_Transmit_FS', self.reply)

    def select(self, port, pin, state, _):
        assert (port, pin) == (0x40020c00, 1 << 7) and state in (0, 1)
        assert self.cs == bool(state), 'unbalanced flash CS'
        self.cs = not state
        self.address = None
        self.events.append('select' if self.cs else 'release')
        return 0

    def tx(self, spi, src, n, timeout):
        assert self.cs and self.address is None and timeout == 0xffffffff
        assert spi == self.t.symbols['hspi1']
        cmd = self.t.read(src, n)
        addr = int.from_bytes(cmd[1:4], 'big')
        assert (cmd[:1] == b'\x03' and n == 4 and addr == LOCAL) or (
            cmd[:1] == b'\x48' and n == 5 and cmd[4] == 0 and addr in (0x1000, 0x2000, 0x3000))
        self.address = addr
        self.events.append(('tx', addr))
        return 2 if ('tx', addr) in self.fail else 0  # HAL_BUSY / HAL_OK

    def rx(self, spi, dst, n, timeout):
        assert self.cs and self.address is not None and timeout == 0xffffffff
        assert spi == self.t.symbols['hspi1']
        addr = self.address
        if addr == LOCAL:
            assert n == N
            data = self.local
        else:
            assert 0 < n <= PAGE
            off = (addr // 0x1000 - 1) * PAGE
            data = self.factory[off:off + n]
        assert len(data) == n
        self.events.append(('rx', addr, n))
        failed = ('rx', addr) in self.fail
        self.t.cpu.mem_write(dst, data[:min(19, n)] if failed else data)
        return 3 if failed else 0  # HAL_TIMEOUT / HAL_OK

    def save(self, addr, ptr, n, _):
        assert (addr, ptr, n) == (LOCAL, self.live, N) and not self.cs
        self.writes.append(self.t.read(ptr, n))
        return int(self.persist)

    def reply(self, ptr, n, *_):
        self.replies.append(self.t.read(ptr, n))
        return 0

    def cps(self, area, addr, n):
        self.t.cpu.mem_write(self.t.symbols['com_requestbuffer'], struct.pack('>cBIH', b'R', area, addr, n))
        self.t.cpu.mem_write(self.t.symbols['com_request'], struct.pack('<I', 1))
        self.t.cpu.mem_write(self.t.symbols['settingsUsbMode'], bytes(4))
        self.replies.clear()
        self.t.call('tick_com_request')
        assert len(self.replies) == 1 and not self.cs
        return self.replies[0]

    def data(self):
        return self.t.read(self.live, N)


def transaction(addr, n):
    return ['select', ('tx', addr), ('rx', addr, n), 'release']


def check_reader(path):
    r = Radio(path)
    t = r.t
    guard_size = 12
    guard = GUARD * guard_size
    buf = guard + GUARD * (PAGE * 3) + guard
    addr = t.put(0, buf) + guard_size
    good = ((0, 1), (0, 255), (0, 256), (0, 257), (0, 511), (0, 512), (0, 513),
            (0, 768), (1, 1), (1, 256), (1, 257), (1, 512), (2, 1), (2, 255), (2, 256))
    for start, n in good:
        r.events.clear()
        t.put(0, buf)
        assert t.call('SPI_Flash_readSecurityRegisters', start, addr, n) == 1
        off = start * PAGE
        expected = guard + r.factory[off:off + n] + GUARD * (PAGE * 3 - n) + guard
        assert t.read(addr - guard_size, len(buf)) == expected
        assert r.events == sum((transaction((start + i // PAGE + 1) * 0x1000, min(PAGE, n - i))
                                for i in range(0, n, PAGE)), [])
    for start, n, dst in ((-1, 1, addr), (3, 1, addr), (0, -1, addr), (1, 0, addr), (1, 1, 0),
                          (0, 769, addr), (1, 513, addr), (2, 257, addr), (0, 0x7fffffff, addr)):
        r.events.clear()
        t.put(0, buf)
        assert t.call('SPI_Flash_readSecurityRegisters', start, dst, n) == 0
        assert not r.events and t.read(addr - guard_size, len(buf)) == buf
    for loc in (0x1000, 0x2000, 0x3000):
        for op in ('tx', 'rx'):
            r.events.clear()
            t.put(0, buf)
            r.fail = {(op, loc)}
            assert t.call('SPI_Flash_readSecurityRegisters', 0, addr, PAGE * 3) == 0
            log = sum((transaction(a, PAGE) for a in range(0x1000, loc, 0x1000)), [])
            log += ['select', ('tx', loc)] + ([('rx', loc, PAGE)] if op == 'rx' else []) + ['release']
            assert r.events == log and not r.cs
            assert t.read(addr - guard_size, guard_size) == t.read(addr + PAGE * 3, guard_size) == guard
    return t.stack_used()


def check_getters(t, raw):
    """PA and digital I/Q at every MD-UV380 calibration frequency."""
    out = t.put(1200, bytes(16))
    for off, count, iq, step, pa in ((0, 9, 40000000, 1000000, 40000000),
                                      (9, 5, 13600000, 950000, 13500000)):
        for i in range(count):
            assert t.call('calibrationGetDigitalIGainForFrequency', iq + i * step) == raw[0x130 + off + i]
            assert t.call('calibrationGetDigitalQGainForFrequency', iq + i * step) == raw[0x140 + off + i]
            t.call('calibrationGetPowerForFrequency', pa + i * 1000000, out)
            assert struct.unpack('<4I', t.read(out, 16)) == tuple(
                raw[p + off + i] << 4 for p in (0x1a0, 0x20, 0x190, 0x10))


def check_load(path):
    r = Radio(path)
    t = r.t
    r.local = table(11, True)
    # A unit can have zero per-band I/Q or PA fields; retain its genuine marked table byte-for-byte.
    old = bytearray(r.local)
    old[0x130:0x14e] = bytes(0x1e)
    old[0x10:0x1e] = bytes(14)
    r.local = bytes(old)
    t.call('calibrationInit')
    assert t.call('calibrationIsLoaded') == 1 and r.data() == r.local
    check_getters(t, r.local)
    assert r.events == transaction(LOCAL, N) and not r.writes
    for op in ('tx', 'rx'):
        for loc in (0x1000, 0x2000):
            r.fail = {(op, loc)}
            assert t.call('calibrationReadFactory', 1) == 0 and r.data() == r.local and not r.writes
    for fill in (b'\x00', b'\xff'):
        for page in (0, 1):
            bad = bytearray(table(9, True))
            bad[page * PAGE:(page + 1) * PAGE] = fill * PAGE
            bad[0x1b0:0x1b8] = MARK  # the marker alone must not make a page appear plausible
            r.factory, r.fail = bytes(bad), set()
            assert t.call('calibrationReadFactory', 1) == 0 and r.data() == r.local and not r.writes
    r.factory = table(5)
    for mode in (0, 1):
        assert t.call('calibrationReadFactory', mode) == 1 and r.data() == converted(r.factory, mode)
        check_getters(t, converted(r.factory, mode))
        assert not r.writes
    peak = t.stack_used()

    for failed in ('tx', 'rx', None):
        r = Radio(path)
        t = r.t
        if failed:
            r.fail = {(failed, LOCAL)}
        t.call('calibrationInit')
        exp = converted(r.factory[:N], True)
        assert t.call('calibrationIsLoaded') == 1 and r.data() == exp
        assert r.writes == ([] if failed else [exp])
        r.persist = False
        assert t.call('calibrationSaveLocal') == 0 and r.data() == exp
        peak = max(peak, t.stack_used())
    for faults in ({('rx', LOCAL), ('rx', 0x2000)}, {('tx', 0x1000)}, set()):
        r = Radio(path)
        t = r.t
        r.fail = faults
        if not faults:
            r.factory = b'\xff' * N
        t.call('calibrationInit')
        assert t.call('calibrationIsLoaded') == 0 and r.data() == bytes(N)
        assert t.call('calibrationSaveLocal') == 0 and not r.writes
        peak = max(peak, t.stack_used())
    r = Radio(path)
    r.local = bytes(0x1b0) + MARK + bytes(N - 0x1b8)
    r.t.call('calibrationInit')
    assert r.t.call('calibrationIsLoaded') == 1 and r.data() == converted(r.factory[:N], True) and not r.writes
    return max(peak, r.t.stack_used())


def check_cps(path):
    r = Radio(path)
    def reply(payload):
        return b'R' + len(payload).to_bytes(2, 'big') + payload
    assert r.cps(1, LOCAL, N) == b'-' and not r.events
    r.local = table(17, True)
    r.t.call('calibrationInit')
    r.events.clear()
    assert r.cps(1, LOCAL, N) == reply(r.local) and r.cps(1, LOCAL + N - 1, 1) == reply(r.local[-1:])
    assert not r.events
    assert r.cps(10, 1, 257) == reply(r.factory[PAGE:PAGE + 257])
    assert r.events == transaction(0x2000, PAGE) + transaction(0x3000, 1)
    r.events.clear()
    for start, size in ((3, 1), (2, 257), (0, 0), (1, 513)):
        assert r.cps(10, start, size) == b'-' and not r.events
    r.fail = {('rx', 0x2000)}
    assert r.cps(10, 0, N) == b'-' and r.events == transaction(0x1000, PAGE) + transaction(0x2000, PAGE)
    assert not r.writes


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--elf', type=Path, default=DEFAULT)
    parser.add_argument('--sha256', help='require the exact candidate digest before any test')
    args = parser.parse_args()
    digest = sha256(args.elf.read_bytes()).hexdigest()
    if args.sha256 and digest != args.sha256.lower():
        parser.error('ELF digest mismatch: ' + digest)
    print('ELF SHA-256:', digest)
    peak = max(check_reader(args.elf), check_load(args.elf))
    check_cps(args.elf)
    s = Target(args.elf).symbols
    free_ram = 0x20020000 - (s['_ebss'] + s['_Min_Heap_Size'] + s['_Min_Stack_Size'])
    free_ccm = 0x10010000 - s['_eccmram']
    assert free_ram > 0 and free_ccm > 0 and 0 < peak < 512
    print(f'PASS: page bounds, HAL faults/CS, all 512 calibration bytes, first migration, CPS replies; '
          f'ARM stack watermark {peak} B (HAL/scheduler hooks); static headroom RAM {free_ram} B, CCM {free_ccm} B')


if __name__ == '__main__':
    main()
