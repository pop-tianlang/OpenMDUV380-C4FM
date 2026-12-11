#!/usr/bin/env python3
"""Run the linked bench TX controller/DN encoder with fake GPIO, SPI and mic DMA.

The model records slot bytes and PA GPIO commands. It cannot validate a carrier,
frequency deviation, modem pulse shape, analogue power or interrupt latency.
"""
import argparse
from pathlib import Path
import struct

from unicorn import UC_HOOK_MEM_WRITE

from make_vectors import make_frame
from test_codec import CODEC, STACK_BYTES, Target, donor_region, tone
from test_multimode import C4FM, RX_ONLY, internal_record
from test_rx import FW

BANK = 36
PA_MASK = (1 << 4) | (1 << 5)
PA_BSRR = 0x40020818
PTT_IDR = 0x40021010
PTT_SWITCH, PTT_EXTERNAL = 1 << 11, 1 << 12
FREQ = 43853500
REGS = (0x01, 0x10, 0x20, 0x21, 0x22, 0x26, 0x36, 0x40, 0x45, 0x46, 0x60, 0x81, 0xe0, 0xe4)


def pcm(block):
    return [tone(160 * block + i) for i in range(160)]


def u32(value):
    return struct.pack('<I', value)


def setup_encoder(t, donor):
    # No codec must leave the caller's destination untouched.
    audio = t.put(0, struct.pack('<160h', *pcm(0)))
    out = t.put(384, b'\xa5' * 9)
    assert t.call('codecEncodeDnBlock', audio, out + 1) == 0
    assert t.read(out, 9) == b'\xa5' * 9
    t.cpu.mem_write(CODEC, donor)
    t.call('codecInitInternalBuffers')
    blocks = [t.encode_ambe(pcm(i)) for i in range(20)]
    t.call('codecInitInternalBuffers')
    for i, expected in enumerate(blocks):
        audio = t.put(0, struct.pack('<160h', *pcm(i)))
        out = t.put(384, b'\xa5' * 9)
        assert t.call('codecEncodeDnBlock', audio, out + 1) == 1
        assert t.read(out, 9) == b'\xa5' + expected + b'\xa5'
    print(f'Linked DN encoder: {len(blocks)} exact 49-bit blocks versus donor + DMR ECC round trip')
    return blocks


class Radio:
    def __init__(self, elf, donor, *, rx_only=False, split=False, mic_clock=True,
                 normal=False, rx_freq=FREQ, tx_freq=FREQ, power=0, tot=0,
                 calibration=(200, 300, 500, 700), tx_inhibit=False, passthrough=()):
        t = self.t = Target(elf)
        self.rc = 'ysfRadioRelease' in t.symbols
        self.calibration = calibration
        self.tx_frequency = tx_freq if normal else FREQ
        self.reg_numbers = REGS + ((0x04, 0x47, 0x48) if normal else ())
        for base, size in ((0x40013000, 0x1000), (0x40020000, 0x2000), (0xe000e000, 0x1000)):
            t.cpu.mem_map(base, size)
        t.cpu.hook_add(UC_HOOK_MEM_WRITE, self.pa_write, begin=PA_BSRR, end=PA_BSRR)
        t.cpu.mem_write(CODEC, donor)
        record = bytearray(internal_record(C4FM, 71, RX_ONLY if rx_only else 0))
        if split:
            struct.pack_into('<I', record, 20, FREQ + 1000)
        record[27] = tot
        self.set_global('currentChannelData', u32(t.put(1024, bytes(record) + bytes(8))))
        # MD-UV380 DWARF: effective RX/TX +4/+8, current mode +28, power +34.
        dev = int.from_bytes(t.read(t.symbols['currentRadioDevice'], 4), 'little')
        t.cpu.mem_write(dev + 4, struct.pack('<II', rx_freq, tx_freq))
        t.cpu.mem_write(dev + 28, u32(C4FM))
        t.cpu.mem_write(dev + 34, bytes((power,)))
        settings = t.symbols['nonVolatileSettings']
        t.cpu.mem_write(settings + 36, u32((1 << 25) if tx_inhibit else 0))
        t.cpu.mem_write(settings + 60, struct.pack('<H', 2100))  # userPower above factory max
        self.set_global('trxDMRID', u32(36))
        self.set_global('digitalIGain', b'\x20')
        self.set_global('digitalQGain', b'\x40')
        if self.rc:
            self.lut((32, 64), (0, 0))
        self.rf_reads = {}
        self.fail_rf_read = self.fail_rf_write = None
        self.initial_regs = {r: (3 if r == 0x40 else (r + 71) & 255) for r in self.reg_numbers}
        self.regs = self.initial_regs.copy()
        self.at1846s = {}
        self.trim_bands = []
        self.drive = []
        self.now = 0
        self.pa = 0
        self.transitions = []
        self.air = bytearray()
        self.banks = []
        self.next_payload = b''
        self.poll_cut = 0
        self.capture_cut = 0
        self.mic_completed = 0
        self.after_release = 0
        self.release_at = 0
        self.skip_polls = (0, 0)
        self.slot = 0
        self.rx_restored = 0
        self.mic_clock = mic_clock
        self.fail_data = False
        self.in_slot = False
        self.ptt(True)
        for name, action in (
            ('HAL_GetTick', lambda *_: self.now),
            ('trxCheckFrequencyInAmateurBand', lambda *_: 1),
            ('ysfChannelRxRelease', lambda *_: 1), ('trxActivateRx', self.restore_rx),
            ('codeplugGetRadioName', self.read_name), ('calibrationGetPowerForFrequency', self.calibrate),
            ('AT1846sSetMode', lambda *_: 0), ('radioWriteReg2byte', self.write_rf),
            ('HAL_GPIO_WritePin', lambda *_: 0), ('LedWrite', lambda *_: 0), ('dacOut', self.write_dac),
            ('I2SC4fmMicStart', self.start_mic), ('I2SC4fmMicStop', self.stop_mic),
            ('SPI0ReadPageRegByte', self.read_reg), ('SPI0WritePageRegByte', self.write_reg),
            ('SPI0WritePageRegByteArray', self.write_bank),
            ('vPortEnterCritical', lambda *_: 0), ('vPortExitCritical', lambda *_: 0),
        ):
            if name not in passthrough:
                t.hook(name, action)
        if normal:
            t.hook('calibrationGetMod2Offset', self.read_trim)
        if self.rc:
            t.hook('radioReadReg2byte', self.read_rf)

    def lut(self, digital, analog, *, vhf=None):
        base = self.t.symbols['calibrationData']
        for off, u, v in zip((0x130, 0x140, 0x170, 0x180), (*digital, *analog),
                             (*digital, *analog) if vhf is None else vhf):
            self.t.cpu.mem_write(base + off, bytes([u]) * 9 + bytes([v]) * 5)

    def read_rf(self, reg, high, low, _):
        if reg == self.fail_rf_read:
            return 0
        # Distinct starting values detect un-restored profile and PLL registers.
        v = self.at1846s.get(reg, 0x6026 if reg == 0x30 else (0x5a00 | reg))
        self.rf_reads.setdefault(reg, v)
        self.t.cpu.mem_write(high, bytes([v >> 8]))
        self.t.cpu.mem_write(low, bytes([v & 255]))
        return 1

    def set_global(self, name, data):
        self.t.cpu.mem_write(self.t.symbols[name], data)

    def ptt(self, pressed):
        self.t.cpu.mem_write(PTT_IDR, u32(PTT_EXTERNAL | (0 if pressed else PTT_SWITCH)))

    def pa_write(self, _, access, address, size, value, data):
        before = self.pa
        self.pa = (before | (value & PA_MASK)) & ~((value >> 16) & PA_MASK)
        if self.pa == PA_MASK and before != PA_MASK:
            assert self.in_slot, 'PA keyed outside timeslot scheduling'
            self.transitions.append((self.now, True))
        if self.pa == 0 and before:
            self.transitions.append((self.now, False))

    def read_name(self, pointer, *_):
        self.t.cpu.mem_write(pointer, b' k1abc  ')
        return 0

    def calibrate(self, frequency, pointer, *_):
        assert frequency == self.tx_frequency and not self.pa
        self.t.cpu.mem_write(pointer, struct.pack('<4I', *self.calibration))
        return 0

    def write_dac(self, channel, drive, *_):
        assert channel == 1 and not self.pa
        self.drive.append(drive)
        return 0

    def write_rf(self, register, high, low, _):
        assert not self.pa
        if register == self.fail_rf_write:
            return 0
        self.at1846s[register] = (high << 8) | low
        return 1

    def read_trim(self, band, *_):
        assert not self.pa
        self.trim_bands.append(band)
        return -7

    def restore_rx(self, *_):
        assert self.pa == 0, 'receiver restore started with PA on'
        self.rx_restored += 1
        return 0

    def start_mic(self, *_):
        self.set_global('isReceiving', bytes([self.mic_clock]))
        return int(self.mic_clock)

    def stop_mic(self, *_):
        self.set_global('stopOnNextI2SDMAInterrupt', b'\x00')
        self.set_global('isSending', b'\x00')
        self.set_global('isReceiving', b'\x00')
        return 1

    def publish_dma(self):
        if not self.mic_clock or (self.capture_cut and self.now >= self.capture_cut):
            return
        block = self.mic_completed
        bank = block & 1
        stereo = struct.pack('<320h', *(v for x in pcm(block) for v in (x, 0x3456)))
        address = self.t.symbols['i2s_Rx_Buffer'] + bank * len(stereo)
        self.t.cpu.mem_write(address, stereo)
        count = self.t.symbols['wavbuffer_count']
        before = int.from_bytes(self.t.read(count, 2), 'little')
        callback = ('HAL_I2SEx_TxRxCpltCallback' if bank else 'HAL_I2SEx_TxRxHalfCpltCallback')
        self.t.call(callback, self.t.symbols['hi2s3'])
        after = int.from_bytes(self.t.read(count, 2), 'little')
        assert after in (before, before + 2)
        self.mic_completed += 1
        if self.release_at and after != before:
            self.after_release += 1

    def read_reg(self, page, reg, pointer, _):
        assert page == 4 and reg in self.initial_regs
        self.t.cpu.mem_write(pointer, bytes((self.regs[reg],)))
        return 0

    def write_reg(self, page, reg, value, _):
        assert page == 4 and reg in (*self.reg_numbers, 0x41, 0x83)
        self.regs[reg] = value
        return 0

    def write_bank(self, page, address, pointer, length):
        assert page == 2 and address in (0, BANK) and length == BANK
        data = self.t.read(pointer, length)
        if self.in_slot:
            assert address == (0 if self.slot & 1 else BANK), (self.slot, address)
            if self.fail_data:
                return 1
            self.next_payload = data
        else:
            assert not self.pa and data == b'\x77' * BANK
        self.banks.append((self.now, address, data))
        return 0

    def text(self, pointer):
        return self.t.read(pointer, 48).split(b'\x00', 1)[0].decode() if pointer else None

    def start(self, armed=True):
        return self.text(self.t.call('ysfTxBenchStart', int(armed)))

    def start_through_menu(self, parent):
        # MD-UV380 MENU_SCREENS DWARF: VFO 33, Channel 34; Radio Options 8.
        printed = []
        def show(_y, string, *_):
            printed.append(self.text(string))
            return 0
        for name in ('displayClearBuf', 'displayRender', 'menuSystemRegisterExitCallback'):
            self.t.hook(name, lambda *_: 0)
        self.t.hook('menuSystemGetPreviousMenuNumber', lambda *_: parent)
        self.t.hook('displayPrintCentered', show)
        # A normal TX transition must use the actual PTT GPIO, not SK2 or
        # synthetic event button bits. Passing a zeroed uiEvent_t models it.
        event = self.t.put(1100, bytes(20))
        self.t.call('menuTxScreen', event, 1)
        return printed

    def finish(self, *, release=0, last_slot=0, fail_at=0, ceiling=900, poll_period=1):
        for self.now in range(1, ceiling + 1):
            if self.now == release:
                self.release_at = self.now
                self.ptt(False)
            if self.now == fail_at:
                self.fail_data = True
            if self.now % 30 == 0 and (not last_slot or self.now <= last_slot):
                if self.pa == PA_MASK:
                    assert self.next_payload
                    self.air.extend(self.next_payload)
                self.next_payload = b''
                self.slot += 1
                self.in_slot = True
                self.t.call('ysfTxBenchSlotIsr')
                self.in_slot = False
            self.t.call('ysfTxBenchWatchdogIsr', self.now)
            if self.now % 20 == 0:
                self.publish_dma()
            skip_lo, skip_hi = self.skip_polls
            if (self.now % poll_period == 0 and not skip_lo <= self.now < skip_hi
                    and (not self.poll_cut or self.now < self.poll_cut or not self.pa)):
                self.t.call('ysfTxBenchPoll', self.now)
            if not self.t.call('ysfTxBenchBusy'):
                assert not self.pa and self.rx_restored == 1
                assert all(self.regs[k] == value for k, value in self.initial_regs.items())
                if self.rc:
                    assert self.at1846s == self.rf_reads, (self.at1846s, self.rf_reads)
                assert self.regs[0x41] == 0
                return self.text(self.t.call('ysfTxBenchStatus'))
        raise AssertionError(('TX not restored within budget', ceiling, self.transitions))


def unbits(block):
    return [(block[i // 8] >> (7 - i % 8)) & 1 for i in range(49)]


def independent_air(blocks):
    destination = b'*****00010'
    source = b'K1ABC     '
    csd1, csd2 = destination + source, b' ' * 20
    header = make_frame(bytes((0x24, 6, 2, 71)), csd1=csd1, csd2=csd2)
    term = make_frame(bytes((0xa4, 6, 2, 71)), csd1=csd1, csd2=csd2)
    voice_frames = [make_frame(bytes((0x64, fn * 8 + 6, 2, 71)),
                               dch=(destination, source, b' ' * 10, b' ' * 10)[fn],
                               voices=[unbits(block) for block in blocks[5 * fn:5 * (fn + 1)]])
                    for fn in range(4)]
    return b'\x77' * 120 + header + b''.join(voice_frames) + term


def release_case(elf, donor, *, normal=False):
    r = Radio(elf, donor, normal=normal)
    # After consuming the 360 ms completion, the task loses two polls while
    # both 380/400 ms DMA completions still arrive before PTT opens at 410.
    r.skip_polls = (369, 443)
    assert r.start() is None
    assert r.finish(release=410, ceiling=940) == 'TX ended'
    assert 410 < r.transitions[-1][0] <= 930
    return r


def check(elf, donor, *, normal=False):
    blocks = setup_encoder(Target(elf), donor)
    delayed = release_case(elf, donor, normal=normal)
    expected = independent_air(blocks)
    assert delayed.air[:len(expected)] == expected, 'two completed mic blocks lost on PTT release'
    assert set(delayed.air[len(expected):]) <= {0x77}
    assert delayed.after_release == 0, 'DMA published new blocks after the PTT edge'
    print('ARM release gap: both completed 20 ms blocks transmitted before EOT; no post-release capture')
    r = Radio(elf, donor, normal=normal)
    if normal:
        assert r.start_through_menu(34) == ['C4FM DN TX', 'Waiting for mic', 'K1ABC']
        assert r.t.call('ysfTxBenchBusy') and not r.transitions
    else:
        assert r.start(False) == 'Hold SK2 + PTT' and not r.transitions and not r.banks
        assert r.start() is None
    assert r.text(r.t.call('ysfTxBenchCall')) == 'K1ABC'
    assert r.finish(release=410) == 'TX ended'
    expected = independent_air(blocks)
    assert r.air[:len(expected)] == expected
    assert set(r.air[len(expected):]) <= {0x77}
    air = bytes(r.air)
    assert r.transitions[0] == (60, True) and len(r.transitions) == 2
    assert 410 < r.transitions[1][0] <= 410 + 520
    assert 0 < r.t.stack_used() < STACK_BYTES
    print(f'Linked ARM: 4 DN frames, header and terminator byte-exact; PA off {r.transitions[1][0] - 410} ms after simulated release; stack {r.t.stack_used()}/{STACK_BYTES} B')

    rejects = [({'rx_only': True}, 'RX-only channel'), ({'tx_inhibit': True}, 'TX inhibited'),
               ({'mic_clock': False}, 'Mic clock/codec')]
    rejects += ([({'tx_freq': 46500000}, 'TX out of band')] if normal else
                [({'split': True}, 'Bench: simplex only')])
    for overrides, error in rejects:
        r = Radio(elf, donor, normal=normal, **overrides)
        assert r.start() == error and not r.transitions, (overrides, error)
        if overrides.get('mic_clock') is not False:
            assert not any(r.drive) and not r.at1846s, (overrides, r.drive)
        else:
            assert r.drive[-1] == 0 and r.rx_restored == 1
    if normal:
        # Out-of-order or out-of-range calibration must not kill the PTT. The
        # stock TX path only clamps what its own interpolator produces, so v7
        # normalises the four tiers instead of refusing to key: the very-low
        # tier is pulled down to the low tier, never raised above high.
        r = Radio(elf, donor, normal=True, power=2, calibration=(200, 160, 500, 700))
        assert r.start() is None and r.drive == [0, 160], r.drive
        assert r.finish(release=75, ceiling=680) == 'TX ended'
        # An unknown power level is not a fault either; stock falls back to low.
        r = Radio(elf, donor, normal=True, power=10)
        assert r.start() is None and r.drive == [0, 300], r.drive
        assert r.finish(release=75, ceiling=680) == 'TX ended'
        print('Normal ARM: out-of-order calibration normalised; unknown power level falls back to low')
        # A blank DMR I/Q table is not a hardware fault: the FM deviation pair
        # is a valid stand-in for a frequency-modulated mode, so key up with it.
        r = Radio(elf, donor, normal=True)
        r.set_global('digitalIGain', b'\x00')
        r.set_global('digitalQGain', b'\x00')
        r.set_global('analogIGain', b'\x20')
        r.set_global('analogQGain', b'\x40')
        if r.rc:
            r.lut((0, 0), (32, 64))
        assert r.start() is None and r.drive[-1] > 0, r.text(r.t.call('ysfTxBenchStatus'))
        assert r.regs[0x45] == 40 and r.regs[0x46] == 79, (r.regs[0x45], r.regs[0x46])
        assert r.finish(release=75, ceiling=680) == 'TX ended'
        print('Normal ARM: blank DMR IQ gain falls back to the FM deviation pair')
        # With neither table populated there is no deviation data at all: report
        # it as calibration, not as a bus fault, and never key the PA.
        r = Radio(elf, donor, normal=True)
        r.set_global('digitalIGain', b'\x00')
        r.set_global('digitalQGain', b'\x00')
        if r.rc:
            r.lut((0, 0), (0, 0))
        assert r.start() == 'Cal: no mod lvl' and not r.transitions, r.text(r.t.call('ysfTxBenchStatus'))
        assert r.drive[-1] == 0 and r.rx_restored == 1
        print('Normal ARM: empty gain tables report Cal: no mod lvl and restore RX')
        # Stock writes the raw IQ gain into MOD2/MOD1, so an I/Q imbalance can
        # push the derived MOD2 level past the 7-bit field. Clamp it and keep
        # transmitting: 0x70/0x40 derives 138, which must go out as 0x7f.
        r = Radio(elf, donor, normal=True)
        r.set_global('digitalIGain', b'\x70')
        if r.rc:
            r.lut((112, 64), (0, 0))
        assert r.start() is None and r.drive[-1] > 0, r.text(r.t.call('ysfTxBenchStatus'))
        assert r.regs[0x45] == 0x7f and r.regs[0x46] == 79, (r.regs[0x45], r.regs[0x46])
        assert r.finish(release=75, ceiling=680) == 'TX ended'
        print('Normal ARM: unbalanced IQ gain clamps MOD2 to 0x7f instead of refusing to key')
        if r.rc:
            check_rc(elf, donor)
    fault_cases = [
        ('PTT released before key', {}, {'release': 55}, 'TX cancelled', 55),
        ('missing slot interrupt', {}, {'last_slot': 90}, 'Slot timing fault', 156),
        ('microphone stops', {'capture_cut': 120}, {}, 'Mic clock/codec', 175),
        ('bank write error', {}, {'fail_at': 120}, 'Radio IO failed', 120),
        ('task poll stalls', {'poll_cut': 105}, {}, 'Slot timing fault', 224),
    ]
    if not normal:
        fault_cases.append(('held PTT hard limit', {}, {'ceiling': 5100}, 'Bench timeout', 5000))
    for label, config, inputs, status, cutoff in fault_cases:
        r = Radio(elf, donor, normal=normal)
        for name, value in config.items():
            setattr(r, name, value)
        assert r.start() is None
        assert r.finish(**inputs) == status, (label, r.text(r.t.call('ysfTxBenchStatus')))
        assert (not r.transitions if label.startswith('PTT') else
                len(r.transitions) == 2 and not r.transitions[1][1] and r.transitions[1][0] <= cutoff), (label, r.transitions)
        print(f'Linked ARM: {label}, PA never keyed or dekeyed by {cutoff} ms')
    if normal:
        check_normal(elf, donor)
    return air


def check_normal(elf, donor):
    r = Radio(elf, donor, normal=True)
    assert r.start_through_menu(8) == ['C4FM DN TX', 'Channel or VFO only']
    assert not r.t.call('ysfTxBenchBusy') and not r.drive and not r.banks
    r = Radio(elf, donor, normal=True)
    r.ptt(False)
    assert r.start() == 'Press PTT' and not r.drive and not r.banks
    for effective, power, expected_drive, cross in ((FREQ + 1000, 5, 500, False),
                                                     (14550000, 9, 700, True)):
        # The saved TX frequency intentionally stays at FREQ. The live TX
        # frequency is what matters after a split, Reverse or Talkaround.
        r = Radio(elf, donor, normal=True, tx_freq=effective, power=power)
        assert r.start_through_menu(33) == ['C4FM DN TX', 'Waiting for mic', 'K1ABC']
        assert not r.pa and r.drive == [0, expected_drive], r.drive
        assert ((r.at1846s[0x29] << 16) | r.at1846s[0x2a]) == effective * 4 // 25
        assert r.trim_bands == ([0] if cross else [])
        assert tuple(r.regs[i] for i in (0x04, 0x47, 0x48)) == (
            (0xf9, 0xf9, 3) if cross else tuple(r.initial_regs[i] for i in (0x04, 0x47, 0x48)))
        assert r.finish(release=75, ceiling=680) == 'TX ended'
        assert r.drive[-1] == 0 and len(r.transitions) == 2
    print('Normal ARM: plain PTT in Channel/VFO; effective split PLL; stock power and custom cap; cross-band trim restored')

    # Exercise real queue and watchdog for long virtual transmissions. Only
    # the slow successful vocoder call is stubbed here; checked byte-exact above.
    for setting, release, ceiling, status in ((0, 5250, 5780, 'TX ended'),
                                              (1, 0, 15020, 'TX timeout')):
        r = Radio(elf, donor, normal=True, tot=setting)
        def fast_voice(_pcm, out, *_):
            r.t.cpu.mem_write(out, bytes(7))
            return 1
        r.t.hook('codecEncodeDnBlock', fast_voice)
        if setting:
            r.skip_polls = (14998, 15004)  # exact deadline must not depend on the task
        assert r.start() is None
        assert r.finish(release=release, ceiling=ceiling, poll_period=5) == status
        expected_on = (60, True)
        assert len(r.transitions) == 2 and r.transitions[0] == expected_on
        stop, active = r.transitions[-1]
        assert not active
        assert (release < stop <= release + 520) if setting == 0 else stop == 15000
    print('Normal ARM: TOT Off transmits past 5 s; 15 s TOT cuts PA at 15000 ms without a task poll')


def check_rc(elf, donor):
    for digi, fm, expected in [((0, 64), (32, 64), (0, 79)), ((32, 0), (32, 64), (40, 0)),
                               ((255, 255), (32, 64), (40, 79)), ((0, 0), (255, 255), None)]:
        r = Radio(elf, donor, normal=True, tx_freq=14550000, power=5,
                  calibration=(160, 260, 940, 500))
        r.lut((45, 47), (60, 61), vhf=(*digi, *fm))
        t = r.t
        device = int.from_bytes(t.read(t.symbols['currentRadioDevice'], 4), 'little')
        original = [(device + 20, u32(2)), (t.symbols['trxPowerSettings'], struct.pack('<4I', 100, 200, 300, 400)),
                    (t.symbols['txDACDrivePower'], b'\x43\x01')]
        for addr, data in original:
            t.cpu.mem_write(addr, data)
        result = r.start()
        if expected:
            assert result is None and not r.pa and r.drive[-1] == 500, (result, r.drive)
            assert (r.regs[0x45], r.regs[0x46]) == expected
            assert r.finish(release=75, ceiling=680) == 'TX ended'
        else:
            assert result == 'Cal: no mod lvl' and not r.transitions
        assert all(t.read(addr, len(data)) == data for addr, data in original)

    r = Radio(elf, donor, normal=True)
    r.fail_rf_read = 0x29
    assert r.start() == 'Radio IO failed' and not r.t.call('ysfTxBenchBusy')
    assert r.regs == r.initial_regs and not r.at1846s and not r.transitions
    r = Radio(elf, donor, normal=True)
    assert r.start() is None
    r.fail_rf_write = 0x29
    r.t.call('ysfTxBenchAbort')
    assert r.t.call('ysfTxBenchBusy') and not r.pa
    assert r.t.call('ysfRadioRelease') == 0
    r.fail_rf_write = None
    r.now = 99
    assert r.t.call('ysfRadioRelease') == 0
    r.now = 100
    assert r.t.call('ysfRadioRelease') == 1 and not r.t.call('ysfTxBenchBusy')
    assert r.at1846s == r.rf_reads and not r.transitions
    print('RC ARM: live TX-band LUT, single zero/erased/all-empty inputs, PA cache unchanged, snapshot failure and retry')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('donor', type=Path)
    parser.add_argument('--elf', type=Path, default=FW / 'build-c4fm-c4fm-channel-tx-bench/OpenMDUV380-C4FM-CHANNEL-TX-BENCH.elf')
    parser.add_argument('--air-out', type=Path, help='write the fake-peripheral ARM slot stream for an external oracle')
    parser.add_argument('--normal', action='store_true', help='exercise the normal v7 PTT, split, power and TOT policies')
    args = parser.parse_args()
    air = check(args.elf, donor_region(args.donor), normal=args.normal)
    if args.air_out:
        args.air_out.write_bytes(air)


if __name__ == '__main__':
    main()
