#!/usr/bin/env python3
"""Fault-inject C4FM handoffs in the linked ARM application (no RF hardware)."""
import argparse
from pathlib import Path
import struct

from unicorn import UC_HOOK_CODE
from test_channel_ui import Radio
from test_codec import Target
from test_multimode import C4FM, DMR, FM, internal_record
from test_rx import FW


CANDIDATE = FW / 'build-c4fm-dn8rc1/OpenMDUV380-C4FM-DN-v8-RC1.elf'
FREQ = 43853500


class FaultRadio(Radio):
    """Keep the actual RX owner, LAB menu, mode/frequency switches and USB dispatcher."""
    def __init__(self, path):
        target = Target(path)
        self.css = []
        # Observe before Radio installs its transport stub. The positive loader
        # control below confirms that an actual CSS call is seen by this probe.
        css = target.symbols['trxSetRxCSS'] & ~1
        target.cpu.hook_add(UC_HOOK_CODE, lambda *_: self.css.append(True), begin=css, end=css)
        super().__init__(target)
        self.fail = None
        self.reads = []
        self.writes = []
        self.replies = []
        self.dev = int.from_bytes(self.t.read(self.t.symbols['currentRadioDevice'], 4), 'little')
        self.t.cpu.mem_write(self.dev + 4, struct.pack('<II', FREQ, FREQ))
        channel = self.t.put(1024, internal_record(C4FM) + bytes(8))
        self.t.cpu.mem_write(self.t.symbols['currentChannelData'], struct.pack('<I', channel))
        hooks = {
            'menuSystemRegisterExitCallback': lambda *_: 0,
            'menuSystemPopPreviousMenu': lambda *_: self.note('popped'),
            'radioSetFrequency': lambda freq, *_: self.note(('tuned', freq)),
            'trxSetRX': lambda *_: self.note('rx'),
            'CDC_Transmit_FS': self.reply,
        }
        for name in ('displayClearBuf', 'displayRender', 'displayPrintCentered'):
            hooks[name] = lambda *_: 0
        for name, fn in hooks.items():
            self.t.hook(name, fn)

    def read_reg(self, page, reg, pointer, unused):
        self.reads.append(reg)
        return super().read_reg(page, reg, pointer, unused)

    def write_reg(self, page, reg, value, unused):
        self.writes.append((reg, value))
        if (page, reg) == (4, 0x1f):  # actual DMR colour-code write
            return 0
        if self.fail == 'hrc' and reg == 0x36 and value == self.initial[reg]:
            return -1
        return super().write_reg(page, reg, value, unused)

    def set_flat(self, enabled):
        if enabled and self.flat:
            raise AssertionError('a second owner tried to replace the live AT1846 snapshot')
        if not enabled and self.fail == 'flat-once':
            self.fail = None
            return 0
        if not enabled and self.fail == 'flat':
            return 0
        return super().set_flat(enabled)

    def set_audio(self, enabled):
        if not enabled and self.fail == 'audio':
            return 0
        return super().set_audio(enabled)

    def reply(self, pointer, length, *_):
        self.replies.append(self.t.read(pointer, length))
        return 0

    def request(self, hotspot=False):
        self.t.cpu.mem_write(self.t.symbols['settingsUsbMode'], bytes([int(hotspot)]))
        self.t.cpu.mem_write(self.t.symbols['com_requestbuffer'], b'W\x42')  # CPS echo; no storage
        self.t.cpu.mem_write(self.t.symbols['com_request'], struct.pack('<I', 1))

    def pending(self):
        return int.from_bytes(self.t.read(self.t.symbols['com_request'], 4), 'little')


def check_lab(path):
    r = FaultRadio(path)
    t = r.t
    r.enter_c4fm()
    before = (list(r.reads), list(r.writes), list(r.events))
    ev = t.put(128, bytes(128))
    for _ in range(2):
        t.call('menuC4fmRx', ev, 1)  # actual first-run path, not just channel start
        assert t.call('ysfDiagnosticActive') == 1
    assert (r.reads, r.writes, r.events) == before
    r.fail = 'hrc'
    assert t.call('ysfDiagnosticLeave') == 0 and 'popped' not in r.events
    assert t.call('ysfChannelRxStart') == 0  # pending image cannot be overwritten
    r.fail = None
    assert t.call('ysfDiagnosticLeave') == 1 and r.events.count('popped') == 1
    assert r.regs == r.initial and not r.flat and not r.audio


def check_mode(path):
    for mode in (FM, DMR):
        for failure in ('hrc', 'flat', 'audio'):
            r = FaultRadio(path)
            t = r.t
            r.enter_c4fm()
            r.fail = failure
            r.events.clear()
            for _ in range(2):
                t.call('trxSetModeAndBandwidth', mode, int(mode == FM))
                assert t.call('trxGetMode') == C4FM and t.call('trxGetBandwidthIs25kHz') == 0
                assert ('physical', mode) not in r.events and 'dmr-on' not in r.events
                assert t.call('ysfChannelRxStart') == 0
            r.fail = None
            r.mode(mode, int(mode == FM))
            assert ('physical', mode) in r.events and (('dmr-on' in r.events) == (mode == DMR))
            assert r.regs == r.initial and not r.flat and not r.audio


def check_frequency(path):
    r = FaultRadio(path)
    t = r.t
    r.enter_c4fm()
    original = t.read(r.dev, 40)
    r.fail = 'flat'
    t.call('trxSetFrequency', FREQ + 1250, FREQ + 2500, 0)
    assert t.read(r.dev, 40) == original and not any(e[0] == 'tuned' for e in r.events)
    r.fail = None
    t.call('trxSetFrequency', FREQ + 1250, FREQ + 2500, 0)
    assert t.read(r.dev + 4, 8) == struct.pack('<II', FREQ + 1250, FREQ + 2500)
    assert ('tuned', FREQ + 1250) in r.events and r.regs == r.initial


def check_ui_callers(path):
    # Same frequency isolates the mode failure. A changed frequency injects a
    # failure that would clear on a second release *in the same UI action*.
    for entry, args, delta in (('uiChannelModeLoadChannelData', (1, 0), 0),
                               ('uiChannelModeLoadChannelData', (1, 0), 1250),
                               ('uiVFOModeLoadChannelData', (0,), 0)):
        for mode in (FM, DMR):
            r = FaultRadio(path)
            t = r.t
            r.enter_c4fm()
            for name in ('codeplugGetLastUsedChannelNumberInCurrentZone', 'codeplugRxGroupGetDataForIndex',
                         'codeplugContactGetDataForIndex', 'uiVFOLoadContact', 'HRC6000CCIsHeld',
                         'menuSystemGetPreviouslyPushedMenuNumber', 'checkChannelLocation', 'announceItem',
                         'aprsBeaconingResetTimers'):
                t.hook(name, lambda *_: 0)
            record = bytearray(internal_record(mode) + bytes(8))
            struct.pack_into('<II', record, 16, FREQ + delta, FREQ + delta)
            t.put(1024, bytes(record))
            r.css.clear()
            r.events.clear()
            r.writes.clear()
            r.fail = 'flat-once'
            t.call(entry, *args)
            assert r.fail is None, 'caller did not attempt release'
            assert t.call('trxGetMode') == C4FM and t.read(r.dev + 4, 8) == struct.pack('<II', FREQ, FREQ)
            assert ('physical', mode) not in r.events and not any(e[0] == 'tuned' for e in r.events)
            assert not r.css and not any(reg == 0x1f for reg, _ in r.writes), (entry, mode, delta)
            t.call(entry, *args)  # a separate action can now finish the handoff
            assert t.call('trxGetMode') == mode and r.regs == r.initial and not r.flat and not r.audio
            assert t.read(r.dev + 4, 8) == struct.pack('<II', FREQ + delta, FREQ + delta)
            assert bool(r.css) == (mode == FM)
            assert ((0x1f, record[44] << 4) in r.writes) == (mode == DMR)


def check_usb(path):
    for hotspot in (False, True):
        r = FaultRadio(path)
        t = r.t
        r.enter_c4fm()
        r.fail = 'hrc'
        r.request(hotspot)
        for _ in range(2):
            t.call('tick_com_request')
            assert r.pending() == 1 and not r.replies
            assert t.call('ysfChannelRxStart') == 0
        r.fail = None
        t.call('tick_com_request')
        assert r.pending() == 0 and r.regs == r.initial and not r.flat and not r.audio
        assert r.replies == ([] if hotspot else [b'W\x42'])


def check_cold_and_tx(path):
    r = FaultRadio(path)
    t = r.t
    assert r.mode(DMR) == [('physical', DMR), 'dmr-on']
    r.request()
    t.call('tick_com_request')
    assert r.replies == [b'W\x42'] and not r.reads and not r.writes
    assert r.events == [('physical', DMR), 'dmr-on']  # no release I/O on cold DMR/CPS
    r.mode(C4FM)
    # Inject a retained TX image after PA-off. This check exercises consumers,
    # not the transmitter's own rollback (covered by the TX bench tests).
    tx = {'owned': True, 'stuck': True, 'aborts': 0}

    def abort(*_):
        tx['aborts'] += 1
        tx['owned'] = tx['stuck']
        return 0

    t.hook('ysfTxBenchBusy', lambda *_: int(tx['owned']))
    t.hook('ysfTxBenchAbort', abort)
    r.events.clear()
    # A same-mode VFO refresh must not abort the transmitter's live snapshot.
    t.call('uiVFOModeLoadChannelData', 0)
    assert tx['aborts'] == 0 and not r.events and not r.writes
    for name in ('ysfDiagnosticEnd', 'ysfDiagnosticLeave', 'ysfChannelRxStart', 'ysfChannelRxRelease'):
        assert t.call(name) == 0, name
    assert not r.events and not r.reads and not r.writes and tx['aborts'] == 0
    t.call('trxSetModeAndBandwidth', DMR, 0)
    assert t.call('trxGetMode') == C4FM and not r.events and tx['aborts'] == 1
    r.request()
    t.call('tick_com_request')
    assert r.pending() == 1 and len(r.replies) == 1 and tx['aborts'] == 2
    tx['stuck'] = False
    t.call('tick_com_request')
    assert r.pending() == 0 and len(r.replies) == 2 and not tx['owned']


def check_prompt(path):
    # Separate target: run actual ysfAudioBegin/End/Pump with only peripheral I/O mocked.
    t = Target(path)
    fail = False
    writes = []

    def read(page, reg, pointer, _):
        assert (page, reg) == (4, 6)
        t.cpu.mem_write(pointer, b'\x0f')
        return 0

    def write(page, reg, value, _):
        assert (page, reg, value) == (4, 6, 0x0d)
        writes.append(value)
        return -1 if fail else 0

    t.hook('SPI0ReadPageRegByte', read)
    t.hook('SPI0WritePageRegByte', write)
    for name in ('vPortEnterCritical', 'vPortExitCritical', 'audioAmpDisable', 'soundInit', 'codecIsAvailable'):
        t.hook(name, lambda *_: 0)
    t.call('ysfAudioBegin')
    fail = True
    assert t.call('ysfAudioEnd') == 0 and t.call('ysfAudioPump', 0) == 1
    fail = False
    assert t.call('ysfAudioEnd') == 1 and t.call('ysfAudioPump', 1) == 0
    assert writes == [0x0d] * 3


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--elf', type=Path, default=CANDIDATE)
    elf = parser.parse_args().elf
    for check in (check_lab, check_mode, check_frequency, check_ui_callers, check_usb, check_cold_and_tx, check_prompt):
        check(elf)
        print(f'{check.__name__}: OK')
