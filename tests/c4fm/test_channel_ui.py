#!/usr/bin/env python3
"""Exercise the linked C4FM callsign panel and FM/DMR modem handoff.

The ARM firmware runs its own mode switch, receiver setup/restore, decoder
and panel. Only register transport, audio ownership and display I/O are mocked.
"""
import argparse
from hashlib import sha256
import json
from pathlib import Path

from test_codec import Target
from test_fusionlab import DIGEST
from test_multimode import C4FM, DMR, FM
from test_rx import FW


class Radio:
    COPY = {0x41: 0, 0x36: 0, 0x60: 0, 0x34: 0, 0x10: 0x80, 0x81: 2}

    def __init__(self, target):
        self.t = target
        self.events = []
        self.panel = []
        self.now = 0
        self.initial = {reg: reg ^ 0xf3 for reg in self.COPY}
        self.regs = self.initial.copy()
        self.flat = False
        self.audio = False
        hooks = {
            'trxGetFrequency': lambda *_: 43853500,
            'ticksGetMillis': lambda *_: self.now,
            'rxPowerSavingIsRxOn': lambda *_: 1,
            'radioSetMode': lambda mode, *_: self.note(('physical', mode)),
            'HRC6000InitDigital': lambda *_: self.note('dmr-on'),
            'HRC6000TerminateDigital': lambda *_: self.note('dmr-off'),
            'AT1846sBeginFlatRx': lambda *_: self.set_flat(True),
            'AT1846sEndFlatRx': lambda *_: self.set_flat(False),
            'ysfAudioBegin': lambda *_: self.set_audio(True),
            'ysfAudioEnd': lambda *_: self.set_audio(False),
            'SPI0ReadPageRegByte': self.read_reg,
            'SPI0WritePageRegByte': self.write_reg,
            'displayPrintAt': self.draw,
        }
        for name in ('vPortEnterCritical', 'vPortExitCritical', 'ticksTimerStart',
                     'rxPowerSavingSetState', 'trxUpdateC6000Calibration', 'trxUpdateRadioCalibration',
                     'radioSetIF', 'trxSetRxCSS', 'voicePromptsTerminateNoTail', 'soundStopMelody',
                     'soundTerminateSound', 'audioAmpDisable', 'ysfAudioFinishStream', 'ysfAudioEnqueue'):
            hooks[name] = lambda *_: 0
        for name, fn in hooks.items():
            self.t.hook(name, fn)
        self.t.cpu.mem_write(self.t.symbols['settingsUsbMode'], bytes(4))
        # The harness bypasses applicationMain(), which clears this flag after
        # the V26.45 codec check. Offset from uiDataGlobal's MD-UV380 ARM DWARF.
        dmr_disabled = self.t.symbols['uiDataGlobal'] + 36
        assert self.t.read(dmr_disabled, 1) == b'\x01'
        self.t.cpu.mem_write(dmr_disabled, b'\x00')

    def note(self, event):
        self.events.append(event)
        return 0

    def set_flat(self, enabled):
        self.flat = enabled
        self.note(('flat', enabled))
        return 1

    def set_audio(self, enabled):
        self.audio = enabled
        self.note(('audio', enabled))
        return 1

    def read_reg(self, page, reg, pointer, _):
        assert page == 4 and reg in self.regs
        self.t.cpu.mem_write(pointer, bytes([self.regs[reg]]))
        return 0

    def write_reg(self, page, reg, value, _):
        assert page == 4 and reg in {*self.COPY, 0x83}
        if reg in self.COPY:
            self.regs[reg] = value
        return 0

    def draw(self, x, y, pointer, _):
        suffix = self.t.read(pointer, 32).split(b'\0', 1)[0].decode('ascii')
        self.panel.append((x, y, suffix))
        return 0

    def mode(self, mode, wide=0):
        self.events.clear()
        self.t.call('trxSetModeAndBandwidth', mode, wide)
        assert self.t.call('trxGetMode') == mode
        assert self.t.call('trxGetBandwidthIs25kHz') == (wide if mode == FM else 0)
        return list(self.events)

    def enter_c4fm(self):
        events = self.mode(C4FM, wide=1)
        assert events == ['dmr-off', ('physical', FM)], events
        assert self.t.call('ysfChannelRxStart') == 1
        assert self.flat and self.audio and self.regs == self.COPY

    def leave_c4fm(self, mode, wide=0):
        events = self.mode(mode, wide)
        expect = [('audio', False), ('flat', False)]
        expect += [('physical', DMR), 'dmr-on'] if mode == DMR else ['dmr-off', ('physical', FM)]
        assert events == expect, events
        assert self.regs == self.initial and not self.flat and not self.audio
        assert self.t.call('ysfChannelRxStart') == 0

    def receive(self, frame, at):
        assert len(frame) == 120
        self.now = at
        self.t.call('onFrame', 0, self.t.put(0, frame), 0, 0)

    def dirty(self, now):
        self.now = now
        return self.t.call('ysfChannelRxNeedsRedraw', now) == 1

    def paint(self, expected):
        self.panel.clear()
        self.t.call('ysfChannelRxDraw', 35)
        assert self.panel == expected, self.panel
        assert not self.dirty(self.now)


def check(target, frames):
    r = Radio(target)
    r.mode(FM, wide=1)
    assert r.mode(DMR) == [('physical', DMR), 'dmr-on']
    r.enter_c4fm()
    assert not r.dirty(0)
    r.receive(frames['header'], 100)
    assert r.dirty(100)
    r.paint([(2, 35, 'RX PA3EKE  DG00'), (2, 46, 'To **********')])
    assert not r.dirty(499)  # same call: no redraw on every frame/tick
    assert r.dirty(500)
    r.paint([(2, 35, 'Last PA3EKE  DG00'), (2, 46, 'To **********')])
    r.t.call('loseContinuity')
    assert r.dirty(501)
    r.paint([])
    r.receive(frames['voice-fn0'], 600)
    assert not r.dirty(600)  # destination-only is not the sender
    r.receive(frames['voice-fn1'], 700)
    assert r.dirty(700)
    r.paint([(2, 35, 'RX PA3EKE  DG00'), (2, 46, 'To **********')])
    r.leave_c4fm(DMR)
    assert r.dirty(701)
    r.paint([])
    r.enter_c4fm()
    r.leave_c4fm(FM, wide=1)
    assert r.mode(DMR) == [('physical', DMR), 'dmr-on']
    print('Linked ARM panel: header/late-entry callsign, RX→Last→clear; FM↔DMR↔C4FM audio/register handoff')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('fixture', type=Path, help='pinned FusionLab DroidStarTX.json')
    parser.add_argument('--elf', type=Path, default=FW / 'build-c4fm-c4fm-channel-rx/OpenMDUV380-C4FM-CHANNEL-RX.elf')
    args = parser.parse_args()
    raw = args.fixture.read_bytes()
    if sha256(raw).hexdigest() != DIGEST:
        raise ValueError('unexpected FusionLab fixture digest')
    check(Target(args.elf), {key: bytes.fromhex(value)[35:] for key, value in json.loads(raw).items()})


if __name__ == '__main__':
    main()
