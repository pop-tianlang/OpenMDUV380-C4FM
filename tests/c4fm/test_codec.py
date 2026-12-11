#!/usr/bin/env python3
"""Exercise the MD-UV380 DN codec and audio queue in the linked ARM target.

Requires Unicorn and pyelftools, the --audio ELF, and the official MD-9600
V26.45 donor. The donor is mapped in emulator memory. SPI hooks model the
prompt FIFO and amplifier while the linked target runs its own codec and queue.
"""
import argparse
import ast
import ctypes as C
from hashlib import sha256
import math
from pathlib import Path
import struct

from elftools.elf.elffile import ELFFile
from unicorn import Uc, UC_ARCH_ARM, UC_HOOK_CODE, UC_MODE_MCLASS, UC_MODE_THUMB
from unicorn.arm_const import (
    UC_ARM_REG_LR, UC_ARM_REG_PC, UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2,
    UC_ARM_REG_R3, UC_ARM_REG_SP, UC_ARM_REG_XPSR,
)

from make_vectors import packed
from test_capture import F5ZOO, decimate_48k_to_8k, replay, signed16le
from test_rx import COMMS, DCH, FW, HE, TE, HostBuild, decode, encode_voice

APP = 0x0800C000
CODEC = 0x0807537C
RETURN = APP + 2
# Separate emulated memory for the test harness's input and stack, outside
# the ELF's bss, data and FreeRTOS heap.
SCRATCH = 0x20020000
STACK = SCRATCH + 0x4000
STACK_BYTES = 8192
ARGS = (UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2, UC_ARM_REG_R3)
DONOR_SHA = 'd8a653307222e576ee416ab6d4704d14758fa71c1b0e826ffd840f26266cf11f'


def donor_region(path):
    image = path.read_bytes()
    if len(image) != 1_096_192 or sha256(image).hexdigest() != DONOR_SHA:
        raise ValueError('expected the published MD-9600 V26.45 donor')
    loader = FW / 'tools/opengd77_stm32_firmware_loader.py'
    tree = ast.parse(loader.read_text(encoding='utf-8-sig'))
    table = bytes(ast.literal_eval(next(entry.value for entry in tree.body
                       if isinstance(entry, ast.AnnAssign) and isinstance(entry.target, ast.Name)
                       and entry.target.id == 'MD9600_ENCODE_CIPHER')))
    assert len(table) == 1024
    # Same range and phase as the official loader's donor merge.
    return bytes(value ^ table[(i + CODEC - APP) % len(table)]
                 for i, value in enumerate(image[0xC2C7C:0xC2C7C + 0x48BB0]))


class Target:
    def __init__(self, path):
        self.cpu = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
        self.cpu.mem_map(0x08000000, 0x100000)
        self.cpu.mem_map(0x20000000, 0x24000)
        self.cpu.mem_map(0x10000000, 0x10000)
        self.cpu.mem_write(STACK - STACK_BYTES, bytes([0xA5]) * STACK_BYTES)
        with path.open('rb') as stream:
            elf = ELFFile(stream)
            assert elf.elfclass == 32 and elf.little_endian and elf['e_machine'] == 'EM_ARM'
            for section in elf.iter_sections():
                if (section['sh_flags'] & 2 and section['sh_type'] != 'SHT_NOBITS' and section.data_size):
                    self.cpu.mem_write(section['sh_addr'], section.data())
            self.symbols = {symbol.name: symbol['st_value']
                            for symbol in elf.get_section_by_name('.symtab').iter_symbols()}
        assert self.symbols['g_pfnVectors'] == APP
        assert self.cpu.mem_read(CODEC, 0x48BB0) == bytes([0xFF]) * 0x48BB0

    def call(self, entry, *params):
        address = self.symbols[entry] if isinstance(entry, str) else entry
        tail = params[4:]
        sp = STACK - (4 * len(tail) + 7) // 8 * 8
        self.cpu.reg_write(UC_ARM_REG_SP, sp)
        self.cpu.reg_write(UC_ARM_REG_LR, RETURN | 1)
        self.cpu.reg_write(UC_ARM_REG_XPSR, 1 << 24)
        for i, reg in enumerate(ARGS):
            self.cpu.reg_write(reg, params[i] & 0xFFFFFFFF if i < len(params) else 0)
        if tail:
            self.cpu.mem_write(sp, struct.pack(f'<{len(tail)}I', *tail))
        # Instruction ceiling bounds a hang, without a timer thread per simulated millisecond.
        self.cpu.emu_start(address | 1, RETURN, count=3_000_000)
        assert self.cpu.reg_read(UC_ARM_REG_PC) == RETURN, f'{entry} did not return'
        return self.cpu.reg_read(UC_ARM_REG_R0)

    def hook(self, name, replacement):
        def intercept(cpu, _, size, data):
            arguments = [cpu.reg_read(reg) for reg in ARGS]
            value = replacement(*arguments)
            cpu.reg_write(UC_ARM_REG_R0, value & 0xFFFFFFFF)
            cpu.reg_write(UC_ARM_REG_PC, cpu.reg_read(UC_ARM_REG_LR))
        address = (self.symbols[name] if isinstance(name, str) else name) & ~1
        self.cpu.hook_add(UC_HOOK_CODE, intercept, begin=address, end=address)

    def put(self, offset, data):
        self.cpu.mem_write(SCRATCH + offset, data)
        return SCRATCH + offset

    def read(self, address, size):
        return bytes(self.cpu.mem_read(address, size))

    def stack_used(self):
        watermark = self.read(STACK - STACK_BYTES, STACK_BYTES)
        return len(watermark.lstrip(b'\xA5'))  # stack grows down from STACK

    def decode_ambe(self, voice):
        source = self.put(0, voice)
        output = self.put(32, b'\xA5' * 324)
        assert self.call('codecDecodeDnBlock', source, output) == 1
        raw = self.read(output, 324)
        assert raw[320:] == b'\xA5' * 4
        return struct.unpack('<160h', raw[:320])

    def encode_ambe(self, samples):
        audio = self.put(32, struct.pack('<160h', *samples))
        out = self.put(384, bytes(144))
        state = self.symbols['ambebuffer_encode']
        for half, flags in enumerate((0x1840, 0x0800)):
            self.call(CODEC + 0x130, out, 0, audio + 160 * half, 80, flags, half, 0x2000, state)
        parameters = struct.unpack('<49H', self.read(out, 98))
        assert set(parameters) == {0, 1}
        ecc = self.symbols['ambebuffer_encode_ecc']
        self.call(CODEC + 0x4E8, out, out, 0, ecc)
        fecd = struct.unpack('<72H', self.read(out, 144))
        wire = self.put(576, packed([bit & 1 for bit in fecd]))
        verified = self.put(640, bytes(98))
        self.call('initFrame', wire, verified)
        assert struct.unpack('<49H', self.read(verified, 98)) == parameters
        return packed(list(parameters) + [0] * 7)


class PromptFifo:
    def __init__(self, target):
        self.target = target
        self.control = 0x20
        self.pending = bytearray()
        self.amp = False
        self.stuck = False
        self.now = 0
        self.submitted = bytearray()
        self.played = bytearray()
        self.muted = bytearray()
        for name, action in (
            ('SPI0ReadPageRegByte', self.read_reg), ('SPI0WritePageRegByte', self.write_reg),
            ('SPI0WritePageRegByteArray', self.write_pcm), ('radioAudioAmp', self.set_amp),
            ('ticksGetMillis', lambda *_: self.now), ('vPortEnterCritical', lambda *_: 0),
            ('vPortExitCritical', lambda *_: 0),
        ):
            target.hook(name, action)

    def read_reg(self, page, reg, pointer, _):
        assert page == 4 and reg in (0x06, 0x88)
        value = self.control if reg == 0x06 else int(len(self.pending) >= 64 or self.stuck)
        self.target.cpu.mem_write(pointer, bytes((value,)))
        return 0

    def write_reg(self, page, reg, value, _):
        assert (page, reg) == (4, 0x06) and value in (0x20, 0x22)
        # Switching audio routes does not clear the chip's sample storage.
        self.control = value
        return 0

    def write_pcm(self, page, reg, pointer, size):
        assert (page, reg, size) == (3, 0, 64)
        assert self.control & 2 and len(self.pending) < 64
        data = self.target.read(pointer, size)
        self.pending.extend(data)
        self.submitted.extend(data)
        return 0

    def set_amp(self, value, *_):
        self.amp = bool(value)
        return 0

    def advance(self, now):
        assert now >= self.now
        count = min(len(self.pending), 16 * (now - self.now))
        heard = self.played if self.amp and self.control & 2 else self.muted
        heard.extend(self.pending[:count])
        del self.pending[:count]
        self.now = now

    def pump(self, now):
        self.advance(now)
        assert self.target.call('ysfAudioPump', now) == 1


def tone(sample):
    return round(8500 * math.sin(2 * math.pi * 675 * sample / 8000)
                 + 2700 * math.sin(2 * math.pi * 1025 * sample / 8000))


def check_queue(target, frames, expected):
    fifo = PromptFifo(target)
    target.call('ysfAudioBegin')
    end = 100 * len(frames)
    for now in range(end + 220):
        if now < end and now % 100 == 0:
            target.call('ysfAudioEnqueue', target.put(0, b''.join(frames[now // 100])))
        if now == end:
            target.call('ysfAudioFinishStream')
        target.call('ysfAudioDecodeNext')
        fifo.pump(now)
    assert fifo.submitted == fifo.played == expected and not fifo.muted and not fifo.pending
    assert not fifo.amp and fifo.control == 0x20
    assert target.call('ysfAudioEnd') == 1
    assert target.call('ysfAudioPump', fifo.now) == 0
    print(f'Prompt FIFO model: {len(expected)//64} aligned writes, {len(expected)//2} samples played')

    # A full status that never clears must leave the amp closed and release
    # the register on exit. The producer must not overwrite a queued frame.
    fifo.stuck = True
    target.call('ysfAudioBegin')
    target.call('ysfAudioEnqueue', target.put(0, b''.join(frames[0])))
    target.call('ysfAudioFinishStream')
    for now in range(fifo.now+1, fifo.now+90):
        target.call('ysfAudioDecodeNext')
        fifo.pump(now)
    assert fifo.submitted == expected and not fifo.amp and fifo.control == 0x20
    assert target.call('ysfAudioEnd') == 1
    print('Prompt FIFO model: stuck status timed out and returned ownership')
    fifo.stuck = False
    return fifo


def check_call_boundaries(target, fifo, dll, frames):
    # Exercise the linked diagnostic callback, not a Python copy of its
    # call state. The times are aligned to the 32 ms PCM copy cadence.
    a, b, c = (encode_voice(dll, COMMS, DCH, frame) for frame in frames[:3])
    cases = (
        ('missed EOT then new header', {0: HE, 96: a, 192: b, 288: HE, 384: c, 480: TE}, (2, 1), (), ()),
        ('RF gap with partially decoded frame', {0: a, 96: b, 128: None, 224: c, 320: TE}, (2, 1), range(98, 136), ()),
        ('new late entry before previous tail drains', {0: a, 96: TE, 192: b, 288: TE}, (1, 1), (), ()),
        ('next call re-primes after an idle tail', {0: a, 96: TE, 256: b, 352: c, 448: TE}, (1, 2), (), range(256, 356)),
    )
    failures = []
    for name, events, lengths, decode_pause, quiet in cases:
        expected = bytearray()
        offset = 0
        for length in lengths:
            target.call('codecInitInternalBuffers')
            pcm = [sample for frame in frames[offset:offset + length]
                   for block in frame for sample in target.decode_ambe(block)]
            expected.extend(struct.pack(f'>{len(pcm)}h', *pcm))
            offset += length
        start = fifo.now + 1
        sent, heard, muted = map(len, (fifo.submitted, fifo.played, fifo.muted))
        target.call('ysfAudioBegin')
        primed = True
        for time in range(max(events) + 400):
            fifo.advance(start + time)
            if time in events:
                wire = events[time]
                if wire is None:
                    target.call('loseContinuity')
                else:
                    target.call('onFrame', 0, target.put(0, wire), 0, 0)
            if time not in decode_pause:
                target.call('ysfAudioDecodeNext')
            fifo.pump(start + time)
            if time in quiet and fifo.amp:
                primed = False
        data = fifo.played[heard:]
        sent_samples = (len(fifo.submitted) - sent) // 2
        ok = (data == expected and fifo.submitted[sent:] == expected and len(fifo.muted) == muted
              and not fifo.pending and not fifo.amp and fifo.control == 0x20 and primed)
        assert target.call('ysfAudioEnd') == 1
        print(f'{name}: {len(data)//2}/{len(expected)//2} played, {sent_samples} submitted, '
              f'{(len(fifo.muted)-muted)//2} muted ({"PASS" if ok else "FAIL"})')
        if not ok:
            failures.append(name)
    assert not failures, f'call-boundary playback regression: {", ".join(failures)}'


def check(target, donor, dll, raw):
    blank_in = target.put(0, bytes(7))
    blank_out = target.put(32, b'\xA5' * 320)
    assert target.call('codecDecodeDnBlock', blank_in, blank_out) == 0
    assert target.read(blank_out, 320) == b'\xA5' * 320
    target.cpu.mem_write(CODEC, donor)
    assert target.call('codecIsAvailable') == 1
    target.call('codecInitInternalBuffers')
    generated = [target.encode_ambe([tone(block * 160 + i) for i in range(160)])
                 for block in range(5)]
    wire = encode_voice(dll, COMMS, DCH, generated)
    valid, decoded = decode(dll, wire)
    assert valid and decoded.voice_present and list(map(bytes, decoded.voice)) == generated
    output = [sample for block in generated for sample in target.decode_ambe(block)]
    assert max(map(abs, output)) > 100
    print(f'Synthetic PCM → donor → YSF DN → donor: 5 × 49 bits, 800 PCM samples, peak {max(map(abs, output))}')

    stream = replay(dll, decimate_48k_to_8k(signed16le(raw)))
    frames = [list(map(bytes, frame.voice)) for _, ok, frame, _ in stream.frames if ok and frame.voice_present][:12]
    assert len(frames) == 12
    target.call('codecInitInternalBuffers')
    output = [sample for frame in frames for block in frame for sample in target.decode_ambe(block)]
    rms = round(math.sqrt(sum(sample ** 2 for sample in output) / len(output)))
    assert rms > 30
    print(f'F5ZOO capture → donor: {len(frames)} DN frames, {len(output)} signed 8 kHz PCM samples, RMS {rms}')
    expected = struct.pack(f'>{len(output)}h', *output)
    fifo = check_queue(target, frames, expected)
    check_call_boundaries(target, fifo, dll, frames)
    assert 0 < target.stack_used() < STACK_BYTES
    print(f'ARM codec/queue stack watermark: {target.stack_used()} / {STACK_BYTES} B in emulation')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('donor', type=Path, help='MD9600-CSV(2571V5)-V26.45.bin')
    parser.add_argument('--elf', type=Path,
                        default=FW / 'build-c4fm-rx-audio-lab-v4/OpenMDUV380-C4FM-RX-AUDIO-LAB-v4.elf')
    parser.add_argument('--f5zoo', type=Path, help='optional local copy of the pinned F5ZOO recording')
    args = parser.parse_args()
    target = Target(args.elf)
    donor = donor_region(args.donor)
    raw = F5ZOO.load(args.f5zoo)
    try:
        HostBuild.setUpClass()
        check(target, donor, HostBuild.dll, raw)
    finally:
        HostBuild.doClassCleanups()


if __name__ == '__main__':
    main()
