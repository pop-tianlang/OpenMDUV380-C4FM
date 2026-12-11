"""Compile firmware's YSF C files and run repeatable host regression tests."""
import binascii
import ctypes as C
import os
from pathlib import Path
import random
import secrets
import shutil
import subprocess
import unittest

from make_vectors import SYNC, bits, packed, make_frame, pcm

HERE = Path(__file__).resolve().parent
FW = HERE.parent.parent / 'MDUV380_firmware'
CSOURCES = [FW / 'application/source/functions' / f for f in ('ysfFrame.c', 'ysfRx.c', 'ysfTxStream.c')] + [HERE / 'host_bridge.c']
EXPORTS = ['ysfRxReset', 'ysfRxPush', 'ysfDecodeFrame', 'ysfCallReset', 'ysfCallUpdate',
           'ysfEncodeDnHeader', 'ysfEncodeDnVoice', 'ysfTestRxSize', 'ysfTestFrameSize', 'ysfTestCallSize',
           'ysfTxIdentity', 'ysfTxLinkFrame', 'ysfTxVoiceFrame', 'ysfTxStreamReset', 'ysfTxStreamAppend',
           'ysfTxStreamClose', 'ysfTxStreamSlot', 'ysfTestTxStreamSize', 'ysfTestTxIdentitySize']
SAMPLE_PTR = C.POINTER(C.c_int16)
BYTE_PTR = C.POINTER(C.c_uint8)
SOFT_PTR = C.POINTER(C.c_int8)
CALLBACK = C.CFUNCTYPE(None, C.c_void_p, BYTE_PTR, SOFT_PTR, C.c_uint8)


class Decoded(C.Structure):
    _fields_ = ([(k, C.c_uint8) for k in ('fi', 'cs', 'cm', 'bn', 'bt', 'fn', 'ft', 'dt', 'dgId', 'corrections')]
                + [(k, C.c_bool) for k in ('c1_valid', 'c2_valid', 'dch_valid', 'voice_present')]
                + [('c1', C.c_uint8 * 20), ('c2', C.c_uint8 * 20), ('dch', C.c_uint8 * 10),
                   ('voice', (C.c_uint8 * 7) * 5), ('triplets', C.c_uint8)])


class Call(C.Structure):
    _fields_ = [('source', C.c_char * 11), ('destination', C.c_char * 11),
                ('dgId', C.c_uint8), ('dt', C.c_uint8), ('lastFrameMs', C.c_uint32),
                ('active', C.c_bool)]


def load_library(tmp):
    include = FW / 'application/include'
    tmp = Path(tmp)
    lib = tmp / ('ysf.dll' if os.name == 'nt' else 'ysf.so')
    if os.name == 'nt' and shutil.which('cl.exe'):
        cmd = ['cl.exe', '/nologo', '/TC', '/std:c11', '/W4', '/WX', '/O2', '/LD', f'/I{include}',
               *map(str, CSOURCES), '/link', f'/OUT:{lib}', *(f'/EXPORT:{s}' for s in EXPORTS)]
    else:
        cmd = [os.environ.get('CC', 'cc'), '-std=c11', '-Wall', '-Wextra', '-Werror', '-O2',
               '-shared', '-fPIC', '-I', str(include), *map(str, CSOURCES), '-o', str(lib)]
    env = dict(os.environ, TEMP=str(tmp), TMP=str(tmp), TMPDIR=str(tmp))
    subprocess.run(cmd, cwd=tmp, env=env, check=True)
    dll = C.CDLL(str(lib))
    dll.ysfTestRxSize.restype = dll.ysfTestFrameSize.restype = dll.ysfTestCallSize.restype = C.c_size_t
    assert dll.ysfTestFrameSize() == C.sizeof(Decoded), 'Python frame ABI differs from C'
    assert dll.ysfTestCallSize() == C.sizeof(Call), 'Python call ABI differs from C'
    dll.ysfCallReset.argtypes, dll.ysfCallReset.restype = [C.POINTER(Call)], None
    dll.ysfCallUpdate.argtypes = [C.POINTER(Call), C.POINTER(Decoded), C.c_uint32]
    dll.ysfCallUpdate.restype = None
    dll.ysfDecodeFrame.argtypes = [BYTE_PTR, SOFT_PTR, C.POINTER(Decoded)]
    dll.ysfDecodeFrame.restype = C.c_bool
    for encode in (dll.ysfEncodeDnHeader, dll.ysfEncodeDnVoice):
        encode.argtypes, encode.restype = [BYTE_PTR] * 4, C.c_bool
    dll.ysfRxReset.argtypes, dll.ysfRxReset.restype = [C.c_void_p], None
    dll.ysfRxPush.argtypes, dll.ysfRxPush.restype = [C.c_void_p, SAMPLE_PTR, C.c_size_t, CALLBACK, C.c_void_p], None
    return dll


def decode(dll, frame, confidence=None):
    value = Decoded()
    ok = dll.ysfDecodeFrame((C.c_uint8 * 120).from_buffer_copy(frame), confidence, C.byref(value))
    return ok, value


def encode_header(dll, fich, csd1, csd2):
    frame = (C.c_uint8 * 120)()
    args = [(C.c_uint8 * len(buf)).from_buffer_copy(buf) for buf in (fich, csd1, csd2)]
    return bytes(frame) if dll.ysfEncodeDnHeader(frame, *args) else None


def encode_voice(dll, fich, dch, params):
    frame = (C.c_uint8 * 120)()
    args = [(C.c_uint8 * len(buf)).from_buffer_copy(buf) for buf in (fich, dch, b''.join(params))]
    return bytes(frame) if dll.ysfEncodeDnVoice(frame, *args) else None


class Stream:
    def __init__(self, dll):
        self.dll = dll
        self.rx = C.create_string_buffer(dll.ysfTestRxSize())
        self.callback = CALLBACK(self._receive)
        self.frames = []
        self.frame_sample_ends = []
        self.samples_fed = 0
        self.reset()

    def _receive(self, unused, bits, confidence, errors):
        frame = bytes(bits[:120])
        ok, decoded = decode(self.dll, frame, confidence)
        self.frames.append((frame, ok, decoded, errors))
        self.frame_sample_ends.append(self.samples_fed)

    def reset(self):
        self.dll.ysfRxReset(self.rx)

    def feed(self, wave, block=256):
        for i in range(0, len(wave), block):
            sample = wave[i:i+block]
            self.samples_fed += len(sample)
            self.dll.ysfRxPush(self.rx, (C.c_int16 * len(sample))(*sample), len(sample), self.callback, None)


def update_call(dll, call, decoded, now_ms):
    dll.ysfCallUpdate(C.byref(call), C.byref(decoded), now_ms)


HEADER = bytes((0x24, 0x06, 0x02, 0x31))
COMMS = bytes((0x64, 0x0e, 0x02, 0x31))
TERM = bytes((0xa4, 0x06, 0x02, 0x31))
CSD1 = b'ALL       N0CALL    '
CSD2 = b'DOWNLINK  UPLINK    '
DCH = b'N0CALL    '
rand = random.Random(43)
VOICES = [[rand.randrange(2) for _ in range(49)] for i in range(5)]
HE = make_frame(HEADER, csd1=CSD1, csd2=CSD2)
CO = make_frame(COMMS, dch=DCH, voices=VOICES)
TE = make_frame(TERM, csd1=CSD1, csd2=CSD2)


class HostBuild(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        build_root = FW.parent.resolve(strict=True)
        scratch = build_root / ('.ysf-host-' + secrets.token_hex(8))
        # Python 3.12+ applies a private ACL for mkdir(mode=0o700) on Windows;
        # inheriting the workspace ACL lets the restricted compiler access it.
        scratch.mkdir(mode=0o777)
        def cleanup():
            if scratch.resolve(strict=True) != scratch or scratch.parent != build_root:
                raise RuntimeError('unexpected test build path')
            shutil.rmtree(scratch)
        cls.addClassCleanup(cleanup)
        cls.dll = load_library(scratch)
        # Free the Windows loader's reference before removing the test directory.
        if os.name == 'nt':
            cls.addClassCleanup(C.windll.kernel32.FreeLibrary, C.c_void_p(cls.dll._handle))


class TestRx(HostBuild):
    def test_fich_header_term_csd(self):
        for frame, fi in ((HE, 0), (TE, 2)):
            ok, v = decode(self.dll, frame)
            self.assertTrue(ok)
            self.assertEqual((v.fi, v.cs, v.cm, v.bn, v.bt, v.fn, v.ft, v.dt, v.dgId), (fi, 2, 1, 0, 0, 0, 6, 2, 49))
            self.assertTrue(v.c1_valid and v.c2_valid)
            self.assertEqual((bytes(v.c1), bytes(v.c2)), (CSD1, CSD2))

    def test_golay_correction_and_rejection(self):
        frame = make_frame(HEADER, code_errors=(3, 7, 20, 31, 57, 78))
        ok, v = decode(self.dll, frame)
        self.assertTrue(ok)
        self.assertEqual(v.corrections, 6)
        frame = make_frame(HEADER, code_errors=(0, 5, 11, 23))
        self.assertFalse(decode(self.dll, frame)[0])
        bad = b'\x00' * 5 + HE[5:]
        self.assertFalse(decode(self.dll, bad)[0])

    def test_fich_randomized_wire_fields(self):
        rnd = random.Random(7)
        for i in range(48):
            raw = bytes([rnd.randrange(256) for _ in range(4)])
            frame = make_frame(raw, code_errors=(i, i + 48))
            ok, v = decode(self.dll, frame)
            self.assertTrue(ok)
            a, b, c, d = raw
            self.assertEqual((v.fi, v.cs, v.cm, v.bn, v.bt, v.fn, v.ft, v.dt, v.dgId),
                             (a >> 6, a >> 4 & 3, a >> 2 & 3, a & 3, b >> 6, b >> 3 & 7, b & 7, c & 3, d & 127))

    def test_dn_data_and_voice(self):
        ok, v = decode(self.dll, CO)
        self.assertTrue(ok and v.dch_valid and v.voice_present)
        self.assertEqual(v.fn, 1)
        self.assertEqual(bytes(v.dch), DCH)
        self.assertEqual([bytes(b) for b in v.voice], [packed(s) for s in VOICES])
        self.assertEqual(v.triplets, 0)
        raw = bits(CO)
        # Flip one copy in each of the first block's protected first three voice bits.
        for i in (0, 3, 6):
            raw[280 + 4*i] ^= 1
        ok, v = decode(self.dll, packed(raw))
        self.assertTrue(ok and v.dch_valid and v.voice_present)
        self.assertEqual(v.triplets, 3)
        self.assertEqual([bytes(b) for b in v.voice], [packed(s) for s in VOICES])

    def test_dn_transmit_frames_and_wave_loopback(self):
        header = encode_header(self.dll, HEADER, CSD1, CSD2)
        term = encode_header(self.dll, TERM, CSD1, CSD2)
        params = [packed(v) for v in VOICES]
        comms = encode_voice(self.dll, COMMS, DCH, params)
        self.assertEqual((header, comms, term), (HE, CO, TE))
        self.assertIsNone(encode_header(self.dll, COMMS, CSD1, CSD2))
        self.assertIsNone(encode_voice(self.dll, HEADER, DCH, params))
        self.assertIsNone(encode_voice(self.dll, COMMS[:2] + b'\x03\x00', DCH, params))
        rx = Stream(self.dll)
        rx.feed(pcm([header, comms, term], phase=2, gain=-841, dc=-600, noise=160, seed=51))
        self.assertEqual([frame for frame, valid, _, _ in rx.frames if valid], [HE, CO, TE])

    def test_separate_payload_crc(self):
        malformed = HE[:30] + b'\xff' * 90
        ok, v = decode(self.dll, malformed)
        self.assertTrue(ok)
        self.assertFalse(v.c1_valid or v.c2_valid)

    def test_call_names_from_crc_valid_dn_slots(self):
        call = Call()
        for n, payload, destination, source in (
            (0, b'**********', b'**********', b''),
            (2, b'REPEATER  ', b'**********', b''),
            (1, b'N0CALL    ', b'**********', b'N0CALL'),
            (3, b'UPLINK    ', b'**********', b'N0CALL'),
            (1, b' ' * 10, b'**********', b'N0CALL'),
            (1, b'N1CALL\xff   ', b'**********', b'N1CALL'),
        ):
            raw = bytes((COMMS[0], (COMMS[1] & 0xc7) | (n << 3), COMMS[2], COMMS[3]))
            ok, decoded = decode(self.dll, make_frame(raw, dch=payload, voices=VOICES))
            self.assertTrue(ok and decoded.dch_valid)
            update_call(self.dll, call, decoded, call.lastFrameMs + 100)
            self.assertEqual((call.destination, call.source), (destination, source))
        ok, decoded = decode(self.dll, CO[:30] + b'\xff' * 90)
        self.assertTrue(ok and not decoded.dch_valid)
        update_call(self.dll, call, decoded, call.lastFrameMs + 100)
        self.assertEqual(call.source, b'N1CALL')

    def test_call_header_and_term_boundaries(self):
        call = Call()
        good, header = decode(self.dll, HE)
        self.assertTrue(good and header.c1_valid)
        update_call(self.dll, call, header, 100)
        self.assertEqual((call.destination, call.source, call.active), (b'ALL', b'N0CALL', True))
        good, broken_header = decode(self.dll, HE[:30] + b'\xff' * 90)
        self.assertTrue(good and not broken_header.c1_valid)
        update_call(self.dll, call, broken_header, 200)
        self.assertEqual((call.destination, call.source), (b'', b''))
        good, term = decode(self.dll, TE)
        self.assertTrue(good and term.c1_valid)
        update_call(self.dll, call, term, 300)
        self.assertEqual((call.destination, call.source, call.active), (b'ALL', b'N0CALL', False))
        good, comms = decode(self.dll, CO)
        self.assertTrue(good and comms.dch_valid)
        update_call(self.dll, call, comms, 400)
        self.assertEqual((call.destination, call.source, call.active), (b'', b'N0CALL', True))

    def test_call_context_timeout_and_pcm_reset(self):
        _, header = decode(self.dll, HE)
        for updates, ages in (({}, [399, 400]), ({'dgId': 50}, [100]), ({'dt': 1}, [100])):
            for age in ages:
                with self.subTest(updates=updates, age=age):
                    call = Call()
                    update_call(self.dll, call, header, 0xffffff00)
                    _, comms = decode(self.dll, CO)
                    comms.fn = 2
                    for field, value in updates.items():
                        setattr(comms, field, value)
                    update_call(self.dll, call, comms, (0xffffff00 + age) & 0xffffffff)
                    self.assertEqual(call.source, b'N0CALL' if not updates and age == 399 else b'')
                    self.dll.ysfCallReset(C.byref(call))
                    self.assertEqual((call.destination, call.source, call.active), (b'', b'', False))

    def test_soft_decision_fich(self):
        raw = bits(CO)
        weights = [110 if b else -110 for b in raw]
        rng = random.Random(5)
        for k in rng.sample(range(40, 240), 30):
            raw[k] ^= 1
            weights[k] = 5 if raw[k] else -5
        damaged = packed(raw)
        self.assertFalse(decode(self.dll, damaged)[0])
        self.assertTrue(decode(self.dll, damaged, (C.c_int8 * 960)(*weights))[0])

    def test_stream_phase_polarity_dc_and_blocks(self):
        for phase in range(3):
            for gain, dc, block in ((1100, 0, 256), (-890, 2150, 13), (115, -3200, 89)):
                with self.subTest(phase=phase, gain=gain, dc=dc, block=block):
                    s = Stream(self.dll)
                    s.feed(pcm([HE, CO, TE], phase=phase, gain=gain, dc=dc), block)
                    self.assertEqual([(x, d.fi) for x, ok, d, _ in s.frames if ok], [(HE, 0), (CO, 1), (TE, 2)])

    def test_stream_with_noise(self):
        for seed in range(8):
            s = Stream(self.dll)
            s.feed(pcm([HE, CO, CO, TE], phase=seed % 3, gain=900, dc=2400, noise=280, seed=seed))
            self.assertEqual([d.fi for _, ok, d, _ in s.frames if ok], [0, 1, 1, 2])
            self.assertTrue(all(d.dch_valid for _, ok, d, _ in s.frames if ok and d.fi == 1))

    def test_no_crc_frames_from_noise_and_reacquire_after_gap(self):
        s = Stream(self.dll)
        rng = random.Random(240)
        s.feed([rng.randint(-2000, 2000) for _ in range(8000 * 3)])
        self.assertFalse(any(ok for _, ok, _, _ in s.frames))
        s.reset()
        wave = pcm([HE])
        s.feed(wave[:len(wave)//2])
        s.reset()
        s.feed(wave)
        self.assertEqual([d.fi for _, ok, d, _ in s.frames if ok], [0])


if __name__ == '__main__':
    unittest.main(verbosity=2)
