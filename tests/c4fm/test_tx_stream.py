"""Exercise the actual C4FM DN frame-builder and slot FIFO on the host."""
import ctypes as C
import unittest

from make_vectors import make_frame
from test_rx import BYTE_PTR, HostBuild, VOICES, decode

IDLE, DATA, KEY, COMPLETE, UNDERRUN = range(5)
BANK = 36
PAD = b'\x77' * BANK


def u8(data):
    return (C.c_uint8 * len(data)).from_buffer_copy(data)


class Station(C.Structure):
    _fields_ = [('call', C.c_char * 11), ('station_id', C.c_uint8 * 5), ('dg_id', C.c_uint8)]


class TestTxStream(HostBuild):
    @classmethod
    def setUpClass(cls):
        super().setUpClass()
        lib = cls.dll
        for name in ('ysfTestTxStreamSize', 'ysfTestTxIdentitySize'):
            getattr(lib, name).restype = C.c_size_t
        assert lib.ysfTestTxIdentitySize() == C.sizeof(Station)
        lib.ysfTxIdentity.argtypes = [C.POINTER(Station), C.c_char_p, C.c_uint32, C.c_uint8]
        lib.ysfTxLinkFrame.argtypes = [C.POINTER(Station), C.c_bool, BYTE_PTR]
        lib.ysfTxVoiceFrame.argtypes = [C.POINTER(Station), C.c_uint8, BYTE_PTR, BYTE_PTR]
        lib.ysfTxStreamAppend.argtypes = [C.c_void_p, BYTE_PTR, C.c_size_t]
        for name in ('ysfTxIdentity', 'ysfTxLinkFrame', 'ysfTxVoiceFrame', 'ysfTxStreamAppend'):
            getattr(lib, name).restype = C.c_bool
        for name in ('ysfTxStreamReset', 'ysfTxStreamClose'):
            fn = getattr(lib, name)
            fn.argtypes, fn.restype = [C.c_void_p], None
        lib.ysfTxStreamSlot.argtypes = [C.c_void_p, C.c_bool, BYTE_PTR, BYTE_PTR]
        lib.ysfTxStreamSlot.restype = C.c_int

    def setUp(self):
        self.pipe = C.create_string_buffer(self.dll.ysfTestTxStreamSize())
        self.dll.ysfTxStreamReset(self.pipe)

    def append(self, data):
        return self.dll.ysfTxStreamAppend(self.pipe, u8(data), len(data))

    def slot(self, permit=True):
        addr = C.c_uint8()
        data = (C.c_uint8 * BANK)()
        result = self.dll.ysfTxStreamSlot(self.pipe, permit, C.byref(addr), data)
        return result, addr.value, bytes(data)

    def test_dn_air_fields_voice_and_identity(self):
        from make_vectors import packed

        station = Station()
        identify = self.dll.ysfTxIdentity
        for name, dg in ((b'', 0), (b'OPENGD', 0), (b'12345', 0), (b'\xffN0CALL', 0),
                         (b'N0 CALL', 0), (b'/N0CALL', 0), (b'N0CALL/', 0), (b'N0CALL', 100)):
            self.assertFalse(identify(C.byref(station), name, 0, dg))
        self.assertTrue(identify(C.byref(station), b' k1abc/pX', 36, 99))
        self.assertEqual((station.call, bytes(station.station_id), station.dg_id), (b'K1ABC/P', b'00010', 99))
        air = (C.c_uint8 * 120)()
        csd1 = b'*****00010K1ABC/P   '
        for fi in (0, 2):
            self.assertTrue(self.dll.ysfTxLinkFrame(C.byref(station), fi == 2, air))
            fields = bytes((0x24 | fi << 6, 6, 2, 99))
            self.assertEqual(bytes(air), make_frame(fields, csd1=csd1, csd2=b' ' * 20))
        voice = u8(b''.join(packed(v + [0] * 7) for v in VOICES))
        dch = (b'*****00010', b'K1ABC/P   ', b' ' * 10, b' ' * 10, b' ' * 10,
               b'     00010', bytes(10))
        for fn, data in enumerate(dch):
            self.assertTrue(self.dll.ysfTxVoiceFrame(C.byref(station), fn, voice, air))
            fields = bytes((0x64, (fn << 3) | 6, 2, 99))
            self.assertEqual(bytes(air), make_frame(fields, dch=data, voices=VOICES))
            ok, decoded = decode(self.dll, bytes(air))
            self.assertTrue(ok and decoded.dch_valid and decoded.voice_present)
            self.assertEqual((decoded.fn, decoded.ft, decoded.dgId), (fn, 6, 99))
        self.assertFalse(self.dll.ysfTxVoiceFrame(C.byref(station), 7, voice, air))

    def test_two_banks_continuous_frames_wrap_and_graceful_close(self):
        # A long byte stream across several ring and next-bank wraps. 120-byte
        # YSF frames are not padded independently; only the final bank is.
        frames = [bytes((j * 37 + k * 17) & 255 for j in range(120)) for k in range(10)]
        self.assertFalse(self.append(bytes(12 * BANK + 1)))
        self.assertEqual(self.slot(), (IDLE, 0, PAD))
        self.assertTrue(self.append(b''.join(frames[:3])))
        total = b''.join(frames)
        captured = bytearray()
        next_frame = 3
        n = 1
        tails = 0
        while n < 100:
            if next_frame < len(frames) and next_frame * 120 - len(captured) <= 240:
                self.assertTrue(self.append(frames[next_frame]))
                next_frame += 1
            if next_frame == len(frames):
                self.dll.ysfTxStreamClose(self.pipe)
                self.assertFalse(self.append(b'xyz'))
            action, addr, block = self.slot()
            self.assertEqual(addr, BANK if n % 2 else 0)
            if action == COMPLETE:
                break
            if action == IDLE:
                tails += 1
                self.assertEqual(block, PAD)
            else:
                self.assertEqual(action, KEY if not captured else DATA)
                captured.extend(block)
            n += 1
        self.assertEqual(action, COMPLETE)
        self.assertEqual(tails, 2)
        self.assertEqual(captured, total + b'\x77' * (-len(total) % BANK))
        self.assertEqual(self.slot()[0], COMPLETE)

    def test_never_key_after_cancel_or_resume_after_underflow(self):
        self.assertTrue(self.append(b'P' * (2 * BANK)))
        self.assertEqual(self.slot(), (IDLE, 0, PAD))
        self.assertEqual(self.slot(False), (IDLE, BANK, PAD))
        self.dll.ysfTxStreamClose(self.pipe)
        self.assertEqual(self.slot(False), (COMPLETE, 0, PAD))
        self.dll.ysfTxStreamReset(self.pipe)
        self.assertTrue(self.append(b'Q' * (2 * BANK - 1)))
        self.assertEqual(self.slot(), (IDLE, 0, PAD))
        self.assertEqual(self.slot(), (IDLE, BANK, PAD))
        self.assertTrue(self.append(b'Q'))
        self.assertEqual(self.slot(), (KEY, 0, b'Q' * BANK))
        self.assertEqual(self.slot(False), (DATA, BANK, b'Q' * BANK))
        self.assertEqual(self.slot(), (UNDERRUN, 0, PAD))
        self.assertFalse(self.append(b'R' * (2 * BANK)))
        self.dll.ysfTxStreamClose(self.pipe)
        self.assertEqual(self.slot(), (UNDERRUN, BANK, PAD))


if __name__ == '__main__':
    unittest.main(verbosity=2)
