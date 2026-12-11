#!/usr/bin/env python3
"""Optional cross-check against the pinned, independently generated YSF vectors.

The reference header is read as data only, is not compiled, and is not vendored.
Usage: python tests/c4fm/test_oracle.py [path_to_reference_header]
Without a file argument it fetches the pinned public header over HTTPS.
"""
import re
from pathlib import Path
import sys
import unittest
from urllib.request import urlopen

import test_rx
from test_rx import SYNC, decode, packed

URL = ('https://raw.githubusercontent.com/lycanananas/RadioFoundryC4FM/'
       '2a85c495560a542dc99d225b267544c22e458800/tests/host/c4fmOracle.h')


def check_wire(self, text):
    def vector(name, length):
        match = re.search(r'\b' + name + r'(?:\[\d+\])+\s*=\s*\{([^;]+)\};', text)
        if not match:
            raise ValueError('missing reference array: ' + name)
        data = bytes(int(x, 0) for x in re.findall(r'\b(?:0x[0-9a-fA-F]+|\d+)\b', match[1]))
        self.assertEqual(len(data), length, name)
        return data

    fields = vector('oracle_fich_fields', 65)
    fich = vector('oracle_fich_bytes', 125)
    for i in range(5):
        with self.subTest(frame=i):
            payload = (vector('oracle_header_payload', 90) if i in (0, 2) else
                       vector('oracle_vd2_payload', 90) if i == 1 else bytes(90))
            good, v = decode(self.dll, SYNC + fich[25*i:25*i+25] + payload)
            self.assertTrue(good)
            f = fields[13*i:13*i+13]
            self.assertEqual((v.fi, v.cs, v.cm, v.bn, v.bt, v.fn, v.ft, v.dt, v.dgId),
                             tuple(f[j] for j in (0, 1, 2, 3, 4, 5, 6, 10, 12)))
            if i in (0, 2):
                self.assertTrue(v.c1_valid and v.c2_valid)
                csd1 = vector('oracle_csd1', 20)
                csd2 = vector('oracle_csd2', 20)
                self.assertEqual(bytes(v.c1), csd1)
                self.assertEqual(bytes(v.c2), csd2)
                raw_fich = bytes((f[0] << 6 | f[1] << 4, f[5] << 3 | f[6], 2, f[12]))
                self.assertEqual(test_rx.encode_header(self.dll, raw_fich, csd1, csd2),
                                 SYNC + fich[25*i:25*i+25] + payload)
            if i == 1:
                self.assertTrue(v.dch_valid and v.voice_present)
                dch = vector('oracle_vd2_dch', 10)
                self.assertEqual(bytes(v.dch), dch)
                ambe = vector('oracle_vd2_ambe', 5*49)
                params = [packed(list(ambe[49*j:49*j+49]) + [0]*7) for j in range(5)]
                for j in range(5):
                    self.assertEqual(bytes(v.voice[j]), params[j])
                raw_fich = bytes((f[0] << 6 | f[1] << 4, f[5] << 3 | f[6], 2, f[12]))
                self.assertEqual(test_rx.encode_voice(self.dll, raw_fich, dch, params),
                                 SYNC + fich[25*i:25*i+25] + payload)


if __name__ == '__main__':
    if len(sys.argv) > 2:
        raise SystemExit('usage: test_oracle.py [c4fmOracle.h]')
    if len(sys.argv) == 2:
        ref = Path(sys.argv[1]).read_text(encoding='utf-8')
    else:
        with urlopen(URL, timeout=15) as stream:
            ref = stream.read(80_001).decode('utf-8')
    if len(ref) > 80_000:
        raise ValueError('unexpected reference size')
    test_rx.TestRx.test_independent_wire_vectors = lambda self: check_wire(self, ref)
    output = unittest.TextTestRunner(verbosity=2).run(
        unittest.TestSuite([test_rx.TestRx('test_independent_wire_vectors')]))
    raise SystemExit(not output.wasSuccessful())
