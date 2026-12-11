#!/usr/bin/env python3
"""Cross-check the C firmware with the pinned FusionLab/DroidStar DN fixture.

The external 155-byte YSFD packet is not an RF waveform. Test its 120-byte
inner YSF frame and translate the independent fixture's input at the DVSI
boundary only; the radio's MD9600 donor uses native A/B/C bit order.
"""
import argparse
from hashlib import sha256
import json
from pathlib import Path
from urllib.request import urlopen

from make_vectors import bits, packed
from test_rx import HostBuild, decode, encode_header, encode_voice

COMMIT = '9c607bea83b22308c1cade101dd9ad3ea00e2074'
FIXTURE = (f'https://raw.githubusercontent.com/pa3eke/FusionLab/{COMMIT}'
           '/Tests/Fixtures/DroidStarTX.json')
DIGEST = '523bc34b4e3e92941276a169d5cf09df24c0e6d3277977e2935e9255b2fbabe5'
CALL = b'PA3EKE    '
TO = b'**********'
CSD1, CSD2 = TO + CALL, CALL + CALL
# Source case, YSFD network sequence/EOT byte, FICH's four RF information bytes, DCH.
CASES = (
    ('header', 0, '20060200', None),
    ('voice-fn0', 2, '60060200', TO),
    ('voice-fn1', 4, '600e0200', CALL),
    ('voice-wrap', 0, '600e0200', CALL),
    ('end', 7, 'a0060200', None),
)


def expected_voice():
    # Fixture recipe documented in FusionLab Tests/Fixtures/README.md.
    dvsi = bytearray((i * 37 + 11) & 255 for i in range(35))
    dvsi[6::7] = bytes(byte & 0x80 for byte in dvsi[6::7])
    stride = [*range(0, 39, 3), *range(39, 49, 2), *range(1, 39, 3),
              *range(40, 49, 2), *range(2, 39, 3)]
    assert sorted(stride) == list(range(49))
    native = [packed([b[j] for j in stride]) for b in
              (bits(dvsi[i:i + 7]) for i in range(0, 35, 7))]
    # Also published in FusionLab's MD380Tests.swift, independent of the
    # transform above. Comparing only our own encode and decode is not enough.
    assert native[0].hex() == '216e9cb3115b80'
    return native


def check(dll, raw):
    if len(raw) != 1640 or sha256(raw).hexdigest() != DIGEST:
        raise ValueError('unexpected FusionLab fixture SHA-256 or size')
    packets = json.loads(raw)
    assert set(packets) == {case[0] for case in CASES}
    voice = expected_voice()
    for name, seq, fich_hex, dch in CASES:
        packet = bytes.fromhex(packets[name])
        assert len(packet) == 155 and packet[:4] == b'YSFD' and packet[34] == seq, name
        rf = packet[35:]
        assert rf[:5] == bytes.fromhex('d471c9634d'), name
        fich = bytes.fromhex(fich_hex)
        ok, decoded = decode(dll, rf)
        assert ok, name
        assert (decoded.fi, decoded.cs, decoded.cm, decoded.bn) == (fich[0] >> 6, 2, 0, 0), name
        assert (decoded.bt, decoded.fn, decoded.ft, decoded.dt, decoded.dgId) == (
            0, fich[1] >> 3, 6, 2, 0), name
        assert decoded.voice_present == (dch is not None), name
        if dch is None:
            assert decoded.c1_valid and decoded.c2_valid, name
            assert (bytes(decoded.c1), bytes(decoded.c2)) == (CSD1, CSD2), name
            regenerated = encode_header(dll, fich, CSD1, CSD2)
        else:
            assert decoded.dch_valid and bytes(decoded.dch) == dch, name
            assert list(map(bytes, decoded.voice)) == voice, name
            regenerated = encode_voice(dll, fich, dch, voice)
        assert regenerated == rf, name
    print('FusionLab/DroidStar: 5 × 120-byte RF payloads and 15 × 49-bit native AMBE blocks match')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('fixture', nargs='?', type=Path, help='local copy of pinned DroidStarTX.json')
    args = parser.parse_args()
    if args.fixture:
        raw = args.fixture.read_bytes()
    else:
        with urlopen(FIXTURE, timeout=25) as response:
            raw = response.read(1641)
    try:
        HostBuild.setUpClass()
        check(HostBuild.dll, raw)
    finally:
        HostBuild.doClassCleanups()


if __name__ == '__main__':
    main()
