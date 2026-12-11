"""Independent MSB-first YSF wire encoder and synthetic 8 kHz fixtures; no radio I/O."""
from binascii import crc_hqx
import math
import random

SYNC = bytes.fromhex('D4 71 C9 63 4D')
WHITEN = bytes.fromhex('93 D7 51 21 9C 2F 6C D0 EF 0F F8 3D F1 73 20 94 ED 1E 7C D8')


def bits(data):
    return [(byte >> n) & 1 for byte in data for n in range(7, -1, -1)]


def packed(data):
    return bytes(sum(b << (7 - j) for j, b in enumerate(data[i:i+8]))
                 for i in range(0, len(data), 8))


def crc_bytes(data):
    return (crc_hqx(data, 0) ^ 0xffff).to_bytes(2, 'big')


def golay(data):
    q = data << 11
    r = q
    while r.bit_length() >= 12:
        r ^= 0xc75 << (r.bit_length() - 12)
    word = q | r
    return (word << 1) | (word.bit_count() & 1)


def convolution_bits(message):
    delayed = [0] * 4 + message + [0] * 4
    encoded = []
    for i in range(4, len(delayed)):
        a, b, c, d, e = delayed[i-4:i+1]
        encoded.extend((a ^ b ^ e, a ^ c ^ d ^ e))
    return encoded


def weave(encoded, rows):
    matrix = [encoded[2*i:2*i+2] for i in range(len(encoded)//2)]
    return [x for row in range(rows) for pair in matrix[row::rows] for x in pair]


def fich(data, code_errors=()):
    value = int.from_bytes(data + crc_bytes(data), 'big')
    code = b''.join(golay((value >> shift) & 0xfff).to_bytes(3, 'big') for shift in (36, 24, 12, 0))
    encoded = bits(code)
    for bit in code_errors:
        encoded[bit] ^= 1
    return weave(convolution_bits(encoded), 5)


def coded_data(data):
    whitened = bytes(a ^ b for a, b in zip(data, WHITEN))
    return weave(convolution_bits(bits(whitened + crc_bytes(whitened))), (len(data) * 8 + 20) // 20)


def voice(data):
    encoded = [b for b in data[:27] for _ in range(3)] + data[27:] + [0]
    white = [a ^ b for a, b in zip(encoded, bits(WHITEN))]
    rows = [white[i:i+26] for i in range(0, 104, 26)]
    return [v for column in zip(*rows) for v in column]


def make_frame(raw_fich, *, csd1=None, csd2=None, dch=None, voices=None, code_errors=()):
    if csd1 is not None:
        assert len(csd1) == len(csd2) == 20
        a, b = coded_data(csd1), coded_data(csd2)
        body = [x for i in range(0, 360, 72) for x in a[i:i+72] + b[i:i+72]]
    elif dch is not None:
        assert len(dch) == 10 and len(voices) == 5 and all(len(v) == 49 for v in voices)
        a = coded_data(dch)
        body = [x for n, v in enumerate(voices) for x in a[n*40:(n+1)*40] + voice(v)]
    else:
        body = [0] * 720
    frame = SYNC + packed(fich(raw_fich, code_errors) + body)
    assert len(frame) == 120
    return frame


def rrc_taps():
    beta = 0.2
    taps = []
    for i in range(-20, 21):
        t = i / 5
        if i == 0:
            taps.append(1 + beta * (4 / math.pi - 1))
        else:
            p = math.pi * t
            taps.append((math.sin(p * (1 - beta)) + 4 * beta * t * math.cos(p * (1 + beta)))
                        / (p * (1 - (4 * beta * t)**2)))
    return taps


def pcm(frames, *, phase=0, gain=1000, dc=0, noise=0, seed=107, preamble=90, tail=90):
    rng = random.Random(seed)
    levels = (1, 3, -1, -3)
    b = bits(b''.join(frames))
    symbols = [3, -3] * (preamble // 2) + [levels[a*2 + b] for a, b in zip(b[::2], b[1::2])]
    symbols += [3, -3] * (tail // 2)
    wave = [0.0] * (len(symbols) * 5 + 41)
    taps = rrc_taps()
    for i, level in enumerate(symbols):
        for j, t in enumerate(taps):
            wave[5*i+j] += gain * level * t
    return [min(32767, max(-32768, round(v + dc + rng.gauss(0, noise)))) for v in wave[phase::3]]


if __name__ == '__main__':
    taps = rrc_taps()
    print([round(v * 49152 / sum(taps)) for v in taps])
