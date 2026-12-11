#!/usr/bin/env python3
"""Replay two public YSF recordings through the firmware's 8 kHz C receiver.

The fixtures are fetched from pinned commits unless local copies are supplied.
For a target-radio capture, use --pcm8 with a mono 8 kHz 16-bit WAV or raw S16LE.
"""
import argparse
import array
from collections import Counter
from dataclasses import dataclass
import math
from pathlib import Path
import sys
import unittest
from urllib.request import urlopen
import wave

from test_rx import Call, HostBuild, Stream, update_call


@dataclass(frozen=True)
class Capture:
    label: str
    url: str
    size: int
    sha256: str

    def load(self, path):
        reader = path.open('rb') if path else urlopen(self.url, timeout=30)
        with reader as stream:
            data = stream.read(self.size + 1)
        import hashlib
        if len(data) != self.size or hashlib.sha256(data).hexdigest() != self.sha256:
            raise ValueError(f'{self.label}: capture size or SHA-256 mismatch')
        return data


F5ZOO = Capture(
    'F5ZOO discriminator',
    'https://raw.githubusercontent.com/f4exb/dsdcc/'
    'aafe8b34ddf1fa7bb98c4957dd5591e59bc6582d/samples/ysf_f5zoo.dis',
    4_222_976, 'a9d12d1ff8c1b35cac32ba9e6f66c3a8d23cfee275fb6d4b60879d5333134ccd',
)
SIGIDWIKI = Capture(
    'SigIDWiki reconstructed IQ',
    'https://raw.githubusercontent.com/arancormonk/dsd-neo/'
    'b1025610be7177e1a0f61ec997474138ce9fb814/tests/fixtures/iq/ysf.iq',
    576_000, 'a30210f5327e7a8ecf1ac5accd9cff02a1476089ecfd8cf6b3f5133b5048beba',
)
PCM8_LIMIT = 8 * 1024 * 1024


def signed16le(data):
    samples = array.array('h')
    samples.frombytes(data)
    if sys.byteorder != 'little':
        samples.byteswap()
    return samples


def pcm8(path):
    if path.suffix.lower() == '.wav':
        with wave.open(str(path), 'rb') as wav:
            if (wav.getnchannels(), wav.getsampwidth(), wav.getframerate(), wav.getcomptype()) != (1, 2, 8000, 'NONE'):
                raise ValueError('WAV requires mono, 16-bit PCM, 8000 Hz')
            count = wav.getnframes()
            if count * 2 > PCM8_LIMIT:
                raise ValueError('8 kHz capture exceeds 8 MiB')
            raw = wav.readframes(count)
            if len(raw) != count * 2:
                raise ValueError('truncated WAV sample data')
    else:
        with path.open('rb') as stream:
            raw = stream.read(PCM8_LIMIT + 1)
    if not raw or len(raw) > PCM8_LIMIT or len(raw) % 2:
        raise ValueError('expected 1 to 4194304 signed 16-bit little-endian samples')
    return signed16le(raw)


def discriminate_cu8(iq):
    """Use the angle between adjacent complex samples as a signed FM discriminator."""
    previous_i, previous_q = iq[0] - 127.5, iq[1] - 127.5
    samples = [0]
    for i, q in zip(iq[2::2], iq[3::2]):
        i -= 127.5
        q -= 127.5
        cross = previous_i * q - previous_q * i
        dot = previous_i * i + previous_q * q
        samples.append(round((30_000 / math.pi) * math.atan2(cross, dot)))
        previous_i, previous_q = i, q
    return samples


def decimate_48k_to_8k(samples):
    """Centered 129-tap Blackman/sinc antialias filter, then take every sixth sample."""
    radius = 64
    cutoff = 3400 / 48_000
    kernel = []
    for k in range(-radius, radius + 1):
        angle = math.pi * k / radius
        window = 0.42 + 0.50 * math.cos(angle) + 0.08 * math.cos(2 * angle)
        sinc = math.sin(2 * math.pi * cutoff * k) / (math.pi * k) if k else 2 * cutoff
        kernel.append(window * sinc)
    scale = sum(kernel)
    taps = [tap / scale for tap in kernel]
    padded = [samples[0]] * radius + list(samples) + [samples[-1]] * radius
    result = []
    for center in range(0, len(samples), 6):
        value = round(sum(tap * sample for tap, sample in zip(taps, padded[center:center + len(taps)])))
        result.append(max(-32768, min(32767, value)))
    return result


def replay(dll, samples):
    stream = Stream(dll)
    stream.feed(samples)
    return stream


def summarize(stream, dn_only=False):
    counts = Counter(candidates=len(stream.frames))
    calls = set()
    call = Call()
    for sample_end, (_, ok, frame, _) in zip(stream.frame_sample_ends, stream.frames):
        if not ok:
            continue
        counts['fich'] += 1
        counts['head'] += frame.fi == 0
        counts['term'] += frame.fi == 2
        counts['csd1'] += frame.c1_valid
        counts['dn'] += frame.fi == 1 and frame.dt == 2
        counts['dch'] += frame.dch_valid
        if dn_only and (frame.fi != 1 or frame.dt != 2):
            continue
        update_call(stream.dll, call, frame, sample_end // 8)
        if call.active and call.source:
            calls.add(call.source.decode('ascii'))
    return counts, calls


def report(label, stream, dn_only=False):
    counts, calls = summarize(stream, dn_only)
    values = ' '.join(f'{name}={counts[name]}' for name in ('candidates', 'fich', 'head', 'term', 'csd1', 'dn', 'dch'))
    print(f'{label} {stream.samples_fed / 8000:.2f} s {values} SRC={",".join(sorted(calls)) or "-"}', flush=True)
    return counts, calls


def suite(samples1, samples2, external):
    class TestCapture(HostBuild):
        def test_f5zoo(self):
            stream = replay(self.dll, samples1)
            counts, calls = report(F5ZOO.label, stream, dn_only=True)
            self.assertEqual([counts[k] for k in ('candidates', 'fich', 'head', 'term', 'csd1', 'dn', 'dch')],
                             [326, 326, 2, 2, 3, 322, 322])
            self.assertEqual(calls, {'F1SER', 'F6FCE'})
            self.assertEqual({frame.dgId for _, ok, frame, _ in stream.frames if ok}, {0})

        def test_sigidwiki(self):
            stream = replay(self.dll, samples2)
            counts, calls = report(SIGIDWIKI.label, stream)
            self.assertEqual([counts[k] for k in ('candidates', 'fich', 'head', 'csd1', 'dn', 'dch')],
                             [58, 58, 1, 0, 57, 57])
            self.assertIn('N8KDR-TERY', calls)

        def test_external_pcm8(self):
            path, samples = external
            stream = replay(self.dll, samples)
            counts, _ = report(path.name, stream)
            self.assertGreater(counts['fich'], 0, 'No CRC-valid YSF FICH found in this PCM')

    return unittest.TestSuite(
        [TestCapture('test_external_pcm8')] if external else
        [TestCapture(name) for name in ('test_f5zoo', 'test_sigidwiki')]
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--f5zoo', type=Path, help='local pinned DSDcc discriminator file')
    parser.add_argument('--sigidwiki-iq', type=Path, help='local pinned DSD-Neo CU8 IQ file')
    parser.add_argument('--pcm8', type=Path, help='local 8000 Hz mono signed 16-bit WAV or raw S16LE')
    opts = parser.parse_args()
    if opts.pcm8 and (opts.f5zoo or opts.sigidwiki_iq):
        parser.error('--pcm8 selects a separate single-capture run')
    try:
        if opts.pcm8:
            cases = suite(None, None, (opts.pcm8, pcm8(opts.pcm8)))
        else:
            first, second = F5ZOO.load(opts.f5zoo), SIGIDWIKI.load(opts.sigidwiki_iq)
            samples1 = decimate_48k_to_8k(signed16le(first))
            samples2 = decimate_48k_to_8k(discriminate_cu8(second))
            cases = suite(samples1, samples2, None)
    except (OSError, ValueError, wave.Error, EOFError) as error:
        parser.exit(2, f'{error}\n')
    result = unittest.TextTestRunner(verbosity=2).run(cases)
    return not result.wasSuccessful()


if __name__ == '__main__':
    raise SystemExit(main())
