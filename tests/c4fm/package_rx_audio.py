#!/usr/bin/env python3
"""Build a variant-checked MD-UV380 CPS ZIP and verify its loader offline.

The published source and release ZIPs and the user's MD-9600 V26.45 donor
must be supplied separately. The donor is used only in the in-memory loader
simulation and never enters the resulting archive. No USB module is loaded.
"""
import argparse
import ast
import contextlib
import copy
import enum
from hashlib import sha256
import io
import os
from pathlib import Path
import secrets
import struct
import subprocess
import sys
from types import SimpleNamespace
import zipfile


PROJECT = Path(__file__).resolve().parents[2]
FW = PROJECT / 'MDUV380_firmware'
VARIANTS = {
    'audio-v4': ('rx-audio-lab-v4', 'OpenMDUV380-C4FM-RX-AUDIO-LAB-v4', b'c4fm-a4',
                 b'DN receive audio experiment; all transmit disabled.'),
    'channel-rx': ('c4fm-channel-rx', 'OpenMDUV380-C4FM-CHANNEL-RX', b'c4fm-r1',
                   b'FM/DMR transmit retained; C4FM channel receive only.'),
    'channel-tx-bench': ('c4fm-channel-tx-bench', 'OpenMDUV380-C4FM-CHANNEL-TX-BENCH', b'c4fm-t2',
                         b'Conducted-only C4FM DN TX experiment. Unqualified RF. No antenna or repeater.'),
    'channel-tx-v7': ('c4fm-channel-tx-v7', 'OpenMDUV380-C4FM-CHANNEL-TX-v7', b'c4fm-t7',
                      b'Standard MD-UV380 only. FM / DMR / System Fusion DN RX and TX. Not 10W Plus.'),
    'channel-tx-v7-fix3': ('c4fm-channel-tx-v7-fix3', 'OpenMDUV380-C4FM-CHANNEL-TX-v7-FIX3', b'c4fm-t7f3',
                           b'Standard MD-UV380 only. FM / DMR / System Fusion DN RX and TX. Not 10W Plus.'),
    'dn8rc1': ('dn8rc1', 'OpenMDUV380-C4FM-DN-v8-RC1', b'dn8-rx1',
               b'RX1 post-PTT receive candidate; not RF qualified. Standard 5 W MD-UV380 only. FM / DMR / System Fusion DN.'),
}
APP = 0x0800C000
END = 0x08100000
CODEC = 0x6937C
CODEC_LEN = 0x48BB0
SOURCE_SHA = '97764b2cfe6ade4e6ecbbadcfa6dc8b62209e391ac0d05748a807b5031354aa9'
RELEASE_SHA = 'c438a654888a0688a9223c8faba669dbd20ac89a8c514c5bfa9f186457597e01'
LOADER_SHA = '6b43764542a146195c089e46cfb3c7524250c68243290078d89a5f72823e8367'
CLEANER_SHA = '19a71ac3bed0e3ccf791fbc173acb94979ee9c4ae1e7aa2559174ddfc45882f1'
DONOR_SHA = 'd8a653307222e576ee416ab6d4704d14758fa71c1b0e826ffd840f26266cf11f'
NAMES = ('license.txt', 'MDUV380_firmware/Drivers/CMSIS/LICENSE.txt',
         'MDUV380_firmware/Drivers/CMSIS/Device/ST/STM32F4xx/LICENSE.txt',
         'MDUV380_firmware/Drivers/STM32F4xx_HAL_Driver/LICENSE.txt',
         'MDUV380_firmware/Middlewares/ST/STM32_USB_Device_Library/LICENSE.txt',
         'MDUV380_firmware/Middlewares/Third_Party/FreeRTOS/Source/LICENSE')


def require(ok, message):
    if not ok:
        raise ValueError(message)


def checked_file(path, digest):
    data = path.read_bytes()
    require(sha256(data).hexdigest() == digest, f'unexpected SHA-256: {path}')
    return data


def target_symbols(elf, nm, variant):
    lines = subprocess.check_output([str(nm), '--defined-only', str(elf)], text=True).splitlines()
    symbols = {name: int(address, 16) for address, _, name in (line.split(maxsplit=2) for line in lines if line)}
    common = {'g_pfnVectors', 'Reset_Handler', 'codecDecodeDnBlock', 'ysfAudioPump',
              'ysfDiagnosticLeave', 'trxSetTX', 'trxActivateDMRTx', 'radioFastTx'}
    channels = {'ysfChannelRxStart', 'ysfChannelRxTick', 'ysfChannelRxDraw', 'ysfChannelRxNeedsRedraw'}
    legacy_tx = {'radioSetTx', 'trxActivateTx'}
    bench = {'ysfTxBenchStart', 'ysfTxBenchAbort', 'ysfTxBenchSlotIsr', 'ysfTxBenchWatchdogIsr',
             'ysfEncodeDnVoice', 'ysfEncodeDnHeader', 'codecEncodeDnBlock', 'I2SC4fmMicStart', 'soundC4fmTakeMic'}
    bench_paths = bench | {name for name in symbols if name.startswith('ysfTxBench')}
    if variant == 'audio-v4':
        required, excluded = common, channels | legacy_tx | bench_paths
    elif variant == 'channel-rx':
        required, excluded = common | channels | legacy_tx, bench_paths
    else:
        required, excluded = common | channels | legacy_tx | bench, set()
    missing, unexpected = required - symbols.keys(), excluded & symbols.keys()
    require(not missing and not unexpected,
            f'wrong ELF for {variant}: missing={sorted(missing)}, unexpected={sorted(unexpected)}')
    return symbols


def language_slots(image):
    # GD77LANG also occurs in application constants. The actual tables
    # begin with the magic, four version bytes and the 17-byte name.
    slots = []
    offset = image.find(b'GD77LANG')
    while offset >= 0:
        name = image[offset + 12:offset + 29].rstrip(b'\0')
        if name in (b'English', b'User'):
            slots.append(image[offset:offset + 4772])
        offset = image.find(b'GD77LANG', offset + 8)
    return slots


def simulate_loader(loader, image_path, image, donor_path, donor):
    # Evaluate only the single, digest-pinned upstream procedure. All writes,
    # erases and USB commands are record-only stubs. No imports from the loader.
    tree = ast.parse(loader.decode('utf-8-sig'))
    literals = {node.target.id: node.value for node in tree.body
                if isinstance(node, ast.AnnAssign) and isinstance(node.target, ast.Name)}
    names = ('BLOCK_WRITE_SIZE', 'MD9600_ENCODE_CIPHER', 'MDUV380_ENCODE_CIPHER')
    constants = {name: ast.literal_eval(literals[name]) for name in names}
    block_size, donor_cipher, uv380_cipher = (constants[name] for name in names)
    require(block_size == 1024 and len(donor_cipher) == len(uv380_cipher) == 1024,
            'unexpected upstream loader format')
    function = next(node for node in tree.body if isinstance(node, ast.FunctionDef)
                    and node.name == 'patch_and_download_firmware')
    pages = [APP, 0x08010000, *range(0x08020000, END + 1, 0x20000)]
    erases, addresses, commands, exits = [], [], [], []
    writes = bytearray()
    count = 0

    def write(block, data):
        nonlocal count
        pos = addresses[-1] + (block - 2) * block_size
        require(pos == APP + len(writes) and pos + len(data) <= END, 'DFU write outside app or not sequential')
        require(len(data) == block_size, 'incorrect DFU block size')
        writes.extend(data)
        count += 1

    platform = enum.Enum('FWPlatformOutput', 'MD_9600 MD_UV380 MD_2017 MD_380 DM_1701')
    namespace = dict(constants, FWPlatformOutput=platform, os=os, sys=sys,
                     config={'GLOBAL': {'SourceSTM32Firmware': str(donor_path)}},
                     wait_for_idle=lambda: None, send_custom_command=lambda a, b: commands.append((a, b)),
                     page_erase=erases.append, set_address=addresses.append,
                     write_firmware_data=write, exit_dfu=exits.append)
    exec(compile(ast.Module(body=[function], type_ignores=[]), 'offline-official-loader', 'exec'), namespace)
    with contextlib.redirect_stdout(io.StringIO()):
        namespace[function.name](str(image_path), None, platform.MD_UV380)
    # The legacy procedure includes END as an erase/address command; verify
    # its exact sequence separately from the strictly bounded data windows.
    require(erases == addresses == pages and commands == [(0x91, 1), (0x91, 0x31)] and exits == [True],
            'unexpected legacy loader command sequence')
    require(count == (len(image) + block_size - 1) // block_size, 'incorrect number of upload blocks')
    # Padding is FF after transmission encoding, so only decipher image bytes.
    require(all(value == 0xff for value in writes[len(image):]), 'incorrect DFU padding')
    decoded = bytes(value ^ uv380_cipher[i % 1024] for i, value in enumerate(writes[:len(image)]))
    voice = bytes(value ^ donor_cipher[(i + CODEC) % 1024]
                  for i, value in enumerate(donor[0xC2C7C:0xC2C7C + CODEC_LEN]))
    stop = CODEC + CODEC_LEN
    require(decoded[:CODEC] == image[:CODEC] and decoded[CODEC:stop] == voice
            and decoded[stop:] == image[stop:] and voice[:4] == b'\x2d\xe9\xf0\x4f',
            'donor merge or selected platform did not round-trip')
    print(f'Official loader simulation: {count} × {block_size} B, application writes only; no USB')


@contextlib.contextmanager
def tool_scratch(output):
    # On Windows, Python's 0700 temporary directories can prevent child
    # tools in a different token from opening files. Inherit output ACLs.
    base = output.absolute().parent.resolve(strict=True)
    directory = base / ('.c4fm-package-' + secrets.token_hex(12))
    directory.mkdir(mode=0o777)
    try:
        yield directory
    finally:
        if directory.resolve(strict=True) != directory:
            raise RuntimeError(f'not cleaning redirected scratch directory: {directory}')
        for file in ('raw-app.bin', 'OpenMDUV380.bin', 'codec_cleaner.exe'):
            (directory / file).unlink(missing_ok=True)
        directory.rmdir()


def package(args):
    require(os.name == 'nt', 'the pinned codec cleaner in this script is the Windows build')
    require(not args.output.exists(), f'refusing to overwrite {args.output}')
    mode, stem, revision, variant_notice = VARIANTS[args.variant]
    args.elf = args.elf or FW / ('build-c4fm-' + mode) / (stem + '.elf')
    source = checked_file(args.source, SOURCE_SHA)
    release = checked_file(args.release, RELEASE_SHA)
    donor = checked_file(args.donor, DONOR_SHA)
    require(len(donor) == 1_096_192, 'unexpected donor size')
    project_root = 'OpenGD77_MDUV380_DM1701_20260130/'
    with zipfile.ZipFile(io.BytesIO(source)) as archive:
        cleaner_data = archive.read(project_root + 'MDUV380_firmware/tools/codec_cleaner.exe')
        require(sha256(cleaner_data).hexdigest() == CLEANER_SHA, 'unexpected codec cleaner bytes')
        loader = archive.read(project_root + 'MDUV380_firmware/tools/opengd77_stm32_firmware_loader.py')
        require(sha256(loader).hexdigest() == LOADER_SHA, 'unexpected loader bytes')
        notice = b'OpenGD77 R20260131 derivative. ' + variant_notice + b'\n'
        for name in NAMES:
            notice += b'\n--- ' + name.encode('ascii') + b' ---\n' + archive.read(project_root + name)
        require(len(notice) <= 65535, 'ZIP comment cannot fit notices')
    with zipfile.ZipFile(io.BytesIO(release)) as archive:
        infos = archive.infolist()
        require(len(infos) == 19 and infos[0].filename == 'OpenMDUV380.bin'
                and all(info.filename.endswith('.gla') and info.file_size == 4772 for info in infos[1:]),
                'unexpected release archive members')
        require(archive.testzip() is None, 'release CRC mismatch')
        stock = archive.read(infos[0])
        languages = [archive.read(info) for info in infos[1:]]
    bin_dir = args.arm_bin.resolve()
    nm = bin_dir / 'arm-none-eabi-nm.exe'
    objcopy = bin_dir / 'arm-none-eabi-objcopy.exe'
    symbols = target_symbols(args.elf, nm, args.variant)
    with tool_scratch(args.output) as directory:
        raw_path = directory / 'raw-app.bin'
        clean_path = directory / 'OpenMDUV380.bin'
        cleaner = directory / 'codec_cleaner.exe'
        cleaner.write_bytes(cleaner_data)
        subprocess.run([str(objcopy), '-O', 'binary', '--gap-fill', '0xff', str(args.elf), str(raw_path)], check=True)
        subprocess.run([str(cleaner), '-i', str(raw_path), '-o', str(clean_path)], check=True)
        raw, image = raw_path.read_bytes(), clean_path.read_bytes()
        stop = CODEC + CODEC_LEN
        require(stop <= len(image) == len(raw) <= END - APP, 'application length is out of bounds')
        require(image[:CODEC] == raw[:CODEC] and image[stop:] == raw[stop:]
                and image[CODEC:stop] == b'\xff' * CODEC_LEN, 'codec hole must be erased')
        sp, reset = struct.unpack_from('<II', image)
        require(symbols['g_pfnVectors'] == APP and sp == 0x2001FFFC
                and reset == symbols['Reset_Handler'] | 1 and APP <= reset < APP + len(image),
                'incorrect reset vector or stack pointer')
        require(revision + b'\0' in image, f'missing firmware revision {revision!r}')
        for name in ('trxSetTX', 'trxActivateDMRTx'):
            offset = (symbols[name] & ~1) - APP
            require(0 <= offset <= len(image) - 2, f'{name} outside application image')
            returns = image[offset:offset + 2] == b'\x70\x47'
            require(returns == (args.variant == 'audio-v4'), f'unexpected legacy TX entry: {name}')
        expected_slots = language_slots(stock)
        require(len(expected_slots) == 2 and language_slots(image) == expected_slots, 'embedded language changed')
        require(all(language[:12] == expected_slots[0][:12] for language in languages), 'language version mismatch')
        simulate_loader(loader, clean_path, image, args.donor, donor)
    bundle = io.BytesIO()
    with zipfile.ZipFile(bundle, 'w') as archive:
        archive.comment = notice
        for info, data in zip(infos, [image, *languages]):
            archive.writestr(copy.copy(info), data)
    with zipfile.ZipFile(bundle) as archive:
        require(archive.namelist() == [info.filename for info in infos] and archive.testzip() is None
                and [archive.read(info.filename) for info in infos] == [image, *languages]
                and archive.comment == notice, 'package did not round-trip')
    data = bundle.getvalue()
    with args.output.open('xb') as output:
        output.write(data)
    for label, content in (('ELF', args.elf.read_bytes()), ('BIN', image), ('ZIP', data)):
        print(f'{label}: {len(content)} B, SHA-256 {sha256(content).hexdigest()}')
    print(f'Wrote {args.output.resolve()}')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', required=True, type=Path, help='untouched R20260131 source ZIP')
    parser.add_argument('--release', required=True, type=Path, help='untouched non-Plus R20260131 firmware ZIP')
    parser.add_argument('--donor', required=True, type=Path, help='official V26.45 donor BIN for offline simulation')
    parser.add_argument('--arm-bin', required=True, type=Path, help='Arm GNU toolchain bin directory')
    parser.add_argument('--variant', choices=VARIANTS, default='audio-v4', help='matches the linked target')
    parser.add_argument('--elf', type=Path, help='override the selected variant ELF path')
    parser.add_argument('--output', required=True, type=Path, help='new CPS ZIP path')
    package(parser.parse_args())
