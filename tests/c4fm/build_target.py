#!/usr/bin/env python3
"""Compile/link the upstream MD-UV380 project without packaging or flashing.

Inputs are the release's CubeIDE metadata and GNU Arm Embedded GCC 13.3.Rel1.
Never run the codec cleaner or a programmer. ELF/map files are build evidence.
"""
import argparse
from concurrent.futures import ThreadPoolExecutor
import os
from pathlib import Path
import shutil
import subprocess
import xml.etree.ElementTree as ET

FW = Path(__file__).resolve().parents[2] / 'MDUV380_firmware'
CPU = ['-mcpu=cortex-m4', '-mthumb', '-mfpu=fpv4-sp-d16', '-mfloat-abi=hard']


def build(args):
    exe = shutil.which(args.gcc)
    if not exe:
        raise SystemExit('Specify --gcc with the path to arm-none-eabi-gcc')
    exe = str(Path(exe).resolve())
    config = ET.parse(FW / '.cproject').find(".//configuration[@name='MDUV380_FW']")
    chain = config.find('./folderInfo/toolChain')
    c_tool = chain.find("tool[@name='MCU GCC Compiler']")
    asm_tool = chain.find("tool[@name='MCU GCC Assembler']")
    def flags(tool, key):
        return [node.get('value') for option in tool.findall('option')
                if f'.{key}' in option.get('superClass', '')
                for node in option.findall('listOptionValue')]
    defines = flags(c_tool, 'definedsymbols')
    link_script = FW / 'STM32F405VGTX_FLASH.ld'
    include = ['-I' + str((FW / p.removeprefix('../')).resolve()) for p in flags(c_tool, 'includepaths')]
    if args.channel_tx or args.channel_tx_fix3:
        raise SystemExit('Historical v7 artifacts are read-only; use --dn8rc1 for the current channel sources')
    normal = args.dn8rc1
    mode = ('baseline' if args.baseline else 'dn8rc1' if normal
            else 'c4fm-channel-tx-bench' if args.bench_tx else 'c4fm-channel-rx' if args.multimode
            else 'rx-audio-lab-v4' if args.audio else 'rx-lab')
    output = FW / ('build-c4fm-' + mode)
    output.mkdir(exist_ok=True)
    env = dict(os.environ, TEMP=str(output), TMP=str(output), TMPDIR=str(output))
    common = CPU + ['-ffunction-sections', '-fdata-sections']
    optional = [] if args.baseline else ['-DENABLE_C4FM_RX_DIAGNOSTICS']
    if args.audio or args.multimode or args.bench_tx or normal:
        optional.append('-DENABLE_C4FM_RX_AUDIO')
    if args.multimode or args.bench_tx or normal:
        optional.append('-DENABLE_C4FM_CHANNELS')
    if args.bench_tx or normal:
        optional.append('-DENABLE_C4FM_TX_BENCH')
    if normal:
        optional.append('-DENABLE_C4FM_TX_NORMAL')
    cflags = common + ['-std=gnu11', '-g3', '-Wall', '--specs=nano.specs', '-fstack-usage']
    cflags += ['-D' + d for d in defines] + optional + include + flags(c_tool, 'otherflags')
    aflags = common + ['-x', 'assembler-with-cpp', '-g3'] + ['-D' + d for d in flags(asm_tool, 'definedsymbols')] + optional + include
    files = []
    for entry in config.findall('sourceEntries/entry'):
        root = FW / entry.get('name')
        exclude = set(entry.get('excluding', '').split('|'))
        files.extend(p for p in root.rglob('*') if p.is_file() and p.suffix.lower() in ('.s', '.c')
                     and p.relative_to(root).as_posix() not in exclude)
    files.sort()
    if len(files) < 100:
        raise SystemExit('CubeIDE source discovery returned an incomplete project')
    # The released source deliberately lacks codec_bin_section_1.bin. Model
    # the loader's flash reservation with erased bytes; no executable codec.
    # Keep this evidence-only placeholder outside the source tree inputs.
    placeholder = output / 'no-codec-link-only.S'
    placeholder.write_text('.section .codec_bin_section_1,"a",%progbits\n'
                           '.space 0x48bb0, 0xff\n', encoding='ascii')
    if sum(p.name == 'codec_bin.S' for p in files) != 1:
        raise SystemExit('unexpected codec placeholder location in source manifest')
    files = [placeholder if p.name == 'codec_bin.S' else p for p in files]

    revision = ('base077' if args.baseline else 'dn8-rx1' if normal
                else 'c4fm-t2' if args.bench_tx
                else 'c4fm-r1' if args.multimode else 'c4fm-a4' if args.audio else 'c4fm-lb')
    def compile_file(entry):
        i, src = entry
        obj = f'{i:03d}-{src.stem}.o'
        log = output / (obj + '.log')
        if src.suffix.lower() == '.s':
            opts = aflags
        else:
            opts = cflags + ['-O0' if src.name == 'codec_interface.c' else '-Os',
                             '-DGITVERSION=' + revision]
        with log.open('w', encoding='utf-8') as f:
            p = subprocess.run([exe, *opts, '-c', str(src), '-o', obj], cwd=output, env=env,
                               stdout=f, stderr=subprocess.STDOUT)
        return obj, log, p.returncode

    print(f'Building {mode}: {len(files)} translation units', flush=True)
    with ThreadPoolExecutor(max_workers=args.jobs) as pool:
        results = list(pool.map(compile_file, enumerate(files)))
    bad = [log for _, log, status in results if status != 0]
    if bad:
        for log in bad[:12]:
            print(log.read_text(encoding='utf-8', errors='replace'))
        raise SystemExit(f'{len(bad)} translation units failed; logs in {output}')

    names = {'baseline': 'OpenMDUV380-baseline', 'rx-lab': 'OpenMDUV380-C4FM-RX-LAB',
             'rx-audio-lab-v4': 'OpenMDUV380-C4FM-RX-AUDIO-LAB-v4',
             'c4fm-channel-rx': 'OpenMDUV380-C4FM-CHANNEL-RX',
             'c4fm-channel-tx-bench': 'OpenMDUV380-C4FM-CHANNEL-TX-BENCH',
             'dn8rc1': 'OpenMDUV380-C4FM-DN-v8-RC1'}
    elf = names[mode] + '.elf'
    rsp = output / 'link.rsp'
    resp = [*CPU, '-o', elf, '-T', '"' + link_script.as_posix() + '"',
            '--specs=nano.specs', '--specs=nosys.specs', '-static',
            f'-Wl,--gc-sections,-Map,{elf}.map,--print-memory-usage',
            *('"' + obj + '"' for obj, _, _ in results), '-Wl,--start-group', '-lc', '-lm', '-Wl,--end-group']
    rsp.write_text('\n'.join(resp) + '\n', encoding='utf-8')
    link = subprocess.run([exe, '@' + rsp.name], cwd=output, env=env)
    link.check_returncode()
    print(output / elf, flush=True)
    print('Build evidence only. No .bin, donor merge or upload performed.', flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--gcc', default='arm-none-eabi-gcc')
    target = parser.add_mutually_exclusive_group()
    target.add_argument('--baseline', action='store_true', help='link the project with the experimental hooks disabled')
    target.add_argument('--audio', action='store_true', help='link the DN speaker test target')
    target.add_argument('--multimode', action='store_true', help='FM/DMR and channel C4FM receive; C4FM RF TX locked')
    target.add_argument('--bench-tx', action='store_true', help='conducted-only MD-UV380 DN transmit experiment')
    target.add_argument('--channel-tx', action='store_true', help='archived v7 target (disabled)')
    target.add_argument('--channel-tx-fix3', action='store_true', help='archived FIX3 target (disabled)')
    target.add_argument('--dn8rc1', action='store_true', help='standard MD-UV380 DN candidate, not RF qualified')
    parser.add_argument('--jobs', type=int, default=min(os.cpu_count() or 1, 6))
    opts = parser.parse_args()
    if not 1 <= opts.jobs <= 16:
        parser.error('--jobs must be 1..16')
    build(opts)
