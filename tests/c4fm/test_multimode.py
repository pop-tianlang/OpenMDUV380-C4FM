#!/usr/bin/env python3
"""Exercise the linked MD-UV380 codeplug and CPS dispatcher without a radio."""
import argparse
from pathlib import Path
import struct

from elftools.elf.elffile import ELFFile

from test_codec import Target
from test_rx import FW

CHANNEL_BYTES = 56
INTERNAL_BYTES = 64
EEPROM_CHANNEL = 0x3790
FLASH_CHANNEL = 0x20000 + 0x7B1C0  # MD-UV380 external Flash partition offset + logical channel offset
VFO_A = 0x7590
RX_ONLY = 4
FM, DMR, C4FM = 1, 2, 3


class Storage:
    """EEPROM and external flash are intercepted, not passed to the host."""
    def __init__(self, target):
        self.target = target
        self.data = bytearray(b'\xff' * 0x100000)
        self.erase_addrs = []
        self.replies = []
        self.fail_read = None
        self.corrupt_at = None
        # On this board EEPROM_Read/Write themselves are Flash wrappers.
        for name, operation in (
            ('SPI_Flash_read', self.load), ('SPI_Flash_writePage', self.page),
            ('SPI_Flash_eraseSector', self.erase), ('CDC_Transmit_FS', self.reply),
            ('vPortEnterCritical', lambda *_: 0), ('vPortExitCritical', lambda *_: 0),
        ):
            target.hook(name, operation)

    def load(self, address, pointer, length, _):
        assert 0 <= address <= address + length <= len(self.data)
        if self.fail_read == (address, length):
            return 0
        self.target.cpu.mem_write(pointer, bytes(self.data[address:address + length]))
        return 1

    def save(self, address, pointer, length, _):
        assert 0 <= address <= address + length <= len(self.data)
        self.data[address:address + length] = self.target.read(pointer, length)
        if self.corrupt_at is not None and address <= self.corrupt_at < address + length:
            self.data[self.corrupt_at] ^= 1  # transport reported success, bytes did not stick
        return 1

    def page(self, address, pointer, *_):
        assert address % 256 == 0
        return self.save(address, pointer, 256, 0)

    def erase(self, address, *_):
        assert address % 4096 == 0 and 0 <= address <= len(self.data) - 4096
        self.erase_addrs.append(address)
        self.data[address:address + 4096] = b'\xff' * 4096
        return 1

    def reply(self, pointer, length, *_):
        self.replies.append(self.target.read(pointer, length))
        return 0

    def read_cps(self, area, address, length):
        t = self.target
        t.cpu.mem_write(t.symbols['com_requestbuffer'], struct.pack('>cBIH', b'R', area, address, length))
        t.cpu.mem_write(t.symbols['settingsUsbMode'], bytes(4))
        t.cpu.mem_write(t.symbols['com_request'], b'\x01')
        before = len(self.replies)
        t.call('tick_com_request')
        assert t.read(t.symbols['com_request'], 1) == b'\x00'
        assert len(self.replies) == before + 1, 'no CPS reply'
        reply = self.replies[-1]
        assert reply[:1] == b'R' and len(reply) == 3 + int.from_bytes(reply[1:3], 'big'), reply.hex()
        return reply[3:]


def internal_record(mode, dg=0, flags=0):
    result = bytearray(CHANNEL_BYTES)
    result[:8] = b'TEST-VFO'
    struct.pack_into('<II', result, 16, 43853500, 43853500)
    result[24], result[25], result[27] = mode, 3, 4
    struct.pack_into('<HH', result, 32, 0xffff, 0xffff)
    result[37], result[42] = 0x2a, 0x80 + dg if mode == C4FM else 0x39
    result[43], result[44], result[49], result[51], result[55] = 3, 8, 0x40, flags, 10
    struct.pack_into('<H', result, 46, 23)
    return bytes(result)


def expected_wire(record):
    raw = bytearray(record)
    struct.pack_into('<II', raw, 16, 0x43853500, 0x43853500)
    if raw[24] == C4FM:
        raw[24], raw[37], raw[51] = 0, 0xc5 if raw[51] & RX_ONLY else 0xc4, raw[51] | RX_ONLY
    else:
        raw[24] = int(raw[24] == DMR)
    return bytes(raw)


def read_channel(t, index):
    address = t.put(256, b'\xa5' * (INTERNAL_BYTES + 4))
    t.call('codeplugChannelGetDataForIndex', index, address)
    assert t.read(address + INTERNAL_BYTES, 4) == b'\xa5' * 4
    return t.read(address, CHANNEL_BYTES)


def check_storage(new, old):
    # Exercise both EEPROM and a Flash channel whose record spans two sectors.
    offset = next(i * CHANNEL_BYTES for i in range(128)
                  if (FLASH_CHANNEL + i * CHANNEL_BYTES) % 4096 > 4096 - CHANNEL_BYTES)
    channels = ((1, EEPROM_CHANNEL), (129 + offset // CHANNEL_BYTES, FLASH_CHANNEL + offset))
    legacy_paths = {FM: 'FM', DMR: 'DMR', C4FM: 'C4FM'}
    for index, address in channels:
        for mode, dg, flags in ((FM, 0, 0x02), (DMR, 0, 0x80), (C4FM, 0, 0x02), (C4FM, 99, RX_ONLY | 0x80)):
            record = internal_record(mode, dg, flags)
            new.data[address - 1] = 0x55
            new.data[address + CHANNEL_BYTES] = 0xa7
            pointer = new.target.put(0, record + b'\xa5' * 8)
            assert new.target.call('codeplugChannelSaveDataForIndex', index, pointer) == 1
            assert new.target.read(pointer, INTERNAL_BYTES) == record + b'\xa5' * 8
            stored = bytes(new.data[address:address + CHANNEL_BYTES])
            assert stored == expected_wire(record), (index, legacy_paths[mode], stored.hex(), expected_wire(record).hex())
            assert (new.data[address - 1], new.data[address + CHANNEL_BYTES]) == (0x55, 0xa7)
            recovered = read_channel(new.target, index)
            logical = bytearray(record)
            if mode == C4FM:
                logical[37] = stored[37]
            assert recovered == logical, (index, mode, recovered.hex(), logical.hex())
            if mode == C4FM:
                buf = new.target.put(0, recovered)
                assert new.target.call('codeplugC4fmDgId', buf) & 255 == dg
            old.data[address:address + CHANNEL_BYTES] = stored
            legacy = read_channel(old.target, index)
            assert legacy[24] == (FM if mode == C4FM else mode)
            assert legacy[51] == (flags | RX_ONLY if mode == C4FM else flags)
    expected_sectors = {pos // 4096 * 4096 for _, address in channels
                        for pos in (address, address + CHANNEL_BYTES - 1)}
    assert set(new.erase_addrs) == expected_sectors

    t = new.target
    candidate = t.put(0, internal_record(C4FM, 42) + bytes(8))
    erase_count = len(new.erase_addrs)
    for index in (0, 1025):
        assert t.call('codeplugChannelSaveDataForIndex', index, candidate) == 0
    for index, address in channels:
        saved = bytes(new.data)
        # Inject a full-sector read error; for a split record this is
        # the preflight read of the second sector, before either erase.
        new.fail_read = ((address + CHANNEL_BYTES - 1) // 4096 * 4096, 4096)
        assert t.call('codeplugChannelSaveDataForIndex', index, candidate) == 0
        assert len(new.erase_addrs) == erase_count and new.data == saved
        new.fail_read = None
    for index, address in channels:
        # As if the SPI write returned success but one byte did not stick.
        new.corrupt_at = address + CHANNEL_BYTES - 1
        assert t.call('codeplugChannelSaveDataForIndex', index, candidate) == 0
        new.corrupt_at = None
        assert t.call('codeplugChannelSaveDataForIndex', index, candidate) == 1
        assert new.data[address:address + CHANNEL_BYTES] == expected_wire(internal_record(C4FM, 42))
    print('Codeplug faults: out-of-range index and sector-read failure cause no erase; bad readback is rejected and retry works')

    invalid = bytearray(expected_wire(internal_record(C4FM, 99)))
    invalid[42] = 0xe4  # tag + reserved DG-ID 100
    new.data[EEPROM_CHANNEL:EEPROM_CHANNEL + CHANNEL_BYTES] = invalid
    recovered = read_channel(new.target, 1)
    assert recovered[24] == FM and recovered[51] & RX_ONLY
    print('EEPROM + two-sector Flash: legacy fields unchanged; C4FM RX-only fallback, DG-ID 0/99 and malformed tag verified')

    # Save/load both VFOs, then check the actual CPS dispatcher serializes
    # the in-memory VFO records without changing the old protocol format.
    t = new.target
    records = (internal_record(C4FM, 71), internal_record(DMR, flags=0x80))
    for number, record in enumerate(records):
        address = VFO_A + number * CHANNEL_BYTES
        t.call('codeplugSetVFO_ChannelData', t.put(0, record + bytes(8)), number)
        assert new.data[address:address + CHANNEL_BYTES] == expected_wire(record)
        destination = t.symbols['settingsVFOChannel'] + number * INTERNAL_BYTES
        t.call('codeplugGetVFO_ChannelData', destination, number)
        assert t.read(destination + 24, 1) == bytes((record[24],))
    data = new.read_cps(1, VFO_A, 144)
    assert len(data) == 144 and data[:112] == b''.join(map(expected_wire, records)), data[:112].hex()
    info = new.read_cps(9, 0, 0)
    assert len(info) == 46 and struct.unpack_from('<II', info) == (3, 6)
    if 'ysfRadioRelease' in t.symbols:
        assert info[8:24].split(b'\0')[0] == b'dn8-rx1', info[8:24]
    else:
        assert info[8:24].startswith((b'c4fm-r1', b'c4fm-t1', b'c4fm-t2', b'c4fm-t7'))
    print('VFO A/B persistence + CPS replies: legacy VFO format and 46-byte MD-UV380 radio info')


def check_menu(storage, elf_path):
    # Enter an already opened Mode row; mock screen and application side
    # effects, not keys, the editor, codeplug or its readback check.
    target = storage.target
    sym = target.symbols
    with elf_path.open('rb') as stream:
        units = ELFFile(stream).get_dwarf_info().iter_CUs()
        unit = next(cu for cu in units if cu.get_top_DIE().attributes['DW_AT_name'].value
                    .replace(b'\\', b'/').endswith(b'/menuChannelDetails.c'))
        renderer = next(d.attributes['DW_AT_low_pc'].value for d in unit.iter_DIEs()
                        if 'DW_AT_low_pc' in d.attributes and 'DW_AT_name' in d.attributes
                        and d.attributes['DW_AT_name'].value == b'updateScreen')
    outcomes = []
    def notify(_kind, _id, _time, message):
        outcomes.append(target.read(message, 32).split(b'\0', 1)[0])
        return 0

    def leave(*_):
        outcomes.append('exit')
        return 0

    target.hook(renderer, lambda *_: 0)
    for name in ('displayThemeApply', 'displayThemeResetToDefault', 'settingsIsOptionBitSet',
                 'trxSetPowerFromLevel', 'settingsSaveIfNeeded', 'aprsBeaconingInvalidateFixedPosition',
                 'aprsBeaconingResetTimers'):
        target.hook(name, lambda *_: 0)
    target.hook('uiNotificationShow', notify)
    target.hook('menuSystemPopAllAndDisplayRootMenu', leave)

    original = internal_record(FM)
    original = original[:8] + b'\xff' * 8 + original[16:]
    legacy_wire = expected_wire(original)
    storage.data[EEPROM_CHANNEL:EEPROM_CHANNEL + CHANNEL_BYTES] = legacy_wire
    current = target.put(1024, original + b'\xa5' * 8)
    target.cpu.mem_write(sym['currentChannelData'], struct.pack('<I', current))
    target.cpu.mem_write(sym['tmpChannel'], original + bytes(8))
    target.cpu.mem_write(sym['channelName'], b'TEST-VFO\0')
    # MD-UV380 DWARF: selected channel at +20 and current row at +0.
    target.cpu.mem_write(sym['uiDataGlobal'] + 20, struct.pack('<i', 1))
    target.cpu.mem_write(sym['menuDataGlobal'], struct.pack('<i', 3))  # CH_DETAILS_MODE

    def key(code, buttons=0):
        # uiEvent_t, with KEY_MOD_UP, KEY_EVENT and hasEvent set.
        event = struct.pack('<IBB2xIHBBI', buttons, 2, code, 0, 0, 1, 1, 3000)
        return target.call('menuChannelDetails', target.put(1088, event), 0)

    for arrow, mode in ((4, DMR), (4, C4FM), (4, FM), (3, C4FM), (3, DMR), (4, C4FM)):
        assert not key(arrow) & 1
        assert target.read(sym['tmpChannel'] + 24, 1) == bytes((mode,))
        assert target.read(sym['menuDataGlobal'], 4) == struct.pack('<i', 3)
        assert target.read(current, CHANNEL_BYTES) == original
    candidate = target.read(sym['tmpChannel'], CHANNEL_BYTES)
    erase_count = len(storage.erase_addrs)
    storage.fail_read = (EEPROM_CHANNEL & ~4095, 4096)
    assert key(13, 0x20) & 1  # SK2 + Green fails before erase
    assert outcomes == [b'Channel save\nfailed']
    assert target.read(sym['tmpChannel'], CHANNEL_BYTES) == candidate
    assert target.read(current, INTERNAL_BYTES) == original + b'\xa5' * 8
    assert len(storage.erase_addrs) == erase_count and storage.data[EEPROM_CHANNEL:EEPROM_CHANNEL + CHANNEL_BYTES] == legacy_wire
    storage.fail_read = None
    assert key(13, 0x20) == 0
    assert outcomes == [b'Channel save\nfailed', 'exit']
    assert target.read(current + 24, 1) == bytes((C4FM,))
    assert target.read(current + CHANNEL_BYTES, 8) == b'\xa5' * 8
    c4_wire = bytes(storage.data[EEPROM_CHANNEL:EEPROM_CHANNEL + CHANNEL_BYTES])
    assert c4_wire[24] == 0 and c4_wire[37] == 0xc4 and c4_wire[42] == 0x80 and c4_wire[51] & RX_ONLY
    assert read_channel(target, 1)[24] == C4FM

    # Opening the same record and pressing Green without SK2 applies locally.
    key(4)
    assert key(13) == 0 and outcomes[-1] == 'exit'
    assert target.read(current + 24, 1) == bytes((FM,))
    assert storage.data[EEPROM_CHANNEL:EEPROM_CHANNEL + CHANNEL_BYTES] == c4_wire
    print('Channel Details: same left/right Mode row, SK2+Green fail/stay/retry, Green alone is temporary')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--elf', type=Path, default=FW / 'build-c4fm-c4fm-channel-rx/OpenMDUV380-C4FM-CHANNEL-RX.elf')
    parser.add_argument('--baseline', type=Path, default=FW / 'build-c4fm-baseline/OpenMDUV380-baseline.elf')
    args = parser.parse_args()
    new, old = Storage(Target(args.elf)), Storage(Target(args.baseline))
    check_storage(new, old)
    check_menu(new, args.elf)


if __name__ == '__main__':
    main()
