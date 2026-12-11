"""Execute linked ARM mode init / key-up after a YSF call; no RF or USB I/O."""
import argparse
from pathlib import Path

from test_codec import Target, donor_region
from test_multimode import C4FM, DMR, FM, internal_record
from test_tx_bench import PA_MASK, Radio, u32


class ModeTrace(Radio):
    def __init__(self, elf, donor):
        super().__init__(elf, donor, normal=True, power=5, passthrough={
            'trxActivateRx', 'ysfChannelRxRelease', 'AT1846sSetMode', 'HAL_GPIO_WritePin'})
        self.trace, self.hwpa, self.seen = [], 0, {}
        t = self.t
        for f in ('audioAmpDisable', 'ticksTimerStart', 'rxPowerSavingSetState', 'osDelay'):
            t.hook(f, lambda *_: 0)
        t.hook('rxPowerSavingIsRxOn', lambda *_: 1)
        t.hook('HAL_GPIO_WritePin', self.pin)
        self.dev = int.from_bytes(t.read(t.symbols['currentRadioDevice'], 4), 'little')
        t.cpu.mem_write(self.dev + 16, u32(2) * 2)  # both bands UHF
        t.cpu.mem_write(self.dev + 28, u32(0))
        assert t.call('codecIsAvailable')
        t.cpu.mem_write(t.symbols['uiDataGlobal'] + 36, bytes([not t.call('codecIsAvailable')]))
        self.lut((32, 64), (22, 44))

    def pin(self, port, bit, level, _):
        self.trace.append(('gpio', port, bit, level))
        if port == 0x40020800 and bit & PA_MASK:
            self.hwpa = self.hwpa | bit if level else self.hwpa & ~bit
        return 0

    def read_reg(self, page, reg, addr, _):
        self.t.cpu.mem_write(addr, bytes([self.seen.get((page, reg), self.regs.get(reg, 0))]))
        return 0

    def write_reg(self, page, reg, val, _):
        v = val & 255
        self.seen[page, reg] = v
        self.trace.append(('hrc', page, reg, v))
        if page == 4:
            self.regs[reg] = v
        return 0

    def write_rf(self, reg, high, low, _):
        self.trace.append(('at', reg, high, low))
        return super().write_rf(reg, high, low, 0)

    def write_bank(self, page, address, pointer, length):
        if length == 12:
            self.trace.append(('lc', page, address, self.t.read(pointer, length)))
            return 0
        return super().write_bank(page, address, pointer, length)

    def cycle(self):
        t = self.t
        t.call('trxSetModeAndBandwidth', C4FM, 0)
        assert self.start() is None and not self.pa
        for self.now in range(10, 701, 10):
            if self.now == 160:
                self.ptt(False)
            if self.now % 30 == 0:
                self.slot += 1
                self.in_slot = True
                t.call('ysfTxBenchSlotIsr')
                self.in_slot = False
            t.call('ysfTxBenchWatchdogIsr', self.now)
            if self.now % 20 == 0:
                self.publish_dma()
            t.call('ysfTxBenchPoll', self.now)
            if not t.call('ysfTxBenchBusy'):
                break
        assert not t.call('ysfTxBenchBusy') and not self.pa and not self.hwpa
        assert self.text(t.call('ysfTxBenchStatus')) == 'TX ended'
        assert [v for _, v in self.transitions] == [True, False]

    def key(self, mode):
        t = self.t
        self.set_global('currentChannelData', u32(t.put(1024, internal_record(mode) + bytes(8))))
        t.call('trxSetModeAndBandwidth', mode, 0)
        assert t.call('trxGetMode') == mode
        if mode == DMR:
            assert self.regs[0x40] == 0xc3 and self.regs[0x41] == 0x50
            self.set_global('trxTalkGroupOrPcId', u32(91))
            self.set_global('trxDMRID', u32(12345))
            t.call('trxSetDMRColourCode', 7)
        self.trace.clear()
        t.call('trxSetTX')
        if mode == DMR:
            assert not self.hwpa
            t.call('trxActivateDMRTx')
            t.call('hrc6000SendPcOrTgLCHeader')
            assert self.regs[0x1f] == 0x70 and ('lc', 2, 0, bytes.fromhex('00000000005b003039000000')) in self.trace
        assert self.hwpa == PA_MASK and self.drive[-1] > 0
        assert self.at1846s[0x30] == (0x60c6 if mode == DMR else 0x6046)
        assert (self.regs[0x45], self.regs[0x46], self.regs[0x10]) == (
            (32, 64, 0x6e) if mode == DMR else (22, 44, 0x80))
        result = (self.trace[:], self.drive[-1], self.at1846s[0x29], self.at1846s[0x2a])
        t.call('trxActivateRx', 0)
        assert not self.hwpa
        return result


def check_dma(elf):
    for enabled in ((0, 0), (1, 0), (0, 1), (1, 1)):
        t = Target(elf)
        spi, ext, rx, tx = 0x40003c00, 0x40004000, 0x40026010, 0x40026088
        for base, length in ((spi & ~4095, 8192), (rx & ~4095, 4096)):
            t.cpu.mem_map(base, length)
        handle = t.symbols['hi2s3']
        t.cpu.mem_write(handle, u32(spi))
        hdmas = [t.put(1024 + 128 * i, u32(stream) + bytes(96)) for i, stream in enumerate((rx, tx))]
        t.cpu.mem_write(handle + 56, u32(hdmas[1]) + u32(hdmas[0]))  # MD-UV380 ELF DWARF
        edges = iter((1, 0, 1))
        for f in ('HAL_GetTick', 'vPortEnterCritical', 'vPortExitCritical'):
            t.hook(f, lambda *_: 0)
        t.hook('HAL_GPIO_ReadPin', lambda *_: next(edges))

        def dma(*_):
            for h, stream, en in zip(hdmas, (rx, tx), enabled):
                t.cpu.mem_write(stream, u32(en))
                t.cpu.mem_write(h + 53, bytes([2 if en else 1]))
            return 0  # vendor I2S HAL returns OK even after partial DMA start

        def abort(h, *_):
            t.cpu.mem_write(int.from_bytes(t.read(h, 4), 'little'), bytes(4))
            t.cpu.mem_write(h + 53, b'\x01')
            return 0

        t.hook('HAL_I2SEx_TransmitReceive_DMA', dma)
        t.hook('HAL_DMA_Abort', abort)
        assert t.call('I2SC4fmMicStart') == int(all(enabled))
        assert t.read(t.symbols['isReceiving'], 1) == bytes([all(enabled)])
        assert t.call('I2SC4fmMicStop')
        assert t.read(rx, 4) == t.read(tx, 4) == bytes(4)
        assert t.read(spi + 4, 4) == t.read(ext + 4, 4) == bytes(4)
    print('ARM mic: both circular DMA streams required, partial HAL success unwinds')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('elf', type=Path)
    parser.add_argument('donor', type=Path)
    args = parser.parse_args()
    check_dma(args.elf)
    donor = donor_region(args.donor)
    for mode, name in ((DMR, 'DMR'), (FM, 'FM')):
        cold = ModeTrace(args.elf, donor).key(mode)
        radio = ModeTrace(args.elf, donor)
        radio.cycle()
        hot = radio.key(mode)
        assert cold == hot, (name, cold, hot)
        print(f'ARM {name}: {len(cold[0])} real TX register/GPIO commands, PLL and DAC match cold vs post-DN; no reboot')
