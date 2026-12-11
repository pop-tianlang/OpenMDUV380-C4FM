#!/usr/bin/env python3
"""Offline MD-UV380 post-PTT receive regression. No files, radio, or USB written by replay.

Run with --elf FILE --donor FILE --f5zoo FILE. --trace prints ordered hardware
writes; --fault clean is the nominal/no injected-read trial. Faults
only change the indicated *TX snapshot read*, never a write or decoder/counter.
The capture is a conditional test signal, not a simulated RF measurement. Passing
requires matching RX hardware commands AND a real linked decoder/callsign result.
"""
import argparse
from collections import defaultdict
import hashlib
from pathlib import Path
import re
import struct

from test_capture import F5ZOO, signed16le, decimate_48k_to_8k
from test_codec import Target, CODEC, donor_region
from test_multimode import C4FM, internal_record
from test_tx_bench import Radio, u32, PA_BSRR, PA_MASK, FREQ
from unicorn import UC_HOOK_MEM_WRITE

H = (0x10, 0x26, 0x34, 0x36, 0x40, 0x41, 0x60, 0x81, 0xe0, 0x47, 0x48, 0x04)
A = (0x05, 0x29, 0x2a, 0x30, 0x40, 0x58, 0x44)
FAULTS = ('clean', 'hrc-input', 'rx-trim', 'at-rx', 'pll')
GPIOA, GPIOC = 0x40020000, 0x40020800

def clip(path, start, halves):
    raw = F5ZOO.load(path)
    # Decimate a short slice only (plus 72 leading/trailing 48-kHz points for
    # the original symmetric 129-tap filter). Exact full-file FIR output.
    i = start * 48000
    n = halves * 256
    assert 72 <= i and i + 6*n + 72 < len(raw)//2
    samples = decimate_48k_to_8k(signed16le(raw[(i-72)*2:(i+6*n+72)*2]))[12:12+n]
    return [struct.pack('>256h', *samples[j:j+256]) for j in range(0, n, 256)]

class Board(Radio):
    # Inherit just physical PTT, synthetic mic DMA producer and PA edge monitor,
    # not Radio.__init__'s mocks of ownership, AT mode, and trxActivateRx.
    def __init__(self, elf, donor, fault, split, command_readback=0):
        t = self.t = Target(elf)
        self.fault, self.tx_frequency = fault, 14550000 if split else FREQ
        # HR_C6000 translated pp.41–42: START and STOP are commands at 0x22,
        # not an enable bit that can be cancelled by writing an earlier readback.
        # This command-only invariant does not gate the received IQ/audio fixture.
        self.command_readback, self.encoder_on = command_readback, False
        self.events, self.command_reads = [], 0
        self.snapshot = False
        self.fired, self.trace, self.lines = [], [], []
        self.hrc = defaultdict(int, {(4,0x40):0x43, (4,6):0x20})
        self.at, self.atpage, self.atptr = defaultdict(int), 0, 0
        self.ram = bytearray(2048)
        self.phase, self.pending, self.ready, self.ramreads = 'cold', 0, 0, 0
        self.pins = defaultdict(int)
        self.now = self.slot = self.pa = self.mic_completed = self.release_at = self.capture_cut = 0
        self.mic_clock, self.in_slot, self.transitions, self.drive = True, False, [], []
        self.reads_in_phase, self.next_payload = 0, b''
        for base, size in ((0x40013000,4096),(GPIOA,8192),(0xe000e000,4096),(0x1fff0000,65536)):
            t.cpu.mem_map(base, size)
        t.cpu.hook_add(UC_HOOK_MEM_WRITE, self.pa_write, begin=PA_BSRR, end=PA_BSRR)
        t.cpu.mem_write(CODEC, donor)
        rec = bytearray(internal_record(C4FM, 0)); struct.pack_into('<II', rec,16,FREQ,self.tx_frequency)
        self.set_global('currentChannelData', u32(t.put(1024,bytes(rec)+bytes(8))))
        self.dev = int.from_bytes(t.read(t.symbols['currentRadioDevice'],4),'little')
        t.cpu.mem_write(self.dev+4, struct.pack('<II',FREQ,self.tx_frequency))
        t.cpu.mem_write(self.dev+16, u32(2)+u32(0 if split else 2))
        t.cpu.mem_write(self.dev+28, u32(0)); t.cpu.mem_write(self.dev+34, b'\x03')
        self.set_global('trxDMRID',u32(36)); self.lut((32,64),(22,44))
        self.set_global('settingsUsbMode',u32(0)); self.ptt(False)
        # Make boot gate match this nonblank donor without modifying persistent data.
        assert t.call('codecIsAvailable'); t.cpu.mem_write(t.symbols['uiDataGlobal']+36,b'\0')
        hooks = {'HAL_I2C_Master_Transmit':self.i2c_tx,'HAL_I2C_Master_Receive':self.i2c_rx,
                 'SPI0Read':self.spi_read,'SPI0Write':self.spi_write, 'dacOut':self.dac,
                 'HAL_GPIO_WritePin':self.pin,'ticksGetMillis':lambda *_:self.now,'HAL_GetTick':lambda *_:self.now,
                 'calibrationGetPowerForFrequency':self.cal_power,'calibrationGetMod2Offset':lambda band,*_:-7 if band==2 else 4,
                 'rxPowerSavingIsRxOn':lambda *_:1,'I2SC4fmMicStart':self.start_mic,'I2SC4fmMicStop':self.stop_mic,
                 'codeplugGetRadioName':self.read_name,'displayPrintAt':self.draw,'displayPrintCentered':self.draw_center,
                 'displayClearBuf':self.clear,'displayRender':lambda *_:0}
        for name in ('vPortEnterCritical','vPortExitCritical','osDelay','ticksTimerStart','rxPowerSavingSetState',
                     'displayEnableBacklight','keyboardReset','voicePromptsTerminateNoTail','soundStopMelody',
                     'soundTerminateSound','soundInit','audioAmpDisable','audioAmpEnable','LedWrite'):
            hooks[name]=lambda *_:0
        for name,fn in hooks.items():
            if name in t.symbols: t.hook(name,fn)
        # No mocks of the HRC/AT setup/restore, register caching, RX demod, frame
        # decoder, call tracking, menus, mic encoder, or slot and watchdog handlers.
        t.call('trxSetModeAndBandwidth',C4FM,0)
        assert t.call('trxGetMode') == C4FM
        t.call('trxActivateRx',0)
        self.func = {}
        for name in ('menuFirmwareInfoScreen','menuC4fmRx','menuTxScreen','uiChannelMode'):
            table=t.symbols['menuFunctions']; target=t.symbols[name]|1
            self.func[name]=next(i for i in range(48) if int.from_bytes(t.read(table+16*i,4),'little')==target)

    def pa_write(self, *args):
        n = len(self.transitions)
        super().pa_write(*args)
        if n != len(self.transitions):
            on = int(self.transitions[-1][1]); self.events.append(('PA', on))
            self.trace.append((self.phase, 'PA', on, self.now))

    def pin(self,p,b,v,_):
        self.pins[p]=self.pins[p]|b if v else self.pins[p]&~b
        self.t.cpu.mem_write(p+0x14,u32(self.pins[p])); self.trace.append((self.phase,'GPIO',hex(p),hex(b),v)); return 0
    def dac(self,ch,v,*_):
        self.drive.append(v); self.trace.append((self.phase,'DAC',ch,v)); return 0
    def cal_power(self,f,p,*_):
        self.t.cpu.mem_write(p,struct.pack('<4I',200,300,500,700)); return 0
    def i2c_tx(self,h,device,p,n):
        assert device==0x5c and n in (1,3)
        buf=self.t.read(p,n); r=self.atptr=buf[0]
        if n==3:
            val=int.from_bytes(buf[1:],'big'); self.at[self.atpage,r]=val
            if self.atpage==0 and r in A: self.trace.append((self.phase,'AT',hex(r),hex(val)))
            if r==0x7f: self.atpage=val
        return 0
    def i2c_rx(self,h,device,p,n):
        assert device==0x5c and n==2
        r=self.atptr; v=self.at[self.atpage,r]
        if self.snapshot and self.atpage==0 and ((self.fault=='at-rx' and r==0x30) or (self.fault=='pll' and r==0x29)):
            orig=v; v=0x6006 if r==0x30 else (v ^ 0x08); self.fired.append(('AT',hex(r),hex(orig),hex(v)))
        self.t.cpu.mem_write(p,struct.pack('>H',v)); return 0
    def spi_read(self,p,q,n,_):
        b=self.t.read(p,n); pg=b[0]&7
        if b[0]&0x40:
            assert pg==2 and n in (5,67)
            r=b[1]|(b[2]<<8); assert 0x30<=r and r+n-3<=0x430
            out=bytes(3)+self.ram[r:r+n-3]; self.ramreads += (n==67)
        else:
            assert n==3
            r=b[1]; v= self.ready if (pg,r)==(4,0x82) else (int(self.pending>=64) if (pg,r)==(4,0x88) else self.hrc[pg,r])
            if (pg,r)==(4,0x22):
                self.command_reads += 1
                # The command decoder is *not* readable as a plain state bit.
                # 00/06 exercise static low bits; 86 stress-tests stale START.
                v=self.command_readback
            if self.snapshot and pg==4 and ((self.fault=='hrc-input' and r==0xe0) or (self.fault=='rx-trim' and r in (4,0x47,0x48))):
                orig=v; v=0xc9 if r==0xe0 else (0 if r==0x48 else 0x38); self.fired.append(('HRC',hex(r),hex(orig),hex(v)))
            out=bytes((0,0,v))
        self.t.cpu.mem_write(q,bytes(out)); return 0
    def spi_write(self,p,n,*_):
        b=self.t.read(p,n); pg,r=b[0],b[1]
        if pg==4 and n==3:
            v=b[2]; self.hrc[pg,r]=v
            if r==0x83: self.ready &= ~v
            if r in (0x22,0x40,0x41): self.events.append((r,v))
            if r==0x22:
                assert v & 0xc0 != 0xc0, ('contradictory encode commands',hex(v))
                if v & 0x80: self.encoder_on=True
                if v & 0x40: self.encoder_on=False
            if r in H or r==0x22: self.trace.append((self.phase,'HRC',hex(r),hex(v)))
        elif pg==3 and r==0 and n==66: self.pending+=32
        elif pg==2 and n==38: self.next_payload=b[2:]
        else: self.trace.append((self.phase,'SPI',hex(pg),hex(r),n))
        return 0
    def clear(self,*_): self.lines=[]; return 0
    def draw(self,x,y,p,_): self.lines.append(self.t.read(p,32).split(b'\0')[0].decode('ascii','replace')); return 0
    def draw_center(self,y,p,*_): return self.draw(0,y,p,0)
    def seed_menu(self,name):
        # Fixture boundary: start on an already open root. The # handler, menu
        # stack push, first-run, register setup, and RF-page toggle are real.
        m=self.t.symbols['menuDataGlobal']; self.t.cpu.mem_write(m+24,u32(0)+u32(self.func[name]))
        assert self.t.call('menuSystemGetCurrentMenuNumber')==self.func[name]
    def tick_menu(self,key=0):
        ev=struct.pack('<IBB2xIHBBI',0,2 if key else 0,key,0,0,bool(key),bool(key),self.now)
        self.t.call('menuSystemCallCurrentMenuTick',self.t.put(1600,ev))
    def enter_lab(self):
        self.seed_menu('menuFirmwareInfoScreen'); self.set_global('menuFirmwareInfoNextUpdateTime',u32(0xffffffff))
        self.tick_menu(ord('#')); assert self.t.call('menuSystemGetCurrentMenuNumber')==self.func['menuC4fmRx']
        assert self.t.call('ysfDiagnosticActive')
    def state(self):
        return {'pll':self.at[0,0x29]<<16|self.at[0,0x2a],'rxctl':self.at[0,0x30],
                'flat':(self.at[0,0x40],self.at[0,0x58],self.at[0,0x44]),'lna':self.pins[GPIOA]&0x24,
                'pa':self.pa|(self.pins[GPIOC]&PA_MASK), 'dac':self.drive[-1],
                'source':tuple(self.hrc[4,r] for r in (0xe0,0x26,0x10,0x34,0x36,0x60)),
                'copy':tuple(self.hrc[4,r] for r in (0x41,0x81)), 'trim':tuple(self.hrc[4,r] for r in (0x47,0x48,4))}
    def replay(self,blocks):
        self.enter_lab()
        s=self.state()
        want={'pll':FREQ*4//25,'rxctl':0x6026,'flat':(0x31,0x9cdd,0x7ff),'lna':4,'pa':0,'dac':0,
              'source':(0x89,0xfd,0x80,0,0,0),'copy':(0,2),'trim':(0xf9,3,0xf9)}
        bad={k:(s[k],v) for k,v in want.items() if s[k]!=v}
        reads=self.ramreads
        for k,block in enumerate(blocks):
            # The transport model supplies a varying non-YSF input when the RF
            # path is not in its documented reference state. This makes the
            # model assumption explicit; in particular, it does not establish
            # any exact real-hardware BER threshold or mux behavior for 0xe0.
            if bad: block=struct.pack('>256h',*[((i*47+k*117)%501)-250 for i in range(256)])
            for j in range(8):
                self.now+=4; self.pending=max(0,self.pending-32)
                if j==0 and s['copy']==(0,2):
                    off=0x30+(k&1)*512; self.ram[off:off+512]=block; self.ready|=2
                self.t.call('ysfDiagnosticPoll', self.now); self.t.call('ysfAudioDecodeNext'); self.t.call('ysfAudioPump',self.now)
        for _ in range(2):
            self.tick_menu(ord('#'))
            if any(x.startswith('FICH ') for x in self.lines): break
        def counter(name): return int(next(x for x in self.lines if x.startswith(name+' ')).split()[1])
        src=next((x[4:].strip() for x in self.lines if x.startswith('SRC ')),'')
        ret=(counter('PCM'),counter('FICH'),src,self.ramreads-reads)
        assert ret[0]>0 and ret[3]==ret[0]*8,ret
        return ret,bad,s
    def cycle(self):
        # Model traversal from RX LAB back to the channel. Use the same RX
        # owner release as the screen exit; full settings menu navigation and
        # whole FreeRTOS cartridge boot are deliberately not emulated.
        assert self.t.call('ysfDiagnosticEnd'); self.seed_menu('uiChannelMode')
        assert self.t.call('ysfChannelRxStart'); self.phase='ptt-snapshot'; self.snapshot=True; self.ptt(True)
        self.t.call('menuSystemPushNewMenu',self.func['menuTxScreen']); self.snapshot=False
        assert self.t.call('ysfTxBenchBusy'),self.lines
        self.phase='call'; base=self.now
        for elapsed in range(1,761):
            self.now=base+elapsed
            if elapsed==160: self.ptt(False)
            if elapsed%30==0:
                self.slot+=1; self.in_slot=True; self.t.call('ysfTxBenchSlotIsr'); self.in_slot=False
            self.t.call('ysfTxBenchWatchdogIsr',self.now)
            if elapsed%20==0: self.publish_dma()
            self.t.call('ysfTxBenchPoll',self.now)
            if not self.t.call('ysfTxBenchBusy'): break
        assert self.text(self.t.call('ysfTxBenchStatus'))=='TX ended' and [v for _,v in self.transitions]==[True,False],self.transitions
        self.phase='post'; assert self.t.call('ysfChannelRxStart')

def command_order(r):
    # Independent of both RX register matching and the choice of received samples.
    # Limit the tail to AFTER dekey so we cannot mistake setup's 41=00,40=03
    # for the manuals' END sequence. Keep later writes (including RX re-entry)
    # so a saved command replay AFTER a legitimate STOP cannot slip through.
    ev = r.events
    up, down = ev.index(('PA',1)), ev.index(('PA',0))
    assert up < down and (0x22,0x86) in ev[:up], ev
    tail=ev[down+1:]
    close=tail.index((0x40,0x03)); slot=tail.index((0x41,0))
    stops=[i for i,(reg,val) in enumerate(tail) if reg==0x22 and val&0x40]
    starts=[i for i,(reg,val) in enumerate(tail) if reg==0x22 and val&0x80]
    seq=[f'{reg:02x}={val:02x}' for reg,val in tail[:close+1] if reg in (0x41,0x22,0x40)]
    late=[f'{val:02x}' for reg,val in tail[close+1:] if reg==0x22]
    good=any(slot<i<close for i in stops) and not starts and not r.encoder_on
    return good, ','.join(seq), ','.join(late) or '-', len(stops)

def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--elf',type=Path,required=True)
    ap.add_argument('--expect',choices=('original','fixed','observe'),default='fixed')
    ap.add_argument('--donor',type=Path,required=True)
    ap.add_argument('--f5zoo',type=Path,required=True)
    ap.add_argument('--start',type=int,default=10); ap.add_argument('--halves',type=int,default=48); ap.add_argument('--fault',choices=('all',*FAULTS),default='all')
    ap.add_argument('--split',action='store_true',help='RX UHF and TX VHF instead of same-frequency UHF'); ap.add_argument('--trace',action='store_true')
    ap.add_argument('--command-readback',type=lambda x:int(x,0),choices=(0,6,0x86),help='fixed value returned by HRC 0x22 reads; by default clean sweeps all 3')
    a=ap.parse_args(); sha=hashlib.sha256(a.elf.read_bytes()).hexdigest(); print('ELF',sha,flush=True)
    expect=a.expect
    blocks=clip(a.f5zoo,a.start,a.halves); donor=donor_region(a.donor)
    print('F5ZOO',a.start,'s,',len(blocks),'halves, big-endian 8kHz data SHA256',hashlib.sha256(b''.join(blocks)).hexdigest(),flush=True)
    faults=FAULTS if a.fault=='all' else (a.fault,)
    for fault,rb in ((f,x) for f in faults for x in ((a.command_readback,) if a.command_readback is not None else ((0,6,0x86) if f=='clean' else (0,)))):
        r=Board(a.elf,donor,fault,a.split,rb); cold,bc,sc=r.replay(blocks); r.cycle(); hot,bh,sh=r.replay(blocks)
        order,seq,late,stops=command_order(r)
        print(f'{fault} CMDread={rb:02x}/{r.command_reads} afterPAoff=[{seq}] later22=[{late}] stops={stops} encoderOn={int(r.encoder_on)} orderOK={int(order)}',flush=True)
        print(f'  (PCM,FICH,SRC,bank reads) cold={cold} post={hot} changed={bh} injected={r.fired}',flush=True)
        if a.trace:
            for e in r.trace: print(*e)
        assert not bc and cold[1]>=3 and cold[2],(bc,cold)
        if expect!='observe':
            if expect=='original': assert not order and stops==0 and r.encoder_on,(seq,late)
            else: assert order and stops==1 and not r.encoder_on,(seq,late,stops)
            if fault=='clean' or expect=='fixed': assert not bh and hot==cold,(bh,hot,cold)
            else: assert r.fired and bh and hot[0]==cold[0] and hot[1:3]==(0,''),(r.fired,bh,hot)
    print('PASS (offline; no physical RF or audio)',flush=True)
if __name__=='__main__': main()
