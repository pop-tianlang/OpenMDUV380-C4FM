/* System Fusion DN TX for the standard MD-UV380. Keep the tested modem
 * stream common to the v6 conducted build and the normal channel build. */
#include "functions/ysfTxBench.h"
#if defined(ENABLE_C4FM_TX_BENCH)
#include "main.h"
#include "dmr_codec/codec.h"
#include "functions/settings.h"
#include "functions/ysfDiagnostic.h"
#include "functions/ysfTxStream.h"
#include "hardware/AT1846S.h"
#include "user_interface/uiGlobals.h"
#include "usb/usb_com.h"

#define SYS_PAGE 4U
#define DATA_PAGE 2U
#define SLOT_CTL 0x41U
#define OWN_CLOCK 0x40U
#define MIC_LIMIT_MS 75U
#define SLOT_LIMIT_MS 66U
#define POLL_LIMIT_MS 120U
#define RELEASE_LIMIT_MS 520U
#define BENCH_LIMIT_MS 5000U
#define DMR_LEVEL_HZ 1944U
#define BENCH_LEVEL_HZ 2400U
#define MEASURED_MOD1_CAP 0x65U
#define MOD_LEVEL_MAX 0x7fU

/* Only these system registers are changed. Keep the receive image on exit.
 * Slot clock and arm are switched in separate steps with both PA gates off. */
static const uint8_t regs[] = {0x01, 0x10, 0x20, 0x21, 0x22, 0x26, 0x36,
	0x40, 0x45, 0x46, 0x60, 0x81, 0xe0, 0xe4,
#if defined(ENABLE_C4FM_TX_NORMAL)
	0x04, 0x47, 0x48, /* TX reference trim if the effective TX band changes */
#endif
};
static const uint8_t tuneRegs[] = {0x05U, 0x29U, 0x2aU, 0x30U}; /* RX enable last */
static const IRQn_Type hrcIrq[] = {EXTI0_IRQn, EXTI1_IRQn, EXTI2_IRQn};

typedef enum { ARMING, KEYED, TAIL, DONE, CANCELLED, MIC_ERROR, SLOT_ERROR,
	STREAM_ERROR, IO_ERROR, CAL_PA, CAL_GAIN, LIMIT_ERROR, RESTORE_ERROR } Status;

static struct
{
	bool owned, saved, fatal;
	uint8_t calFail; /* 0 none, 1 no PA drive data, 2 no modulation gain (DMR or FM) */
	uint8_t savedTune[sizeof(tuneRegs)][2];
	GPIO_PinState savedPaSelect;
	uint32_t lastRestore;
	uint8_t irqMask, savedRegs[sizeof(regs)];
	uint8_t fn, voiceCount;
	uint8_t voice[YSF_DN_VOICE_BLOCKS][YSF_DN_VOICE_BYTES];
	ysfTxIdentity_t station;
	volatile Status status;
	volatile bool running, ready, paOn, sawSlot, released;
	volatile uint32_t started, lastPoll, lastSlot, releasedAt;
	uint32_t lastMic;
#if defined(ENABLE_C4FM_TX_NORMAL)
	uint32_t timeoutMs; /* Latched Channel Details TOT, 0 = off. */
#endif
} tx;

/* CPU-only; explicitly reset before it is visible to EXTI0. */
static __attribute__((section(".ccmram"))) ysfTxStream_t stream;

static bool hrcWrite(uint8_t reg, uint8_t value)
{
	return SPI0WritePageRegByte(SYS_PAGE, reg, value) == kStatus_Success;
}

bool ysfTxBenchPhysicalPtt(void)
{
	return (PTT_GPIO_Port->IDR & PTT_Pin) == 0U ||
			(PTT_EXTERNAL_GPIO_Port->IDR & PTT_EXTERNAL_Pin) == 0U;
}

/* Unlike radioFastTx(), this has no I2C, RTOS or sleep dependency. */
static void gatePa(bool on)
{
	PA_EN_1_GPIO_Port->BSRR = on ? PA_EN_1_Pin : (uint32_t)PA_EN_1_Pin << 16U;
	PA_EN_2_GPIO_Port->BSRR = on ? PA_EN_2_Pin : (uint32_t)PA_EN_2_Pin << 16U;
	tx.paOn = on;
	txPAEnabled = on;
	trxIsTransmitting = on;
}

static void stopNow(Status status)
{
	uint32_t mask = __get_PRIMASK();
	__disable_irq();
	if (tx.running)
	{
		gatePa(false);
		tx.running = false;
		tx.status = status;
	}
	__set_PRIMASK(mask);
}

static void irqsOff(void)
{
	for (unsigned i = 0; i < sizeof(hrcIrq) / sizeof(hrcIrq[0]); ++i)
		NVIC_DisableIRQ(hrcIrq[i]);
	__HAL_GPIO_EXTI_CLEAR_IT(TIME_SLOT_INTER_Pin | SYS_INTER_Pin | RF_TX_INTER_Pin);
	for (unsigned i = 0; i < sizeof(hrcIrq) / sizeof(hrcIrq[0]); ++i)
		NVIC_ClearPendingIRQ(hrcIrq[i]);
}

/* Application task only. Always dekey before a potentially blocking restore. */
static void restore(void)
{
	if (!tx.owned) return;
	gatePa(false);
	if (tx.fatal && HAL_GetTick() - tx.lastRestore < 100U) return;
	irqsOff();
	trxTransmissionEnabled = false;
	bool ok = true;
	/* A failed snapshot read hasn't changed either chip or started DMA. */
	if (tx.saved)
	{
		ok = hrcWrite(SLOT_CTL, 0U);
		/* SYS 22[7:4] are start/stop commands, not readable enable bits.
		 * Stop the TX encoder before releasing the slot clock (C6000 sec. 5.4). */
		ok = hrcWrite(0x22U, 0x40U | (tx.savedRegs[4] & 0x0fU)) && ok;
		ok = hrcWrite(OWN_CLOCK, 0x03U) && ok;
		ok = I2SC4fmMicStop() && ok;
		dacOut(1, 0);
		ok = AT1846sEndFlatRx() && ok;
		ok = radioWriteReg2byte(0x30U, 0x60U, 0x06U) && ok;
		/* Never replay a sampled TX/RX enable. The stock path below selects RX. */
		for (unsigned i = 0; i + 1U < sizeof(tuneRegs); ++i)
			ok = radioWriteReg2byte(tuneRegs[i], tx.savedTune[i][0], tx.savedTune[i][1]) && ok;
		HAL_GPIO_WritePin(PA_SEL_SW_GPIO_Port, PA_SEL_SW_Pin, tx.savedPaSelect);
		for (unsigned i = 0; i < sizeof(regs); ++i)
			if (regs[i] != OWN_CLOCK && regs[i] != 0x22U) ok = hrcWrite(regs[i], tx.savedRegs[i]) && ok;
		/* Restore passive RX if it was enabled, never a stale TX enable. */
		ok = hrcWrite(OWN_CLOCK, tx.savedRegs[7] & 0x7fU) && ok;
		/* Reapply the effective RX band/PLL/IF, FM input and reference trim
		 * AFTER restoring shared state. No stale snapshot overrides them. */
		const uint8_t activeLevel = currentRadioDevice->txPowerLevel;
		trxActivateRx(false);
		currentRadioDevice->txPowerLevel = activeLevel;
		/* trxActivateRx() cannot report a failed AT write. C4FM is narrow RX. */
		ok = radioWriteReg2byte(0x30U, 0x60U, 0x26U) && ok;
		ok = hrcWrite(0x83U, 0xffU) && ok;
	}
	irqsOff();
	LedWrite(LED_RED, 0);
	if (!ok)
	{
		/* Keep the original image, IRQ mask and exclusive ownership for retry. */
		tx.fatal = true;
		tx.status = RESTORE_ERROR;
		tx.lastRestore = HAL_GetTick();
		return;
	}
	for (unsigned i = 0; i < sizeof(hrcIrq) / sizeof(hrcIrq[0]); ++i)
		if ((tx.irqMask & (1U << i)) != 0U) NVIC_EnableIRQ(hrcIrq[i]);
	tx.fatal = false;
	tx.saved = false;
	tx.owned = false;
}

#if defined(ENABLE_C4FM_TX_NORMAL)
/* The stock key-up path never validates the calibration block: it clamps the
 * DAC drive and transmits. A custom or partly erased block can hold tiers that
 * are zero, above the DAC range or out of order, so rejecting it would turn a
 * usable radio into a dead PTT. Normalise instead, conservatively, and refuse
 * only when nothing at all is left to drive the PA. */
static bool normalisePower(calibrationPowerValues_t *power)
{
	const uint32_t cap = (uint32_t)MAX_PA_DAC_VALUE;
	if (power->veryLowPower > cap) power->veryLowPower = cap;
	if (power->lowPower > cap) power->lowPower = cap;
	if (power->midPower > cap) power->midPower = cap;
	if (power->highPower > cap) power->highPower = cap;
	if (power->highPower == 0U) return false;
	/* Fill gaps downward so a table written by an older routine still yields a
	 * usable ramp, then force the four tiers into order. */
	if (power->lowPower == 0U) power->lowPower = power->highPower / 2U + 1U;
	if (power->midPower == 0U) power->midPower = (power->lowPower + power->highPower) / 2U;
	if (power->veryLowPower == 0U) power->veryLowPower = power->lowPower / 2U + 1U;
	if (power->lowPower > power->highPower) power->lowPower = power->highPower;
	if (power->veryLowPower > power->lowPower) power->veryLowPower = power->lowPower;
	if (power->midPower < power->lowPower) power->midPower = power->lowPower;
	if (power->midPower > power->highPower) power->midPower = power->highPower;
	return true;
}
#endif

static bool prepareRf(uint32_t frequency, uint32_t band)
{
	/* Do not reuse the legacy FM narrow +3 kHz tuning workaround. Conducted
	 * tests must establish offset for this raw mode with the PA gated. */
	uint32_t pll = (frequency * 4U) / 25U;
	dacOut(1, 0);
	uint16_t drive;
	calibrationPowerValues_t power = {0};
	calibrationGetPowerForFrequency(frequency, &power);
#if defined(ENABLE_C4FM_TX_NORMAL)
	/* Sanitise before the stock interpolator subtracts unsigned points. */
	if (!normalisePower(&power))
	{
		tx.calFail = 1;
		return false;
	}
	/* Only borrow the stock interpolator; DMR/FM own all three cached values. */
	taskENTER_CRITICAL();
	calibrationPowerValues_t prevPower = trxPowerSettings;
	uint32_t prevBand = currentRadioDevice->trxCurrentBand[TRX_TX_FREQ_BAND];
	uint16_t prevDrive = txDACDrivePower;
	currentRadioDevice->trxCurrentBand[TRX_TX_FREQ_BAND] = band;
	trxPowerSettings = power;
	trxUpdate_PA_DAC_Drive();
	drive = trxGetPA_DAC_Drive();
	txDACDrivePower = prevDrive;
	trxPowerSettings = prevPower;
	currentRadioDevice->trxCurrentBand[TRX_TX_FREQ_BAND] = prevBand;
	taskEXIT_CRITICAL();
	if (drive > power.highPower) drive = (uint16_t)power.highPower;
#else
	if (power.veryLowPower == 0U || power.veryLowPower > 4095U) return false;
	drive = power.veryLowPower > 160U ? power.veryLowPower - 160U : 0U;
#endif
	if (!AT1846sBeginFlatRx()) return false; /* checked digital profile, saved for release */
	HAL_GPIO_WritePin(R5_V_SW_GPIO_Port, R5_V_SW_Pin, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(R5_U_SW_GPIO_Port, R5_U_SW_Pin, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(PA_SEL_SW_GPIO_Port, PA_SEL_SW_Pin,
			band == RADIO_BAND_VHF ? GPIO_PIN_RESET : GPIO_PIN_SET);
	if (!radioWriteReg2byte(0x30U, 0x60U, 0x06U) ||
			!radioWriteReg2byte(0x05U, 0x87U, 0x63U) ||
			!radioWriteReg2byte(0x29U, (uint8_t)(pll >> 24U), (uint8_t)(pll >> 16U)) ||
			!radioWriteReg2byte(0x2aU, (uint8_t)(pll >> 8U), (uint8_t)pll) ||
			!radioWriteReg2byte(0x30U, 0x60U, 0xc6U)) return false;
	dacOut(1, drive);
	return true;
}

static bool setupModem(uint32_t band)
{
#if defined(ENABLE_C4FM_TX_NORMAL)
	/* Same-band TX keeps the v6 reference trim unchanged. For a cross-band
	 * split, select the factory trim for the actual transmit band. */
	if (trxGetBandFromFrequency(currentRadioDevice->currentRxFrequency) != band)
	{
		int8_t trim = calibrationGetMod2Offset((int)band);
		if (!hrcWrite(0x47U, (uint8_t)trim) || !hrcWrite(0x48U, trim < 0 ? 3U : 0U) ||
				!hrcWrite(0x04U, (uint8_t)trim)) return false;
	}
#else
	(void)band;
#endif
	/* MOD2 and MOD1 are separate calibrated paths, not numerator/denominator.
	 * Resolve a pair at the actual TX frequency; never mix modes or bands. */
	int freq = (int)currentRadioDevice->currentTxFrequency;
	uint32_t gainI = calibrationGetDigitalIGainForFrequency(freq);
	uint32_t gainQ = calibrationGetDigitalQGainForFrequency(freq);
	if ((gainI | gainQ) == 0U || gainI == 0xffU || gainQ == 0xffU)
	{
		gainI = calibrationGetAnalogIGainForFrequency(freq);
		gainQ = calibrationGetAnalogQGainForFrequency(freq);
	}
	if ((gainI | gainQ) == 0U || gainI == 0xffU || gainQ == 0xffU)
	{
		tx.calFail = 2;
		return false;
	}
	unsigned mod1 = (gainQ * BENCH_LEVEL_HZ + DMR_LEVEL_HZ / 2U) / DMR_LEVEL_HZ;
	if (mod1 > MEASURED_MOD1_CAP) mod1 = MEASURED_MOD1_CAP;
	/* Match the v6 ratio and caps when both paths exist. If Q is off, use
	 * the same scale on I directly; don't turn a disabled leg back on. */
	unsigned mod2 = gainQ ? (gainI * mod1 + gainQ / 2U) / gainQ :
		(gainI * BENCH_LEVEL_HZ + DMR_LEVEL_HZ / 2U) / DMR_LEVEL_HZ;
	if (mod2 > MOD_LEVEL_MAX) mod2 = MOD_LEVEL_MAX;
	uint8_t idle[YSF_TX_BANK_BYTES];
	memset(idle, 0x77, sizeof(idle));
	return hrcWrite(SLOT_CTL, 0U) && hrcWrite(OWN_CLOCK, 0x03U) &&
		hrcWrite(0x01U, 0xf0U) && hrcWrite(0x10U, 0x66U) && hrcWrite(0x20U, 0U) &&
		hrcWrite(0x21U, 0x02U) && hrcWrite(0x22U, 0x86U) && hrcWrite(0x26U, 0xfdU) &&
		hrcWrite(0x36U, 0U) && hrcWrite(0x45U, (uint8_t)mod2) && hrcWrite(0x46U, (uint8_t)mod1) &&
		hrcWrite(0x60U, 0U) && hrcWrite(0x81U, 0U) && hrcWrite(0xe0U, 0xc9U) &&
		hrcWrite(0xe4U, (uint8_t)(0x20U + nonVolatileSettings.micGainDMR)) &&
		hrcWrite(0x83U, 0xffU) &&
		SPI0WritePageRegByteArray(DATA_PAGE, 0, idle, sizeof(idle)) == kStatus_Success &&
		SPI0WritePageRegByteArray(DATA_PAGE, YSF_TX_BANK_BYTES, idle, sizeof(idle)) == kStatus_Success;
}

const char *ysfTxBenchStart(bool armed)
{
#if defined(ENABLE_C4FM_TX_NORMAL)
	if (!armed) return "Channel or VFO only";
	if (!ysfTxBenchPhysicalPtt()) return "Press PTT";
#else
	if (!armed || !ysfTxBenchPhysicalPtt()) return "Hold SK2 + PTT";
#endif
	if (tx.fatal) return "Restore: retry";
	if (tx.owned || trxGetMode() != RADIO_MODE_C4FM || trxTransmissionEnabled ||
			trxIsTransmitting || settingsUsbMode != USB_MODE_CPS || com_request != 0 ||
			uiDataGlobal.Scan.active || uiDataGlobal.Scan.toneActive || currentChannelData == NULL) return "Radio busy";
	if (settingsIsOptionBitSet(BIT_TX_INHIBIT)) return "TX inhibited";
	if (codeplugChannelGetFlag(currentChannelData, CHANNEL_FLAG_RX_ONLY)) return "RX-only channel";
#if defined(ENABLE_C4FM_TX_NORMAL)
	/* Effective tuning already accounts for split, reverse and talkaround. */
	uint32_t frequency = currentRadioDevice->currentTxFrequency;
#else
	uint32_t frequency = currentChannelData->txFreq;
#endif
	uint32_t band = trxGetBandFromFrequency(frequency);
	if ((band != RADIO_BAND_VHF && band != RADIO_BAND_UHF) ||
			!trxCheckFrequencyInAmateurBand(frequency) ||
			frequency < DEFAULT_USER_FREQUENCY_BANDS[band].minFreq ||
			frequency > DEFAULT_USER_FREQUENCY_BANDS[band].maxFreq) return "TX out of band";
#if !defined(ENABLE_C4FM_TX_NORMAL)
	if (frequency != trxGetFrequency() || frequency != currentChannelData->rxFreq) return "Bench: simplex only";
#endif
	char name[9] = {0};
	codeplugGetRadioName(name);
	if (!ysfTxIdentity(&tx.station, name, trxDMRID, codeplugC4fmDgId(currentChannelData))) return "Set CPS radio call";
	if (!codecIsAvailable()) return "No DN codec";
	if (!ysfChannelRxRelease()) return "RX restore failed";

	tx.saved = false;
	tx.irqMask = 0U;
	for (unsigned i = 0; i < sizeof(hrcIrq) / sizeof(hrcIrq[0]); ++i)
		if (NVIC_GetEnableIRQ(hrcIrq[i])) tx.irqMask |= (uint8_t)(1U << i);
	irqsOff();
	tx.owned = true;
	gatePa(false);
	for (unsigned i = 0; i < sizeof(regs); ++i)
	{
		if (SPI0ReadPageRegByte(SYS_PAGE, regs[i], &tx.savedRegs[i]) != kStatus_Success) goto ioFailure;
	}
	for (unsigned i = 0; i < sizeof(tuneRegs); ++i)
	{
		if (!radioReadReg2byte(tuneRegs[i], &tx.savedTune[i][0], &tx.savedTune[i][1])) goto ioFailure;
	}
	tx.savedPaSelect = (PA_SEL_SW_GPIO_Port->ODR & PA_SEL_SW_Pin) ? GPIO_PIN_SET : GPIO_PIN_RESET;
	tx.saved = true;
	tx.calFail = 0;
	/* Report each gate with its own status: the bench text is the only field
	 * diagnosis a user can report back, so a dead microphone clock must not
	 * read the same as a broken SPI bus. */
	if (!I2SC4fmMicStop())
	{
		stopNow(MIC_ERROR);
		tx.status = MIC_ERROR;
		restore();
		return ysfTxBenchStatus();
	}
	if (!prepareRf(frequency, band) || !setupModem(band))
	{
		Status failed = tx.calFail == 1U ? CAL_PA : tx.calFail == 2U ? CAL_GAIN : IO_ERROR;
		stopNow(failed);
		tx.status = failed;
		restore();
		return ysfTxBenchStatus();
	}
	codecInitInternalBuffers();
	ysfTxStreamReset(&stream);
	uint8_t packet[YSF_FRAME_BYTES];
	memset(packet, 0x77, sizeof(packet));
	if (!ysfTxStreamAppend(&stream, packet, sizeof(packet)) ||
			!ysfTxLinkFrame(&tx.station, false, packet) || !ysfTxStreamAppend(&stream, packet, sizeof(packet)))
		goto ioFailure;

	tx.fn = 0U;
	tx.voiceCount = 0U;
	tx.ready = false;
	tx.released = false;
	tx.sawSlot = false;
#if defined(ENABLE_C4FM_TX_NORMAL)
	tx.timeoutMs = (uint32_t)currentChannelData->tot * 15000U;
#endif
	tx.started = tx.lastPoll = tx.lastSlot = tx.lastMic = HAL_GetTick();
	tx.status = ARMING;
	trxTransmissionEnabled = true;
	tx.running = true;
	if (!hrcWrite(OWN_CLOCK, 0xe3U)) goto ioFailure;
	NVIC_EnableIRQ(EXTI0_IRQn);
	if (!I2SC4fmMicStart())
	{
		stopNow(MIC_ERROR);
		restore();
		return ysfTxBenchStatus();
	}
	return NULL;

ioFailure:
	stopNow(IO_ERROR);
	tx.status = IO_ERROR;
	restore();
	return ysfTxBenchStatus();
}

void ysfTxBenchSlotIsr(void)
{
	if (!tx.running) return;
	uint32_t now = HAL_GetTick();
	uint32_t interval = now - tx.lastSlot;
	if (tx.sawSlot && (interval < 20U || interval > 43U))
	{
		stopNow(SLOT_ERROR);
		return;
	}
	tx.sawSlot = true;
	tx.lastSlot = now;
	if (!tx.paOn && !ysfTxBenchPhysicalPtt())
	{
		stopNow(CANCELLED);
		return;
	}
	uint8_t bank, payload[YSF_TX_BANK_BYTES];
	ysfTxSlotAction_t action = ysfTxStreamSlot(&stream, tx.ready, &bank, payload);
	if (action == YSF_TX_COMPLETE || action == YSF_TX_UNDERRUN)
	{
		stopNow(action == YSF_TX_COMPLETE ? DONE : STREAM_ERROR);
		return;
	}
	if (SPI0WritePageRegByteArray(DATA_PAGE, bank, payload, sizeof(payload)) != kStatus_Success ||
			!hrcWrite(SLOT_CTL, 0x80U))
	{
		stopNow(IO_ERROR);
		return;
	}
	if (action == YSF_TX_KEY_SLOT)
	{
		/* TIM14 can have stopped us while SPI was active. Do not re-key. */
		uint32_t mask = __get_PRIMASK();
		__disable_irq();
		if (tx.running && !tx.released && ysfTxBenchPhysicalPtt())
		{
			gatePa(true);
			tx.status = KEYED;
		}
		else stopNow(CANCELLED);
		__set_PRIMASK(mask);
	}
}

void ysfTxBenchWatchdogIsr(uint32_t now)
{
	if (!tx.running) return;
	if (now - tx.lastSlot >= SLOT_LIMIT_MS || now - tx.lastPoll >= POLL_LIMIT_MS)
	{
		stopNow(SLOT_ERROR);
		return;
	}
#if defined(ENABLE_C4FM_TX_NORMAL)
	if (tx.timeoutMs != 0U && now - tx.started >= tx.timeoutMs)
#else
	if (now - tx.started >= BENCH_LIMIT_MS)
#endif
	{
		stopNow(LIMIT_ERROR);
		return;
	}
	if (!tx.released && !ysfTxBenchPhysicalPtt())
	{
		tx.releasedAt = now;
		I2SC4fmMicSealCapture();
		tx.released = true;
		if (!tx.paOn) stopNow(CANCELLED);
	}
	if (tx.released && now - tx.releasedAt >= RELEASE_LIMIT_MS) stopNow(LIMIT_ERROR);
}

static bool queuePacket(const uint8_t packet[YSF_FRAME_BYTES], bool end)
{
	taskENTER_CRITICAL();
	bool ok = tx.running && ysfTxStreamAppend(&stream, packet, YSF_FRAME_BYTES);
	if (ok && end) ysfTxStreamClose(&stream);
	taskEXIT_CRITICAL();
	return ok;
}

void ysfTxBenchPoll(uint32_t now)
{
	if (!tx.owned) return;
	if (!tx.running)
	{
		restore();
		return;
	}
	tx.lastPoll = now;
	if (tx.paOn) LedWrite(LED_RED, 1);
	bool release = tx.released;
	if (tx.status == TAIL) return;
	if (tx.voiceCount < YSF_DN_VOICE_BLOCKS)
	{
		int16_t pcm[160];
		/* The watchdog seals the producer before publishing release. Drain
		 * real PCM first; pad only a final incomplete YSF frame. */
		bool got = soundC4fmTakeMic(pcm);
		if (got || (release && tx.voiceCount != 0U))
		{
			if (!got) memset(pcm, 0, sizeof(pcm));
			if (!codecEncodeDnBlock(pcm, tx.voice[tx.voiceCount]))
			{
				stopNow(MIC_ERROR);
				return;
			}
			++tx.voiceCount;
			if (got)
			{
				tx.lastMic = now;
				tx.ready = true;
			}
		}
		else if (!release && now - tx.lastMic >= MIC_LIMIT_MS)
		{
			stopNow(MIC_ERROR);
			return;
		}
	}
	uint8_t packet[YSF_FRAME_BYTES];
	if (tx.voiceCount == YSF_DN_VOICE_BLOCKS)
	{
		if (!ysfTxVoiceFrame(&tx.station, tx.fn, tx.voice, packet))
		{
			stopNow(STREAM_ERROR);
			return;
		}
		if (!queuePacket(packet, false)) return; /* wait for bank space */
		tx.voiceCount = 0U;
		tx.fn = (uint8_t)((tx.fn + 1U) % 7U);
	}
	if (release && tx.voiceCount == 0U && soundC4fmMicPendingFrames() == 0U)
	{
		if (!ysfTxLinkFrame(&tx.station, true, packet))
		{
			stopNow(STREAM_ERROR);
			return;
		}
		if (!queuePacket(packet, true)) return;
		/* A higher-priority stop must not be overwritten. */
		uint32_t mask = __get_PRIMASK();
		__disable_irq();
		if (tx.running) tx.status = TAIL;
		__set_PRIMASK(mask);
	}
}

void ysfTxBenchAbort(void)
{
	if (!tx.owned) return;
	stopNow(CANCELLED);
	restore();
}

bool ysfTxBenchBusy(void) { return tx.owned; }
const char *ysfTxBenchCall(void) { return tx.station.call; }
const char *ysfTxBenchStatus(void)
{
	static const char *const text[] = {"Waiting for mic",
#if defined(ENABLE_C4FM_TX_NORMAL)
		"DN voice",
#else
		"DN bench TX",
#endif
		"Sending tail", "TX ended", "TX cancelled", "Mic clock/codec", "Slot timing fault", "TX queue fault", "Radio IO failed",
		"Cal: no PA data", "Cal: no mod lvl",
#if defined(ENABLE_C4FM_TX_NORMAL)
		"TX timeout",
#else
		"Bench timeout",
#endif
		"Restore: retry"};
	return text[tx.status];
}
#endif
