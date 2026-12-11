/* MD-UV380 C4FM receive diagnostics and optional DN playback. */
#include "functions/ysfDiagnostic.h"
#include "functions/ysfAudio.h"
#include "functions/ysfTxBench.h"

#if defined(ENABLE_C4FM_RX_DIAGNOSTICS)
#include <stdio.h>
#include <string.h>
#include "functions/rxPowerSaving.h"
#include "functions/settings.h"
#include "functions/sound.h"
#include "functions/ticks.h"
#include "functions/trx.h"
#include "functions/voicePrompts.h"
#include "functions/ysfRx.h"
#include "hardware/AT1846S.h"
#include "hardware/HX8353E.h"
#include "interfaces/hr-c6000_spi.h"
#include "usb/usb_com.h"
#include "user_interface/menuSystem.h"
#include "user_interface/uiGlobals.h"

#define HRC_SYSTEM 4U
#define HRC_RX_RAM 2U
#define COPY_FLAG 0x02U
#define COPY_START 0x030U
#define HALF_SAMPLES 256U
#define HALF_BYTES (2U * HALF_SAMPLES)
#define COPY_PERIOD_MS 32U
#define COPY_STALL_MS 200U

/* HRC FM RAM copy, but leave the application in FM so the DMR task/ISRs
 * stay out of the chip. The RF chip separately uses the flat DMR profile. */
static const struct { uint8_t reg, value; } copySetup[] = {
	{0x41, 0x00}, {0x36, 0x00}, {0x60, 0x00},
	{0x34, 0x00}, {0x10, 0x80}, {0x81, COPY_FLAG}
};
#define COPY_REG_COUNT (sizeof(copySetup) / sizeof(copySetup[0]))

static struct
{
	bool active, saved, restoreFailed, seen, halfKnown, valid;
	uint8_t restore[COPY_REG_COUNT], lastHalf, syncErrors;
	uint8_t dgId, dt, fn, ft;
	uint16_t halfTail[2];
	uint32_t lastReady, nextDraw;
	uint32_t halves, gaps, stalls, ioErrors, fichGood, fichBad, dnBlocks;
	int16_t minimum, maximum;
	ysfCall_t call;
#if defined(ENABLE_C4FM_RX_AUDIO)
	bool showAudio, audioInCall;
	uint32_t lastVoiceMs;
#endif
} diag;

/* CPU-only storage, never passed to DMA. CCM contents are not assumed to be
 * zero at reset; begin() resets the stream, readHalf() fills the entire PCM. */
static __attribute__((section(".ccmram"))) ysfRx_t demod;
static __attribute__((section(".ccmram"))) int16_t pcm[HALF_SAMPLES];

static bool chipRead(uint8_t reg, uint8_t *value)
{
	return SPI0ReadPageRegByte(HRC_SYSTEM, reg, value) == kStatus_Success;
}

static bool chipWrite(uint8_t reg, uint8_t value)
{
	return SPI0WritePageRegByte(HRC_SYSTEM, reg, value) == kStatus_Success;
}

static bool configureCopy(void)
{
	for (size_t i = 0; i < COPY_REG_COUNT; ++i)
	{
		if (!chipWrite(copySetup[i].reg, copySetup[i].value))
		{
			return false;
		}
	}
	return chipWrite(0x83, 0xffU);
}

static void loseContinuity(void)
{
	++diag.gaps;
	diag.seen = false;
	diag.halfKnown = false;
	diag.valid = false;
	ysfRxReset(&demod);
	ysfCallReset(&diag.call);
#if defined(ENABLE_C4FM_RX_AUDIO)
	diag.audioInCall = false;
	/* Unreceived samples cannot invalidate an already accepted DN frame. */
	ysfAudioFinishStream();
#endif
}

bool ysfDiagnosticActive(void)
{
	return diag.active;
}

bool ysfDiagnosticEnd(void)
{
#if defined(ENABLE_C4FM_TX_BENCH)
	/* The TX owner may hold the same AT1846 flat-profile snapshot. */
	if (ysfTxBenchBusy()) return false;
#endif
	/* Cold boot, normal FM/DMR and the second half of a successful handoff
	 * must not touch the prompt FIFO or either modem. */
	if (!diag.active && !diag.saved && !diag.restoreFailed) return true;
	diag.active = false;
	/* The main task owns RF. Return the FIFO from the beep task first. */
	bool audioOk = true;
#if defined(ENABLE_C4FM_RX_AUDIO)
	audioOk = ysfAudioEnd();
#endif
	if (diag.saved)
	{
		bool ok = true;
		for (size_t i = COPY_REG_COUNT; i-- > 0U; )
		{
			ok = chipWrite(copySetup[i].reg, diag.restore[i]) && ok;
		}
		ok = chipWrite(0x83, 0xffU) && ok;
		diag.saved = !ok;
	}
	diag.restoreFailed = !AT1846sEndFlatRx() || diag.saved || !audioOk;
	return !diag.restoreFailed;
}

bool ysfRadioRelease(void)
{
#if defined(ENABLE_C4FM_TX_BENCH)
	if (ysfTxBenchBusy())
	{
		ysfTxBenchAbort();
		/* PA off is not a successful restore; the TX owner may still hold
		 * the register/IRQ snapshot. Never let a new user overwrite it. */
		if (ysfTxBenchBusy()) return false;
	}
#endif
	return ysfDiagnosticEnd();
}

bool ysfDiagnosticLeave(void)
{
	if (!ysfDiagnosticEnd())
	{
		return false;
	}
	menuSystemRegisterExitCallback(NULL, NULL);
	menuSystemPopPreviousMenu();
	return true;
}

static bool begin(void)
{
#if defined(ENABLE_C4FM_TX_BENCH)
	if (ysfTxBenchBusy()) return false;
#endif
	if (com_request != 0 || settingsUsbMode != USB_MODE_CPS || diag.restoreFailed) return false;
	/* The RX LAB is a second view of the running receiver. Reusing it keeps
	 * the original (pre-copy) HRC snapshot and the live decoder/voice queue. */
	if (diag.active) return true;
	const int mode = trxGetMode();
	if ((mode != RADIO_MODE_ANALOG
#if defined(ENABLE_C4FM_CHANNELS)
			&& mode != RADIO_MODE_C4FM
#endif
			) || trxGetFrequency() == 0U ||
			trxGetBandwidthIs25kHz() || trxTransmissionEnabled || trxIsTransmitting ||
			uiDataGlobal.Scan.active || uiDataGlobal.Scan.toneActive)
	{
		return false;
	}
	memset(&diag, 0, sizeof(diag));
	rxPowerSavingSetState(ECOPHASE_POWERSAVE_INACTIVE);
	voicePromptsTerminateNoTail();
	soundStopMelody();
	soundTerminateSound();
	audioAmpDisable(AUDIO_AMP_CHANNEL_RF);
	for (size_t i = 0; i < COPY_REG_COUNT; ++i)
	{
		if (!chipRead(copySetup[i].reg, &diag.restore[i]))
		{
			++diag.ioErrors;
			return false;
		}
	}
	diag.saved = true;
#if defined(ENABLE_C4FM_CHANNELS)
	if (mode == RADIO_MODE_C4FM)
	{
		/* Turn off a prior FM channel's hardware source/tone gates. */
		trxSetRxCSS(RADIO_DEVICE_PRIMARY, CODEPLUG_CSS_TONE_NONE);
	}
#endif
	if (!AT1846sBeginFlatRx() || !configureCopy())
	{
		++diag.ioErrors;
		ysfDiagnosticEnd();
		return false;
	}
	ysfRxReset(&demod);
#if defined(ENABLE_C4FM_RX_AUDIO)
	ysfAudioBegin();
	diag.showAudio = true;
#endif
	diag.lastReady = ticksGetMillis();
	diag.active = true;
	return true;
}

static void onFrame(void *unused, const uint8_t frame[YSF_FRAME_BYTES],
		const int8_t soft[YSF_FRAME_BITS], uint8_t syncErrors)
{
	(void)unused;
	ysfDecodedFrame_t decoded;
	if (!ysfDecodeFrame(frame, soft, &decoded))
	{
		++diag.fichBad;
		return;
	}
	diag.dgId = decoded.dgId;
	diag.dt = decoded.dt;
	diag.fn = decoded.fn;
	diag.ft = decoded.ft;
	diag.valid = true;
	diag.syncErrors = syncErrors;
	++diag.fichGood;
	uint32_t now = ticksGetMillis();
#if defined(ENABLE_C4FM_RX_AUDIO)
	if (decoded.dnVoicePresent)
	{
		if (diag.audioInCall && (diag.call.dgId != decoded.dgId || diag.call.dt != decoded.dt))
		{
			ysfAudioFinishStream();
		}
		diag.audioInCall = true;
		diag.lastVoiceMs = now;
		ysfAudioEnqueue(decoded.dnVoice);
	}
	else if (diag.audioInCall)
	{
		/* A new header can stand in for a missed terminator. Neither event
		 * should truncate the prior call's already accepted speech. */
		ysfAudioFinishStream();
		diag.audioInCall = false;
	}
#endif
	ysfCallUpdate(&diag.call, &decoded, now);
	if (decoded.dnVoicePresent)
	{
		diag.dnBlocks += YSF_DN_VOICE_BLOCKS;
	}
}

static bool readTail(unsigned half, uint16_t *value)
{
	uint8_t word[2];
	uint16_t address = (uint16_t)(COPY_START + (half + 1U) * HALF_BYTES - 2U);
	if (SPI0ReadPageRegExtended(HRC_RX_RAM, address, word, sizeof(word)) != kStatus_Success)
	{
		return false;
	}
	*value = ((uint16_t)word[0] << 8) | word[1];
	return true;
}

static bool readHalf(unsigned half)
{
	uint8_t bytes[64];
	uint16_t base = (uint16_t)(COPY_START + half * HALF_BYTES);
	int16_t low = INT16_MAX, high = INT16_MIN;
	for (unsigned pos = 0; pos < HALF_BYTES; pos += sizeof(bytes))
	{
		if (SPI0ReadPageRegExtended(HRC_RX_RAM, (uint16_t)(base + pos), bytes, sizeof(bytes)) != kStatus_Success)
		{
			return false;
		}
		for (unsigned i = 0; i < sizeof(bytes); i += 2U)
		{
			uint16_t word = ((uint16_t)bytes[i] << 8) | bytes[i + 1U];
			int16_t x = (int16_t)(word <= INT16_MAX ? (int32_t)word : (int32_t)word - 65536);
			pcm[(pos + i) / 2U] = x;
			if (x < low) low = x;
			if (x > high) high = x;
		}
	}
	diag.minimum = low;
	diag.maximum = high;
	return true;
}

void ysfDiagnosticPoll(uint32_t now)
{
	if (!diag.active)
	{
		return;
	}
#if defined(ENABLE_C4FM_RX_AUDIO)
	if (diag.audioInCall && now - diag.lastVoiceMs >= 275U)
	{
		ysfAudioFinishStream();
		diag.audioInCall = false;
	}
#endif
	uint8_t flags;
	if (!chipRead(0x82, &flags))
	{
		++diag.ioErrors;
		loseContinuity();
		return;
	}
	uint32_t elapsed = now - diag.lastReady;
	if ((flags & COPY_FLAG) == 0U)
	{
		if (elapsed >= COPY_STALL_MS)
		{
			++diag.stalls;
			loseContinuity();
			if (!configureCopy()) ++diag.ioErrors;
			diag.lastReady = now;
		}
		return;
	}

	diag.lastReady = now;
	uint16_t tail[2];
	if (!chipWrite(0x83, flags) || !readTail(0, &tail[0]) || !readTail(1, &tail[1]))
	{
		++diag.ioErrors;
		loseContinuity();
		return;
	}
	bool changed0 = tail[0] != diag.halfTail[0], changed1 = tail[1] != diag.halfTail[1];
	diag.halfTail[0] = tail[0];
	diag.halfTail[1] = tail[1];
	if (!diag.seen || elapsed > COPY_PERIOD_MS + COPY_PERIOD_MS / 2U || (changed0 && changed1))
	{
		if (diag.seen) loseContinuity();
		diag.seen = true;
		return;
	}
	unsigned half = diag.lastHalf ^ 1U;
	if (changed0 != changed1)
	{
		unsigned observed = changed1 ? 1U : 0U;
		if (diag.halfKnown && half != observed)
		{
			loseContinuity();
			diag.seen = true;
		}
		half = observed;
		diag.halfKnown = true;
	}
	if (!diag.halfKnown)
	{
		return; /* No change yet to establish the bank order. */
	}
	diag.lastHalf = (uint8_t)half;
	if (!readHalf(half) || !chipRead(0x82, &flags))
	{
		++diag.ioErrors;
		loseContinuity();
		return;
	}
	if ((flags & COPY_FLAG) != 0U || (ticksGetMillis() - now >= COPY_PERIOD_MS))
	{
		/* Do not decode a window that may have crossed the next half IRQ. */
		loseContinuity();
		return;
	}
	++diag.halves;
	ysfRxPush(&demod, pcm, HALF_SAMPLES, onFrame, NULL);
}

#if defined(ENABLE_C4FM_CHANNELS)
bool ysfChannelRxRelease(void)
{
	/* TX calls this before taking ownership. Do not call the TX abort path. */
	return ysfDiagnosticEnd();
}

bool ysfChannelRxStart(void)
{
	return trxGetMode() == RADIO_MODE_C4FM && begin();
}

bool ysfChannelRxSignal(uint32_t now)
{
	return diag.active && diag.call.active && now - diag.call.lastFrameMs < YSF_CALL_IDLE_MS;
}

void ysfChannelRxTick(uint32_t now)
{
	if (!ysfChannelRxStart()) return;
	ysfDiagnosticPoll(now);
	ysfAudioDecodeNext();
}

/* Remember the actual channel/VFO panel, not every frame. Keep this outside
 * diag: a retune or an RX owner restart must clear the old painted caller. */
static struct
{
	char source[11], destination[11];
	uint8_t dgId;
	bool live;
} paintedCall;

static bool channelCallVisible(void)
{
	return diag.active && diag.valid && diag.call.source[0] != '\0';
}

bool ysfChannelRxNeedsRedraw(uint32_t now)
{
	if (!channelCallVisible()) return paintedCall.source[0] != '\0';
	return paintedCall.live != ysfChannelRxSignal(now) || paintedCall.dgId != diag.dgId ||
			strcmp(paintedCall.source, diag.call.source) != 0 ||
			strcmp(paintedCall.destination, diag.call.destination) != 0;
}

void ysfChannelRxDraw(int y)
{
	if (!channelCallVisible())
	{
		paintedCall.source[0] = '\0';
		return;
	}
	paintedCall.live = ysfChannelRxSignal(ticksGetMillis());
	paintedCall.dgId = diag.dgId;
	memcpy(paintedCall.source, diag.call.source, sizeof(paintedCall.source));
	memcpy(paintedCall.destination, diag.call.destination, sizeof(paintedCall.destination));
	char line[32];
	snprintf(line, sizeof(line), "%s %s  DG%02u", paintedCall.live ? "RX" : "Last",
			paintedCall.source, (unsigned)paintedCall.dgId);
	displayPrintAt(2, y, line, FONT_SIZE_1);
	if (paintedCall.destination[0] != '\0')
	{
		snprintf(line, sizeof(line), "To %s", paintedCall.destination);
		displayPrintAt(2, y + 11, line, FONT_SIZE_1);
	}
}
#endif

static void draw(void)
{
	char line[32];
	displayClearBuf();
	displayPrintCentered(2, "C4FM RX LAB", FONT_SIZE_2);
	if (!diag.active)
	{
		displayPrintAt(2, 22, diag.restoreFailed ? "Restore failed: reboot" :
				(diag.ioErrors ? "Baseband setup failed" : "Tune narrow FM first"), FONT_SIZE_1);
	}
	else
	{
		uint32_t f = trxGetFrequency();
		snprintf(line, sizeof(line), "%lu.%05lu MHz", (unsigned long)(f / 100000U), (unsigned long)(f % 100000U));
		displayPrintAt(2, 17, line, FONT_SIZE_1);
#if defined(ENABLE_C4FM_RX_AUDIO)
		if (diag.showAudio)
		{
			ysfAudioStats_t a = ysfAudioStats();
			snprintf(line, sizeof(line), "Codec %s", a.codecAvailable ? "OK" : "missing");
			displayPrintAt(2, 29, line, FONT_SIZE_1);
			snprintf(line, sizeof(line), "Voice %lu", (unsigned long)a.frames);
			displayPrintAt(2, 39, line, FONT_SIZE_1);
			snprintf(line, sizeof(line), "FIFO %lu", (unsigned long)a.fifoWrites);
			displayPrintAt(2, 49, line, FONT_SIZE_1);
			snprintf(line, sizeof(line), "Drop %lu", (unsigned long)a.drops);
			displayPrintAt(2, 59, line, FONT_SIZE_1);
			snprintf(line, sizeof(line), "Under %lu", (unsigned long)a.underruns);
			displayPrintAt(2, 69, line, FONT_SIZE_1);
			snprintf(line, sizeof(line), "Audio IO %lu", (unsigned long)a.ioErrors);
			displayPrintAt(2, 79, line, FONT_SIZE_1);
			snprintf(line, sizeof(line), "Decode %lu ms", (unsigned long)a.maxDecodeMs);
			displayPrintAt(2, 89, line, FONT_SIZE_1);
			snprintf(line, sizeof(line), "SRC %s", diag.call.source);
			displayPrintAt(2, 101, line, FONT_SIZE_1);
			displayPrintAt(2, 117, "#: RF   RED: Exit", FONT_SIZE_1);
			displayRender();
			return;
		}
#endif
		snprintf(line, sizeof(line), "PCM %lu  gap %lu", (unsigned long)diag.halves, (unsigned long)diag.gaps);
		displayPrintAt(2, 29, line, FONT_SIZE_1);
		snprintf(line, sizeof(line), "%d..%d", (int)diag.minimum, (int)diag.maximum);
		displayPrintAt(2, 39, line, FONT_SIZE_1);
		snprintf(line, sizeof(line), "stall %lu  IO %lu", (unsigned long)diag.stalls, (unsigned long)diag.ioErrors);
		displayPrintAt(2, 49, line, FONT_SIZE_1);
		snprintf(line, sizeof(line), "FICH %lu  bad %lu", (unsigned long)diag.fichGood, (unsigned long)diag.fichBad);
		displayPrintAt(2, 62, line, FONT_SIZE_1);
		if (diag.valid)
		{
			snprintf(line, sizeof(line), "DG %02u DT %u FN %u/%u", (unsigned)diag.dgId,
					(unsigned)diag.dt, (unsigned)diag.fn, (unsigned)diag.ft);
			displayPrintAt(2, 73, line, FONT_SIZE_1);
			snprintf(line, sizeof(line), "SRC %s", diag.call.source);
			displayPrintAt(2, 83, line, FONT_SIZE_1);
			snprintf(line, sizeof(line), "DST %s", diag.call.destination);
			displayPrintAt(2, 93, line, FONT_SIZE_1);
			bool live = diag.call.active && ticksGetMillis() - diag.call.lastFrameMs < YSF_CALL_IDLE_MS;
			snprintf(line, sizeof(line), "DN %lu sync %u %s", (unsigned long)diag.dnBlocks,
					(unsigned)diag.syncErrors, live ? "RX" : "last");
			displayPrintAt(2, 103, line, FONT_SIZE_1);
		}
	}
#if defined(ENABLE_C4FM_RX_AUDIO)
	displayPrintAt(2, 117, "#: Audio  RED: Exit", FONT_SIZE_1);
#else
	displayPrintAt(2, 117, "RED: Exit", FONT_SIZE_1);
#endif
	displayRender();
}

static void onExit(void *unused)
{
	(void)unused;
	ysfDiagnosticEnd();
}

menuStatus_t menuC4fmRx(uiEvent_t *ev, bool isFirstRun)
{
	if (isFirstRun)
	{
		menuDataGlobal.numItems = 0;
		menuSystemRegisterExitCallback(onExit, NULL);
		(void)begin();
		diag.nextDraw = ev->time + 250U;
		draw();
	}
	else if (ev->hasEvent && KEYCHECK_SHORTUP(ev->keys, KEY_RED))
	{
		if (!ysfDiagnosticLeave())
		{
			draw();
		}
	}
#if defined(ENABLE_C4FM_RX_AUDIO)
	else if (diag.active && ev->hasEvent && KEYCHECK_SHORTUP(ev->keys, KEY_HASH))
	{
		diag.showAudio = !diag.showAudio;
		draw();
	}
#endif
	else if ((int32_t)(ev->time - diag.nextDraw) >= 0)
	{
		diag.nextDraw = ev->time + 250U;
		draw();
	}
	return MENU_STATUS_SUCCESS;
}
#endif
