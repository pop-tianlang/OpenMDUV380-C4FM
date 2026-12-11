/* DN PCM playout through the HR-C6000 prompt DAC in FM-copy mode. */
#include "functions/ysfAudio.h"

#if defined(ENABLE_C4FM_RX_AUDIO)
#include <string.h>
#include "dmr_codec/codec.h"
#include "functions/sound.h"
#include "functions/ticks.h"
#include "interfaces/hr-c6000_spi.h"

#define SYSTEM_PAGE 4U
#define PROMPT_PAGE 3U
#define PROMPT_CONTROL 0x06U
#define PROMPT_ENABLE 0x02U
#define PROMPT_STATUS 0x88U
#define PROMPT_BUSY 0x01U
#define CHUNK_SAMPLES 32U
#define CHUNK_BYTES (CHUNK_SAMPLES * 2U)
#define AMBE_SAMPLES 160U
#define CHUNKS_PER_FRAME (YSF_DN_VOICE_BLOCKS * AMBE_SAMPLES / CHUNK_SAMPLES)
#define RING_CHUNKS (sizeof(audioAndHotspotDataBuffer) / CHUNK_BYTES)
#define PRIME_CHUNKS (2U * CHUNKS_PER_FRAME)
#define PRIME_WAIT_MS 155U
#define FIFO_TAIL_MS 10U
#define FIFO_STALL_MS 32U

_Static_assert(AMBE_SAMPLES % CHUNK_SAMPLES == 0U, "AMBE block must fill whole chunks");
_Static_assert(RING_CHUNKS > PRIME_CHUNKS && RING_CHUNKS <= UINT8_MAX, "unexpected audio ring capacity");

/* Same-core, single producer and consumer. The main task publishes a whole
 * frame in one critical section after writing its samples. The beep task
 * cannot be preempted by the main task. */
static struct
{
	volatile bool owned, faulted, ending;
	bool restorePending, playing;
	bool resetAtNextFrame, pendingReset; /* Main task only. */
	uint8_t promptOff;
	volatile uint8_t read, write;
	uint8_t voice[YSF_DN_VOICE_BLOCKS][YSF_DN_VOICE_BYTES];
	unsigned block, pendingWrite;
	bool pending;
	uint32_t primeSince, lastWrite, decodeMs;
	ysfAudioStats_t stats;
} audio;

static volatile uint8_t *chunkData(unsigned index)
{
	return (volatile uint8_t *)&audioAndHotspotDataBuffer + index * CHUNK_BYTES;
}

static unsigned usedChunks(void)
{
	unsigned read = audio.read;
	return (audio.write + RING_CHUNKS - read) % RING_CHUNKS;
}

static bool setPrompt(uint8_t value)
{
	return SPI0WritePageRegByte(SYSTEM_PAGE, PROMPT_CONTROL, value) == kStatus_Success;
}

static bool closePrompt(void)
{
	audioAmpDisable(AUDIO_AMP_CHANNEL_RF);
	audio.playing = false;
	if (audio.restorePending && !setPrompt(audio.promptOff))
	{
		++audio.stats.ioErrors;
		audio.faulted = true;
		return false;
	}
	return true;
}

void ysfAudioBegin(void)
{
	memset(&audio, 0, sizeof(audio));
	audio.stats.codecAvailable = codecIsAvailable();
	uint8_t reg;
	if (SPI0ReadPageRegByte(SYSTEM_PAGE, PROMPT_CONTROL, &reg) != kStatus_Success)
	{
		++audio.stats.ioErrors;
		audio.faulted = true;
	}
	else
	{
		/* The caller stopped the melody and voice prompts. Keep prompt mode
		 * off until there is buffered speech and restore it off on exit. */
		audio.promptOff = reg & (uint8_t)~PROMPT_ENABLE;
		audio.restorePending = true;
		(void)closePrompt();
	}
	if (audio.stats.codecAvailable)
	{
		codecInitInternalBuffers();
	}
	taskENTER_CRITICAL();
	audio.owned = true;
	taskEXIT_CRITICAL();
}

bool ysfAudioEnd(void)
{
	if (!audio.owned && !audio.restorePending)
	{
		return true;
	}
	taskENTER_CRITICAL();
	bool ok = closePrompt();
	/* On a failed close keep the (faulted) beep-task guard until retry. */
	audio.owned = !ok;
	audio.restorePending = !ok;
	audio.read = audio.write = 0U;
	audio.pending = false;
	soundInit();
	taskEXIT_CRITICAL();
	return ok;
}

void ysfAudioFinishStream(void)
{
	if (!audio.owned)
	{
		return;
	}
	/* Keep the accepted compressed frame, published PCM, and DAC tail.
	 * Reset codec history only before decoding the next epoch's first frame. */
	audio.resetAtNextFrame = true;
	taskENTER_CRITICAL();
	audio.ending = true;
	taskEXIT_CRITICAL();
}

void ysfAudioEnqueue(const uint8_t voice[YSF_DN_VOICE_BLOCKS][YSF_DN_VOICE_BYTES])
{
	if (!audio.owned || !audio.stats.codecAvailable || audio.faulted)
	{
		return;
	}
	if (audio.pending || usedChunks() + CHUNKS_PER_FRAME >= RING_CHUNKS)
	{
		++audio.stats.drops;
		return;
	}
	memcpy(audio.voice, voice, sizeof(audio.voice));
	audio.block = 0U;
	audio.pendingWrite = audio.write;
	audio.decodeMs = 0U;
	audio.pendingReset = audio.resetAtNextFrame;
	audio.resetAtNextFrame = false;
	audio.pending = true;
}

void ysfAudioDecodeNext(void)
{
	if (!audio.owned || !audio.pending || audio.faulted)
	{
		return;
	}
	uint32_t start = ticksGetMillis();
	if (audio.block == 0U && audio.pendingReset)
	{
		codecInitInternalBuffers();
	}
	int16_t pcm[AMBE_SAMPLES];
	if (!codecDecodeDnBlock(audio.voice[audio.block], pcm))
	{
		audio.stats.codecAvailable = false;
		++audio.stats.drops;
		audio.pending = false;
		return;
	}
	for (unsigned i = 0; i < AMBE_SAMPLES; i += CHUNK_SAMPLES)
	{
		volatile uint8_t *wire = chunkData(audio.pendingWrite);
		for (unsigned j = 0; j < CHUNK_SAMPLES; ++j)
		{
			uint16_t value = (uint16_t)pcm[i + j];
			wire[2U * j] = (uint8_t)(value >> 8U);
			wire[2U * j + 1U] = (uint8_t)value;
		}
		audio.pendingWrite = (audio.pendingWrite + 1U) % RING_CHUNKS;
	}
	uint32_t now = ticksGetMillis();
	audio.decodeMs += now - start;
	if (++audio.block < YSF_DN_VOICE_BLOCKS)
	{
		return;
	}
	audio.pending = false;
	taskENTER_CRITICAL();
	if (audio.pendingReset && !audio.resetAtNextFrame)
	{
		/* Clear the sealed state only when an open successor has published
		 * PCM. A short call sealed mid-decode must still play promptly. */
		audio.ending = false;
	}
	if (audio.read == audio.write)
	{
		audio.primeSince = now;
	}
	audio.write = (uint8_t)audio.pendingWrite;
	++audio.stats.frames;
	if (audio.decodeMs > audio.stats.maxDecodeMs)
	{
		audio.stats.maxDecodeMs = audio.decodeMs;
	}
	taskEXIT_CRITICAL();
}

ysfAudioStats_t ysfAudioStats(void)
{
	taskENTER_CRITICAL();
	ysfAudioStats_t stats = audio.stats;
	taskEXIT_CRITICAL();
	return stats;
}

bool ysfAudioPump(uint32_t now)
{
	if (!audio.owned)
	{
		return false;
	}
	if (audio.faulted)
	{
		return true;
	}
	unsigned queued = usedChunks();
	if (queued == 0U)
	{
		if (audio.playing && now - audio.lastWrite >= FIFO_TAIL_MS)
		{
			if (!audio.ending)
			{
				++audio.stats.underruns;
			}
			(void)closePrompt();
		}
		return true;
	}
	if (!audio.playing)
	{
		if (queued < PRIME_CHUNKS && !audio.ending && now - audio.primeSince < PRIME_WAIT_MS)
		{
			return true;
		}
		if (!setPrompt(audio.promptOff | PROMPT_ENABLE))
		{
			++audio.stats.ioErrors;
			if (now - audio.primeSince >= PRIME_WAIT_MS + FIFO_STALL_MS)
			{
				audio.faulted = true;
				(void)closePrompt();
			}
			return true;
		}
		audio.playing = true;
		audio.lastWrite = now;
	}

	/* The chip documents a 32-sample transfer when status bit 0 is clear.
	 * At most two writes per tick fill its 64-sample FIFO. */
	for (unsigned i = 0; i < 2U && audio.read != audio.write; ++i)
	{
		uint8_t status;
		if (SPI0ReadPageRegByte(SYSTEM_PAGE, PROMPT_STATUS, &status) != kStatus_Success)
		{
			++audio.stats.ioErrors;
			break;
		}
		if ((status & PROMPT_BUSY) != 0U)
		{
			break;
		}
		uint8_t wire[CHUNK_BYTES];
		const volatile uint8_t *chunk = chunkData(audio.read);
		for (unsigned j = 0; j < CHUNK_BYTES; ++j)
		{
			wire[j] = chunk[j];
		}
		if (SPI0WritePageRegByteArray(PROMPT_PAGE, 0U, wire, sizeof(wire)) != kStatus_Success)
		{
			++audio.stats.ioErrors;
			break;
		}
		audio.read = (uint8_t)((audio.read + 1U) % RING_CHUNKS);
		audio.lastWrite = now;
		++audio.stats.fifoWrites;
		audioAmpEnable(AUDIO_AMP_CHANNEL_RF);
	}
	if (now - audio.lastWrite >= FIFO_STALL_MS)
	{
		++audio.stats.ioErrors;
		audio.faulted = true;
		(void)closePrompt();
	}
	return true;
}
#endif
