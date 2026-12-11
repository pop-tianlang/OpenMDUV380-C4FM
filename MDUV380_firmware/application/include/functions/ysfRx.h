/* Experimental Yaesu System Fusion framing and receive DSP. See README-C4FM.md. */
#ifndef OPENGD77_YSF_RX_H
#define OPENGD77_YSF_RX_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define YSF_FRAME_BYTES 120U
#define YSF_FRAME_BITS (YSF_FRAME_BYTES * 8U)
#define YSF_SYNC_BYTES 5U
#define YSF_RX_SAMPLE_RATE 8000U
#define YSF_DN_VOICE_BLOCKS 5U
#define YSF_DN_VOICE_BYTES 7U

#define YSF_FI_HEADER 0U
#define YSF_FI_COMMUNICATIONS 1U
#define YSF_FI_TERMINATOR 2U
#define YSF_DT_DN 2U
#define YSF_CALL_IDLE_MS 400U

/* Buffers are on-air order, MSB first. Soft values are positive for 1. */
typedef struct
{
	uint8_t fi, cs, cm, bn, bt, fn, ft, dt, dgId;
	uint8_t fichGolayCorrections;
	bool csd1Valid, csd2Valid, dchValid, dnVoicePresent;
	uint8_t csd1[20], csd2[20], dch[10];
	/* Packed 49 parameters per 20 ms, remaining 7 bits zero. No voice CRC. */
	uint8_t dnVoice[YSF_DN_VOICE_BLOCKS][YSF_DN_VOICE_BYTES];
	uint8_t dnTripletsDisagreed;
} ysfDecodedFrame_t;

/* Returns true for a valid sync/FICH. CSD/DCH validity is reported separately.
 * soft can be NULL for hard bits. Other pointers must not be NULL or overlap. */
bool ysfDecodeFrame(const uint8_t frame[YSF_FRAME_BYTES],
		const int8_t soft[YSF_FRAME_BITS], ysfDecodedFrame_t *decoded);

/* Protocol encoders with no radio I/O. Supply four FICH field bytes before
 * CRC, and a separate output buffer. The header encoder also accepts a
 * terminator. The voice encoder consumes five packed 49-bit AMBE+2 blocks. */
bool ysfEncodeDnHeader(uint8_t frame[YSF_FRAME_BYTES], const uint8_t fich[4],
		const uint8_t csd1[20], const uint8_t csd2[20]);
bool ysfEncodeDnVoice(uint8_t frame[YSF_FRAME_BYTES], const uint8_t fich[4],
		const uint8_t dch[10], const uint8_t voice[YSF_DN_VOICE_BLOCKS][YSF_DN_VOICE_BYTES]);

typedef struct
{
	char source[11], destination[11];
	uint8_t dgId, dt;
	uint32_t lastFrameMs;
	bool active;
} ysfCall_t;

/* Reset on loss of PCM continuity. Only update after ysfDecodeFrame succeeds.
 * The last names remain readable after a terminator, with active cleared. */
void ysfCallReset(ysfCall_t *call);
void ysfCallUpdate(ysfCall_t *call, const ysfDecodedFrame_t *frame, uint32_t nowMs);

typedef void (*ysfRxFrameCallback_t)(void *context, const uint8_t frame[YSF_FRAME_BYTES],
		const int8_t soft[YSF_FRAME_BITS], uint8_t syncErrors);

/* Caller owns state; one non-reentrant stream per instance. No dynamic memory. */
typedef struct
{
	int16_t input[14];
	int16_t history[100];
	uint8_t historyPos, historyFill;
	uint8_t searchRemaining, untilSymbol, syncErrors;
	uint16_t rawBit;
	uint32_t bestScore;
	int16_t gain, center;
	uint8_t frame[YSF_FRAME_BYTES];
	int8_t soft[YSF_FRAME_BITS];
} ysfRx_t;

/* Reset on retune or any missing PCM samples. Callback buffers are borrowed. */
void ysfRxReset(ysfRx_t *rx);
void ysfRxPush(ysfRx_t *rx, const int16_t *samples, size_t count,
		ysfRxFrameCallback_t callback, void *context);

#endif
