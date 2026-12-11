/* Optional MD-UV380 DN voice playback. Main task produces, beep task feeds. */
#ifndef OPENGD77_YSF_AUDIO_H
#define OPENGD77_YSF_AUDIO_H

#if defined(ENABLE_C4FM_RX_AUDIO)
#if !defined(ENABLE_C4FM_RX_DIAGNOSTICS) || !defined(PLATFORM_MDUV380) || defined(PLATFORM_VARIANT_UV380_PLUS_10W)
#error C4FM RX audio requires the standard MD-UV380 RX diagnostics target
#endif
#include "functions/ysfRx.h"

typedef struct
{
	uint32_t frames, drops, underruns, ioErrors, maxDecodeMs, fifoWrites;
	bool codecAvailable;
} ysfAudioStats_t;

/* Begin/end and frame callbacks run in the application task with normal
 * DMR, voice prompts, beeps, hotspot and CPS traffic suspended. */
void ysfAudioBegin(void);
bool ysfAudioEnd(void);
/* Seal this decoder epoch without discarding accepted speech. */
void ysfAudioFinishStream(void);
void ysfAudioEnqueue(const uint8_t voice[YSF_DN_VOICE_BLOCKS][YSF_DN_VOICE_BYTES]);
void ysfAudioDecodeNext(void);
ysfAudioStats_t ysfAudioStats(void);

/* Called from the existing higher-priority beep task. Returns true while
 * the diagnostic owns the speaker FIFO, including during idle intervals. */
bool ysfAudioPump(uint32_t now);
#endif

#endif
