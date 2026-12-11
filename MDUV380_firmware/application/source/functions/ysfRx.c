/* Experimental streaming 8 kHz discriminator receiver; no radio dependencies. */
#include "functions/ysfRx.h"

#include <string.h>

#define HISTORY_SAMPLES 100U
#define SAMPLES_PER_SYMBOL 5U
#define SYNC_SYMBOLS 20U
#define SYNC_LEVEL_SUM 12
#define SYNC_VAR_X20 2336U
#define MIN_GAIN 12

/* RRC alpha 0.2, length 41 at 24 kHz, DC-normalized interpolation by 3.
 * Q14. Coefficients can be reproduced by tests/c4fm/make_vectors.py. */
static const int16_t rrc[3][14] = {
	{272, -495, 76, 982, -1452, -522, 7611, 9706, 1806, -2059, 463, 616, -574, 70},
	{70, -574, 616, 463, -2059, 1806, 9706, 7611, -522, -1452, 982, 76, -495, 272},
	{-230, -375, 997, -457, -1833, 4738, 10473, 4738, -1833, -457, 997, -375, -230, 0}
};
/* The 20 dibits D471C9634D mapped to the discriminator levels. */
static const int8_t syncLevel[SYNC_SYMBOLS] = {
	-3, 3, 3, 1, 3, -3, 1, 3, -3, 1, -1, 3, 3, -1, 1, -3, 3, 1, -3, 3
};

void ysfRxReset(ysfRx_t *rx)
{
	memset(rx, 0, sizeof(*rx));
}

static int16_t limitSample(int32_t value)
{
	if (value < INT16_MIN)
	{
		return INT16_MIN;
	}
	if (value > INT16_MAX)
	{
		return INT16_MAX;
	}
	return (int16_t)value;
}

static int8_t clipSoft(int32_t value)
{
	if (value < -127)
	{
		return -127;
	}
	if (value > 127)
	{
		return 127;
	}
	return (int8_t)value;
}

static unsigned getDibit(int sample, int gain, int center, int8_t *soft)
{
	int offset = sample - center;
	if (gain < 0)
	{
		gain = -gain;
		offset = -offset;
	}
	int magnitude = (offset < 0) ? -offset : offset;
	int innerOuter = magnitude - 2 * gain;
	soft[0] = clipSoft(-32 * offset / gain);
	soft[1] = clipSoft(32 * innerOuter / gain);
	return ((offset < 0) ? 2U : 0U) | ((innerOuter > 0) ? 1U : 0U);
}

static unsigned stepHistory(unsigned pos)
{
	return (pos >= SAMPLES_PER_SYMBOL) ? pos - SAMPLES_PER_SYMBOL : pos + HISTORY_SAMPLES - SAMPLES_PER_SYMBOL;
}

static void searchSync(ysfRx_t *rx, unsigned newest)
{
	int32_t sum = 0, dot = 0;
	uint64_t sumSq = 0;
	unsigned pos = newest;
	for (unsigned i = SYNC_SYMBOLS; i-- > 0U; )
	{
		int32_t x = rx->history[pos];
		sum += x;
		dot += x * syncLevel[i];
		sumSq += (uint32_t)(x * x);
		pos = stepHistory(pos);
	}
	int32_t covariance = (int32_t)SYNC_SYMBOLS * dot - SYNC_LEVEL_SUM * sum;
	int gain = covariance / (int32_t)SYNC_VAR_X20;
	if (gain > -MIN_GAIN && gain < MIN_GAIN)
	{
		return;
	}
	uint64_t energy = SYNC_SYMBOLS * sumSq - (uint64_t)((int64_t)sum * sum);
	uint64_t corrSq = (uint64_t)((int64_t)covariance * covariance);
	/* Normalized correlation squared >= 5/8, either discriminator polarity. */
	if (energy == 0 || corrSq * 8U < energy * (SYNC_VAR_X20 * 5U))
	{
		return;
	}
	uint32_t score = (uint32_t)(corrSq / energy);
	if (rx->searchRemaining != 0U && score <= rx->bestScore)
	{
		return;
	}
	int center = (sum - SYNC_LEVEL_SUM * gain) / (int32_t)SYNC_SYMBOLS;
	uint8_t bits[YSF_SYNC_BYTES] = {0};
	int8_t soft[2U * SYNC_SYMBOLS];
	unsigned errors = 0;
	pos = newest;
	for (unsigned i = SYNC_SYMBOLS; i-- > 0U; )
	{
		int level = syncLevel[i];
		unsigned expected = ((level < 0) ? 2U : 0U) | ((level > 1 || level < -1) ? 1U : 0U);
		unsigned dibit = getDibit(rx->history[pos], gain, center, soft + i * 2U);
		unsigned mismatch = dibit ^ expected;
		errors += (mismatch & 1U) + (mismatch >> 1U);
		bits[i / 4U] |= (uint8_t)(dibit << (6U - 2U * (i % 4U)));
		pos = stepHistory(pos);
	}
	if (errors > 4U)
	{
		return;
	}
	if (rx->searchRemaining == 0U)
	{
		/* Compare all five sampling phases, then continue from the best. */
		rx->searchRemaining = SAMPLES_PER_SYMBOL;
	}
	rx->bestScore = score;
	rx->untilSymbol = SAMPLES_PER_SYMBOL;
	rx->gain = (int16_t)gain;
	rx->center = limitSample(center);
	rx->syncErrors = (uint8_t)errors;
	memcpy(rx->frame, bits, sizeof(bits));
	memcpy(rx->soft, soft, sizeof(soft));
}

static void push24k(ysfRx_t *rx, int16_t x, ysfRxFrameCallback_t callback, void *context)
{
	unsigned newest = rx->historyPos;
	rx->history[newest] = x;
	rx->historyPos = (uint8_t)((newest + 1U == HISTORY_SAMPLES) ? 0U : newest + 1U);
	if (rx->historyFill < HISTORY_SAMPLES)
	{
		++rx->historyFill;
		return;
	}
	if (rx->rawBit != 0U)
	{
		if (--rx->untilSymbol != 0U)
		{
			return;
		}
		rx->untilSymbol = SAMPLES_PER_SYMBOL;
		unsigned bit = rx->rawBit;
		uint8_t dibit = (uint8_t)getDibit(x, rx->gain, rx->center, rx->soft + bit);
		if (bit % 8U == 0U)
		{
			rx->frame[bit / 8U] = 0;
		}
		rx->frame[bit / 8U] |= (uint8_t)(dibit << (6U - bit % 8U));
		rx->rawBit += 2U;
		if (rx->rawBit == YSF_FRAME_BITS)
		{
			rx->rawBit = 0;
			callback(context, rx->frame, rx->soft, rx->syncErrors);
		}
		return;
	}
	if (rx->searchRemaining != 0U)
	{
		--rx->untilSymbol;
	}
	searchSync(rx, newest);
	if (rx->searchRemaining != 0U && --rx->searchRemaining == 0U)
	{
		rx->rawBit = YSF_SYNC_BYTES * 8U;
	}
}

void ysfRxPush(ysfRx_t *rx, const int16_t *samples, size_t count,
		ysfRxFrameCallback_t callback, void *context)
{
	for (size_t n = 0; n < count; ++n)
	{
		memmove(rx->input + 1, rx->input, 13U * sizeof(rx->input[0]));
		rx->input[0] = samples[n];
		for (unsigned phase = 0; phase < 3U; ++phase)
		{
			int32_t filtered = 0;
			for (unsigned tap = 0; tap < 14U; ++tap)
			{
				filtered += rx->input[tap] * rrc[phase][tap];
			}
			filtered += (filtered < 0) ? -8192 : 8192;
			push24k(rx, limitSample(filtered / 16384), callback, context);
		}
	}
}
