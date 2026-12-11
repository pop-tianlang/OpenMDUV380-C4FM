/* Experimental YSF frame decoder, implemented from documented wire formats. */
#include "functions/ysfRx.h"

#include <string.h>

#define FICH_BITS 200U
#define PAYLOAD_START (YSF_SYNC_BYTES * 8U + FICH_BITS)
#define PAYLOAD_BLOCK_BITS 144U
#define VITERBI_STATES 16U
#define MAX_CODE_STEPS 180U

static const uint8_t syncWord[YSF_SYNC_BYTES] = {0xd4, 0x71, 0xc9, 0x63, 0x4d};
static const uint8_t whitening[20] = {0x93, 0xd7, 0x51, 0x21, 0x9c, 0x2f, 0x6c, 0xd0,
	0xef, 0x0f, 0xf8, 0x3d, 0xf1, 0x73, 0x20, 0x94, 0xed, 0x1e, 0x7c, 0xd8};

typedef struct
{
	const uint8_t *bits;
	const int8_t *soft;
} frameBits_t;

static unsigned bitAt(const uint8_t *bytes, unsigned bit)
{
	return (bytes[bit / 8U] >> (7U - bit % 8U)) & 1U;
}

static void setBit(uint8_t *bytes, unsigned bit)
{
	bytes[bit / 8U] |= (uint8_t)(0x80U >> (bit % 8U));
}

static int confidence(frameBits_t frame, unsigned bit)
{
	if (frame.soft != NULL)
	{
		return frame.soft[bit];
	}
	return bitAt(frame.bits, bit) ? 32 : -32;
}

static unsigned parity(uint32_t x)
{
	x ^= x >> 16U;
	x ^= x >> 8U;
	x ^= x >> 4U;
	return (0x6996U >> (x & 15U)) & 1U;
}

/* The wire transpose is 20 columns of dibits and either 5 or 9 rows.
 * For CSD/DCH, each row on the wire also carries data from other channels. */
static unsigned dibitOffset(unsigned step, unsigned rows, unsigned width, unsigned start)
{
	unsigned serial = ((step % rows) * 20U + step / rows) * 2U;
	if (width == 0U)
	{
		return start + serial;
	}
	return start + (serial / width) * PAYLOAD_BLOCK_BITS + serial % width;
}

static int metric(unsigned reg, int a, int b)
{
	return (parity(reg & 0x19U) ? a : -a) + (parity(reg & 0x17U) ? b : -b);
}

static void decodeConvolution(frameBits_t frame, unsigned start, unsigned width, unsigned rows,
		uint8_t *out)
{
	const unsigned steps = 20U * rows;
	int32_t score[2][VITERBI_STATES];
	uint16_t survivors[MAX_CODE_STEPS];
	for (unsigned s = 0; s < VITERBI_STATES; ++s)
	{
		score[0][s] = (s == 0U) ? 0 : -1000000;
	}
	for (unsigned t = 0; t < steps; ++t)
	{
		unsigned bit = dibitOffset(t, rows, width, start);
		int a = confidence(frame, bit), b = confidence(frame, bit + 1U);
		int32_t *old = score[t % 2U], *next = score[(t + 1U) % 2U];
		uint16_t path = 0;
		for (unsigned s = 0; s < VITERBI_STATES; ++s)
		{
			unsigned lowState = s >> 1U;
			int32_t low = old[lowState] + metric(s, a, b);
			int32_t high = old[lowState | 8U] + metric(s | 16U, a, b);
			if (high > low)
			{
				path |= (uint16_t)(1U << s);
				next[s] = high;
			}
			else
			{
				next[s] = low;
			}
		}
		survivors[t] = path;
	}
	/* Four zero tail bits force final encoder state to zero. */
	memset(out, 0, (steps - 4U) / 8U);
	unsigned state = 0;
	for (unsigned t = steps; t-- > 0U; )
	{
		if (t < steps - 4U && (state & 1U) != 0U)
		{
			setBit(out, t);
		}
		state = (state >> 1U) | (((survivors[t] >> state) & 1U) << 3U);
	}
}

static uint16_t golaySyndrome(uint32_t word)
{
	/* Extended systematic Golay: cyclic (23,12) code with an even parity bit. */
	uint32_t rem = word >> 1U;
	for (unsigned s = 12; s-- > 0U; )
	{
		if ((rem & (1U << (s + 11U))) != 0U)
		{
			rem ^= 0xc75U << s;
		}
	}
	return (uint16_t)((rem << 1U) | parity(word));
}

static bool correctGolay(uint32_t *word, uint8_t *corrections)
{
	const uint16_t check = golaySyndrome(*word);
	if (check == 0U)
	{
		return true;
	}
	uint16_t column[24];
	for (unsigned i = 0; i < 24U; ++i)
	{
		column[i] = golaySyndrome(1UL << i);
	}
	/* Distance 8 makes any matching pattern of at most 3 errors unique. */
	for (unsigned i = 0; i < 24U; ++i)
	{
		uint16_t tail = check ^ column[i];
		if (tail == 0U)
		{
			*word ^= 1UL << i;
			*corrections += 1U;
			return true;
		}
		for (unsigned j = i + 1U; j < 24U; ++j)
		{
			uint16_t last = tail ^ column[j];
			if (last == 0U)
			{
				*word ^= (1UL << i) | (1UL << j);
				*corrections += 2U;
				return true;
			}
			for (unsigned k = j + 1U; k < 24U; ++k)
			{
				if (last == column[k])
				{
					*word ^= (1UL << i) | (1UL << j) | (1UL << k);
					*corrections += 3U;
					return true;
				}
			}
		}
	}
	return false;
}

static uint16_t crcValue(const uint8_t *bytes, unsigned count)
{
	uint32_t crc = 0;
	for (unsigned i = 0; i < count; ++i)
	{
		crc ^= (uint32_t)bytes[i] << 8U;
		for (unsigned b = 0; b < 8U; ++b)
		{
			crc = ((crc << 1U) ^ ((crc & 0x8000U) ? 0x1021U : 0U)) & 0xffffU;
		}
	}
	return (uint16_t)(crc ^ 0xffffU);
}

static bool crcOk(const uint8_t *bytes, unsigned count)
{
	return crcValue(bytes, count) == (((uint32_t)bytes[count] << 8U) | bytes[count + 1U]);
}

static bool decodeFich(frameBits_t frame, ysfDecodedFrame_t *out)
{
	uint8_t code[12], data[6];
	decodeConvolution(frame, YSF_SYNC_BYTES * 8U, 0, 5, code);
	for (unsigned pair = 0; pair < 2U; ++pair)
	{
		uint32_t word[2];
		for (unsigned k = 0; k < 2U; ++k)
		{
			const uint8_t *b = code + 6U * pair + 3U * k;
			word[k] = ((uint32_t)b[0] << 16U) | ((uint32_t)b[1] << 8U) | b[2];
			if (!correctGolay(&word[k], &out->fichGolayCorrections))
			{
				return false;
			}
		}
		uint32_t bits = ((word[0] >> 12U) << 12U) | (word[1] >> 12U);
		data[3U * pair] = (uint8_t)(bits >> 16U);
		data[3U * pair + 1U] = (uint8_t)(bits >> 8U);
		data[3U * pair + 2U] = (uint8_t)bits;
	}
	if (!crcOk(data, 4))
	{
		return false;
	}
	out->fi = data[0] >> 6U;
	out->cs = (data[0] >> 4U) & 3U;
	out->cm = (data[0] >> 2U) & 3U;
	out->bn = data[0] & 3U;
	out->bt = data[1] >> 6U;
	out->fn = (data[1] >> 3U) & 7U;
	out->ft = data[1] & 7U;
	out->dt = data[2] & 3U;
	out->dgId = data[3] & 0x7fU;
	return true;
}

static bool decodeData(frameBits_t frame, unsigned start, unsigned width, unsigned rows, uint8_t *out)
{
	uint8_t bytes[22];
	unsigned len = (rows * 20U - 4U) / 8U - 2U;
	decodeConvolution(frame, start, width, rows, bytes);
	if (!crcOk(bytes, len))
	{
		return false;
	}
	for (unsigned i = 0; i < len; ++i)
	{
		out[i] = bytes[i] ^ whitening[i];
	}
	return true;
}

static int voiceBit(frameBits_t frame, unsigned start, unsigned bit)
{
	unsigned wire = 4U * (bit % 26U) + bit / 26U;
	int value = confidence(frame, start + wire);
	return bitAt(whitening, bit) ? -value : value;
}

static void decodeDnVoice(frameBits_t frame, ysfDecodedFrame_t *out)
{
	for (unsigned block = 0; block < YSF_DN_VOICE_BLOCKS; ++block)
	{
		unsigned start = PAYLOAD_START + block * PAYLOAD_BLOCK_BITS + 40U;
		for (unsigned bit = 0; bit < 49U; ++bit)
		{
			int vote;
			if (bit < 27U)
			{
				int a = voiceBit(frame, start, bit * 3U);
				int b = voiceBit(frame, start, bit * 3U + 1U);
				int c = voiceBit(frame, start, bit * 3U + 2U);
				vote = a + b + c;
				if ((a > 0) != (b > 0) || (a > 0) != (c > 0))
				{
					++out->dnTripletsDisagreed;
				}
			}
			else
			{
				vote = voiceBit(frame, start, 81U + bit - 27U);
			}
			if (vote > 0)
			{
				setBit(out->dnVoice[block], bit);
			}
		}
	}
	out->dnVoicePresent = true;
}

bool ysfDecodeFrame(const uint8_t frame[YSF_FRAME_BYTES], const int8_t soft[YSF_FRAME_BITS],
		ysfDecodedFrame_t *decoded)
{
	unsigned syncErrors = 0;
	for (unsigned i = 0; i < YSF_SYNC_BYTES * 8U; ++i)
	{
		syncErrors += bitAt(frame, i) != bitAt(syncWord, i);
	}
	memset(decoded, 0, sizeof(*decoded));
	frameBits_t stream = {frame, soft};
	if (syncErrors > 4U || !decodeFich(stream, decoded))
	{
		return false;
	}
	if (decoded->fi == YSF_FI_HEADER || decoded->fi == YSF_FI_TERMINATOR)
	{
		decoded->csd1Valid = decodeData(stream, PAYLOAD_START, 72, 9, decoded->csd1);
		decoded->csd2Valid = decodeData(stream, PAYLOAD_START + 72U, 72, 9, decoded->csd2);
	}
	else if (decoded->fi == YSF_FI_COMMUNICATIONS && decoded->dt == YSF_DT_DN)
	{
		decoded->dchValid = decodeData(stream, PAYLOAD_START, 40, 5, decoded->dch);
		decodeDnVoice(stream, decoded);
	}
	return true;
}

static void appendCrc(uint8_t *data, unsigned length)
{
	uint16_t crc = crcValue(data, length);
	data[length] = (uint8_t)(crc >> 8U);
	data[length + 1U] = (uint8_t)crc;
}

static void encodeConvolution(uint8_t *frame, unsigned start, unsigned width,
		unsigned rows, const uint8_t *data)
{
	unsigned reg = 0U;
	unsigned steps = 20U * rows;
	for (unsigned step = 0; step < steps; ++step)
	{
		unsigned input = step < steps - 4U ? bitAt(data, step) : 0U;
		reg = ((reg << 1U) | input) & 31U;
		unsigned bit = dibitOffset(step, rows, width, start);
		if (parity(reg & 0x19U)) setBit(frame, bit);
		if (parity(reg & 0x17U)) setBit(frame, bit + 1U);
	}
}

static void startFrame(uint8_t *frame, const uint8_t fich[4])
{
	uint8_t data[6], golay[12];
	memset(frame, 0, YSF_FRAME_BYTES);
	memcpy(frame, syncWord, sizeof(syncWord));
	memcpy(data, fich, 4U);
	appendCrc(data, 4U);
	for (unsigned pair = 0; pair < 2U; ++pair)
	{
		for (unsigned side = 0; side < 2U; ++side)
		{
			unsigned firstBit = 24U * pair + 12U * side;
			uint32_t word = 0;
			for (unsigned i = 0; i < 12U; ++i)
			{
				word = (word << 1U) | bitAt(data, firstBit + i);
			}
			word <<= 12U;
			word |= golaySyndrome(word) & 0xffeU;
			word |= parity(word);
			unsigned index = 6U * pair + 3U * side;
			golay[index] = (uint8_t)(word >> 16U);
			golay[index + 1U] = (uint8_t)(word >> 8U);
			golay[index + 2U] = (uint8_t)word;
		}
	}
	encodeConvolution(frame, sizeof(syncWord) * 8U, 0U, 5U, golay);
}

static void encodeData(uint8_t *frame, unsigned start, unsigned width, unsigned rows,
		const uint8_t *source, unsigned length)
{
	uint8_t whitened[22];
	for (unsigned i = 0; i < length; ++i)
	{
		whitened[i] = source[i] ^ whitening[i];
	}
	appendCrc(whitened, length);
	encodeConvolution(frame, start, width, rows, whitened);
}

bool ysfEncodeDnHeader(uint8_t frame[YSF_FRAME_BYTES], const uint8_t fich[4],
		const uint8_t csd1[20], const uint8_t csd2[20])
{
	unsigned fi = fich[0] >> 6U;
	if ((fi != YSF_FI_HEADER && fi != YSF_FI_TERMINATOR) || (fich[2] & 3U) != YSF_DT_DN)
	{
		return false;
	}
	startFrame(frame, fich);
	encodeData(frame, PAYLOAD_START, 72U, 9U, csd1, 20U);
	encodeData(frame, PAYLOAD_START + 72U, 72U, 9U, csd2, 20U);
	return true;
}

bool ysfEncodeDnVoice(uint8_t frame[YSF_FRAME_BYTES], const uint8_t fich[4],
		const uint8_t dch[10], const uint8_t voice[YSF_DN_VOICE_BLOCKS][YSF_DN_VOICE_BYTES])
{
	if (fich[0] >> 6U != YSF_FI_COMMUNICATIONS || (fich[2] & 3U) != YSF_DT_DN)
	{
		return false;
	}
	startFrame(frame, fich);
	encodeData(frame, PAYLOAD_START, 40U, 5U, dch, 10U);
	for (unsigned block = 0; block < YSF_DN_VOICE_BLOCKS; ++block)
	{
		unsigned start = PAYLOAD_START + block * PAYLOAD_BLOCK_BITS + 40U;
		for (unsigned i = 0; i < 104U; ++i)
		{
			unsigned bit = i == 103U ? 0U : bitAt(voice[block], i < 81U ? i / 3U : i - 54U);
			if (bit ^ bitAt(whitening, i))
			{
				setBit(frame, start + 4U * (i % 26U) + i / 26U);
			}
		}
	}
	return true;
}

void ysfCallReset(ysfCall_t *call)
{
	memset(call, 0, sizeof(*call));
}

static void saveCallsign(char out[11], const uint8_t field[10])
{
	char text[10];
	size_t length = 0;
	for (size_t i = 0; i < sizeof(text); ++i)
	{
		text[i] = (field[i] >= 32U && field[i] <= 126U) ? (char)field[i] : ' ';
		if (text[i] != ' ')
		{
			length = i + 1U;
		}
	}
	if (length != 0U)
	{
		memcpy(out, text, length);
		out[length] = '\0';
	}
}

void ysfCallUpdate(ysfCall_t *call, const ysfDecodedFrame_t *frame, uint32_t nowMs)
{
	if (frame->fi > YSF_FI_TERMINATOR)
	{
		ysfCallReset(call);
		return;
	}
	if (!call->active || frame->fi == YSF_FI_HEADER || call->dgId != frame->dgId ||
			call->dt != frame->dt || nowMs - call->lastFrameMs >= YSF_CALL_IDLE_MS)
	{
		ysfCallReset(call);
	}
	call->dgId = frame->dgId;
	call->dt = frame->dt;
	call->lastFrameMs = nowMs;
	call->active = frame->fi != YSF_FI_TERMINATOR;

	if (frame->fi == YSF_FI_COMMUNICATIONS)
	{
		/* The conventional DN DCH cycles through ten-byte fields. Only
		 * FN 0 and 1 represent the destination and source, respectively. */
		if (frame->dt == YSF_DT_DN && frame->dchValid && frame->fn <= frame->ft)
		{
			if (frame->fn == 0U)
			{
				saveCallsign(call->destination, frame->dch);
			}
			else if (frame->fn == 1U)
			{
				saveCallsign(call->source, frame->dch);
			}
		}
	}
	else if (frame->csd1Valid)
	{
		saveCallsign(call->destination, frame->csd1);
		saveCallsign(call->source, frame->csd1 + 10);
	}
}
