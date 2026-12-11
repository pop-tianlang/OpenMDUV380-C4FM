/* System Fusion DN continuous byte stream; no hardware dependencies. */
#include "functions/ysfTxStream.h"
#include <string.h>

#define TX_IDLE 0x77U

bool ysfTxIdentity(ysfTxIdentity_t *station, const char *radioName, uint32_t token, uint8_t dgId)
{
	static const uint8_t digits[] = "0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ";
	if (station == NULL || radioName == NULL || dgId > 99U) return false;
	memset(station, 0, sizeof(*station));
	unsigned start = 0U, end = 0U;
	while (end < 8U && radioName[end] != '\0') ++end;
	while (start < end && radioName[start] == ' ') ++start;
	while (end > start && radioName[end - 1U] == ' ') --end;
	bool letter = false, digit = false, slash = false;
	for (unsigned i = start; i < end; ++i)
	{
		uint8_t c = (uint8_t)radioName[i];
		if (c >= 'a' && c <= 'z') c -= ('a' - 'A');
		if (c >= '0' && c <= '9') digit = true;
		else if (c >= 'A' && c <= 'Z') letter = true;
		else if (c == '/' && !slash && i > start && i + 1U < end) slash = true;
		else return false;
		station->call[i - start] = (char)c;
	}
	if (end - start < 3U || !letter || !digit) return false;
	for (size_t i = sizeof(station->stationId); i != 0U; --i)
	{
		station->stationId[i - 1U] = digits[token % 36U];
		token /= 36U;
	}
	station->dgId = dgId;
	return true;
}

static void fich(const ysfTxIdentity_t *station, uint8_t fi, uint8_t fn, uint8_t out[4])
{
	out[0] = (uint8_t)((fi << 6U) | 0x24U); /* CS=2, CM=1, BN=0 */
	out[1] = (uint8_t)((fn << 3U) | 6U);   /* BT=0, FN 0..6, FT=6 */
	out[2] = YSF_DT_DN;                    /* MR=0 direct, DT=DN */
	out[3] = station->dgId;
}

static void stationCall(const ysfTxIdentity_t *station, uint8_t destination[10])
{
	for (unsigned i = 0U; i < 10U && station->call[i] != '\0'; ++i)
	{
		destination[i] = (uint8_t)station->call[i];
	}
}

static void stationTarget(const ysfTxIdentity_t *station, uint8_t destination[10])
{
	memset(destination, '*', 5U);
	memcpy(destination + 5U, station->stationId, sizeof(station->stationId));
}

bool ysfTxLinkFrame(const ysfTxIdentity_t *station, bool end, uint8_t frame[YSF_FRAME_BYTES])
{
	uint8_t fields[4], csd1[20], csd2[20];
	if (station == NULL || frame == NULL) return false;
	fich(station, end ? YSF_FI_TERMINATOR : YSF_FI_HEADER, 0U, fields);
	memset(csd1, ' ', sizeof(csd1));
	memset(csd2, ' ', sizeof(csd2));
	stationTarget(station, csd1);
	stationCall(station, csd1 + 10U);
	return ysfEncodeDnHeader(frame, fields, csd1, csd2);
}

bool ysfTxVoiceFrame(const ysfTxIdentity_t *station, uint8_t fn,
		const uint8_t voice[YSF_DN_VOICE_BLOCKS][YSF_DN_VOICE_BYTES], uint8_t frame[YSF_FRAME_BYTES])
{
	uint8_t fields[4], dch[10];
	if (station == NULL || fn > 6U || voice == NULL || frame == NULL) return false;
	fich(station, YSF_FI_COMMUNICATIONS, fn, fields);
	memset(dch, ' ', sizeof(dch));
	if (fn == 0U) stationTarget(station, dch);
	else if (fn == 1U) stationCall(station, dch);
	else if (fn == 5U) memcpy(dch + 5U, station->stationId, sizeof(station->stationId));
	else if (fn == 6U) memset(dch, 0, sizeof(dch)); /* no ancillary data */
	return ysfEncodeDnVoice(frame, fields, dch, voice);
}

void ysfTxStreamReset(ysfTxStream_t *pipe)
{
	pipe->head = 0U;
	pipe->tail = 0U;
	pipe->count = 0U;
	pipe->bank = 0U;
	pipe->tailSlots = 0U;
	pipe->first = true;
	pipe->keyed = false;
	pipe->closed = false;
	pipe->underrun = false;
}

bool ysfTxStreamAppend(ysfTxStream_t *pipe, const uint8_t *bytes, size_t count)
{
	if (pipe->closed || pipe->underrun || count > YSF_TX_QUEUE_BYTES - pipe->count ||
			(count != 0U && bytes == NULL)) return false;
	if (count == 0U) return true;
	size_t first = YSF_TX_QUEUE_BYTES - pipe->head;
	if (first > count) first = count;
	memcpy(pipe->ring + pipe->head, bytes, first);
	if (first < count) memcpy(pipe->ring, bytes + first, count - first);
	pipe->head = (uint16_t)((pipe->head + count) % YSF_TX_QUEUE_BYTES);
	pipe->count += (uint16_t)count;
	return true;
}

void ysfTxStreamClose(ysfTxStream_t *pipe)
{
	if (pipe->closed || pipe->underrun) return;
	pipe->closed = true;
	if (pipe->keyed && pipe->count == 0U) pipe->tailSlots = 2U;
}

ysfTxSlotAction_t ysfTxStreamSlot(ysfTxStream_t *pipe, bool permitKey,
		uint8_t *address, uint8_t payload[YSF_TX_BANK_BYTES])
{
	*address = pipe->bank;
	pipe->bank ^= YSF_TX_BANK_BYTES;
	memset(payload, TX_IDLE, YSF_TX_BANK_BYTES);
	if (pipe->first)
	{
		pipe->first = false;
		return YSF_TX_IDLE_SLOT;
	}
	if (!pipe->keyed)
	{
		if (pipe->closed) return YSF_TX_COMPLETE;
		if (!permitKey || pipe->count < 2U * YSF_TX_BANK_BYTES) return YSF_TX_IDLE_SLOT;
	}
	if (pipe->closed && pipe->count == 0U)
	{
		if (pipe->tailSlots == 0U) return YSF_TX_COMPLETE;
		--pipe->tailSlots;
		return YSF_TX_IDLE_SLOT;
	}
	if (pipe->underrun) return YSF_TX_UNDERRUN;
	if (!pipe->closed && pipe->count < YSF_TX_BANK_BYTES)
	{
		pipe->underrun = true;
		return YSF_TX_UNDERRUN;
	}
	unsigned n = pipe->count < YSF_TX_BANK_BYTES ? pipe->count : YSF_TX_BANK_BYTES;
	/* Head advances only in the task, tail only here, both under the slot lock. */
	for (unsigned i = 0U; i < n; ++i)
	{
		payload[i] = pipe->ring[pipe->tail];
		if (++pipe->tail == YSF_TX_QUEUE_BYTES) pipe->tail = 0U;
	}
	pipe->count -= (uint16_t)n;
	if (pipe->closed && pipe->count == 0U) pipe->tailSlots = 2U;
	if (pipe->keyed) return YSF_TX_DATA_SLOT;
	pipe->keyed = true;
	return YSF_TX_KEY_SLOT;
}
