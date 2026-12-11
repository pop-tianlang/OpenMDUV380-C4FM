/* Portable System Fusion DN transmit metadata and continuous slot packing. */
#ifndef OPENGD77_YSF_TX_STREAM_H
#define OPENGD77_YSF_TX_STREAM_H

#include "functions/ysfRx.h"

#define YSF_TX_BANK_BYTES 36U
#define YSF_TX_QUEUE_BYTES (12U * YSF_TX_BANK_BYTES)
#define YSF_TX_SLOT_MS 30U

typedef struct
{
	char call[11];
	uint8_t stationId[5];
	uint8_t dgId;
} ysfTxIdentity_t;

/* The CPS radio name has at most eight characters. The sender ID is
 * independent of the callsign and stable on a particular board. */
bool ysfTxIdentity(ysfTxIdentity_t *station, const char *radioName, uint32_t token, uint8_t dgId);
bool ysfTxLinkFrame(const ysfTxIdentity_t *station, bool end, uint8_t frame[YSF_FRAME_BYTES]);
bool ysfTxVoiceFrame(const ysfTxIdentity_t *station, uint8_t fn,
		const uint8_t voice[YSF_DN_VOICE_BLOCKS][YSF_DN_VOICE_BYTES], uint8_t frame[YSF_FRAME_BYTES]);

typedef struct
{
	uint8_t ring[YSF_TX_QUEUE_BYTES];
	uint16_t head, tail, count;
	uint8_t bank, tailSlots;
	bool first, keyed, closed, underrun;
} ysfTxStream_t;

typedef enum
{
	YSF_TX_IDLE_SLOT, YSF_TX_DATA_SLOT, YSF_TX_KEY_SLOT, YSF_TX_COMPLETE, YSF_TX_UNDERRUN
} ysfTxSlotAction_t;

void ysfTxStreamReset(ysfTxStream_t *pipe);
bool ysfTxStreamAppend(ysfTxStream_t *pipe, const uint8_t *bytes, size_t count);
void ysfTxStreamClose(ysfTxStream_t *pipe);
/* First IRQ and unprimed IRQs prepare idle. The first data write is for the
 * NEXT 30 ms slot; KEY means enable the PA only after that write succeeds.
 * Serialize IRQ consumption against task-side writes/close. */
ysfTxSlotAction_t ysfTxStreamSlot(ysfTxStream_t *pipe, bool permitKey,
		uint8_t *address, uint8_t payload[YSF_TX_BANK_BYTES]);

#endif
