/* DN transmitter for the standard (non-Plus) MD-UV380. The historical
 * ENABLE_C4FM_TX_BENCH guard selects the shared v6 modem backend; adding
 * ENABLE_C4FM_TX_NORMAL selects ordinary channel controls instead of lab limits. */
#ifndef OPENGD77_YSF_TX_BENCH_H
#define OPENGD77_YSF_TX_BENCH_H

#if defined(ENABLE_C4FM_TX_NORMAL) && !defined(ENABLE_C4FM_TX_BENCH)
#error C4FM normal TX requires the shared MD-UV380 TX backend
#endif
#if defined(ENABLE_C4FM_TX_BENCH)
#if !defined(PLATFORM_MDUV380) || defined(PLATFORM_VARIANT_UV380_PLUS_10W) || \
    !defined(ENABLE_C4FM_CHANNELS) || !defined(ENABLE_C4FM_RX_AUDIO)
#error C4FM TX bench requires the standard MD-UV380 channel and audio build
#endif
#include <stdbool.h>
#include <stdint.h>

/* Task only except where explicitly marked as an interrupt entry. */
const char *ysfTxBenchStart(bool armed);
void ysfTxBenchPoll(uint32_t now);
void ysfTxBenchAbort(void);
bool ysfTxBenchBusy(void);
bool ysfTxBenchPhysicalPtt(void);
const char *ysfTxBenchCall(void);
const char *ysfTxBenchStatus(void);
void ysfTxBenchSlotIsr(void);
void ysfTxBenchWatchdogIsr(uint32_t now);

#endif
#endif
