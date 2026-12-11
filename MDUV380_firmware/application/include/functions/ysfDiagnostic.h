/* Optional MD-UV380-only YSF receive bench diagnostic; see README-C4FM.md. */
#ifndef OPENGD77_YSF_DIAGNOSTIC_H
#define OPENGD77_YSF_DIAGNOSTIC_H

#if defined(ENABLE_C4FM_RX_DIAGNOSTICS)
#if !defined(PLATFORM_MDUV380) || defined(PLATFORM_VARIANT_UV380_PLUS_10W)
#error C4FM RX diagnostics are scoped to the MD-UV380 build only
#endif
#include <stdbool.h>
#include <stdint.h>

/* All calls, sampling and display use the application task, not an ISR. */
bool ysfDiagnosticActive(void);
void ysfDiagnosticPoll(uint32_t now);
bool ysfDiagnosticEnd(void);
/* Task-only handoff before another mode, frequency or USB client uses the radio.
 * A false result leaves the previous owner's restore image intact for retry. */
bool ysfRadioRelease(void);
bool ysfDiagnosticLeave(void);
#if defined(ENABLE_C4FM_CHANNELS)
bool ysfChannelRxStart(void);
bool ysfChannelRxRelease(void);
void ysfChannelRxTick(uint32_t now);
bool ysfChannelRxSignal(uint32_t now);
bool ysfChannelRxNeedsRedraw(uint32_t now);
void ysfChannelRxDraw(int y);
#endif
#endif

#endif
