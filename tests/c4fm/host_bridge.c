/* Test-only ABI helpers. This file is not built into the firmware. */
#include "functions/ysfTxStream.h"

size_t ysfTestTxIdentitySize(void)
{
	return sizeof(ysfTxIdentity_t);
}

size_t ysfTestTxStreamSize(void)
{
	return sizeof(ysfTxStream_t);
}

size_t ysfTestRxSize(void)
{
	return sizeof(ysfRx_t);
}

size_t ysfTestFrameSize(void)
{
	return sizeof(ysfDecodedFrame_t);
}

size_t ysfTestCallSize(void)
{
	return sizeof(ysfCall_t);
}
