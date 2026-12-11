#include "Utils.h"
#include <cstdint>

// Exact tiny utility subset used by the pinned MMDVMHost YSF decode objects.
void CUtils::bitsToByteBE(const bool* bits, unsigned char& byte)
{
    byte = 0U;
    for (unsigned i = 0U; i < 8U; ++i)
        byte = static_cast<unsigned char>((byte << 1U) | (bits[i] ? 1U : 0U));
}

unsigned int CUtils::countBits(unsigned int value)
{
    unsigned int count = 0U;
    while (value != 0U) { count += value & 1U; value >>= 1U; }
    return count;
}
