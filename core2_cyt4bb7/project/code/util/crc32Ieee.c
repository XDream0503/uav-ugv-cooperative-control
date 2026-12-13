#include "crc32Ieee.h"

uint32_t crc32IeeeCalc(const uint8_t* data, uint32_t len)
{
    uint32_t crc = 0xFFFFFFFFu;
    uint32_t i;

    for (i = 0u; i < len; i++)
    {
        uint8_t b;
        crc ^= (uint32_t) data[i];
        for (b = 0u; b < 8u; b++)
        {
            uint32_t mask = (uint32_t) (-(int32_t) (crc & 1u));
            crc = (crc >> 1) ^ (0xEDB88320u & mask);
        }
    }
    return ~crc;
}
