#ifndef CRC32_IEEE_H
#define CRC32_IEEE_H

#include <stdint.h>

uint32_t crc32IeeeCalc(const uint8_t* data, uint32_t len);

#endif
