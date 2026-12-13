#ifndef VISION_PARAMS_FLASH_SCHEMA_INTERNAL_H
#define VISION_PARAMS_FLASH_SCHEMA_INTERNAL_H

#include <stddef.h>

#include "visionParams.h"

#define VISION_FLASH_PAGE    (0u)
#define VISION_FLASH_MAGIC   (0x43314256u) /* C1BV */
#define VISION_FLASH_VERSION (48u)
#define VISION_FLASH_EPOCH_PAGE_A (18u)
#define VISION_FLASH_EPOCH_PAGE_B (19u)
#define VISION_FLASH_EPOCH_MAGIC (0x31455056u) /* VPE1 */

typedef struct
{
    uint32_t magic;
    uint32_t version;
    uint32_t recordBytes;
    uint32_t crc;
} visionFlashEpochStruct;

typedef struct
{
    uint32_t magic;
    uint32_t version;
    uint32_t payloadBytes;
    visionParamsStruct param;
    uint32_t crc;
} visionFlashBlobStruct;

typedef char visionParamsV48_size_assert[(sizeof(visionParamsStruct) == 324u) ? 1 : -1];
typedef char visionFlashBlob_params_offset_assert[(offsetof(visionFlashBlobStruct, param) == 12u) ? 1 : -1];
typedef char visionFlashBlob_crc_offset_assert[(offsetof(visionFlashBlobStruct, crc) == 336u) ? 1 : -1];
typedef char visionFlashBlob_size_assert[(sizeof(visionFlashBlobStruct) == 340u) ? 1 : -1];
typedef char visionFlashEpoch_size_assert[(sizeof(visionFlashEpochStruct) == 16u) ? 1 : -1];

#endif
