#ifndef CORE4_VISION_PARAMS_BLOB_H
#define CORE4_VISION_PARAMS_BLOB_H

#include <stdint.h>
#include "core4VisionParams.h"

#define CORE4_VISION_PARAMS_FLASH_MAGIC   (0x43345650u)
#define CORE4_VISION_PARAMS_FLASH_VERSION (2u)
#define CORE4_VISION_PARAMS_PARAM_BYTES   (22u)
#define CORE4_VISION_PARAMS_BLOB_CRC_BYTES (34u)
#define CORE4_VISION_PARAMS_BLOB_BYTES    (38u)

typedef struct { uint8_t bytes[CORE4_VISION_PARAMS_BLOB_BYTES]; } core4VisionParamsFlashBlob;
typedef enum { CORE4_VISION_PARAMS_BLOB_VALID=0, CORE4_VISION_PARAMS_BLOB_BAD_MAGIC, CORE4_VISION_PARAMS_BLOB_BAD_LENGTH, CORE4_VISION_PARAMS_BLOB_BAD_CRC, CORE4_VISION_PARAMS_BLOB_UNSUPPORTED_VERSION } core4VisionParamsBlobStatus;
void core4VisionParamsBlobEncode(const core4VisionParamsStruct *params, core4VisionParamsFlashBlob *blob);
core4VisionParamsBlobStatus core4VisionParamsBlobDecode(const core4VisionParamsFlashBlob *blob, core4VisionParamsStruct *params);
#endif
