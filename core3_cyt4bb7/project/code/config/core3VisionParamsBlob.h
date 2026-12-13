#ifndef CORE3_VISION_PARAMS_BLOB_H
#define CORE3_VISION_PARAMS_BLOB_H

#include <stdint.h>
#include "core3VisionParams.h"

#define CORE3_VISION_PARAMS_FLASH_MAGIC   (0x43335650u)
#define CORE3_VISION_PARAMS_FLASH_VERSION (8u)
#define CORE3_VISION_PARAMS_PARAM_BYTES   (22u)
#define CORE3_VISION_PARAMS_BLOB_CRC_BYTES (34u)
#define CORE3_VISION_PARAMS_BLOB_BYTES    (38u)

typedef struct { uint8_t bytes[CORE3_VISION_PARAMS_BLOB_BYTES]; } core3VisionParamsFlashBlob;
typedef enum { CORE3_VISION_PARAMS_BLOB_VALID=0, CORE3_VISION_PARAMS_BLOB_BAD_MAGIC, CORE3_VISION_PARAMS_BLOB_BAD_LENGTH, CORE3_VISION_PARAMS_BLOB_BAD_CRC, CORE3_VISION_PARAMS_BLOB_UNSUPPORTED_VERSION } core3VisionParamsBlobStatus;
void core3VisionParamsBlobEncode(const core3VisionParamsStruct *params, core3VisionParamsFlashBlob *blob);
core3VisionParamsBlobStatus core3VisionParamsBlobDecode(const core3VisionParamsFlashBlob *blob, core3VisionParamsStruct *params);
#endif
