#ifndef CORE4_VISION_WORKSPACE_H
#define CORE4_VISION_WORKSPACE_H

#include <stdint.h>

#include "openMorph_config.h"

typedef struct
{
    uint32_t visitMap[OM_BUFFER_SIZE];
    union
    {
        uint32_t bfsQueue[OM_BUFFER_SIZE];
        struct
        {
            uint8_t gaussian[OM_BUFFER_SIZE];
            uint16_t edgeQueue[OM_BUFFER_SIZE];
        } canny;
    } scratch;
} core4VisionWorkspaceStruct;

extern core4VisionWorkspaceStruct g_core4VisionWorkspace;

_Static_assert(OM_BUFFER_SIZE == (188u * 120u), "Core4 vision pixel count mismatch");
_Static_assert(sizeof(uint8_t) == 1u, "Core4 gray pixel must remain one byte");
_Static_assert(sizeof(uint16_t) == 2u, "Canny pixel index must remain two bytes");
_Static_assert(OM_BUFFER_SIZE <= UINT16_MAX, "Canny pixel index must fit uint16_t");
_Static_assert(sizeof(((core4VisionWorkspaceStruct*) 0)->visitMap[0]) == sizeof(uint32_t),
               "Beacon generation tag must remain uint32_t");
_Static_assert(sizeof(((core4VisionWorkspaceStruct*) 0)->scratch.canny) <=
                   sizeof(((core4VisionWorkspaceStruct*) 0)->scratch.bfsQueue),
               "Canny scratch must fit the shared BFS queue storage");
_Static_assert(sizeof(core4VisionWorkspaceStruct) == (OM_BUFFER_SIZE * sizeof(uint32_t) * 2u),
               "Core4 shared vision workspace must remain 180480 bytes");

#endif /* CORE4_VISION_WORKSPACE_H */
