#include "core4VisionWorkspace.h"

core4VisionWorkspaceStruct g_core4VisionWorkspace;

uint16_t contourGeneration = 0u;
const int8_t contourDx[8] = {-1, 0, 1, 1, 1, 0, -1, -1};
const int8_t contourDy[8] = {-1, -1, -1, 0, 1, 1, 1, 0};
