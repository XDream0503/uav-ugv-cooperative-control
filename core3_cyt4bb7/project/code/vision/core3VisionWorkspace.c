#include "core3VisionWorkspace.h"

core3VisionWorkspaceStruct g_core3VisionWorkspace;

uint16_t contourGeneration = 0u;
const int8_t contourDx[8] = {-1, 0, 1, 1, 1, 0, -1, -1};
const int8_t contourDy[8] = {-1, -1, -1, 0, 1, 1, 1, 0};
