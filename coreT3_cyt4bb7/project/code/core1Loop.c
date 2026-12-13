#include "core1Loop.h"

#include "commonDef.h"

static volatile uint8_t initReadyFlag = 0u;

void processInit(void)
{
    initReadyFlag = 1u;
}

void pitProcess0(void)
{
    if (!initReadyFlag) return;
}

void whileProcess(void)
{
    if (!initReadyFlag) return;
}
