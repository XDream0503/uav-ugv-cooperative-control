#include "core1Loop.h"

#include "core4Runtime.h"
#include "paramSyncOwnerService.h"

void processInit(void)
{
    core4ParamSyncOwnerServiceInit();
    core4RuntimeInit();
}

void pitProcess0(void)
{
    core4RuntimeTick10msIsr();
}

void whileProcess(void)
{
    core4ParamSyncOwnerServicePoll();
    core4RuntimeProcess();
}
