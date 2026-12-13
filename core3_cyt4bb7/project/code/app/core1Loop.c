#include "core1Loop.h"

#include "core3Runtime.h"
#include "paramSyncOwnerService.h"

void processInit(void)
{
    core3ParamSyncOwnerServiceInit();
    core3RuntimeInit();
}

void pitProcess0(void)
{
    core3RuntimeTick10msIsr();
}

void whileProcess(void)
{
    core3ParamSyncOwnerServicePoll();
    core3RuntimeProcess();
}
