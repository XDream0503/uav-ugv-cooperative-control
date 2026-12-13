#ifndef _CORE_DATA_TRANSFER_TEST_CY_DEVICE_HEADERS_H_
#define _CORE_DATA_TRANSFER_TEST_CY_DEVICE_HEADERS_H_

#include <stdint.h>

#define __no_init

typedef struct
{
    uint32_t CTRL;
    uint32_t CYCCNT;
} coreDataTestDwtStruct;

typedef struct
{
    uint32_t DEMCR;
} coreDataTestCoreDebugStruct;

static coreDataTestDwtStruct coreDataTestDwt __attribute__((unused));
static coreDataTestCoreDebugStruct coreDataTestCoreDebug __attribute__((unused));

#define DWT (&coreDataTestDwt)
#define CoreDebug (&coreDataTestCoreDebug)
#define DWT_CTRL_NOCYCCNT_Msk (1u << 25)
#define DWT_CTRL_CYCCNTENA_Msk (1u << 0)
#define CoreDebug_DEMCR_TRCENA_Msk (1u << 24)

void coreDataTestClean(volatile void *address, int32_t size);
void coreDataTestInvalidate(volatile void *address, int32_t size);
void coreDataTestDsb(void);

#define SCB_CleanDCache_by_Addr(address, size) coreDataTestClean((address), (int32_t) (size))
#define SCB_InvalidateDCache_by_Addr(address, size) coreDataTestInvalidate((address), (int32_t) (size))
#define __DSB() coreDataTestDsb()
#define __DMB() coreDataTestDsb()
#define __ISB() coreDataTestDsb()
#define __NOP() do { DWT->CYCCNT++; } while (0)

#endif
