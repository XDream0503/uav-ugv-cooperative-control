#include "zf_common_interrupt.h"

void interrupt_global_enable(uint32 primask)
{
    __set_PRIMASK(primask);
}

uint32 interrupt_global_disable(void)
{
    uint32 primask = __get_PRIMASK();
    __disable_irq();
    return primask;
}

void assert_interrupt_config(void)
{
    __disable_irq();
}

void interrupt_set_priority(IRQn_Type irqn, uint8 priority)
{
    NVIC_SetPriority(irqn, priority);
}

void interrupt_init(cy_stc_sysint_irq_t *isrConfig,
    cy_systemIntr_Handler userIsrFunc, uint8 priority)
{
    Cy_SysInt_InitIRQ(isrConfig);
    Cy_SysInt_SetSystemIrqVector(isrConfig->sysIntSrc, userIsrFunc);
    interrupt_set_priority(isrConfig->intIdx, priority);
    NVIC_ClearPendingIRQ(isrConfig->intIdx);
    NVIC_EnableIRQ(isrConfig->intIdx);
}
