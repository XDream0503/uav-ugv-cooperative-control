#ifndef _CROSS_CORE_STATUS_TEST_ZF_COMMON_INTERRUPT_H_
#define _CROSS_CORE_STATUS_TEST_ZF_COMMON_INTERRUPT_H_

#include <stdint.h>

#define __no_init
#define CPUIntIdx2_IRQn (2)
#define __DMB() do {} while (0)

static inline uint32_t __get_PRIMASK(void) { return 0u; }
static inline void __disable_irq(void) {}
static inline void __set_PRIMASK(uint32_t value) { (void) value; }
static inline uint32_t NVIC_GetEnableIRQ(int irq) { (void) irq; return 1u; }
static inline void NVIC_DisableIRQ(int irq) { (void) irq; }
static inline void NVIC_EnableIRQ(int irq) { (void) irq; }

#endif
