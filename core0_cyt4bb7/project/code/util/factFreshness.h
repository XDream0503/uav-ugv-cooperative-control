#ifndef FACT_FRESHNESS_H_
#define FACT_FRESHNESS_H_

#include <stdint.h>

/* 调用方以相邻采样点的uint32模减传入elapsedMs；饱和后仅显式新事实可清零。 */
static inline uint16_t factFreshnessAdvanceAgeU16(uint16_t ageMs, uint32_t elapsedMs)
{
    if (elapsedMs >= (uint32_t) (0xFFFFu - ageMs)) return 0xFFFFu;
    return (uint16_t) (ageMs + elapsedMs);
}

/* 首次一致快照只建立当前会话基线，避免__no_init历史READY被当作新事实。 */
static inline uint8_t factFreshnessAcceptSeq(uint8_t *primed,
    uint32_t *baselineSeq, uint32_t candidateSeq)
{
    if (*primed == 0u)
    {
        *primed = 1u;
        *baselineSeq = candidateSeq;
        return 0u;
    }
    if (candidateSeq == *baselineSeq) return 0u;
    *baselineSeq = candidateSeq;
    return 1u;
}

#endif
