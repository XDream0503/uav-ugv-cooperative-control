#ifndef PARAM_SYNC_COORDINATOR_JOURNAL_H
#define PARAM_SYNC_COORDINATOR_JOURNAL_H

#include <stdint.h>

typedef struct
{
    uint32_t transactionId;
    uint8_t decision;
    uint8_t targetMask;
    uint8_t slot;
    uint8_t valid;
} paramSyncCoordinatorDecision;

uint8_t paramSyncCoordinatorJournalInit(void);
uint8_t paramSyncCoordinatorJournalGet(paramSyncCoordinatorDecision *decision);
uint8_t paramSyncCoordinatorJournalWrite(uint8_t decision,
    uint32_t transactionId, uint8_t targetMask, uint8_t slot);
uint8_t paramSyncCoordinatorJournalClear(void);

#endif
