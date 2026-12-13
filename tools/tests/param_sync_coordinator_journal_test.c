#include <assert.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "crc32Ieee.h"
#include "paramSyncCoordinatorJournal.h"
#include "paramSyncMailbox.h"
#include "zf_driver_flash.h"

typedef struct
{
    uint32_t magic;
    uint32_t version;
    uint32_t recordBytes;
    uint32_t sequence;
    uint32_t transactionId;
    uint8_t decision;
    uint8_t targetMask;
    uint8_t slot;
    uint8_t reserved0;
    uint32_t reserved1;
    uint32_t crc;
} coordinatorRecordFixture;

typedef char coordinatorRecordFixtureSizeAssert[
    (sizeof(coordinatorRecordFixture) == 32u) ? 1 : -1];

uint8_t paramRuntimeTestFlash[FLASH_PAGE_NUM * FLASH_PAGE_SIZE];
#define paramSlotTestFlash paramRuntimeTestFlash
flash_data_union flash_union_buffer[FLASH_PAGE_LENGTH];
static uint8_t journalReadFaultMode;
static uint8_t journalReadFaultCountdown;
static uint8_t journalReadFaultArmed;

void flash_init(void) {}
uint8_t flash_check(uint32_t sector, uint32_t page)
{
    uint32_t i;
    (void) sector;
    for (i = 0u; i < FLASH_PAGE_SIZE; i++)
        if (paramSlotTestFlash[page * FLASH_PAGE_SIZE + i] != 0xFFu) return 1u;
    return 0u;
}
void flash_erase_page(uint32_t sector, uint32_t page)
{
    (void) sector;
    memset(&paramSlotTestFlash[page * FLASH_PAGE_SIZE], 0xFF, FLASH_PAGE_SIZE);
}
void flash_buffer_clear(void) {}
void flash_read_page_to_buffer(uint32_t sector, uint32_t page, uint32_t words)
{
    (void) sector; (void) page; (void) words;
}
uint8_t flash_write_page_from_buffer(uint32_t sector, uint32_t page, uint32_t words)
{
    (void) sector; (void) page; (void) words;
    return 0u;
}
cy_en_flashdrv_status_t Cy_FlashWriteWork(uintptr_t address,
    const uint32_t *data, uint32_t blocking)
{
    uintptr_t base = (uintptr_t) paramSlotTestFlash;
    uint32_t current;
    (void) blocking;
    if (address < base || address + 4u > base + sizeof(paramSlotTestFlash)) return 1u;
    memcpy(&current, (const void *) address, sizeof(current));
    if ((current & *data) != *data) return 1u;
    current &= *data;
    memcpy((void *) address, &current, sizeof(current));
    if (journalReadFaultMode != 0u)
    {
        uintptr_t offset = address - base;
        uint32_t page = (uint32_t) (offset / FLASH_PAGE_SIZE);
        uint32_t pageOffset = (uint32_t) (offset % FLASH_PAGE_SIZE);
        if ((page == 12u || page == 13u) && (pageOffset % 32u) == 0u)
        {
            journalReadFaultArmed = 1u;
            journalReadFaultCountdown = 2u;
        }
    }
    return CY_FLASH_DRV_SUCCESS;
}
cy_en_flashdrv_status_t Cy_Flash_BlankCheck(void *base,
    const cy_stc_flash_blankcheck_config_t *config, uint32_t blocking)
{
    uint32_t i;
    (void) base; (void) blocking;
    if (journalReadFaultCountdown != 0u)
    {
        journalReadFaultCountdown--;
        if (journalReadFaultCountdown == 0u)
        {
            if (journalReadFaultMode == 1u)
            {
                journalReadFaultMode = 0u;
                journalReadFaultArmed = 0u;
            }
            return 2u;
        }
    }
    else if (journalReadFaultMode == 2u && journalReadFaultArmed != 0u)
    {
        return 2u;
    }
    for (i = 0u; i < config->numOfWordsToBeChecked; i++)
        if (config->addrToBeChecked[i] != UINT32_MAX)
            return CY_FLASH_DRV_FLASH_NOT_ERASED;
    return CY_FLASH_DRV_SUCCESS;
}

static void testSemanticRecovery(void)
{
    paramSyncCoordinatorDecision decision;
    uint8_t mutation;
    for (mutation = 0u; mutation < 8u; mutation++)
    {
        coordinatorRecordFixture corrupt;
        memset(paramSlotTestFlash, 0xFF, sizeof(paramSlotTestFlash));
        assert(paramSyncCoordinatorJournalInit());
        assert(paramSyncCoordinatorJournalWrite(PARAM_SYNC_OP_ABORT,
            300u, 0x1Fu, 2u));
        memcpy(&corrupt, &paramSlotTestFlash[12u * FLASH_PAGE_SIZE],
            sizeof(corrupt));
        corrupt.sequence++;
        switch (mutation)
        {
            case 0u: corrupt.sequence = 0u; break;
            case 1u: corrupt.targetMask = 0x80u; break;
            case 2u: corrupt.reserved0 = 1u; break;
            case 3u: corrupt.reserved1 = 1u; break;
            case 4u:
                corrupt.decision = PARAM_SYNC_OP_NONE;
                break;
            case 5u: corrupt.slot = 6u; break;
            case 6u:
                corrupt.decision = PARAM_SYNC_OP_FINISH;
                corrupt.targetMask = 0x0Fu;
                break;
            default: corrupt.transactionId = UINT32_MAX; break;
        }
        corrupt.crc = crc32IeeeCalc((const uint8_t *) &corrupt,
            (uint32_t) offsetof(coordinatorRecordFixture, crc));
        memcpy(&paramSlotTestFlash[12u * FLASH_PAGE_SIZE + sizeof(corrupt)],
            &corrupt, sizeof(corrupt));
        assert(paramSyncCoordinatorJournalInit());
        assert(paramSyncCoordinatorJournalGet(&decision) && decision.valid);
        assert(decision.transactionId == 300u && decision.slot == 2u);
    }
    memset(paramSlotTestFlash, 0xFF, sizeof(paramSlotTestFlash));
    assert(paramSyncCoordinatorJournalInit());
    assert(!paramSyncCoordinatorJournalWrite(PARAM_SYNC_OP_ABORT,
        301u, 0x80u, 2u));
    assert(!paramSyncCoordinatorJournalWrite(PARAM_SYNC_OP_FINISH,
        301u, 0x0Fu, 2u));
    assert(!paramSyncCoordinatorJournalWrite(PARAM_SYNC_OP_ABORT,
        UINT32_MAX, 0x1Fu, 2u));
    assert(!paramSyncCoordinatorJournalWrite(PARAM_SYNC_OP_FINISH,
        UINT32_MAX, 0x1Fu, 2u));
    /* transactionId=0 remains the activation-only recovery encoding. */
    assert(paramSyncCoordinatorJournalWrite(PARAM_SYNC_OP_ABORT,
        0u, 0x1Fu, 2u));
}

int main(void)
{
    paramSyncCoordinatorDecision decision;
    uint32_t i;
    memset(paramSlotTestFlash, 0xFF, sizeof(paramSlotTestFlash));
    /* Tail programmed before magic is torn and must never be reused as blank. */
    paramSlotTestFlash[12u * FLASH_PAGE_SIZE + 4u] = 0u;
    assert(paramSyncCoordinatorJournalInit());
    assert(paramSyncCoordinatorJournalGet(&decision) && !decision.valid);
    assert(paramSyncCoordinatorJournalWrite(PARAM_SYNC_OP_FINISH, 77u, 0x1Fu, 3u));
    assert(paramSyncCoordinatorJournalInit());
    assert(paramSyncCoordinatorJournalGet(&decision) && decision.valid);
    assert(decision.decision == PARAM_SYNC_OP_FINISH &&
        decision.transactionId == 77u && decision.targetMask == 0x1Fu &&
        decision.slot == 3u);
    assert(paramSyncCoordinatorJournalClear());
    assert(paramSyncCoordinatorJournalInit());
    assert(paramSyncCoordinatorJournalGet(&decision) && !decision.valid);

    /* A valid FINISH whose final read fails must replace the cached ABORT
       immediately after a successful journal rescan, without a reboot. */
    assert(paramSyncCoordinatorJournalWrite(PARAM_SYNC_OP_ABORT, 80u, 0x1Fu, 4u));
    journalReadFaultMode = 1u;
    assert(paramSyncCoordinatorJournalWrite(PARAM_SYNC_OP_FINISH, 80u, 0x1Fu, 4u));
    assert(paramSyncCoordinatorJournalGet(&decision) && decision.valid);
    assert(decision.decision == PARAM_SYNC_OP_FINISH &&
        decision.transactionId == 80u && decision.slot == 4u);
    journalReadFaultMode = 1u;
    assert(paramSyncCoordinatorJournalClear());
    assert(paramSyncCoordinatorJournalGet(&decision) && !decision.valid);

    /* Persistent read uncertainty must inhibit recovery decisions until the
       journal can be rescanned; the retry then adopts the committed record. */
    journalReadFaultMode = 2u;
    assert(!paramSyncCoordinatorJournalWrite(PARAM_SYNC_OP_FINISH,
        81u, 0x1Fu, 5u));
    assert(!paramSyncCoordinatorJournalGet(&decision));
    journalReadFaultMode = 0u;
    journalReadFaultCountdown = 0u;
    journalReadFaultArmed = 0u;
    assert(paramSyncCoordinatorJournalGet(&decision) && decision.valid);
    assert(decision.decision == PARAM_SYNC_OP_FINISH &&
        decision.transactionId == 81u && decision.slot == 5u);

    memset(paramSlotTestFlash, 0xFF, sizeof(paramSlotTestFlash));
    assert(paramSyncCoordinatorJournalInit());
    for (i = 1u; i <= 64u; i++)
        assert(paramSyncCoordinatorJournalWrite(PARAM_SYNC_OP_ABORT,
            100u + i, 0x1Fu, (uint8_t) ((i % 5u) + 1u)));
    journalReadFaultMode = 1u;
    assert(paramSyncCoordinatorJournalWrite(PARAM_SYNC_OP_FINISH,
        165u, 0x1Fu, 1u));
    assert(paramSyncCoordinatorJournalGet(&decision) && decision.valid);
    assert(decision.decision == PARAM_SYNC_OP_FINISH &&
        decision.transactionId == 165u && decision.slot == 1u);

    memset(paramSlotTestFlash, 0xFF, sizeof(paramSlotTestFlash));
    assert(paramSyncCoordinatorJournalInit());
    for (i = 1u; i <= 70u; i++)
        assert(paramSyncCoordinatorJournalWrite(PARAM_SYNC_OP_FINISH,
            100u + i, 0x1Fu, (uint8_t) ((i % 5u) + 1u)));
    assert(paramSyncCoordinatorJournalInit());
    assert(paramSyncCoordinatorJournalGet(&decision) && decision.valid);
    assert(decision.transactionId == 170u && decision.slot == 1u);

    /* A tail-only next record whose magic is still erased is uncommitted and
       must leave the latest valid decision readable. */
    paramSlotTestFlash[13u * FLASH_PAGE_SIZE + 6u * 32u + 4u] = 0u;
    assert(paramSyncCoordinatorJournalInit());
    assert(paramSyncCoordinatorJournalGet(&decision) && decision.valid);
    assert(decision.transactionId == 170u);

    /* A damaged committed tail is rebuilt from the latest independently
       valid decision instead of permanently poisoning the journal. */
    memset(paramSlotTestFlash, 0xFF, sizeof(paramSlotTestFlash));
    assert(paramSyncCoordinatorJournalInit());
    assert(paramSyncCoordinatorJournalWrite(PARAM_SYNC_OP_ABORT,
        200u, 0x1Fu, 2u));
    {
        coordinatorRecordFixture corrupt;
        memcpy(&corrupt, &paramSlotTestFlash[12u * FLASH_PAGE_SIZE],
            sizeof(corrupt));
        corrupt.sequence++;
        corrupt.transactionId = 201u;
        corrupt.crc = crc32IeeeCalc((const uint8_t *) &corrupt,
            (uint32_t) offsetof(coordinatorRecordFixture, crc));
        corrupt.crc ^= 0x01u;
        memcpy(&paramSlotTestFlash[12u * FLASH_PAGE_SIZE + sizeof(corrupt)],
            &corrupt, sizeof(corrupt));
    }
    assert(paramSyncCoordinatorJournalInit());
    assert(paramSyncCoordinatorJournalGet(&decision) && decision.valid);
    assert(decision.transactionId == 200u && decision.slot == 2u);

    /* A tail written before magic is not committed and the older decision
       remains authoritative. */
    memset(paramSlotTestFlash, 0xFF, sizeof(paramSlotTestFlash));
    journalReadFaultMode = 0u;
    journalReadFaultCountdown = 0u;
    journalReadFaultArmed = 0u;
    assert(paramSyncCoordinatorJournalInit());
    assert(paramSyncCoordinatorJournalWrite(PARAM_SYNC_OP_ABORT,
        202u, 0x1Fu, 3u));
    paramSlotTestFlash[12u * FLASH_PAGE_SIZE +
        sizeof(coordinatorRecordFixture) + sizeof(uint32_t)] = 0u;
    assert(paramSyncCoordinatorJournalInit());
    assert(paramSyncCoordinatorJournalGet(&decision) && decision.valid);
    assert(decision.decision == PARAM_SYNC_OP_ABORT &&
        decision.transactionId == 202u && decision.slot == 3u);
    testSemanticRecovery();
    puts("param sync coordinator journal tests PASS");
    return 0;
}
