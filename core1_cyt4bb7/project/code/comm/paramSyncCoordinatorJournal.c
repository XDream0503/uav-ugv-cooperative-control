#include "paramSyncCoordinatorJournal.h"

#include <stddef.h>
#include <string.h>

#include "crc32Ieee.h"
#include "paramSyncMailbox.h"
#include "zf_driver_flash.h"

#define PARAM_COORD_MAGIC          (0x314A4350u) /* PCJ1 */
#define PARAM_COORD_VERSION        (1u)
#define PARAM_COORD_RECORD_BYTES   (32u)
#define PARAM_COORD_PAGE_A         (12u)
#define PARAM_COORD_PAGE_B         (13u)
#define PARAM_COORD_RECORD_WORDS   (PARAM_COORD_RECORD_BYTES / 4u)
#define PARAM_COORD_RECORDS_PER_PAGE (FLASH_PAGE_SIZE / PARAM_COORD_RECORD_BYTES)
#define PARAM_COORD_TARGET_MASK    (0x1Fu)

#ifndef PARAM_COORD_FLASH_ADDRESS_TYPE
#define PARAM_COORD_FLASH_ADDRESS_TYPE uint32_t
#endif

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
} paramCoordinatorRecord;

typedef char paramCoordinatorRecordSizeAssert[
    (sizeof(paramCoordinatorRecord) == PARAM_COORD_RECORD_BYTES) ? 1 : -1];
typedef char paramCoordinatorPagesExistAssert[(FLASH_PAGE_NUM >= 14u) ? 1 : -1];

static paramCoordinatorRecord g_latest;
static uint8_t g_ready;
static uint8_t g_uncertain;
static uint8_t g_committedInvalid;

static const uint32_t *flashWord(uint32_t page, uint32_t word)
{
    uintptr_t address = (uintptr_t) FLASH_BASE_ADDR +
        (uintptr_t) page * FLASH_PAGE_SIZE +
        (uintptr_t) word * sizeof(uint32_t);
    return (const uint32_t *) address;
}

static uint8_t readWord(uint32_t page, uint32_t word, uint32_t *value)
{
    cy_stc_flash_blankcheck_config_t config = {0};
    cy_en_flashdrv_status_t status;
    const uint32_t *address;
    if (page >= FLASH_PAGE_NUM || word >= FLASH_PAGE_LENGTH || value == NULL)
        return 0u;
    address = flashWord(page, word);
    config.addrToBeChecked = address;
    config.numOfWordsToBeChecked = 1u;
    status = Cy_Flash_BlankCheck(NULL, &config, CY_FLASH_DRIVER_BLOCKING);
    if (status == CY_FLASH_DRV_SUCCESS)
    {
        *value = UINT32_MAX;
        return 1u;
    }
    if (status != CY_FLASH_DRV_FLASH_NOT_ERASED) return 0u;
#if CY_CORE_CM7_0 || CY_CORE_CM7_1
    {
        uintptr_t line = ((uintptr_t) address) & ~(uintptr_t) 31u;
        SCB_InvalidateDCache_by_Addr((uint32_t *) line, 32);
    }
#endif
    *value = *((const volatile uint32_t *) address);
    return 1u;
}

static uint8_t readRecord(uint32_t page, uint32_t index,
    paramCoordinatorRecord *record)
{
    uint32_t *words = (uint32_t *) (void *) record;
    uint32_t i;
    if (record == NULL || index >= PARAM_COORD_RECORDS_PER_PAGE) return 0u;
    for (i = 0u; i < PARAM_COORD_RECORD_WORDS; i++)
        if (!readWord(page, index * PARAM_COORD_RECORD_WORDS + i, &words[i]))
            return 0u;
    return 1u;
}

static uint8_t recordValid(const paramCoordinatorRecord *record)
{
    uint32_t crc;
    if (record->magic != PARAM_COORD_MAGIC ||
        record->version != PARAM_COORD_VERSION ||
        record->recordBytes != PARAM_COORD_RECORD_BYTES ||
        record->sequence == 0u || record->reserved0 != 0u ||
        record->reserved1 != 0u ||
        (record->targetMask & (uint8_t) ~PARAM_COORD_TARGET_MASK) != 0u)
        return 0u;
    if (record->decision != PARAM_SYNC_OP_NONE &&
        record->decision != PARAM_SYNC_OP_ABORT &&
        record->decision != PARAM_SYNC_OP_FINISH) return 0u;
    if (record->decision == PARAM_SYNC_OP_NONE)
    {
        if (record->transactionId != 0u || record->targetMask != 0u ||
            record->slot != 0u) return 0u;
    }
    else if (record->transactionId == UINT32_MAX ||
             record->targetMask == 0u || record->slot > 5u ||
             (record->decision == PARAM_SYNC_OP_FINISH &&
              record->targetMask != PARAM_COORD_TARGET_MASK))
    {
        return 0u;
    }
    crc = crc32IeeeCalc((const uint8_t *) record,
        (uint32_t) offsetof(paramCoordinatorRecord, crc));
    return (uint8_t) (crc == record->crc);
}

static uint8_t recordBlank(uint32_t page, uint32_t index)
{
    uint32_t i;
    if (index >= PARAM_COORD_RECORDS_PER_PAGE) return 2u;
    for (i = 0u; i < PARAM_COORD_RECORD_WORDS; i++)
    {
        uint32_t value;
        if (!readWord(page, index * PARAM_COORD_RECORD_WORDS + i, &value))
            return 2u;
        if (value != UINT32_MAX) return 0u;
    }
    return 1u;
}

static uint8_t sequenceNewer(uint32_t candidate, uint32_t reference)
{
    return (uint8_t) ((int32_t) (candidate - reference) > 0);
}

static uint8_t loadLatest(uint32_t *pageOut, uint32_t *indexOut)
{
    const uint32_t pages[2] = {PARAM_COORD_PAGE_A, PARAM_COORD_PAGE_B};
    uint8_t found = 0u;
    uint8_t committedInvalid = 0u;
    uint32_t p;
    g_committedInvalid = 0u;
    memset(&g_latest, 0, sizeof(g_latest));
    *pageOut = PARAM_COORD_PAGE_A;
    *indexOut = 0u;
    for (p = 0u; p < 2u; p++)
    {
        uint32_t index;
        for (index = 0u; index < PARAM_COORD_RECORDS_PER_PAGE; index++)
        {
            paramCoordinatorRecord candidate;
            if (!readRecord(pages[p], index, &candidate)) return 0u;
            {
                uint8_t blank = recordBlank(pages[p], index);
                if (blank == 2u) return 0u;
                if (blank == 1u) continue;
            }
            if (!recordValid(&candidate))
            {
                if (candidate.magic == PARAM_COORD_MAGIC)
                    committedInvalid = 1u;
            }
            else if (!found ||
                sequenceNewer(candidate.sequence, g_latest.sequence))
            {
                g_latest = candidate;
                *pageOut = pages[p];
                found = 1u;
            }
        }
    }
    if (committedInvalid != 0u)
    {
        g_committedInvalid = 1u;
        return 0u;
    }
    {
        uint32_t index;
        for (index = 0u; index < PARAM_COORD_RECORDS_PER_PAGE; index++)
        {
            uint8_t blank = recordBlank(*pageOut, index);
            if (blank == 2u) return 0u;
            if (blank == 1u)
            {
                *indexOut = index;
                return 1u;
            }
        }
        *indexOut = PARAM_COORD_RECORDS_PER_PAGE;
    }
    return 1u;
}

static uint8_t programWord(uint32_t page, uint32_t word, uint32_t value)
{
    uint32_t readback;
#if CY_CORE_CM7_0 || CY_CORE_CM7_1
    {
        uintptr_t start = ((uintptr_t) &value) & ~(uintptr_t) 31u;
        uintptr_t end = ((uintptr_t) &value + sizeof(value) + 31u) &
            ~(uintptr_t) 31u;
        SCB_CleanDCache_by_Addr((volatile void *) start,
            (int32_t) (end - start));
    }
#endif
    Cy_FlashWriteWork((PARAM_COORD_FLASH_ADDRESS_TYPE) (uintptr_t)
        flashWord(page, word), &value, CY_FLASH_DRIVER_BLOCKING);
    return (uint8_t) (readWord(page, word, &readback) && readback == value);
}

static uint8_t reloadLatest(void)
{
    uint32_t page;
    uint32_t index;
    if (!loadLatest(&page, &index))
    {
        g_ready = 0u;
        g_uncertain = 1u;
        return 0u;
    }
    g_ready = 1u;
    g_uncertain = 0u;
    return 1u;
}

static uint8_t reconcileRecordWrite(const paramCoordinatorRecord *expected)
{
    g_ready = 0u;
    g_uncertain = 1u;
    if (!reloadLatest()) return 0u;
    return (uint8_t) (recordValid(&g_latest) &&
        memcmp(&g_latest, expected, sizeof(*expected)) == 0);
}

static uint8_t appendRecord(paramCoordinatorRecord *record)
{
    uint32_t page, index, i, base;
    paramCoordinatorRecord verified;
    const uint32_t *words = (const uint32_t *) (const void *) record;
    if (g_uncertain != 0u)
    {
        if (!reloadLatest()) return 0u;
        return 0u;
    }
    if (!loadLatest(&page, &index))
    {
        g_ready = 0u;
        g_uncertain = 1u;
        return 0u;
    }
    g_ready = 1u;
    if (index >= PARAM_COORD_RECORDS_PER_PAGE)
    {
        page = (page == PARAM_COORD_PAGE_A) ? PARAM_COORD_PAGE_B :
            PARAM_COORD_PAGE_A;
        if (flash_check(0u, page) != 0u) flash_erase_page(0u, page);
        index = 0u;
    }
    record->magic = PARAM_COORD_MAGIC;
    record->version = PARAM_COORD_VERSION;
    record->recordBytes = PARAM_COORD_RECORD_BYTES;
    record->sequence = g_latest.sequence + 1u;
    if (record->sequence == 0u) record->sequence = 1u;
    record->crc = crc32IeeeCalc((const uint8_t *) record,
        (uint32_t) offsetof(paramCoordinatorRecord, crc));
    base = index * PARAM_COORD_RECORD_WORDS;
    for (i = 1u; i < PARAM_COORD_RECORD_WORDS; i++)
        if (!programWord(page, base + i, words[i]))
            return reconcileRecordWrite(record);
    if (!programWord(page, base, words[0]))
        return reconcileRecordWrite(record);
    if (!readRecord(page, index, &verified) || !recordValid(&verified) ||
        memcmp(&verified, record, sizeof(*record)) != 0)
        return reconcileRecordWrite(record);
    g_latest = verified;
    g_ready = 1u;
    g_uncertain = 0u;
    return 1u;
}

uint8_t paramSyncCoordinatorJournalInit(void)
{
    paramCoordinatorRecord recovered;
    uint8_t recoveredValid;
    flash_init();
    if (reloadLatest()) return 1u;
    if (g_committedInvalid == 0u) return 0u;

    /* Magic is programmed last, so this branch is reserved for a durable but
     * internally inconsistent journal record, not a transient read failure.
     * Rebuild both coordinator-only pages from the newest independently valid
     * decision when one exists.  If none survived, use a verified NONE record;
     * library/runtime pending state remains in its own selector, so recovery
     * observes that identity and chooses ABORT.  This restores SAVE-overwrite
     * without ever treating an INVALID slot as loadable. */
    recovered = g_latest;
    recoveredValid = recordValid(&recovered);
    flash_erase_page(0u, PARAM_COORD_PAGE_A);
    flash_erase_page(0u, PARAM_COORD_PAGE_B);
    memset(&g_latest, 0, sizeof(g_latest));
    g_ready = 1u;
    g_uncertain = 0u;
    g_committedInvalid = 0u;
    if (recoveredValid == 0u) memset(&recovered, 0, sizeof(recovered));
    return appendRecord(&recovered);
}

uint8_t paramSyncCoordinatorJournalGet(paramSyncCoordinatorDecision *decision)
{
    if ((g_uncertain != 0u || g_ready == 0u) &&
        !paramSyncCoordinatorJournalInit()) return 0u;
    if (decision == NULL) return 0u;
    memset(decision, 0, sizeof(*decision));
    if (!recordValid(&g_latest) || g_latest.decision == PARAM_SYNC_OP_NONE)
        return 1u;
    decision->valid = 1u;
    decision->decision = g_latest.decision;
    decision->transactionId = g_latest.transactionId;
    decision->targetMask = g_latest.targetMask;
    decision->slot = g_latest.slot;
    return 1u;
}

uint8_t paramSyncCoordinatorJournalWrite(uint8_t decision,
    uint32_t transactionId, uint8_t targetMask, uint8_t slot)
{
    paramCoordinatorRecord record;
    if ((decision != PARAM_SYNC_OP_FINISH && decision != PARAM_SYNC_OP_ABORT) ||
        transactionId == UINT32_MAX ||
        targetMask == 0u ||
        (targetMask & (uint8_t) ~PARAM_COORD_TARGET_MASK) != 0u ||
        (decision == PARAM_SYNC_OP_FINISH &&
         targetMask != PARAM_COORD_TARGET_MASK) ||
        slot > 5u) return 0u;
    memset(&record, 0, sizeof(record));
    record.decision = decision;
    record.transactionId = transactionId;
    record.targetMask = targetMask;
    record.slot = slot;
    return appendRecord(&record);
}

uint8_t paramSyncCoordinatorJournalClear(void)
{
    paramCoordinatorRecord record;
    memset(&record, 0, sizeof(record));
    return appendRecord(&record);
}
