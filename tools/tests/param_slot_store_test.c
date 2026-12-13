#include <assert.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "crc32Ieee.h"
#include "paramSlotStore.h"
#include "zf_driver_flash.h"

uint8_t paramRuntimeTestFlash[FLASH_PAGE_NUM * FLASH_PAGE_SIZE];
#define paramSlotTestFlash paramRuntimeTestFlash
flash_data_union flash_union_buffer[FLASH_PAGE_LENGTH];
static uint8_t selectorReadFaultMode;
static uint8_t selectorReadFaultCountdown;
static uint8_t selectorReadFaultArmed;

typedef struct
{
    uint32_t magic;
    uint32_t value;
    uint32_t crc;
} testBlob;

typedef struct
{
    uint8_t bytes[13u];
} oddBlob;

static uint8_t validate(const void *data, uint32_t bytes)
{
    const testBlob *blob = (const testBlob *) data;
    return (uint8_t) ((bytes == sizeof(*blob)) &&
        (blob->magic == 0x54455354u) &&
        (blob->crc == crc32IeeeCalc((const uint8_t *) blob, 8u)));
}

static testBlob makeBlob(uint32_t value)
{
    testBlob blob;
    blob.magic = 0x54455354u;
    blob.value = value;
    blob.crc = crc32IeeeCalc((const uint8_t *) &blob, 8u);
    return blob;
}

static uint8_t validateOdd(const void *data, uint32_t bytes)
{
    const oddBlob *blob = (const oddBlob *) data;
    return (uint8_t) ((bytes == sizeof(*blob)) &&
        (blob->bytes[0u] == 0xA5u) && (blob->bytes[12u] == 0x5Au));
}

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
void flash_buffer_clear(void)
{
    uint32_t i;
    /* Match the real SeekFree implementation, including its byte-count bug. */
    for (i = 0u; i < FLASH_PAGE_LENGTH; i++)
        ((uint8_t *) (void *) flash_union_buffer)[i] = 0xFFu;
}
void flash_read_page_to_buffer(uint32_t sector, uint32_t page, uint32_t words)
{
    (void) sector;
    memcpy(flash_union_buffer, &paramSlotTestFlash[page * FLASH_PAGE_SIZE], words * 4u);
}
uint8_t flash_write_page_from_buffer(uint32_t sector, uint32_t page, uint32_t words)
{
    (void) sector;
    if (flash_check(0u, page)) flash_erase_page(0u, page);
    memcpy(&paramSlotTestFlash[page * FLASH_PAGE_SIZE], flash_union_buffer, words * 4u);
    return 0u;
}
cy_en_flashdrv_status_t Cy_FlashWriteWork(uintptr_t address,
    const uint32_t *data, uint32_t blocking)
{
    uintptr_t base = (uintptr_t) paramSlotTestFlash;
    uintptr_t target = (uintptr_t) address;
    uint32_t current;
    uint8_t selectorMagicWord = 0u;
    (void) blocking;
    if ((target < base) || (target + 4u > base + sizeof(paramSlotTestFlash))) return 1u;
    {
        uintptr_t offset = target - base;
        uint32_t page = (uint32_t) (offset / FLASH_PAGE_SIZE);
        uint32_t pageOffset = (uint32_t) (offset % FLASH_PAGE_SIZE);
        selectorMagicWord = (uint8_t) (
            (((page == 10u) || (page == 11u)) &&
             ((pageOffset % 96u) == 0u)) ||
            (((page == 16u) || (page == 17u)) &&
             ((pageOffset % 64u) == 0u)));
    }
    if ((selectorReadFaultMode == 3u) && (selectorMagicWord != 0u))
    {
        selectorReadFaultMode = 0u;
        return 1u;
    }
    memcpy(&current, (const void *) target, sizeof(current));
    if ((current & *data) != *data) return 1u;
    current &= *data;
    memcpy((void *) target, &current, sizeof(current));
    if ((selectorReadFaultMode != 0u) && (selectorMagicWord != 0u))
    {
        selectorReadFaultArmed = 1u;
        selectorReadFaultCountdown = 2u;
    }
    return CY_FLASH_DRV_SUCCESS;
}

cy_en_flashdrv_status_t Cy_Flash_BlankCheck(void *base,
    const cy_stc_flash_blankcheck_config_t *config,
    uint32_t blocking)
{
    uint32_t i;
    (void) base;
    (void) blocking;
    if (selectorReadFaultCountdown != 0u)
    {
        selectorReadFaultCountdown--;
        if (selectorReadFaultCountdown == 0u)
        {
            if (selectorReadFaultMode == 1u)
            {
                selectorReadFaultMode = 0u;
                selectorReadFaultArmed = 0u;
            }
            return 2u;
        }
    }
    else if (selectorReadFaultMode == 2u && selectorReadFaultArmed != 0u)
    {
        return 2u;
    }
    for (i = 0u; i < config->numOfWordsToBeChecked; i++)
    {
        if (config->addrToBeChecked[i] != UINT32_MAX)
            return CY_FLASH_DRV_FLASH_NOT_ERASED;
    }
    return CY_FLASH_DRV_SUCCESS;
}

typedef struct
{
    uint32_t magic;
    uint32_t version;
    uint32_t recordBytes;
    uint32_t sequence;
    uint8_t activeSlot;
    uint8_t validMask;
    uint8_t bankMask;
    uint8_t reserved0;
    uint32_t generation[5u];
    uint32_t blobCrc[5u];
    uint32_t transactionId[5u];
    uint32_t reserved[3u];
    uint32_t crc;
} legacySlotSelectorFixture;

typedef struct
{
    uint32_t magic;
    uint32_t version;
    uint32_t recordBytes;
    uint32_t sequence;
    uint8_t bank;
    uint8_t valid;
    uint8_t pending;
    uint8_t sourceSlot;
    uint32_t generation;
    uint32_t blobCrc;
    uint32_t transactionId;
    uint8_t rollbackBank;
    uint8_t rollbackValid;
    uint8_t rollbackSourceSlot;
    uint8_t reserved0;
    uint32_t rollbackGeneration;
    uint32_t rollbackBlobCrc;
    uint32_t rollbackTransactionId;
    uint32_t reserved[3u];
    uint32_t crc;
} runtimeSelectorFixture;

typedef char runtimeSelectorFixtureSizeAssert[
    (sizeof(runtimeSelectorFixture) == 64u) ? 1 : -1];

static void installLegacyFiveSlot(const testBlob *slot1,
    const testBlob *slot2)
{
    legacySlotSelectorFixture selector;
    memset(paramSlotTestFlash, 0xFF, sizeof(paramSlotTestFlash));
    memcpy(&paramSlotTestFlash[0u * FLASH_PAGE_SIZE], slot1, sizeof(*slot1));
    memcpy(&paramSlotTestFlash[2u * FLASH_PAGE_SIZE], slot2, sizeof(*slot2));
    memset(&selector, 0, sizeof(selector));
    selector.magic = 0x31534C50u;
    selector.version = 1u;
    selector.recordBytes = sizeof(selector);
    selector.sequence = 1u;
    selector.activeSlot = 2u;
    selector.validMask = 0x03u;
    selector.generation[0] = 1u;
    selector.generation[1] = 1u;
    selector.blobCrc[0] = crc32IeeeCalc((const uint8_t *) slot1,
        sizeof(*slot1));
    selector.blobCrc[1] = crc32IeeeCalc((const uint8_t *) slot2,
        sizeof(*slot2));
    selector.crc = crc32IeeeCalc((const uint8_t *) &selector,
        (uint32_t) offsetof(legacySlotSelectorFixture, crc));
    memcpy(&paramSlotTestFlash[10u * FLASH_PAGE_SIZE], &selector,
        sizeof(selector));
}

static void installLegacyPendingActivation(const testBlob *slot1,
    const testBlob *slot2, uint32_t transactionId)
{
    legacySlotSelectorFixture selector;
    memset(paramSlotTestFlash, 0xFF, sizeof(paramSlotTestFlash));
    memcpy(&paramSlotTestFlash[0u * FLASH_PAGE_SIZE], slot1, sizeof(*slot1));
    memcpy(&paramSlotTestFlash[2u * FLASH_PAGE_SIZE], slot2, sizeof(*slot2));
    memset(&selector, 0, sizeof(selector));
    selector.magic = 0x31534C50u;
    selector.version = 1u;
    selector.recordBytes = sizeof(selector);
    selector.sequence = 2u;
    selector.activeSlot = 2u;
    selector.validMask = 0x03u;
    selector.generation[0] = 1u;
    selector.generation[1] = 1u;
    selector.blobCrc[0] = crc32IeeeCalc((const uint8_t *) slot1,
        sizeof(*slot1));
    selector.blobCrc[1] = crc32IeeeCalc((const uint8_t *) slot2,
        sizeof(*slot2));
    selector.transactionId[1] = transactionId;
    selector.reserved[2] = 0x50520000u | 2u | (1u << 4);
    selector.crc = crc32IeeeCalc((const uint8_t *) &selector,
        (uint32_t) offsetof(legacySlotSelectorFixture, crc));
    memcpy(&paramSlotTestFlash[10u * FLASH_PAGE_SIZE], &selector,
        sizeof(selector));
}

static void installLegacyPendingActivationOnly(const testBlob *slot1,
    const testBlob *slot2)
{
    legacySlotSelectorFixture selector;
    memset(paramSlotTestFlash, 0xFF, sizeof(paramSlotTestFlash));
    memcpy(&paramSlotTestFlash[0u * FLASH_PAGE_SIZE], slot1, sizeof(*slot1));
    memcpy(&paramSlotTestFlash[2u * FLASH_PAGE_SIZE], slot2, sizeof(*slot2));
    memset(&selector, 0, sizeof(selector));
    selector.magic = 0x31534C50u;
    selector.version = 1u;
    selector.recordBytes = sizeof(selector);
    selector.sequence = 3u;
    selector.activeSlot = 2u;
    selector.validMask = 0x03u;
    selector.generation[0] = 1u;
    selector.generation[1] = 1u;
    selector.blobCrc[0] = crc32IeeeCalc((const uint8_t *) slot1,
        sizeof(*slot1));
    selector.blobCrc[1] = crc32IeeeCalc((const uint8_t *) slot2,
        sizeof(*slot2));
    selector.transactionId[1] = 52u;
    selector.reserved[0] = 52u;
    selector.reserved[1] = 1u;
    selector.reserved[2] = 0x50520000u | 2u | (1u << 4) |
        (1u << 8) | (1u << 10);
    selector.crc = crc32IeeeCalc((const uint8_t *) &selector,
        (uint32_t) offsetof(legacySlotSelectorFixture, crc));
    memcpy(&paramSlotTestFlash[10u * FLASH_PAGE_SIZE], &selector,
        sizeof(selector));
}

static void testSelectorSemanticPoisoning(void)
{
    paramSlotStore store;
    paramSlotStore rebooted;
    paramSlotMeta slotMeta;
    testBlob defaults = makeBlob(99u);
    testBlob output;
    uint8_t mutation;

    for (mutation = 0u; mutation < 8u; mutation++)
    {
        legacySlotSelectorFixture *selector;
        memset(paramSlotTestFlash, 0xFF, sizeof(paramSlotTestFlash));
        assert(paramSlotStoreInit(&store, sizeof(testBlob), validate,
                   &defaults) == PARAM_SLOT_OK);
        selector = (legacySlotSelectorFixture *) (void *)
            &paramSlotTestFlash[10u * FLASH_PAGE_SIZE];
        switch (mutation)
        {
            case 0u: selector->sequence = 0u; break;
            case 1u: selector->validMask |= 0x80u; break;
            case 2u: selector->bankMask |= 0x80u; break;
            case 3u: selector->reserved0 = 1u; break;
            case 4u: selector->generation[1u] = 1u; break;
            case 5u: selector->activeSlot = 2u; break;
            case 6u: selector->reserved[0u] = 1u; break;
            default:
                selector->reserved[2u] = 0x50520000u | 1u |
                    (1u << 4) | (1u << 11);
                break;
        }
        selector->crc = crc32IeeeCalc((const uint8_t *) selector,
            (uint32_t) offsetof(legacySlotSelectorFixture, crc));
        assert(paramSlotStoreInit(&rebooted, sizeof(testBlob), validate,
                   &defaults) == PARAM_SLOT_OK);
        assert(paramSlotStoreGetMeta(&rebooted, 1u, &slotMeta) ==
            PARAM_SLOT_EMPTY);
        assert(paramSlotStoreReadRuntime(&rebooted, &output,
                   sizeof(output)) == PARAM_SLOT_OK);
        assert(output.value == defaults.value);
    }

    for (mutation = 0u; mutation < 7u; mutation++)
    {
        runtimeSelectorFixture *selector;
        memset(paramSlotTestFlash, 0xFF, sizeof(paramSlotTestFlash));
        assert(paramSlotStoreInit(&store, sizeof(testBlob), validate,
                   &defaults) == PARAM_SLOT_OK);
        selector = (runtimeSelectorFixture *) (void *)
            &paramSlotTestFlash[16u * FLASH_PAGE_SIZE];
        switch (mutation)
        {
            case 0u: selector->sequence = 0u; break;
            case 1u: selector->reserved0 = 1u; break;
            case 2u: selector->reserved[0u] = 1u; break;
            case 3u: selector->rollbackGeneration = 1u; break;
            case 4u:
                selector->pending = 1u;
                selector->transactionId = 77u;
                selector->rollbackValid = 1u;
                selector->rollbackGeneration = 1u;
                selector->rollbackBank = selector->bank;
                break;
            case 5u:
                selector->pending = 1u;
                selector->transactionId = 78u;
                selector->rollbackValid = 1u;
                selector->rollbackBank = (uint8_t) (selector->bank ^ 1u);
                selector->rollbackGeneration = 0u;
                break;
            default: selector->sourceSlot = 6u; break;
        }
        selector->crc = crc32IeeeCalc((const uint8_t *) selector,
            (uint32_t) offsetof(runtimeSelectorFixture, crc));
        assert(paramSlotStoreInit(&rebooted, sizeof(testBlob), validate,
                   &defaults) == PARAM_SLOT_IO_FAILED);
        assert(paramSlotStoreRuntimeDefaultsRewritten(&rebooted) == 0u);
    }
}

static void testNonWordAlignedBlobDoesNotOverrun(void)
{
    paramSlotStore store;
    oddBlob defaults;
    oddBlob candidate;
    struct
    {
        oddBlob blob;
        uint8_t guard[3u];
    } output;
    uint32_t i;

    memset(paramSlotTestFlash, 0xFF, sizeof(paramSlotTestFlash));
    memset(flash_union_buffer, 0x00, sizeof(flash_union_buffer));
    for (i = 0u; i < sizeof(defaults.bytes); i++)
        defaults.bytes[i] = (uint8_t) (0xA5u + i);
    defaults.bytes[12u] = 0x5Au;
    candidate = defaults;
    candidate.bytes[1u] ^= 0x3Cu;
    assert(paramSlotStoreInit(&store, sizeof(defaults), validateOdd,
        &defaults) == PARAM_SLOT_OK);
    memset(&output, 0xCC, sizeof(output));
    assert(paramSlotStoreReadRuntime(&store, &output.blob,
        sizeof(output.blob)) == PARAM_SLOT_OK);
    assert(memcmp(&output.blob, &defaults, sizeof(defaults)) == 0);
    assert(output.guard[0u] == 0xCCu && output.guard[1u] == 0xCCu &&
        output.guard[2u] == 0xCCu);
    assert(paramSlotStorePrepare(&store, 5u, &candidate, sizeof(candidate),
        77u) == PARAM_SLOT_OK);
    assert(paramSlotStoreCommit(&store, 5u, 77u, 0u) == PARAM_SLOT_OK);
    assert(paramSlotStoreFinish(&store, 77u) == PARAM_SLOT_OK);
    memset(&output, 0xCC, sizeof(output));
    assert(paramSlotStoreRead(&store, 5u, &output.blob,
        sizeof(output.blob)) == PARAM_SLOT_OK);
    assert(memcmp(&output.blob, &candidate, sizeof(candidate)) == 0);
    assert(output.guard[0u] == 0xCCu && output.guard[1u] == 0xCCu &&
        output.guard[2u] == 0xCCu);
}

int main(void)
{
    paramSlotStore store;
    paramSlotStore rebooted;
    paramSlotMeta slotMeta;
    paramRuntimeMeta runtimeMeta;
    paramSlotPendingInfo pending;
    testBlob legacy = makeBlob(11u);
    testBlob library = makeBlob(22u);
    testBlob candidate = makeBlob(33u);
    testBlob defaults = makeBlob(99u);
    testBlob output;

    /* A legacy page0 becomes both library slot1 and the independent runtime. */
    memset(paramSlotTestFlash, 0xFF, sizeof(paramSlotTestFlash));
    memcpy(paramSlotTestFlash, &legacy, sizeof(legacy));
    assert(paramSlotStoreInit(&store, sizeof(testBlob), validate, &defaults) ==
        PARAM_SLOT_OK);
    assert(paramSlotStoreGetActive(&store) == 0u);
    assert(paramSlotStoreRead(&store, 1u, &output, sizeof(output)) == PARAM_SLOT_OK);
    assert(output.value == 11u);
    assert(paramSlotStoreReadRuntime(&store, &output, sizeof(output)) ==
        PARAM_SLOT_OK);
    assert(output.value == 11u);
    assert(paramSlotStoreGetRuntimeMeta(&store, &runtimeMeta) == PARAM_SLOT_OK);
    assert(runtimeMeta.valid && !runtimeMeta.pending && runtimeMeta.sourceSlot == 1u);
    assert(paramSlotStoreGetMeta(&store, 1u, &slotMeta) == PARAM_SLOT_OK);
    assert(slotMeta.valid && !slotMeta.active);

    /* Existing five-slot firmware migrates its old active slot without
       changing either library slot. */
    installLegacyFiveSlot(&legacy, &library);
    assert(paramSlotStoreInit(&store, sizeof(testBlob), validate, &defaults) ==
        PARAM_SLOT_OK);
    assert(paramSlotStoreReadRuntime(&store, &output, sizeof(output)) ==
        PARAM_SLOT_OK);
    assert(output.value == 22u);
    assert(paramSlotStoreRead(&store, 1u, &output, sizeof(output)) == PARAM_SLOT_OK);
    assert(output.value == 11u);
    assert(paramSlotStoreRead(&store, 2u, &output, sizeof(output)) == PARAM_SLOT_OK);
    assert(output.value == 22u);

    /* If the old selector had already switched to a transaction candidate,
       migration recreates a pending runtime with the former active slot as
       rollback rather than finalizing the candidate during upgrade. */
    installLegacyPendingActivation(&legacy, &library, 63u);
    assert(paramSlotStoreInit(&store, sizeof(testBlob), validate, &defaults) ==
        PARAM_SLOT_OK);
    assert(paramSlotStoreReadRuntime(&store, &output, sizeof(output)) ==
        PARAM_SLOT_OK);
    assert(output.value == 11u);
    assert(paramSlotStoreGetPending(&store, &pending) == PARAM_SLOT_OK);
    assert(pending.valid && pending.active && pending.slot == 2u &&
        pending.transactionId == 63u);
    assert(paramSlotStoreAbort(&store, 63u) == PARAM_SLOT_OK);
    assert(paramSlotStoreReadRuntime(&store, &output, sizeof(output)) ==
        PARAM_SLOT_OK);
    assert(output.value == 11u);

    installLegacyPendingActivation(&legacy, &library, 64u);
    assert(paramSlotStoreInit(&store, sizeof(testBlob), validate, &defaults) ==
        PARAM_SLOT_OK);
    assert(paramSlotStoreFinish(&store, 64u) == PARAM_SLOT_OK);
    assert(paramSlotStoreReadRuntime(&store, &output, sizeof(output)) ==
        PARAM_SLOT_OK);
    assert(output.value == 22u);

    /* Old activation-only selectors migrate to a runtime pending decision.
       ABORT/FINISH must also remove the old library marker or recovery would
       rediscover the same transaction forever. */
    installLegacyPendingActivationOnly(&legacy, &library);
    assert(paramSlotStoreInit(&store, sizeof(testBlob), validate, &defaults) ==
        PARAM_SLOT_OK);
    assert(paramSlotStoreGetPending(&store, &pending) == PARAM_SLOT_OK);
    assert(pending.valid && pending.active && pending.activationOnly &&
        pending.slot == 2u && pending.transactionId == 0u);
    assert(paramSlotStoreReadPreparedRuntime(&store, UINT32_MAX, &output,
        sizeof(output)) == PARAM_SLOT_OK);
    assert(output.value == 22u);
    assert(paramSlotStoreAbortPendingActivation(&store) == PARAM_SLOT_OK);
    assert(paramSlotStoreGetPending(&store, &pending) == PARAM_SLOT_EMPTY);
    assert(paramSlotStoreReadRuntime(&store, &output, sizeof(output)) ==
        PARAM_SLOT_OK);
    assert(output.value == 11u);
    assert(paramSlotStoreInit(&rebooted, sizeof(testBlob), validate,
        &defaults) == PARAM_SLOT_OK);
    assert(paramSlotStoreGetPending(&rebooted, &pending) == PARAM_SLOT_EMPTY);

    installLegacyPendingActivationOnly(&legacy, &library);
    assert(paramSlotStoreInit(&store, sizeof(testBlob), validate, &defaults) ==
        PARAM_SLOT_OK);
    assert(paramSlotStoreReadPreparedRuntime(&store, UINT32_MAX, &output,
        sizeof(output)) == PARAM_SLOT_OK);
    assert(paramSlotStoreFinishPendingActivation(&store) == PARAM_SLOT_OK);
    assert(paramSlotStoreGetPending(&store, &pending) == PARAM_SLOT_EMPTY);
    assert(paramSlotStoreReadRuntime(&store, &output, sizeof(output)) ==
        PARAM_SLOT_OK);
    assert(output.value == 22u);
    assert(paramSlotStoreInit(&rebooted, sizeof(testBlob), validate,
        &defaults) == PARAM_SLOT_OK);
    assert(paramSlotStoreGetPending(&rebooted, &pending) == PARAM_SLOT_EMPTY);

    installLegacyPendingActivationOnly(&legacy, &library);
    paramSlotTestFlash[2u * FLASH_PAGE_SIZE] ^= 0x01u;
    assert(paramSlotStoreInit(&store, sizeof(testBlob), validate, &defaults) ==
        PARAM_SLOT_OK);
    assert(paramSlotStoreGetPending(&store, &pending) == PARAM_SLOT_OK);
    assert(pending.valid && pending.activationOnly && !pending.active);
    paramSlotTestFlash[2u * FLASH_PAGE_SIZE] ^= 0x01u;
    assert(paramSlotStoreFinishPendingActivation(&store) ==
        PARAM_SLOT_NO_PREPARE);
    assert(paramSlotStoreGetPending(&store, &pending) == PARAM_SLOT_OK);
    assert(pending.valid && pending.activationOnly && !pending.active);
    assert(paramSlotStoreAbortPendingActivation(&store) == PARAM_SLOT_OK);
    assert(paramSlotStoreInit(&rebooted, sizeof(testBlob), validate,
        &defaults) == PARAM_SLOT_OK);
    assert(paramSlotStoreGetPending(&rebooted, &pending) == PARAM_SLOT_EMPTY);

    installLegacyFiveSlot(&legacy, &library);
    assert(paramSlotStoreInit(&store, sizeof(testBlob), validate, &defaults) ==
        PARAM_SLOT_OK);

    /* Library writes never change runtime. */
    assert(paramSlotStoreSave(&store, 3u, &candidate, sizeof(candidate),
        71u, 1u) == PARAM_SLOT_OK);
    assert(paramSlotStoreReadRuntime(&store, &output, sizeof(output)) ==
        PARAM_SLOT_OK);
    assert(output.value == 22u);
    assert(paramSlotStoreGetMeta(&store, 3u, &slotMeta) == PARAM_SLOT_OK);
    assert(!slotMeta.active);

    /* A local runtime save survives reboot and does not mutate the library. */
    assert(paramSlotStoreSaveRuntime(&store, &candidate, sizeof(candidate)) ==
        PARAM_SLOT_OK);
    assert(paramSlotStoreInit(&rebooted, sizeof(testBlob), validate, &defaults) ==
        PARAM_SLOT_OK);
    assert(paramSlotStoreReadRuntime(&rebooted, &output, sizeof(output)) ==
        PARAM_SLOT_OK);
    assert(output.value == 33u);
    assert(paramSlotStoreRead(&rebooted, 2u, &output, sizeof(output)) ==
        PARAM_SLOT_OK);
    assert(output.value == 22u);

    /* Pending runtime candidates are applied by the owner, but are not the
       boot source until FINISH.  ABORT restores the old committed runtime. */
    assert(paramSlotStorePrepareRuntime(&rebooted, &library, sizeof(library),
        81u, 0u) == PARAM_SLOT_OK);
    assert(paramSlotStoreCommitRuntime(&rebooted, 81u) == PARAM_SLOT_OK);
    assert(paramSlotStoreGetRuntimeMeta(&rebooted, &runtimeMeta) == PARAM_SLOT_OK);
    assert(runtimeMeta.pending && runtimeMeta.transactionId == 0u &&
        runtimeMeta.sourceSlot == 0u);
    assert(paramSlotStoreGetPending(&rebooted, &pending) == PARAM_SLOT_OK);
    assert(pending.valid && pending.transactionId == 81u);
    assert(paramSlotStoreReadRuntime(&rebooted, &output, sizeof(output)) ==
        PARAM_SLOT_OK);
    assert(output.value == 33u);
    assert(paramSlotStoreInit(&store, sizeof(testBlob), validate, &defaults) ==
        PARAM_SLOT_OK);
    assert(paramSlotStoreReadRuntime(&store, &output, sizeof(output)) ==
        PARAM_SLOT_OK);
    assert(output.value == 33u);
    assert(paramSlotStoreAbort(&store, 81u) == PARAM_SLOT_OK);
    assert(paramSlotStoreReadRuntime(&store, &output, sizeof(output)) ==
        PARAM_SLOT_OK);
    assert(output.value == 33u);

    assert(paramSlotStorePrepareRuntimeFromSlot(&store, 2u, 82u) ==
        PARAM_SLOT_OK);
    assert(paramSlotStoreCommitRuntime(&store, 82u) == PARAM_SLOT_OK);
    assert(paramSlotStoreReadRuntime(&store, &output, sizeof(output)) ==
        PARAM_SLOT_OK);
    assert(output.value == 33u);
    assert(paramSlotStoreFinish(&store, 82u) == PARAM_SLOT_OK);
    assert(paramSlotStoreReadRuntime(&store, &output, sizeof(output)) ==
        PARAM_SLOT_OK);
    assert(output.value == 22u);

    /* UINT32_MAX belongs exclusively to the local activation compatibility
       path and cannot be injected through global transaction APIs. */
    assert(paramSlotStorePrepare(&store, 5u, &candidate, sizeof(candidate),
        UINT32_MAX) == PARAM_SLOT_BAD_ARGUMENT);
    assert(paramSlotStorePrepareRuntime(&store, &candidate, sizeof(candidate),
        UINT32_MAX, 0u) == PARAM_SLOT_BAD_ARGUMENT);
    assert(paramSlotStorePrepareRuntimeFromSlot(&store, 2u, UINT32_MAX) ==
        PARAM_SLOT_BAD_ARGUMENT);
    assert(paramSlotStoreCommitRuntime(&store, UINT32_MAX) ==
        PARAM_SLOT_BAD_ARGUMENT);

    /* A corrupt pending candidate must not become the startup source or
       prevent a durable ABORT.  FINISH re-verifies it before dropping the
       rollback selector. */
    assert(paramSlotStorePrepareRuntimeFromSlot(&store, 3u, 83u) ==
        PARAM_SLOT_OK);
    assert(paramSlotStoreCommitRuntime(&store, 83u) == PARAM_SLOT_OK);
    assert(paramSlotStoreGetRuntimeMeta(&store, &runtimeMeta) == PARAM_SLOT_OK);
    paramSlotTestFlash[(14u + (runtimeMeta.bank ^ 1u)) * FLASH_PAGE_SIZE] ^=
        0x01u;
    assert(paramSlotStoreInit(&rebooted, sizeof(testBlob), validate, &defaults) ==
        PARAM_SLOT_OK);
    assert(paramSlotStoreReadRuntime(&rebooted, &output, sizeof(output)) ==
        PARAM_SLOT_OK);
    assert(output.value == 22u);
    assert(paramSlotStoreFinish(&rebooted, 83u) == PARAM_SLOT_VERIFY_FAILED);
    assert(paramSlotStoreAbort(&rebooted, 83u) == PARAM_SLOT_OK);
    assert(paramSlotStoreReadRuntime(&rebooted, &output, sizeof(output)) ==
        PARAM_SLOT_OK);
    assert(output.value == 22u);

    store = rebooted;

    /* A library write and its runtime activation share one recoverable tx. */
    assert(paramSlotStorePrepare(&store, 4u, &candidate, sizeof(candidate),
        91u) == PARAM_SLOT_OK);
    assert(paramSlotStoreCommit(&store, 4u, 91u, 0u) == PARAM_SLOT_OK);
    assert(paramSlotStoreActivatePrepared(&store, 4u, 91u) == PARAM_SLOT_OK);
    assert(paramSlotStoreGetPending(&store, &pending) == PARAM_SLOT_OK);
    assert(pending.valid && pending.active && pending.slot == 4u &&
        pending.transactionId == 91u);
    assert(paramSlotStoreReadRuntime(&store, &output, sizeof(output)) ==
        PARAM_SLOT_OK);
    assert(output.value == 22u);
    assert(paramSlotStoreAbort(&store, 91u) == PARAM_SLOT_OK);
    assert(paramSlotStoreGetMeta(&store, 4u, &slotMeta) == PARAM_SLOT_EMPTY);
    assert(paramSlotStoreReadRuntime(&store, &output, sizeof(output)) ==
        PARAM_SLOT_OK);
    assert(output.value == 22u);

    /* tx0 activation has the same boot/rollback semantics. */
    assert(paramSlotStoreSetActivePending(&store, 3u) == PARAM_SLOT_OK);
    assert(paramSlotStoreReadPreparedRuntime(&store,
        UINT32_MAX, &output, sizeof(output)) ==
        PARAM_SLOT_OK);
    assert(output.value == 33u);
    assert(paramSlotStoreReadRuntime(&store, &output, sizeof(output)) ==
        PARAM_SLOT_OK);
    assert(output.value == 22u);
    assert(paramSlotStoreAbortPendingActivation(&store) == PARAM_SLOT_OK);
    assert(paramSlotStoreSetActivePending(&store, 3u) == PARAM_SLOT_OK);
    assert(paramSlotStoreFinishPendingActivation(&store) == PARAM_SLOT_OK);
    assert(paramSlotStoreReadRuntime(&store, &output, sizeof(output)) ==
        PARAM_SLOT_OK);
    assert(output.value == 33u);

    /* Corrupt committed runtime data is rebuilt from defaults; libraries are
       left byte-for-byte addressable. */
    assert(paramSlotStoreGetRuntimeMeta(&store, &runtimeMeta) == PARAM_SLOT_OK);
    paramSlotTestFlash[(14u + runtimeMeta.bank) * FLASH_PAGE_SIZE] ^= 0x01u;
    assert(paramSlotStoreInit(&rebooted, sizeof(testBlob), validate, &defaults) ==
        PARAM_SLOT_OK);
    assert(paramSlotStoreRuntimeDefaultsRewritten(&rebooted) == 1u);
    assert(paramSlotStoreReadRuntime(&rebooted, &output, sizeof(output)) ==
        PARAM_SLOT_OK);
    assert(output.value == 99u);
    assert(paramSlotStoreRead(&rebooted, 3u, &output, sizeof(output)) ==
        PARAM_SLOT_OK);
    assert(output.value == 33u);

    store = rebooted;
    assert(paramSlotStoreInit(&rebooted, sizeof(testBlob), validate, &defaults) ==
        PARAM_SLOT_OK);
    assert(paramSlotStoreRuntimeDefaultsRewritten(&rebooted) == 0u);

    /* Selector readback uncertainty is reconciled for runtime as well. */
    selectorReadFaultMode = 1u;
    assert(paramSlotStoreSaveRuntime(&rebooted, &legacy, sizeof(legacy)) ==
        PARAM_SLOT_OK);
    assert(paramSlotStoreReadRuntime(&rebooted, &output, sizeof(output)) ==
        PARAM_SLOT_OK);
    assert(output.value == 11u);

    /* A prepared library bank is re-read immediately before COMMIT. */
    memset(paramSlotTestFlash, 0xFF, sizeof(paramSlotTestFlash));
    assert(paramSlotStoreInit(&store, sizeof(testBlob), validate, &defaults) ==
        PARAM_SLOT_OK);
    assert(paramSlotStorePrepare(&store, 2u, &candidate, sizeof(candidate),
        301u) == PARAM_SLOT_OK);
    paramSlotTestFlash[2u * FLASH_PAGE_SIZE] ^= 0x01u;
    assert(paramSlotStoreCommit(&store, 2u, 301u, 0u) ==
        PARAM_SLOT_VERIFY_FAILED);
    assert(paramSlotStoreGetPending(&store, &pending) == PARAM_SLOT_EMPTY);
    assert(paramSlotStoreAbort(&store, 301u) == PARAM_SLOT_OK);

    /* FINISH repeats candidate validation from durable selector metadata, so
       reboot cannot turn a damaged committed library bank into final state. */
    assert(paramSlotStorePrepare(&store, 2u, &candidate, sizeof(candidate),
        302u) == PARAM_SLOT_OK);
    assert(paramSlotStoreCommit(&store, 2u, 302u, 0u) == PARAM_SLOT_OK);
    assert(paramSlotStoreGetMeta(&store, 2u, &slotMeta) == PARAM_SLOT_OK);
    paramSlotTestFlash[(2u + slotMeta.bank) * FLASH_PAGE_SIZE] ^= 0x01u;
    assert(paramSlotStoreInit(&rebooted, sizeof(testBlob), validate, &defaults) ==
        PARAM_SLOT_OK);
    assert(paramSlotStoreFinish(&rebooted, 302u) ==
        PARAM_SLOT_VERIFY_FAILED);
    assert(paramSlotStoreGetPending(&rebooted, &pending) == PARAM_SLOT_OK);
    assert(pending.transactionId == 302u);
    assert(paramSlotStoreAbort(&rebooted, 302u) == PARAM_SLOT_OK);
    assert(paramSlotStoreGetMeta(&rebooted, 2u, &slotMeta) == PARAM_SLOT_EMPTY);

    /* With no independently valid slot bank, a corrupt library selector is
       rebuilt as an empty directory.  Runtime remains independently bootable. */
    memset(paramSlotTestFlash, 0xFF, sizeof(paramSlotTestFlash));
    assert(paramSlotStoreInit(&store, sizeof(testBlob), validate, &defaults) ==
        PARAM_SLOT_OK);
    paramSlotTestFlash[10u * FLASH_PAGE_SIZE +
        offsetof(legacySlotSelectorFixture, crc)] ^= 0x01u;
    assert(paramSlotStoreInit(&rebooted, sizeof(testBlob), validate, &legacy) ==
        PARAM_SLOT_OK);
    assert(paramSlotStoreReadRuntime(&rebooted, &output, sizeof(output)) ==
        PARAM_SLOT_OK);
    assert(output.value == defaults.value);
    assert(paramSlotStoreGetMeta(&rebooted, 1u, &slotMeta) ==
        PARAM_SLOT_EMPTY);
    assert(paramSlotStoreGetPending(&rebooted, &pending) == PARAM_SLOT_EMPTY);

    /* The runtime selector uses the same fail-closed scan rule and therefore
       cannot silently rebuild defaults from a programmed-invalid journal. */
    memset(paramSlotTestFlash, 0xFF, sizeof(paramSlotTestFlash));
    assert(paramSlotStoreInit(&store, sizeof(testBlob), validate, &defaults) ==
        PARAM_SLOT_OK);
    paramSlotTestFlash[16u * FLASH_PAGE_SIZE + 60u] ^= 0x01u;
    assert(paramSlotStoreInit(&rebooted, sizeof(testBlob), validate, &legacy) ==
        PARAM_SLOT_IO_FAILED);
    assert(paramSlotStoreRuntimeDefaultsRewritten(&rebooted) == 0u);

    /* A magic-last committed selector that fails full validation is rebuilt
       from the older valid directory record. */
    memset(paramSlotTestFlash, 0xFF, sizeof(paramSlotTestFlash));
    assert(paramSlotStoreInit(&store, sizeof(testBlob), validate, &defaults) ==
        PARAM_SLOT_OK);
    {
        legacySlotSelectorFixture corrupt;
        memcpy(&corrupt, &paramSlotTestFlash[10u * FLASH_PAGE_SIZE],
            sizeof(corrupt));
        corrupt.sequence++;
        corrupt.crc = crc32IeeeCalc((const uint8_t *) &corrupt,
            (uint32_t) offsetof(legacySlotSelectorFixture, crc));
        corrupt.crc ^= 0x01u;
        memcpy(&paramSlotTestFlash[10u * FLASH_PAGE_SIZE + sizeof(corrupt)],
            &corrupt, sizeof(corrupt));
    }
    assert(paramSlotStoreInit(&rebooted, sizeof(testBlob), validate, &legacy) ==
        PARAM_SLOT_OK);
    assert(paramSlotStoreGetMeta(&rebooted, 1u, &slotMeta) ==
        PARAM_SLOT_EMPTY);
    assert(paramSlotStoreReadRuntime(&rebooted, &output, sizeof(output)) ==
        PARAM_SLOT_OK);
    assert(output.value == defaults.value);

    /* A pre-magic torn tail is not committed.  A factory-empty library stays
       EMPTY; only the independent runtime is initialized from defaults. */
    memset(paramSlotTestFlash, 0xFF, sizeof(paramSlotTestFlash));
    assert(paramSlotStoreInit(&store, sizeof(testBlob), validate, &defaults) ==
        PARAM_SLOT_OK);
    paramSlotTestFlash[10u * FLASH_PAGE_SIZE +
        sizeof(legacySlotSelectorFixture) + sizeof(uint32_t)] = 0u;
    assert(paramSlotStoreInit(&rebooted, sizeof(testBlob), validate, &legacy) ==
        PARAM_SLOT_OK);
    assert(paramSlotStoreGetMeta(&rebooted, 1u, &slotMeta) == PARAM_SLOT_EMPTY);

    /* Runtime selectors follow the same rule: a committed-invalid newer
       record blocks startup, while a pre-magic torn tail permits fallback. */
    memset(paramSlotTestFlash, 0xFF, sizeof(paramSlotTestFlash));
    assert(paramSlotStoreInit(&store, sizeof(testBlob), validate, &defaults) ==
        PARAM_SLOT_OK);
    {
        runtimeSelectorFixture corrupt;
        memcpy(&corrupt, &paramSlotTestFlash[16u * FLASH_PAGE_SIZE],
            sizeof(corrupt));
        corrupt.sequence++;
        corrupt.crc = crc32IeeeCalc((const uint8_t *) &corrupt,
            (uint32_t) offsetof(runtimeSelectorFixture, crc));
        corrupt.crc ^= 0x01u;
        memcpy(&paramSlotTestFlash[16u * FLASH_PAGE_SIZE + sizeof(corrupt)],
            &corrupt, sizeof(corrupt));
    }
    assert(paramSlotStoreInit(&rebooted, sizeof(testBlob), validate, &legacy) ==
        PARAM_SLOT_IO_FAILED);
    assert(paramSlotStoreRuntimeDefaultsRewritten(&rebooted) == 0u);

    memset(paramSlotTestFlash, 0xFF, sizeof(paramSlotTestFlash));
    assert(paramSlotStoreInit(&store, sizeof(testBlob), validate, &defaults) ==
        PARAM_SLOT_OK);
    paramSlotTestFlash[16u * FLASH_PAGE_SIZE +
        sizeof(runtimeSelectorFixture) + sizeof(uint32_t)] = 0u;
    assert(paramSlotStoreInit(&rebooted, sizeof(testBlob), validate, &legacy) ==
        PARAM_SLOT_OK);
    assert(paramSlotStoreReadRuntime(&rebooted, &output, sizeof(output)) ==
        PARAM_SLOT_OK);
    assert(output.value == defaults.value);

    testSelectorSemanticPoisoning();
    testNonWordAlignedBlobDoesNotOverrun();

    puts("param runtime/library store tests PASS");
    return 0;
}
