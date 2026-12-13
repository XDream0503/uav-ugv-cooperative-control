#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "zf_driver_flash.h"

#if defined(TEST_CORE3_SELECTOR)
#include "../../core3_cyt4bb7/project/code/config/core3VisionParamsPersistence.c"
#define TEST_LABEL                         "core3"
#define TEST_PARAMS                        core3VisionParamsStruct
#define TEST_SLOT_META                     core3VisionParamsSlotMeta
#define TEST_LIBRARY_META                  core3VisionParamsLibraryMeta
#define TEST_LOAD_DEFAULTS                 core3VisionParamsLoadDefaults
#define TEST_FLASH_LOAD                    core3VisionParamsFlashLoad
#define TEST_PREPARE_SLOT                  core3VisionParamsFlashPrepareSlot
#define TEST_COMMIT_PREPARED               core3VisionParamsFlashCommitPrepared
#define TEST_ABORT_TRANSACTION             core3VisionParamsFlashAbortTransaction
#define TEST_FINISH_TRANSACTION            core3VisionParamsFlashFinishTransaction
#define TEST_READ_SLOT                     core3VisionParamsFlashReadSlot
#define TEST_INSPECT_SLOT                  core3VisionParamsFlashInspectSlot
#define TEST_SAVE_SLOT                     core3VisionParamsFlashSaveSlot
#define TEST_READ_RUNTIME                  core3VisionParamsFlashReadRuntime
#define TEST_GET_RUNTIME_META              core3VisionParamsFlashGetRuntimeMeta
#define TEST_MUTATION_PENDING              core3VisionParamsFlashMutationPending
#define TEST_RUNTIME_META                  core3VisionParamsRuntimeMeta
#define TEST_PREPARE_RUNTIME_FROM_SLOT      core3VisionParamsFlashPrepareRuntimeFromSlot
#define TEST_COMMIT_RUNTIME                core3VisionParamsFlashCommitRuntime
#define TEST_GET_ACTIVE                    core3VisionParamsFlashGetActiveSlot
#define TEST_COMMIT_ACTIVE                 core3VisionParamsCommit
#define TEST_ACTIVE_PARAMS                 core3VisionParamsGetActive
#define TEST_SAVE_OK                       CORE3_VISION_PARAMS_SAVE_VERIFIED
#define TEST_SAVE_FAILED                   CORE3_VISION_PARAMS_SAVE_WRITE_FAILED
#define TEST_SAVE_VERIFY_FAILED            CORE3_VISION_PARAMS_SAVE_VERIFY_FAILED
#define TEST_LOAD_INITIALIZED              CORE3_VISION_PARAMS_LOAD_BLANK_INITIALIZED
#define TEST_LOAD_REWRITTEN                CORE3_VISION_PARAMS_LOAD_DEFAULTS_REWRITTEN
#define TEST_LOAD_VALID                    CORE3_VISION_PARAMS_LOAD_VALID
#define TEST_LOAD_FAILED                   CORE3_VISION_PARAMS_LOAD_READ_FAILED
#define TEST_LIBRARY_EMPTY                 CORE3_VISION_PARAMS_LIBRARY_EMPTY
#define TEST_LIBRARY_INVALID               CORE3_VISION_PARAMS_LIBRARY_INVALID
#define TEST_SELECTOR_PAGE_A               CORE3_SLOT_SELECTOR_PAGE_A
#define TEST_SELECTOR_PAGE_B               CORE3_SLOT_SELECTOR_PAGE_B
#define TEST_SELECTOR_WORDS                CORE3_SELECTOR_WORDS
#define TEST_RUNTIME_DATA_PAGE_A           CORE3_RUNTIME_DATA_PAGE_A
#define TEST_RUNTIME_SELECTOR_PAGE_A       CORE3_RUNTIME_SELECTOR_PAGE_A
#define TEST_RUNTIME_SELECTOR_BYTES        CORE3_RUNTIME_SELECTOR_BYTES
#define TEST_RUNTIME_SELECTOR_TYPE         core3RuntimeSelector
#define TEST_SELECTOR_TYPE                 core3SlotSelector
#define TEST_SLOT_COUNT                    CORE3_VISION_PARAMS_SLOT_COUNT
#elif defined(TEST_CORE4_SELECTOR)
#include "../../core4_cyt4bb7/project/code/config/core4VisionParamsPersistence.c"
#define TEST_LABEL                         "core4"
#define TEST_PARAMS                        core4VisionParamsStruct
#define TEST_SLOT_META                     core4VisionParamsSlotMeta
#define TEST_LIBRARY_META                  core4VisionParamsLibraryMeta
#define TEST_LOAD_DEFAULTS                 core4VisionParamsLoadDefaults
#define TEST_FLASH_LOAD                    core4VisionParamsFlashLoad
#define TEST_PREPARE_SLOT                  core4VisionParamsFlashPrepareSlot
#define TEST_COMMIT_PREPARED               core4VisionParamsFlashCommitPrepared
#define TEST_ABORT_TRANSACTION             core4VisionParamsFlashAbortTransaction
#define TEST_FINISH_TRANSACTION            core4VisionParamsFlashFinishTransaction
#define TEST_READ_SLOT                     core4VisionParamsFlashReadSlot
#define TEST_INSPECT_SLOT                  core4VisionParamsFlashInspectSlot
#define TEST_SAVE_SLOT                     core4VisionParamsFlashSaveSlot
#define TEST_READ_RUNTIME                  core4VisionParamsFlashReadRuntime
#define TEST_GET_RUNTIME_META              core4VisionParamsFlashGetRuntimeMeta
#define TEST_MUTATION_PENDING              core4VisionParamsFlashMutationPending
#define TEST_RUNTIME_META                  core4VisionParamsRuntimeMeta
#define TEST_PREPARE_RUNTIME_FROM_SLOT      core4VisionParamsFlashPrepareRuntimeFromSlot
#define TEST_COMMIT_RUNTIME                core4VisionParamsFlashCommitRuntime
#define TEST_GET_ACTIVE                    core4VisionParamsFlashGetActiveSlot
#define TEST_COMMIT_ACTIVE                 core4VisionParamsCommit
#define TEST_ACTIVE_PARAMS                 core4VisionParamsGetActive
#define TEST_SAVE_OK                       CORE4_VISION_PARAMS_SAVE_VERIFIED
#define TEST_SAVE_FAILED                   CORE4_VISION_PARAMS_SAVE_WRITE_FAILED
#define TEST_SAVE_VERIFY_FAILED            CORE4_VISION_PARAMS_SAVE_VERIFY_FAILED
#define TEST_LOAD_INITIALIZED              CORE4_VISION_PARAMS_LOAD_BLANK_INITIALIZED
#define TEST_LOAD_REWRITTEN                CORE4_VISION_PARAMS_LOAD_DEFAULTS_REWRITTEN
#define TEST_LOAD_VALID                    CORE4_VISION_PARAMS_LOAD_VALID
#define TEST_LOAD_FAILED                   CORE4_VISION_PARAMS_LOAD_READ_FAILED
#define TEST_LIBRARY_EMPTY                 CORE4_VISION_PARAMS_LIBRARY_EMPTY
#define TEST_LIBRARY_INVALID               CORE4_VISION_PARAMS_LIBRARY_INVALID
#define TEST_SELECTOR_PAGE_A               CORE4_SLOT_SELECTOR_PAGE_A
#define TEST_SELECTOR_PAGE_B               CORE4_SLOT_SELECTOR_PAGE_B
#define TEST_SELECTOR_WORDS                CORE4_SELECTOR_WORDS
#define TEST_RUNTIME_DATA_PAGE_A           CORE4_RUNTIME_DATA_PAGE_A
#define TEST_RUNTIME_SELECTOR_PAGE_A       CORE4_RUNTIME_SELECTOR_PAGE_A
#define TEST_RUNTIME_SELECTOR_BYTES        CORE4_RUNTIME_SELECTOR_BYTES
#define TEST_RUNTIME_SELECTOR_TYPE         core4RuntimeSelector
#define TEST_SELECTOR_TYPE                 core4SlotSelector
#define TEST_SLOT_COUNT                    CORE4_VISION_PARAMS_SLOT_COUNT
#else
#error Select TEST_CORE3_SELECTOR or TEST_CORE4_SELECTOR
#endif

uint8_t paramRuntimeTestFlash[FLASH_PAGE_NUM * FLASH_PAGE_SIZE];
#define paramSlotTestFlash paramRuntimeTestFlash
flash_data_union flash_union_buffer[FLASH_PAGE_LENGTH];

typedef enum
{
    SELECTOR_FAULT_NONE = 0,
    SELECTOR_FAULT_MAGIC_PREWRITE_FAIL_ONCE,
    SELECTOR_FAULT_POST_MAGIC_READ_FAIL_ONCE,
    SELECTOR_FAULT_POST_MAGIC_READ_FAIL_PERSIST
} selectorFaultMode;

static selectorFaultMode selectorFault;
static uint8_t postMagicReadFaultArmed;

static uint8_t selectorWordAddress(const uint32_t *address, uint32_t *wordIndex)
{
    uintptr_t base = (uintptr_t) paramSlotTestFlash;
    uintptr_t target = (uintptr_t) address;
    uintptr_t offset;
    uint32_t page;

    if ((target < base) || (target + sizeof(uint32_t) >
        base + sizeof(paramSlotTestFlash))) return 0u;
    offset = target - base;
    page = (uint32_t) (offset / FLASH_PAGE_SIZE);
    if ((page != TEST_SELECTOR_PAGE_A) && (page != TEST_SELECTOR_PAGE_B))
        return 0u;
    if (wordIndex != NULL)
        *wordIndex = (uint32_t) ((offset % FLASH_PAGE_SIZE) / sizeof(uint32_t));
    return 1u;
}

static void clearSelectorFault(void)
{
    selectorFault = SELECTOR_FAULT_NONE;
    postMagicReadFaultArmed = 0u;
}

static void armSelectorFault(selectorFaultMode mode)
{
    selectorFault = mode;
    postMagicReadFaultArmed = 0u;
}

static void resetRuntimeAndFlash(void)
{
    memset(paramSlotTestFlash, 0xFF, sizeof(paramSlotTestFlash));
    memset(flash_union_buffer, 0, sizeof(flash_union_buffer));
    memset(g_flashWords, 0, sizeof(g_flashWords));
    memset(&g_selector, 0, sizeof(g_selector));
    memset(&g_status, 0, sizeof(g_status));
    memset(&g_prepared, 0, sizeof(g_prepared));
    g_flashReady = 0u;
    g_selectorReady = 0u;
    g_selectorPage = 0u;
    g_selectorRecord = 0u;
    g_selectorUncertain = 0u;
    g_selectorUncertainHadDurable = 0u;
    memset(&g_runtimeSelector, 0, sizeof(g_runtimeSelector));
    memset(&g_runtimePrepared, 0, sizeof(g_runtimePrepared));
    g_runtimeSelectorReady = 0u;
    g_runtimeSelectorPage = 0u;
    g_runtimeSelectorRecord = 0u;
    g_runtimeSelectorUncertain = 0u;
    g_runtimeSelectorUncertainHadDurable = 0u;
    clearSelectorFault();
}

static void resetVolatileState(void)
{
    memset(g_flashWords, 0, sizeof(g_flashWords));
    memset(&g_selector, 0, sizeof(g_selector));
    memset(&g_status, 0, sizeof(g_status));
    memset(&g_prepared, 0, sizeof(g_prepared));
    memset(&g_runtimeSelector, 0, sizeof(g_runtimeSelector));
    memset(&g_runtimePrepared, 0, sizeof(g_runtimePrepared));
    g_flashReady = 0u;
    g_selectorReady = 0u;
    g_selectorPage = 0u;
    g_selectorRecord = 0u;
    g_selectorUncertain = 0u;
    g_selectorUncertainHadDurable = 0u;
    g_runtimeSelectorReady = 0u;
    g_runtimeSelectorPage = 0u;
    g_runtimeSelectorRecord = 0u;
    g_runtimeSelectorUncertain = 0u;
    g_runtimeSelectorUncertainHadDurable = 0u;
    clearSelectorFault();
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
void flash_read_page_to_buffer(uint32_t sector, uint32_t page, uint32_t words)
{
    (void) sector;
    memcpy(flash_union_buffer, &paramSlotTestFlash[page * FLASH_PAGE_SIZE],
        words * sizeof(uint32_t));
}
uint8_t flash_write_page_from_buffer(uint32_t sector, uint32_t page,
    uint32_t words)
{
    (void) sector;
    memcpy(&paramSlotTestFlash[page * FLASH_PAGE_SIZE], flash_union_buffer,
        words * sizeof(uint32_t));
    return 0u;
}
void flash_buffer_clear(void)
{
    memset(flash_union_buffer, 0, sizeof(flash_union_buffer));
}

cy_en_flashdrv_status_t Cy_FlashWriteWork(uintptr_t address,
    const uint32_t *data, uint32_t blocking)
{
    (void) blocking;
    *((uint32_t *) address) &= *data;
    return CY_FLASH_DRV_SUCCESS;
}

cy_en_flashdrv_status_t Cy_Flash_BlankCheck(void *base,
    const cy_stc_flash_blankcheck_config_t *config, uint32_t blocking)
{
    uint32_t i;
    (void) base;
    (void) blocking;
    if ((postMagicReadFaultArmed != 0u) &&
        selectorWordAddress(config->addrToBeChecked, NULL))
    {
        if (selectorFault == SELECTOR_FAULT_POST_MAGIC_READ_FAIL_ONCE)
            clearSelectorFault();
        return (cy_en_flashdrv_status_t) 2u;
    }
    for (i = 0u; i < config->numOfWordsToBeChecked; i++)
        if (config->addrToBeChecked[i] != UINT32_MAX)
            return CY_FLASH_DRV_FLASH_NOT_ERASED;
    return CY_FLASH_DRV_SUCCESS;
}

cy_en_flashdrv_status_t Cy_Flash_EraseSector(void *base,
    const cy_stc_flash_erasesector_config_t *config, uint32_t blocking)
{
    uintptr_t offset = (uintptr_t) config->Addr - (uintptr_t) paramSlotTestFlash;
    (void) base;
    (void) blocking;
    memset(&paramSlotTestFlash[(offset / FLASH_PAGE_SIZE) * FLASH_PAGE_SIZE],
        0xFF, FLASH_PAGE_SIZE);
    return CY_FLASH_DRV_SUCCESS;
}

cy_en_flashdrv_status_t Cy_Flash_ProgramRow(void *base,
    const cy_stc_flash_programrow_config_t *config, uint32_t blocking)
{
    uint32_t wordIndex = 0u;
    uint8_t selectorMagic;
    (void) base;
    (void) blocking;
    selectorMagic = (uint8_t) (selectorWordAddress(config->destAddr, &wordIndex) &&
        ((wordIndex % TEST_SELECTOR_WORDS) == 0u));
    if ((selectorMagic != 0u) &&
        (selectorFault == SELECTOR_FAULT_MAGIC_PREWRITE_FAIL_ONCE))
    {
        clearSelectorFault();
        return (cy_en_flashdrv_status_t) 2u;
    }
    *((uint32_t *) config->destAddr) &= *config->dataAddr;
    if ((selectorMagic != 0u) &&
        ((selectorFault == SELECTOR_FAULT_POST_MAGIC_READ_FAIL_ONCE) ||
         (selectorFault == SELECTOR_FAULT_POST_MAGIC_READ_FAIL_PERSIST)))
    {
        postMagicReadFaultArmed = 1u;
    }
    return CY_FLASH_DRV_SUCCESS;
}

static void initializeBaseline(TEST_PARAMS *params)
{
    TEST_LIBRARY_META meta;
    uint32_t slot;
    uint32_t byteIndex;
    resetRuntimeAndFlash();
    TEST_LOAD_DEFAULTS(params);
    assert(TEST_FLASH_LOAD(params) == TEST_LOAD_INITIALIZED);
    assert(TEST_GET_ACTIVE() == 0u);
    assert(g_selectorReady == 1u);
    for (slot = 0u; slot < TEST_SLOT_COUNT; slot++)
    {
        assert(TEST_INSPECT_SLOT((uint8_t) slot, &meta) == TEST_LOAD_VALID);
        assert(meta.state == TEST_LIBRARY_EMPTY);
    }
    for (byteIndex = 0u; byteIndex < TEST_SLOT_COUNT * 2u * FLASH_PAGE_SIZE;
        byteIndex++)
    {
        assert(paramSlotTestFlash[byteIndex] == 0xFFu);
    }
}

static void testInvalidLegacyIsDiagnosedWithoutOverwrite(void)
{
    TEST_PARAMS params;
    TEST_LIBRARY_META meta;

    resetRuntimeAndFlash();
    paramSlotTestFlash[0u] = 0u;
    TEST_LOAD_DEFAULTS(&params);
    assert(TEST_FLASH_LOAD(&params) == TEST_LOAD_VALID);
    assert(paramSlotTestFlash[0u] == 0u);
    assert(TEST_INSPECT_SLOT(0u, &meta) == TEST_LOAD_VALID);
    assert(meta.state == TEST_LIBRARY_INVALID);
    assert(g_status.libraryLoad == TEST_LOAD_FAILED);
}

static void testFirstSelectorPartialRecordRebuildsFromData(void)
{
    TEST_PARAMS params;

    resetRuntimeAndFlash();
    TEST_LOAD_DEFAULTS(&params);
    armSelectorFault(SELECTOR_FAULT_MAGIC_PREWRITE_FAIL_ONCE);
    assert(TEST_FLASH_LOAD(&params) != TEST_LOAD_INITIALIZED);
    assert(g_selectorReady == 0u);
    assert(g_selectorUncertain == 1u);
    assert(g_selectorUncertainHadDurable == 0u);
    assert(TEST_MUTATION_PENDING() != 0u);

    /* A reboot reconstructs the library selector from verified slot data;
       the independent runtime remains the sole startup source. */
    resetVolatileState();
    TEST_LOAD_DEFAULTS(&params);
    assert(TEST_FLASH_LOAD(&params) == TEST_LOAD_VALID);
    assert(TEST_GET_ACTIVE() == 0u);
    assert(g_selectorReady != 0u);
    assert(g_status.libraryLoad == TEST_LOAD_VALID);
    assert(g_status.runtimeLoad == TEST_LOAD_VALID);
}

static void testCommittedSelectorReconcilesTransientReadFailure(void)
{
    TEST_PARAMS params;
    TEST_PARAMS update;
    TEST_PARAMS readback;
    TEST_SLOT_META meta;
    const uint32_t transactionId = 101u;

    initializeBaseline(&params);
    update = params;
    update.exposure++;
    assert(TEST_PREPARE_SLOT(1u, &update, transactionId) == TEST_SAVE_OK);
    armSelectorFault(SELECTOR_FAULT_POST_MAGIC_READ_FAIL_ONCE);
    assert(TEST_COMMIT_PREPARED(1u, transactionId) == TEST_SAVE_OK);
    assert(g_selectorUncertain == 0u);
    assert(TEST_READ_SLOT(1u, &readback, &meta) == TEST_LOAD_VALID);
    assert(meta.transactionId == transactionId);
    assert(TEST_ABORT_TRANSACTION(transactionId) == TEST_SAVE_OK);
    assert(TEST_GET_ACTIVE() == 0u);
    assert(TEST_READ_SLOT(1u, &readback, &meta) == TEST_LOAD_FAILED);
}

static void testPersistentReadFailureBlocksUntilDurableAbort(void)
{
    TEST_PARAMS params;
    TEST_PARAMS update;
    TEST_PARAMS readback;
    TEST_SLOT_META meta;
    const uint32_t transactionId = 102u;

    initializeBaseline(&params);
    update = params;
    update.exposure++;
    assert(TEST_PREPARE_SLOT(1u, &update, transactionId) == TEST_SAVE_OK);
    armSelectorFault(SELECTOR_FAULT_POST_MAGIC_READ_FAIL_PERSIST);
    assert(TEST_COMMIT_PREPARED(1u, transactionId) == TEST_SAVE_FAILED);
    assert(g_selectorUncertain == 1u);
    assert(g_selectorUncertainHadDurable == 1u);
    assert(TEST_ABORT_TRANSACTION(transactionId) == TEST_SAVE_FAILED);
    assert(TEST_FINISH_TRANSACTION(transactionId) == TEST_SAVE_FAILED);

    clearSelectorFault();
    assert(TEST_ABORT_TRANSACTION(transactionId) == TEST_SAVE_OK);
    assert(g_selectorUncertain == 0u);
    assert(TEST_GET_ACTIVE() == 0u);
    assert(TEST_READ_SLOT(1u, &readback, &meta) == TEST_LOAD_FAILED);
}

static void testAbortSelectorReadFailureIsRetryable(void)
{
    TEST_PARAMS params;
    TEST_PARAMS update;
    TEST_PARAMS readback;
    TEST_SLOT_META meta;
    const uint32_t transactionId = 103u;

    initializeBaseline(&params);
    update = params;
    update.exposure++;
    assert(TEST_PREPARE_SLOT(1u, &update, transactionId) == TEST_SAVE_OK);
    assert(TEST_COMMIT_PREPARED(1u, transactionId) == TEST_SAVE_OK);
    armSelectorFault(SELECTOR_FAULT_POST_MAGIC_READ_FAIL_PERSIST);
    assert(TEST_ABORT_TRANSACTION(transactionId) == TEST_SAVE_FAILED);
    assert(g_selectorUncertain == 1u);

    clearSelectorFault();
    assert(TEST_ABORT_TRANSACTION(transactionId) == TEST_SAVE_OK);
    assert(g_selectorUncertain == 0u);
    assert(TEST_GET_ACTIVE() == 0u);
    assert(TEST_READ_SLOT(1u, &readback, &meta) == TEST_LOAD_FAILED);
}

static void testRuntimeIsIndependentAndFinishesAfterReboot(void)
{
    TEST_PARAMS baseline;
    TEST_PARAMS update;
    TEST_PARAMS readback;
    const uint32_t transactionId = 201u;

    initializeBaseline(&baseline);
    update = baseline;
    update.exposure++;
    assert(TEST_SAVE_SLOT(1u, &update, 0u) == TEST_SAVE_OK);
    assert(TEST_READ_RUNTIME(&readback) == TEST_LOAD_VALID);
    assert(readback.exposure == baseline.exposure);
    assert(TEST_PREPARE_RUNTIME_FROM_SLOT(1u, transactionId) == TEST_SAVE_OK);
    assert(TEST_COMMIT_RUNTIME(transactionId) == TEST_SAVE_OK);
    assert(TEST_MUTATION_PENDING() != 0u);
    assert(TEST_READ_RUNTIME(&readback) == TEST_LOAD_VALID);
    assert(readback.exposure == baseline.exposure);

    resetVolatileState();
    TEST_LOAD_DEFAULTS(&readback);
    assert(TEST_FLASH_LOAD(&readback) == TEST_LOAD_VALID);
    assert(readback.exposure == baseline.exposure);
    assert(TEST_FINISH_TRANSACTION(transactionId) == TEST_SAVE_OK);
    assert(TEST_MUTATION_PENDING() == 0u);
    assert(TEST_READ_RUNTIME(&readback) == TEST_LOAD_VALID);
    assert(readback.exposure == update.exposure);
}

static void testCorruptPendingRuntimeRemainsAbortable(void)
{
    TEST_PARAMS baseline;
    TEST_PARAMS update;
    TEST_PARAMS readback;
    TEST_RUNTIME_META meta;
    const uint32_t transactionId = 202u;
    uint8_t candidateBank;

    initializeBaseline(&baseline);
    update = baseline;
    update.exposure++;
    assert(TEST_SAVE_SLOT(1u, &update, 0u) == TEST_SAVE_OK);
    assert(TEST_PREPARE_RUNTIME_FROM_SLOT(1u, UINT32_MAX) == TEST_SAVE_FAILED);
    assert(TEST_PREPARE_RUNTIME_FROM_SLOT(1u, transactionId) == TEST_SAVE_OK);
    assert(TEST_COMMIT_RUNTIME(transactionId) == TEST_SAVE_OK);
    assert(TEST_GET_RUNTIME_META(&meta) == TEST_LOAD_VALID);
    assert(meta.pending != 0u);
    candidateBank = (uint8_t) (meta.bank ^ 1u);
    paramSlotTestFlash[(TEST_RUNTIME_DATA_PAGE_A + candidateBank) *
        FLASH_PAGE_SIZE] ^= 0x01u;

    resetVolatileState();
    TEST_LOAD_DEFAULTS(&readback);
    assert(TEST_FLASH_LOAD(&readback) == TEST_LOAD_VALID);
    assert(readback.exposure == baseline.exposure);
    assert(TEST_FINISH_TRANSACTION(transactionId) == TEST_SAVE_VERIFY_FAILED);
    assert(TEST_ABORT_TRANSACTION(transactionId) == TEST_SAVE_OK);
    assert(TEST_READ_RUNTIME(&readback) == TEST_LOAD_VALID);
    assert(readback.exposure == baseline.exposure);
}

static void testRuntimeDecisionReadFailureRemainsRetryable(void)
{
    TEST_PARAMS baseline;
    TEST_PARAMS update;
    TEST_PARAMS readback;
    TEST_RUNTIME_META meta;
    const uint32_t finishTransaction = 203u;
    const uint32_t abortTransaction = 204u;
    uint32_t candidateAddress;
    uint32_t rollbackAddress;

    initializeBaseline(&baseline);
    update = baseline;
    update.exposure++;
    assert(TEST_SAVE_SLOT(0u, &baseline, 0u) == TEST_SAVE_OK);
    assert(TEST_SAVE_SLOT(1u, &update, 0u) == TEST_SAVE_OK);
    assert(TEST_PREPARE_RUNTIME_FROM_SLOT(1u, finishTransaction) == TEST_SAVE_OK);
    assert(TEST_COMMIT_RUNTIME(finishTransaction) == TEST_SAVE_OK);
    assert(TEST_GET_RUNTIME_META(&meta) == TEST_LOAD_VALID);
    candidateAddress = (TEST_RUNTIME_DATA_PAGE_A + (meta.bank ^ 1u)) *
        FLASH_PAGE_SIZE;
    paramSlotTestFlash[candidateAddress] ^= 0x01u;
    assert(TEST_FINISH_TRANSACTION(finishTransaction) ==
        TEST_SAVE_VERIFY_FAILED);
    assert(g_runtimeSelector.pending != 0u);
    paramSlotTestFlash[candidateAddress] ^= 0x01u;
    assert(TEST_FINISH_TRANSACTION(finishTransaction) == TEST_SAVE_OK);
    assert(TEST_READ_RUNTIME(&readback) == TEST_LOAD_VALID);
    assert(readback.exposure == update.exposure);

    assert(TEST_PREPARE_RUNTIME_FROM_SLOT(0u, abortTransaction) == TEST_SAVE_OK);
    assert(TEST_COMMIT_RUNTIME(abortTransaction) == TEST_SAVE_OK);
    assert(TEST_GET_RUNTIME_META(&meta) == TEST_LOAD_VALID);
    rollbackAddress = (TEST_RUNTIME_DATA_PAGE_A + meta.bank) *
        FLASH_PAGE_SIZE;
    paramSlotTestFlash[rollbackAddress] ^= 0x01u;
    assert(TEST_ABORT_TRANSACTION(abortTransaction) == TEST_SAVE_FAILED);
    assert(g_runtimeSelector.pending != 0u);
    paramSlotTestFlash[rollbackAddress] ^= 0x01u;
    assert(TEST_ABORT_TRANSACTION(abortTransaction) == TEST_SAVE_OK);
    assert(TEST_READ_RUNTIME(&readback) == TEST_LOAD_VALID);
    assert(readback.exposure == update.exposure);
}

static void testCorruptLibrarySelectorRebuildsFromData(void)
{
    TEST_PARAMS baseline;
    TEST_PARAMS readback;
    uint32_t crcOffset;

    initializeBaseline(&baseline);
    crcOffset = (uint32_t) g_selectorPage * FLASH_PAGE_SIZE +
        (uint32_t) g_selectorRecord * TEST_SELECTOR_WORDS * sizeof(uint32_t) +
        (TEST_SELECTOR_WORDS - 1u) * sizeof(uint32_t);
    paramSlotTestFlash[crcOffset] ^= 0x01u;

    resetVolatileState();
    TEST_LOAD_DEFAULTS(&readback);
    assert(TEST_FLASH_LOAD(&readback) == TEST_LOAD_VALID);
    assert(g_selectorReady != 0u);
    assert(g_status.libraryLoad == TEST_LOAD_VALID);
    assert(g_status.runtimeLoad == TEST_LOAD_VALID);
    assert(g_status.runtimeDefaultsRewritten == 0u);
    assert(readback.exposure == baseline.exposure);
}

static void testMalformedPendingLibrarySelectorRebuilds(uint32_t badSlot)
{
    TEST_PARAMS baseline;
    TEST_PARAMS readback;
    TEST_SELECTOR_TYPE malformed;

    initializeBaseline(&baseline);
    malformed = g_selector;
    malformed.pendingTransactionId = 0x10203040u;
    malformed.rollbackActiveSlot = 0u;
    malformed.rollbackSlot = badSlot;
    malformed.rollbackBank = 0u;
    malformed.rollbackValid = 0u;
    malformed.rollbackGeneration = 0u;
    malformed.rollbackTransactionId = 0u;
    malformed.crc = crc32IeeeCalc((const uint8_t *) &malformed,
        (uint32_t) offsetof(TEST_SELECTOR_TYPE, crc));
    memset(&paramSlotTestFlash[TEST_SELECTOR_PAGE_A * FLASH_PAGE_SIZE],
        0xFF, FLASH_PAGE_SIZE);
    memset(&paramSlotTestFlash[TEST_SELECTOR_PAGE_B * FLASH_PAGE_SIZE],
        0xFF, FLASH_PAGE_SIZE);
    memcpy(&paramSlotTestFlash[TEST_SELECTOR_PAGE_A * FLASH_PAGE_SIZE],
        &malformed, sizeof(malformed));

    resetVolatileState();
    TEST_LOAD_DEFAULTS(&readback);
    assert(TEST_FLASH_LOAD(&readback) == TEST_LOAD_VALID);
    assert(g_selectorReady != 0u);
    assert(g_status.libraryLoad == TEST_LOAD_VALID);
    assert(g_status.runtimeLoad == TEST_LOAD_VALID);
    assert(readback.exposure == baseline.exposure);
}

static void testCorruptRuntimeSelectorFailsClosed(void)
{
    TEST_PARAMS params;
    uint32_t crcOffset;

    initializeBaseline(&params);
    crcOffset = (uint32_t) g_runtimeSelectorPage * FLASH_PAGE_SIZE +
        (uint32_t) g_runtimeSelectorRecord * TEST_RUNTIME_SELECTOR_BYTES +
        TEST_RUNTIME_SELECTOR_BYTES - sizeof(uint32_t);
    paramSlotTestFlash[crcOffset] ^= 0x01u;

    resetVolatileState();
    TEST_LOAD_DEFAULTS(&params);
    assert(TEST_FLASH_LOAD(&params) == TEST_LOAD_FAILED);
    assert(g_status.runtimeLoad == TEST_LOAD_FAILED);
    assert(g_status.runtimeDefaultsRewritten == 0u);
    assert(TEST_MUTATION_PENDING() != 0u);
}

static void testCommittedInvalidLibraryRepairsButRuntimeFailsClosed(void)
{
    TEST_PARAMS baseline;
    TEST_PARAMS readback;
    TEST_SELECTOR_TYPE corruptLibrary;
    TEST_RUNTIME_SELECTOR_TYPE corruptRuntime;
    uint32_t offset;

    initializeBaseline(&baseline);
    corruptLibrary = g_selector;
    corruptLibrary.generation++;
    corruptLibrary.crc = crc32IeeeCalc(
        (const uint8_t *) &corruptLibrary,
        (uint32_t) offsetof(TEST_SELECTOR_TYPE, crc));
    corruptLibrary.crc ^= 0x01u;
    offset = (uint32_t) g_selectorPage * FLASH_PAGE_SIZE +
        ((uint32_t) g_selectorRecord + 1u) *
        TEST_SELECTOR_WORDS * sizeof(uint32_t);
    assert((offset % FLASH_PAGE_SIZE) + sizeof(corruptLibrary) <=
        FLASH_PAGE_SIZE);
    memcpy(&paramSlotTestFlash[offset], &corruptLibrary,
        sizeof(corruptLibrary));

    resetVolatileState();
    TEST_LOAD_DEFAULTS(&readback);
    assert(TEST_FLASH_LOAD(&readback) == TEST_LOAD_VALID);
    assert(g_selectorReady != 0u);
    assert(g_status.libraryLoad == TEST_LOAD_VALID);
    assert(g_status.runtimeLoad == TEST_LOAD_VALID);
    assert(readback.exposure == baseline.exposure);

    initializeBaseline(&baseline);
    corruptRuntime = g_runtimeSelector;
    corruptRuntime.sequence++;
    corruptRuntime.crc = crc32IeeeCalc(
        (const uint8_t *) &corruptRuntime,
        (uint32_t) offsetof(TEST_RUNTIME_SELECTOR_TYPE, crc));
    corruptRuntime.crc ^= 0x01u;
    offset = (uint32_t) g_runtimeSelectorPage * FLASH_PAGE_SIZE +
        ((uint32_t) g_runtimeSelectorRecord + 1u) *
        TEST_RUNTIME_SELECTOR_BYTES;
    assert((offset % FLASH_PAGE_SIZE) + sizeof(corruptRuntime) <=
        FLASH_PAGE_SIZE);
    memcpy(&paramSlotTestFlash[offset], &corruptRuntime,
        sizeof(corruptRuntime));

    resetVolatileState();
    TEST_LOAD_DEFAULTS(&readback);
    assert(TEST_FLASH_LOAD(&readback) == TEST_LOAD_FAILED);
    assert(g_runtimeSelectorReady == 0u);
    assert(g_status.runtimeLoad == TEST_LOAD_FAILED);
    assert(g_status.runtimeDefaultsRewritten == 0u);
}

static void testPreMagicTornTailFallsBack(void)
{
    TEST_PARAMS baseline;
    TEST_PARAMS readback;
    uint32_t offset;

    initializeBaseline(&baseline);
    offset = (uint32_t) g_selectorPage * FLASH_PAGE_SIZE +
        ((uint32_t) g_selectorRecord + 1u) *
        TEST_SELECTOR_WORDS * sizeof(uint32_t);
    assert((offset % FLASH_PAGE_SIZE) + sizeof(TEST_SELECTOR_TYPE) <=
        FLASH_PAGE_SIZE);
    paramSlotTestFlash[offset + sizeof(uint32_t)] = 0u;

    resetVolatileState();
    TEST_LOAD_DEFAULTS(&readback);
    assert(TEST_FLASH_LOAD(&readback) == TEST_LOAD_VALID);
    assert(g_selectorReady != 0u);
    assert(g_status.libraryLoad == TEST_LOAD_VALID);
    assert(g_status.runtimeLoad == TEST_LOAD_VALID);
    assert(readback.exposure == baseline.exposure);

    initializeBaseline(&baseline);
    offset = (uint32_t) g_runtimeSelectorPage * FLASH_PAGE_SIZE +
        ((uint32_t) g_runtimeSelectorRecord + 1u) *
        TEST_RUNTIME_SELECTOR_BYTES;
    assert((offset % FLASH_PAGE_SIZE) + TEST_RUNTIME_SELECTOR_BYTES <=
        FLASH_PAGE_SIZE);
    paramSlotTestFlash[offset + sizeof(uint32_t)] = 0u;

    resetVolatileState();
    TEST_LOAD_DEFAULTS(&readback);
    assert(TEST_FLASH_LOAD(&readback) == TEST_LOAD_VALID);
    assert(g_runtimeSelectorReady != 0u);
    assert(g_status.runtimeLoad == TEST_LOAD_VALID);
    assert(readback.exposure == baseline.exposure);
}

static void testRuntimeDefaultsRewriteIsDiagnosable(void)
{
    TEST_PARAMS params;
    TEST_RUNTIME_META meta;

    initializeBaseline(&params);
    assert(TEST_GET_RUNTIME_META(&meta) == TEST_LOAD_VALID);
    paramSlotTestFlash[(TEST_RUNTIME_DATA_PAGE_A + meta.bank) *
        FLASH_PAGE_SIZE] ^= 0x01u;

    resetVolatileState();
    TEST_LOAD_DEFAULTS(&params);
    assert(TEST_FLASH_LOAD(&params) == TEST_LOAD_REWRITTEN);
    assert(g_status.runtimeLoad == TEST_LOAD_REWRITTEN);
    assert(g_status.runtimeDefaultsRewritten == 1u);

    resetVolatileState();
    TEST_LOAD_DEFAULTS(&params);
    assert(TEST_FLASH_LOAD(&params) == TEST_LOAD_VALID);
    assert(g_status.runtimeDefaultsRewritten == 0u);
}

static void testLibraryCandidateRevalidatedAtCommitAndFinish(void)
{
    TEST_PARAMS baseline;
    TEST_PARAMS update;
    TEST_PARAMS readback;
    TEST_SLOT_META meta;
    uint8_t bank;
    const uint32_t commitTransaction = 301u;
    const uint32_t finishTransaction = 302u;

    initializeBaseline(&baseline);
    update = baseline;
    update.exposure++;
    assert(TEST_PREPARE_SLOT(1u, &update, commitTransaction) == TEST_SAVE_OK);
    bank = g_prepared.bank;
    paramSlotTestFlash[slotPage(1u, bank) * FLASH_PAGE_SIZE] ^= 0x01u;
    assert(TEST_COMMIT_PREPARED(1u, commitTransaction) == TEST_SAVE_FAILED);
    assert(TEST_ABORT_TRANSACTION(commitTransaction) == TEST_SAVE_OK);

    initializeBaseline(&baseline);
    update = baseline;
    update.exposure++;
    assert(TEST_PREPARE_SLOT(1u, &update, finishTransaction) == TEST_SAVE_OK);
    assert(TEST_COMMIT_PREPARED(1u, finishTransaction) == TEST_SAVE_OK);
    bank = g_prepared.bank;
    paramSlotTestFlash[slotPage(1u, bank) * FLASH_PAGE_SIZE] ^= 0x01u;

    resetVolatileState();
    TEST_LOAD_DEFAULTS(&readback);
    assert(TEST_FLASH_LOAD(&readback) == TEST_LOAD_VALID);
    assert(TEST_FINISH_TRANSACTION(finishTransaction) ==
        TEST_SAVE_VERIFY_FAILED);
    assert(TEST_ABORT_TRANSACTION(finishTransaction) == TEST_SAVE_OK);
    assert(TEST_READ_SLOT(1u, &readback, &meta) == TEST_LOAD_FAILED);
}

static void testLibraryOnlyFinishAndAbortPreserveDirtyLiveParams(void)
{
    TEST_PARAMS baseline;
    TEST_PARAMS dirty;
    TEST_PARAMS library;

    initializeBaseline(&baseline);
    dirty = baseline;
    dirty.exposure += 7u;
    TEST_COMMIT_ACTIVE(&dirty);

    library = baseline;
    library.exposure++;
    assert(TEST_PREPARE_SLOT(1u, &library, 401u) == TEST_SAVE_OK);
    assert(TEST_COMMIT_PREPARED(1u, 401u) == TEST_SAVE_OK);
    assert(TEST_MUTATION_PENDING() != 0u);
    assert(TEST_FINISH_TRANSACTION(401u) == TEST_SAVE_OK);
    assert(TEST_MUTATION_PENDING() == 0u);
    assert(TEST_ACTIVE_PARAMS()->exposure == dirty.exposure);

    library.exposure++;
    assert(TEST_PREPARE_SLOT(2u, &library, 402u) == TEST_SAVE_OK);
    assert(TEST_COMMIT_PREPARED(2u, 402u) == TEST_SAVE_OK);
    assert(TEST_MUTATION_PENDING() != 0u);
    assert(TEST_ABORT_TRANSACTION(402u) == TEST_SAVE_OK);
    assert(TEST_MUTATION_PENDING() == 0u);
    assert(TEST_ACTIVE_PARAMS()->exposure == dirty.exposure);
}

static void sealLibrarySelector(TEST_SELECTOR_TYPE *selector)
{
    selector->crc = crc32IeeeCalc((const uint8_t *) selector,
        (uint32_t) offsetof(TEST_SELECTOR_TYPE, crc));
}

static void sealRuntimeSelector(TEST_RUNTIME_SELECTOR_TYPE *selector)
{
    selector->crc = crc32IeeeCalc((const uint8_t *) selector,
        (uint32_t) offsetof(TEST_RUNTIME_SELECTOR_TYPE, crc));
}

static void testSelectorSemanticMatrix(void)
{
    TEST_PARAMS baseline;
    TEST_PARAMS update;
    TEST_SELECTOR_TYPE validPending;
    TEST_SELECTOR_TYPE candidate;
    TEST_RUNTIME_SELECTOR_TYPE validRuntimePending;
    const uint32_t transactionId = 0x12345678u;

    initializeBaseline(&baseline);
    candidate = g_selector;
    candidate.activeSlot = 1u; /* Slot 2 is empty. */
    sealLibrarySelector(&candidate);
    assert(selectorValid(&candidate) == 0u);

    candidate = g_selector;
    candidate.rollbackGeneration = 1u;
    sealLibrarySelector(&candidate);
    assert(selectorValid(&candidate) == 0u);

    candidate = g_selector;
    candidate.valid[0u] = 2u; /* Former single-page legacy container. */
    candidate.bank[0u] = 0u;
    candidate.slotGeneration[0u] = 1u;
    candidate.transactionId[0u] = 0u;
    candidate.activeSlot = 0u;
    sealLibrarySelector(&candidate);
    assert(selectorValid(&candidate) != 0u);
    candidate.slotGeneration[0u] = 2u;
    sealLibrarySelector(&candidate);
    assert(selectorValid(&candidate) == 0u);

    update = baseline;
    update.exposure++;
    assert(TEST_SAVE_SLOT(1u, &update, 0u) == TEST_SAVE_OK);
    update.exposure++;
    assert(TEST_PREPARE_SLOT(1u, &update, transactionId) == TEST_SAVE_OK);
    assert(TEST_COMMIT_PREPARED(1u, transactionId) == TEST_SAVE_OK);
    validPending = g_selector;
    assert(selectorValid(&validPending) != 0u);

    /* Old firmware could switch activeSlot before the independent runtime
     * store existed.  The upgrade validator must accept this exact durable
     * regular-pending shape so initializeRuntime can migrate it. */
    candidate = validPending;
    candidate.activeSlot = candidate.rollbackSlot;
    sealLibrarySelector(&candidate);
    assert(selectorValid(&candidate) != 0u);

    candidate = validPending;
    candidate.bank[candidate.rollbackSlot] = candidate.rollbackBank;
    sealLibrarySelector(&candidate);
    assert(selectorValid(&candidate) == 0u);

    candidate = validPending;
    candidate.slotGeneration[candidate.rollbackSlot]++;
    if (candidate.slotGeneration[candidate.rollbackSlot] == 0u)
        candidate.slotGeneration[candidate.rollbackSlot] = 2u;
    sealLibrarySelector(&candidate);
    assert(selectorValid(&candidate) == 0u);

    assert(TEST_ABORT_TRANSACTION(transactionId) == TEST_SAVE_OK);
    assert(TEST_SAVE_SLOT(1u, &update, 0u) == TEST_SAVE_OK);
    candidate = g_selector;
    candidate.generation++;
    if (candidate.generation == 0u) candidate.generation = 1u;
    candidate.pendingTransactionId = UINT32_MAX;
    candidate.rollbackActiveSlot = candidate.activeSlot;
    candidate.rollbackSlot = 1u;
    candidate.rollbackBank = candidate.bank[1u];
    candidate.rollbackValid = candidate.valid[1u];
    candidate.rollbackGeneration = candidate.slotGeneration[1u];
    candidate.rollbackTransactionId = candidate.transactionId[1u];
    candidate.activeSlot = 1u;
    sealLibrarySelector(&candidate);
    assert(selectorValid(&candidate) != 0u);

    assert(TEST_PREPARE_RUNTIME_FROM_SLOT(1u, transactionId) == TEST_SAVE_OK);
    assert(TEST_COMMIT_RUNTIME(transactionId) == TEST_SAVE_OK);
    validRuntimePending = g_runtimeSelector;
    assert(runtimeSelectorValid(&validRuntimePending) != 0u);

    {
        TEST_RUNTIME_SELECTOR_TYPE poisoned = validRuntimePending;
        poisoned.bank = poisoned.rollbackBank;
        sealRuntimeSelector(&poisoned);
        assert(runtimeSelectorValid(&poisoned) == 0u);
        poisoned = validRuntimePending;
        poisoned.generation++;
        if (poisoned.generation == 0u) poisoned.generation = 2u;
        sealRuntimeSelector(&poisoned);
        assert(runtimeSelectorValid(&poisoned) == 0u);
        poisoned = validRuntimePending;
        poisoned.sequence = 0u;
        sealRuntimeSelector(&poisoned);
        assert(runtimeSelectorValid(&poisoned) == 0u);
        poisoned = validRuntimePending;
        poisoned.reserved[1u] = 1u;
        sealRuntimeSelector(&poisoned);
        assert(runtimeSelectorValid(&poisoned) == 0u);
    }
    assert(TEST_ABORT_TRANSACTION(transactionId) == TEST_SAVE_OK);
}

int main(void)
{
    testInvalidLegacyIsDiagnosedWithoutOverwrite();
    testFirstSelectorPartialRecordRebuildsFromData();
    testCommittedSelectorReconcilesTransientReadFailure();
    testPersistentReadFailureBlocksUntilDurableAbort();
    testAbortSelectorReadFailureIsRetryable();
    testRuntimeIsIndependentAndFinishesAfterReboot();
    testCorruptPendingRuntimeRemainsAbortable();
    testRuntimeDecisionReadFailureRemainsRetryable();
    testCorruptLibrarySelectorRebuildsFromData();
    testMalformedPendingLibrarySelectorRebuilds(TEST_SLOT_COUNT);
    testMalformedPendingLibrarySelectorRebuilds(0x100u);
    testCorruptRuntimeSelectorFailsClosed();
    testCommittedInvalidLibraryRepairsButRuntimeFailsClosed();
    testPreMagicTornTailFallsBack();
    testRuntimeDefaultsRewriteIsDiagnosable();
    testLibraryCandidateRevalidatedAtCommitAndFinish();
    testLibraryOnlyFinishAndAbortPreserveDirtyLiveParams();
    testSelectorSemanticMatrix();

    printf("%s selector real fault-injection tests PASS\n", TEST_LABEL);
    return 0;
}
