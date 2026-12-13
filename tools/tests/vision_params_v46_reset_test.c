
#include <assert.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "configBeaconFusion.h"
#include "configBeaconPlanning.h"
#include "configBeaconTrack.h"
#include "crc32Ieee.h"
#include "visionParams.h"
#include "visionParamsFlashSchemaInternal.h"
#include "zf_driver_flash.h"

static visionParamsStruct repository;
uint8_t paramRuntimeTestFlash[FLASH_PAGE_NUM * FLASH_PAGE_SIZE];
static uint8_t applyCount;
static uint8_t writeCount;
static uint32_t eraseBlockedPage;
static uint32_t writeBlockedPage;
static uint32_t writeSilentlyDroppedPage;
flash_data_union flash_union_buffer[FLASH_PAGE_LENGTH];

visionParamsStruct *visionParamsRepositoryMutable(void) { return &repository; }
void visionParamsLoadDefaults(void)
{
    memset(&repository, 0, sizeof(repository));
    repository.c4FreshGateMs = 77u;
    repository.planningVxSlewPerS = 30.0f;
    repository.planningVySlewPerS = 30.0f;
    repository.planningWzSlewPerS = 10.0f;
    repository.core3PlanningKpWz = CORE3_PLANNING_KP_WZ_DEFAULT;
    repository.core4PlanningKpWz = CORE4_PLANNING_KP_WZ_DEFAULT;
    repository.core3PlanningWzSign = CORE3_PLANNING_WZ_SIGN_DEFAULT;
    repository.core4PlanningWzSign = CORE4_PLANNING_WZ_SIGN_DEFAULT;
    repository.c1Core0PoseOffsetX = PLANNING_CORE0_POSE_OFFSET_X_DEFAULT;
    repository.c1Core0PoseOffsetY = PLANNING_CORE0_POSE_OFFSET_Y_DEFAULT;
    repository.c1EdgeBandLeft = VISION_TRACK_EDGE_BAND_C1_LEFT_DEFAULT;
    repository.c1EdgeBandRight = VISION_TRACK_EDGE_BAND_C1_RIGHT_DEFAULT;
    repository.c1EdgeBandTop = VISION_TRACK_EDGE_BAND_C1_TOP_DEFAULT;
    repository.c1EdgeBandBottom = VISION_TRACK_EDGE_BAND_C1_BOTTOM_DEFAULT;
    repository.c1BorderEnterLeft = VISION_TRACK_BORDER_ENTER_LEFT_DEFAULT;
    repository.c1BorderEnterRight = VISION_TRACK_BORDER_ENTER_RIGHT_DEFAULT;
    repository.c1BorderEnterTop = VISION_TRACK_BORDER_ENTER_TOP_DEFAULT;
    repository.c1BorderEnterBottom = VISION_TRACK_BORDER_ENTER_BOTTOM_DEFAULT;
    repository.c1BorderExitLeft = VISION_TRACK_BORDER_EXIT_LEFT_DEFAULT;
    repository.c1BorderExitRight = VISION_TRACK_BORDER_EXIT_RIGHT_DEFAULT;
    repository.c1BorderExitTop = VISION_TRACK_BORDER_EXIT_TOP_DEFAULT;
    repository.c1BorderExitBottom = VISION_TRACK_BORDER_EXIT_BOTTOM_DEFAULT;
    repository.core3Core0PoseOffsetX = CORE3_CORE0_POSE_OFFSET_X_DEFAULT;
    repository.core3Core0PoseOffsetY = CORE3_CORE0_POSE_OFFSET_Y_DEFAULT;
    repository.core4Core0PoseOffsetX = CORE4_CORE0_POSE_OFFSET_X_DEFAULT;
    repository.core4Core0PoseOffsetY = CORE4_CORE0_POSE_OFFSET_Y_DEFAULT;
    repository.core4MountYawRad = CORE4_CALIBRATION_YAW_RAD_DEFAULT;
    repository.core4MirrorX = CORE4_CALIBRATION_MIRROR_X_DEFAULT;
    repository.core4ErrorFwdSign = CORE4_CALIBRATION_FWD_SIGN_DEFAULT;
    repository.core4ErrorRightSign = CORE4_CALIBRATION_RIGHT_SIGN_DEFAULT;
}
void visionParamsClamp(void) {}
void visionParamsApply(void) { applyCount++; }
uint8_t visionParamsCommit(const visionParamsStruct *params)
{
    repository = *params;
    visionParamsApply();
    return 1u;
}
void flash_init(void) {}
uint8_t flash_check(uint32_t sector, uint32_t page)
{
    uint32_t i;
    (void) sector;
    for (i = 0u; i < FLASH_PAGE_SIZE; i++)
        if (paramRuntimeTestFlash[page * FLASH_PAGE_SIZE + i] != 0xFFu) return 1u;
    return 0u;
}
void flash_erase_page(uint32_t sector, uint32_t page)
{
    (void) sector;
    if (page == eraseBlockedPage) return;
    memset(&paramRuntimeTestFlash[page * FLASH_PAGE_SIZE], 0xFF, FLASH_PAGE_SIZE);
}
void flash_read_page_to_buffer(uint32_t sector, uint32_t page, uint32_t words)
{
    (void) sector;
    (void) page;
    memcpy(flash_union_buffer, &paramRuntimeTestFlash[page * FLASH_PAGE_SIZE], words * 4u);
}
uint8_t flash_write_page_from_buffer(uint32_t sector, uint32_t page, uint32_t words)
{
    (void) sector;
    if (page == writeBlockedPage) return 1u;
    if (page == writeSilentlyDroppedPage) return 0u;
    memcpy(&paramRuntimeTestFlash[page * FLASH_PAGE_SIZE], flash_union_buffer, words * 4u);
    writeCount++;
    return 0u;
}
void flash_buffer_clear(void) { memset(flash_union_buffer, 0, sizeof(flash_union_buffer)); }
cy_en_flashdrv_status_t Cy_FlashWriteWork(uintptr_t address,
    const uint32_t *data, uint32_t blocking)
{
    uintptr_t base = (uintptr_t) paramRuntimeTestFlash;
    uint32_t current;
    (void) blocking;
    if (address < base || address + 4u > base + sizeof(paramRuntimeTestFlash)) return 1u;
    memcpy(&current, (const void *) address, sizeof(current));
    if ((current & *data) != *data) return 1u;
    current &= *data;
    memcpy((void *) address, &current, sizeof(current));
    return CY_FLASH_DRV_SUCCESS;
}
cy_en_flashdrv_status_t Cy_Flash_BlankCheck(void *base,
    const cy_stc_flash_blankcheck_config_t *config, uint32_t blocking)
{
    uint32_t i;
    (void) base;
    (void) blocking;
    for (i = 0u; i < config->numOfWordsToBeChecked; i++)
        if (config->addrToBeChecked[i] != UINT32_MAX)
            return CY_FLASH_DRV_FLASH_NOT_ERASED;
    return CY_FLASH_DRV_SUCCESS;
}

static void resetHarness(void)
{
    memset(&repository, 0, sizeof(repository));
    memset(paramRuntimeTestFlash, 0xFF, sizeof(paramRuntimeTestFlash));
    applyCount = 0u;
    writeCount = 0u;
    eraseBlockedPage = UINT32_MAX;
    writeBlockedPage = UINT32_MAX;
    writeSilentlyDroppedPage = UINT32_MAX;
}

static visionParamsStruct defaultParams(void)
{
    visionParamsLoadDefaults();
    return repository;
}

static void installBlob(uint32_t version, const visionParamsStruct *params)
{
    visionFlashBlobStruct blob;
    memset(&blob, 0, sizeof(blob));
    blob.magic = VISION_FLASH_MAGIC;
    blob.version = version;
    blob.payloadBytes = (uint32_t) sizeof(blob);
    blob.param = *params;
    blob.crc = crc32IeeeCalc((const uint8_t *) &blob,
        (uint32_t) offsetof(visionFlashBlobStruct, crc));
    memcpy(paramRuntimeTestFlash, &blob, sizeof(blob));
}

static void installActualV46Blob(void)
{
    uint8_t blob[328u];
    uint32_t value;
    memset(blob, 0, sizeof(blob));
    value = VISION_FLASH_MAGIC;
    memcpy(&blob[0], &value, sizeof(value));
    value = 46u;
    memcpy(&blob[4], &value, sizeof(value));
    value = sizeof(blob);
    memcpy(&blob[8], &value, sizeof(value));
    value = crc32IeeeCalc(blob, 324u);
    memcpy(&blob[324], &value, sizeof(value));
    memcpy(paramRuntimeTestFlash, blob, sizeof(blob));
}

static void installCurrentSchemaEpochPage(uint32_t page)
{
    visionFlashEpochStruct epoch;
    memset(&epoch, 0, sizeof(epoch));
    epoch.magic = VISION_FLASH_EPOCH_MAGIC;
    epoch.version = VISION_FLASH_VERSION;
    epoch.recordBytes = sizeof(epoch);
    epoch.crc = crc32IeeeCalc((const uint8_t *) &epoch,
        (uint32_t) offsetof(visionFlashEpochStruct, crc));
    memcpy(&paramRuntimeTestFlash[page * FLASH_PAGE_SIZE],
        &epoch, sizeof(epoch));
}

static void installCurrentSchemaEpoch(void)
{
    installCurrentSchemaEpochPage(VISION_FLASH_EPOCH_PAGE_A);
    installCurrentSchemaEpochPage(VISION_FLASH_EPOCH_PAGE_B);
}

static visionFlashBlobStruct storedBlob(void)
{
    visionFlashBlobStruct blob;
    memcpy(&blob, paramRuntimeTestFlash, sizeof(blob));
    return blob;
}

static void assertCurrentDefaults(void)
{
    visionParamsStruct expected = defaultParams();
    visionParamsStruct actual;
    visionParamsRuntimeMeta meta;
    assert(visionParamsReadRuntime(&actual, &meta) == VISION_PARAMS_SLOT_OK);
    assert(meta.valid != 0u);
    assert(memcmp(&actual, &expected, sizeof(expected)) == 0);
}

static void testNonCurrentInputsRestoreDefaults(void)
{
    static const uint32_t versions[] = {
        1u, 17u, 40u, 41u, 42u, 43u, 44u, 45u, 46u, 47u, 49u
    };
    visionParamsStruct params;
    visionFlashBlobStruct blob;
    uint32_t i;

    resetHarness();
    visionParamsLoad();
    assert(writeCount != 0u && applyCount == 1u);
    assertCurrentDefaults();

    for (i = 0u; i < (uint32_t) (sizeof(versions) / sizeof(versions[0])); ++i)
    {
        resetHarness();
        params = defaultParams();
        params.planningKpVx = 0.25f;
        params.c1Core0PoseOffsetX = 16.0f;
        params.c1Core0PoseOffsetY = 60.0f;
        installBlob(versions[i], &params);
        visionParamsLoad();
        assert(writeCount != 0u && applyCount == 1u);
        assertCurrentDefaults();
    }

    resetHarness();
    installActualV46Blob();
    visionParamsLoad();
    assert(writeCount != 0u && applyCount == 1u);
    assertCurrentDefaults();

    resetHarness();
    params = defaultParams();
    installBlob(VISION_FLASH_VERSION, &params);
    blob = storedBlob();
    blob.crc ^= 1u;
    memcpy(paramRuntimeTestFlash, &blob, sizeof(blob));
    visionParamsLoad();
    assert(writeCount != 0u);
    assertCurrentDefaults();

    resetHarness();
    params = defaultParams();
    installBlob(VISION_FLASH_VERSION, &params);
    blob = storedBlob();
    blob.payloadBytes--;
    blob.crc = crc32IeeeCalc((const uint8_t *) &blob,
        (uint32_t) offsetof(visionFlashBlobStruct, crc));
    memcpy(paramRuntimeTestFlash, &blob, sizeof(blob));
    visionParamsLoad();
    assert(writeCount != 0u);
    assertCurrentDefaults();
}

static void testCurrentVersionDoesNotRewrite(void)
{
    visionParamsStruct params;

    resetHarness();
    params = defaultParams();
    params.planningKpVx = 0.45f;
    params.planningVxMin = 0.37f;
    params.planningVyMin = 0.19f;
    installBlob(VISION_FLASH_VERSION, &params);
    installCurrentSchemaEpoch();
    visionParamsLoad();
    /* The valid legacy page0 remains byte-for-byte unchanged, while the first
       upgraded boot materializes the independent runtime bank once. */
    assert(writeCount == 1u && applyCount == 1u);
    assert(repository.planningKpVx == 0.45f);
    assert(repository.planningVxMin == 0.37f);
    assert(repository.planningVyMin == 0.19f);
}

static void testMissingEpochDiscardsAllOldAssets(void)
{
    uint32_t page;
    resetHarness();
    for (page = 0u; page <= 17u; page++)
        memset(&paramRuntimeTestFlash[page * FLASH_PAGE_SIZE], 0xA5,
            FLASH_PAGE_SIZE);
    visionParamsLoad();
    assertCurrentDefaults();
    for (page = 0u; page <= 9u; page++)
        assert(flash_check(0u, page) == 0u);
    assert(flash_check(0u, 12u) == 0u);
    assert(flash_check(0u, 13u) == 0u);
    for (page = 1u; page <= 5u; page++)
    {
        visionParamsLibraryMeta meta;
        assert(visionParamsInspectSlot((uint8_t) page, &meta) ==
            VISION_PARAMS_SLOT_OK);
        assert(meta.state == VISION_PARAMS_LIBRARY_EMPTY);
    }
    assert(flash_check(0u, VISION_FLASH_EPOCH_PAGE_A) != 0u);
    assert(flash_check(0u, VISION_FLASH_EPOCH_PAGE_B) != 0u);
}

static void testEpochResetFailuresRemainFailClosed(void)
{
    visionParamsStruct params;
    resetHarness();
    memset(&paramRuntimeTestFlash[5u * FLASH_PAGE_SIZE], 0xA5,
        FLASH_PAGE_SIZE);
    eraseBlockedPage = 5u;
    visionParamsLoad();
    assert(applyCount == 1u);
    assert(visionParamsReadRuntime(&params, NULL) == VISION_PARAMS_SLOT_ERROR);
    assert(flash_check(0u, VISION_FLASH_EPOCH_PAGE_A) == 0u);
    assert(flash_check(0u, VISION_FLASH_EPOCH_PAGE_B) == 0u);

    resetHarness();
    writeSilentlyDroppedPage = VISION_FLASH_EPOCH_PAGE_B;
    visionParamsLoad();
    assert(applyCount == 1u);
    assert(visionParamsReadRuntime(&params, NULL) == VISION_PARAMS_SLOT_OK);
    assert(flash_check(0u, VISION_FLASH_EPOCH_PAGE_A) != 0u);
    assert(flash_check(0u, VISION_FLASH_EPOCH_PAGE_B) == 0u);

    writeSilentlyDroppedPage = UINT32_MAX;
    applyCount = 0u;
    writeCount = 0u;
    visionParamsLoad();
    assert(applyCount == 1u);
    assertCurrentDefaults();
    assert(flash_check(0u, VISION_FLASH_EPOCH_PAGE_B) != 0u);
}

static void testNoEpochCommitDisablesDirectFlashFacades(void)
{
    static uint8_t before[sizeof(paramRuntimeTestFlash)];
    visionParamsStruct params;
    visionParamsPendingInfo pending;
    visionParamsRuntimeMeta runtimeMeta;

    resetHarness();
    writeBlockedPage = VISION_FLASH_EPOCH_PAGE_A;
    writeSilentlyDroppedPage = VISION_FLASH_EPOCH_PAGE_B;
    visionParamsLoad();
    assert(applyCount == 1u);
    assert(visionParamsReadRuntime(&params, NULL) == VISION_PARAMS_SLOT_ERROR);
    memcpy(before, paramRuntimeTestFlash, sizeof(before));
    assert(visionParamsCommitPreparedSlot(1u, 1u, 0u) ==
        VISION_PARAMS_SLOT_ERROR);
    assert(visionParamsAbortPreparedSlot(1u) == VISION_PARAMS_SLOT_ERROR);
    assert(visionParamsFinishPreparedSlot(1u) == VISION_PARAMS_SLOT_ERROR);
    assert(visionParamsAbortPendingActivation() == VISION_PARAMS_SLOT_ERROR);
    assert(visionParamsFinishPendingActivation() == VISION_PARAMS_SLOT_ERROR);
    assert(visionParamsGetPending(&pending) == VISION_PARAMS_SLOT_ERROR);
    assert(visionParamsGetRuntimeMeta(&runtimeMeta) == VISION_PARAMS_SLOT_ERROR);
    assert(visionParamsPrepareRuntimeFromSlot(1u, 1u) ==
        VISION_PARAMS_SLOT_ERROR);
    assert(visionParamsApplyPreparedRuntime(1u) == VISION_PARAMS_SLOT_ERROR);
    assert(visionParamsCommitRuntime(1u) == VISION_PARAMS_SLOT_ERROR);
    assert(memcmp(before, paramRuntimeTestFlash, sizeof(before)) == 0);
}

static void testSingleEpochDamageRepairsWithoutLosingV48Runtime(void)
{
    visionParamsStruct params;
    visionParamsStruct stored;
    visionParamsRuntimeMeta before;
    visionParamsRuntimeMeta after;
    resetHarness();
    visionParamsLoad();
    params = defaultParams();
    params.planningKpVx = 0.45f;
    assert(visionParamsSaveRuntime(&params) == VISION_PARAMS_SLOT_OK);
    assert(visionParamsReadRuntime(&stored, &before) == VISION_PARAMS_SLOT_OK);
    assert(stored.planningKpVx == 0.45f);
    memset(&paramRuntimeTestFlash[VISION_FLASH_EPOCH_PAGE_B * FLASH_PAGE_SIZE],
        0xA5, FLASH_PAGE_SIZE);
    memset(&repository, 0, sizeof(repository));
    applyCount = 0u;
    writeCount = 0u;
    visionParamsLoad();
    assert(repository.planningKpVx == 0.45f);
    assert(visionParamsReadRuntime(&stored, &after) == VISION_PARAMS_SLOT_OK);
    assert(after.generation == before.generation);
    assert(after.blobCrc == before.blobCrc);
    assert(after.transactionId == before.transactionId);
    assert(after.sourceSlot == before.sourceSlot);
    assert(flash_check(0u, VISION_FLASH_EPOCH_PAGE_A) != 0u);
    assert(flash_check(0u, VISION_FLASH_EPOCH_PAGE_B) != 0u);
}

int main(void)
{
    assert(VISION_FLASH_VERSION == 48u);
    assert(sizeof(visionParamsStruct) == 324u);
    assert(sizeof(visionFlashBlobStruct) == 340u);
    testNonCurrentInputsRestoreDefaults();
    testCurrentVersionDoesNotRewrite();
    testMissingEpochDiscardsAllOldAssets();
    testEpochResetFailuresRemainFailClosed();
    testNoEpochCommitDisablesDirectFlashFacades();
    testSingleEpochDamageRepairsWithoutLosingV48Runtime();
    return 0;
}
