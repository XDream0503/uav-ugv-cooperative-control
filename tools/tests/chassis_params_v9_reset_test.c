

#include <assert.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "chassisParams.h"
#include "crc32Ieee.h"
#include "zf_driver_flash.h"

#define TEST_MAGIC   (0x4D324B30u)
#define TEST_VERSION (9u)

typedef struct
{
    uint32_t magic;
    uint32_t version;
    uint32_t payloadBytes;
    chassisParamStruct params;
    uint32_t crc;
} testBlobStruct;

static uint8_t writeCount;
uint8_t paramRuntimeTestFlash[FLASH_PAGE_NUM * FLASH_PAGE_SIZE];
flash_data_union flash_union_buffer[FLASH_PAGE_LENGTH];

static chassisParamStruct defaults(void);
void chassisParamsSanitize(chassisParamStruct *params)
{
    (void) params;
}
void chassisParamsLoadDefaults(chassisParamStruct *params)
{
    *params = defaults();
}
void flash_init(void)
{
}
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
    memset(&paramRuntimeTestFlash[page * FLASH_PAGE_SIZE], 0xFF,
        FLASH_PAGE_SIZE);
}
void flash_read_page_to_buffer(uint32_t sector, uint32_t page, uint32_t words)
{
    (void) sector;
    memcpy(flash_union_buffer,
        &paramRuntimeTestFlash[page * FLASH_PAGE_SIZE], words * 4u);
}
uint8_t flash_write_page_from_buffer(uint32_t sector, uint32_t page, uint32_t words)
{
    (void) sector;
    if (flash_check(0u, page)) flash_erase_page(0u, page);
    memcpy(&paramRuntimeTestFlash[page * FLASH_PAGE_SIZE],
        flash_union_buffer, words * 4u);
    writeCount++;
    return 0u;
}
void flash_buffer_clear(void)
{
    memset(flash_union_buffer, 0, sizeof(flash_union_buffer));
}

cy_en_flashdrv_status_t Cy_FlashWriteWork(uintptr_t address,
    const uint32_t *data, uint32_t blocking)
{
    uintptr_t base = (uintptr_t) paramRuntimeTestFlash;
    uintptr_t target = address;
    uint32_t current;
    (void) blocking;
    if ((target < base) || (target + 4u > base + sizeof(paramRuntimeTestFlash)))
        return 1u;
    memcpy(&current, (const void *) target, sizeof(current));
    if ((current & *data) != *data) return 1u;
    current &= *data;
    memcpy((void *) target, &current, sizeof(current));
    writeCount = 1u;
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

static chassisParamStruct defaults(void)
{
    chassisParamStruct params;
    memset(&params, 0, sizeof(params));
    params.yawRate.kp = 6.0f;
    params.yawRate.ki = 0.031f;
    params.yawRateIntegralMax = 15.0f;
    params.headingKp = 9.0f;
    params.headingRateLimit = 1.0f;
    params.lightStripBrightness = 50.0f;
    return params;
}

static void install(uint32_t version, const chassisParamStruct *params)
{
    testBlobStruct blob;
    memset(&blob, 0, sizeof(blob));
    blob.magic = TEST_MAGIC;
    blob.version = version;
    blob.payloadBytes = (uint32_t) sizeof(blob);
    blob.params = *params;
    blob.crc = crc32IeeeCalc((const uint8_t *) &blob,
        (uint32_t) offsetof(testBlobStruct, crc));
    memcpy(paramRuntimeTestFlash, &blob, sizeof(blob));
}

static void resetHarness(void)
{
    memset(paramRuntimeTestFlash, 0xFF, sizeof(paramRuntimeTestFlash));
    writeCount = 0u;
}

static void assertReset(uint32_t version)
{
    chassisParamStruct expected = defaults();
    chassisParamStruct storedParams = expected;
    chassisParamStruct loaded = expected;
    storedParams.headingKp = 3.0f;
    install(version, &storedParams);
    chassisParamsFlashLoad(&loaded);
    assert(memcmp(&loaded, &expected, sizeof(expected)) == 0);
    assert(chassisParamsGetActiveSlot() == 0u);
    assert(writeCount != 0u);
}

int main(void)
{
    chassisParamStruct loaded;
    chassisParamStruct candidate;
    chassisParamsPendingInfo pending;
    testBlobStruct blob;

    assert(sizeof(chassisParamStruct) == 160u);
    assert(sizeof(testBlobStruct) == 176u);

    resetHarness();
    loaded = defaults();
    chassisParamsFlashLoad(&loaded);
    assert(writeCount != 0u && chassisParamsGetActiveSlot() == 0u);

    resetHarness();
    assertReset(8u);
    resetHarness();
    assertReset(10u);

    resetHarness();
    loaded = defaults();
    loaded.headingKp = 3.5f;
    install(TEST_VERSION, &loaded);
    chassisParamsFlashLoad(&loaded);
    assert(loaded.headingKp == 3.5f && chassisParamsGetActiveSlot() == 0u);

    resetHarness();
    loaded = defaults();
    install(TEST_VERSION, &loaded);
    memcpy(&blob, paramRuntimeTestFlash, sizeof(blob));
    blob.crc ^= 1u;
    memcpy(paramRuntimeTestFlash, &blob, sizeof(blob));
    loaded = defaults();
    chassisParamsFlashLoad(&loaded);
    assert(writeCount != 0u && chassisParamsGetActiveSlot() == 0u);

    resetHarness();
    loaded = defaults();
    install(TEST_VERSION, &loaded);
    memcpy(&blob, paramRuntimeTestFlash, sizeof(blob));
    blob.payloadBytes--;
    blob.crc = crc32IeeeCalc((const uint8_t *) &blob,
        (uint32_t) offsetof(testBlobStruct, crc));
    memcpy(paramRuntimeTestFlash, &blob, sizeof(blob));
    chassisParamsFlashLoad(&loaded);
    assert(writeCount != 0u && chassisParamsGetActiveSlot() == 0u);

    candidate = defaults();
    candidate.headingKp = 4.5f;
    assert(chassisParamsSaveSlot(2u, &candidate, 101u) ==
        CHASSIS_PARAMS_SLOT_OK);
    assert(chassisParamsPrepareRuntimeFromSlot(2u, 201u) ==
        CHASSIS_PARAMS_SLOT_OK);
    assert(chassisParamsCommitRuntime(201u) == CHASSIS_PARAMS_SLOT_OK);
    assert(chassisParamsGetPending(&pending) == CHASSIS_PARAMS_SLOT_OK);
    assert(pending.valid != 0u && pending.active != 0u &&
        pending.activationOnly == 0u && pending.slot == 2u &&
        pending.transactionId == 201u);
    assert(chassisParamsAbortPreparedSlot(201u) == CHASSIS_PARAMS_SLOT_OK);

    assert(chassisParamsActivateSlotPending(2u, &loaded) ==
        CHASSIS_PARAMS_SLOT_OK);
    assert(chassisParamsGetPending(&pending) == CHASSIS_PARAMS_SLOT_OK);
    assert(pending.valid != 0u && pending.active != 0u &&
        pending.activationOnly != 0u && pending.slot == 2u &&
        pending.transactionId == 0u);
    assert(chassisParamsAbortPendingActivation(&loaded) ==
        CHASSIS_PARAMS_SLOT_OK);
    return 0;
}
