#include "tofL8cx.h"

#include <string.h>

#include "configAltitudeTof.h"
#include "vl53lmz_api.h"

#define VL53L8CX_ZONE_COUNT               (16u)
#define VL53L8CX_STATUS_VALID             (5u)
#define VL53L8CX_STATUS_VALID_LARGE_PULSE (9u)

#if ALT_TOF_L8CX_FREQUENCY_HZ == 0u || ALT_TOF_L8CX_FREQUENCY_HZ > 60u
#error "VL53L8CX 4x4 ranging frequency must be in 1..60Hz"
#endif

#if ALT_TOF_L8CX_MIN_VALID_ZONES == 0u || ALT_TOF_L8CX_MIN_VALID_ZONES > VL53L8CX_ZONE_COUNT
#error "ALT_TOF_L8CX_MIN_VALID_ZONES must be in 1..16"
#endif

static VL53LMZ_Configuration device;
static VL53LMZ_ResultsData results;
static uint8_t lastStreamCount;
static uint8_t hasStreamCount;
static float samplePeriodS = 1.0f / (float) ALT_TOF_L8CX_FREQUENCY_HZ;

static void sortDistances(uint16_t *values, uint8_t count)
{
    uint8_t i;

    for (i = 1u; i < count; i++)
    {
        uint16_t value = values[i];
        uint8_t j = i;
        while (j > 0u && values[j - 1u] > value)
        {
            values[j] = values[j - 1u];
            j--;
        }
        values[j] = value;
    }
}

static uint16_t medianDistance(const uint16_t *values, uint8_t count)
{
    uint8_t middle = (uint8_t) (count / 2u);
    if ((count & 1u) != 0u)
    {
        return values[middle];
    }
    return (uint16_t) (((uint32_t) values[middle - 1u] + values[middle]) / 2u);
}

static uint8_t fuseHeight(uint16_t *distanceMm)
{
    uint16_t distances[VL53L8CX_ZONE_COUNT];
    uint8_t count = 0u;
    uint8_t zone;

    for (zone = 0u; zone < VL53L8CX_ZONE_COUNT; zone++)
    {
        uint8_t status = results.target_status[zone];
        int16_t distance = results.distance_mm[zone];
        if (results.nb_target_detected[zone] != 0u &&
            (status == VL53L8CX_STATUS_VALID || status == VL53L8CX_STATUS_VALID_LARGE_PULSE) &&
            distance >= (int16_t) ALT_TOF_L8CX_HARD_MIN_MM &&
            distance <= (int16_t) ALT_TOF_L8CX_HARD_MAX_MM)
        {
            distances[count++] = (uint16_t) distance;
        }
    }

    if (count < ALT_TOF_L8CX_MIN_VALID_ZONES)
    {
        return 0u;
    }

    sortDistances(distances, count);
    uint16_t preliminary = medianDistance(distances, count);
    uint16_t relativeTolerance = (uint16_t) (((uint32_t) preliminary * ALT_TOF_L8CX_OUTLIER_REL_PERMILLE) / 1000u);
    uint16_t tolerance = relativeTolerance > ALT_TOF_L8CX_OUTLIER_ABS_MM
                             ? relativeTolerance
                             : ALT_TOF_L8CX_OUTLIER_ABS_MM;
    uint8_t first = 0u;
    uint8_t last = count;

    while (first < last &&
           ((uint32_t) distances[first] + tolerance < preliminary))
    {
        first++;
    }
    while (last > first &&
           distances[last - 1u] > (uint32_t) preliminary + tolerance)
    {
        last--;
    }

    uint8_t inlierCount = (uint8_t) (last - first);
    if (inlierCount < ALT_TOF_L8CX_MIN_VALID_ZONES)
    {
        return 0u;
    }

    *distanceMm = medianDistance(&distances[first], inlierCount);
    return 1u;
}

uint8_t tofL8cxInit(void)
{
    uint8_t alive = 0u;
    uint8_t status;

    memset(&device, 0, sizeof(device));
    memset(&results, 0, sizeof(results));
    lastStreamCount = 0u;
    hasStreamCount = 0u;
    samplePeriodS = 1.0f / (float) ALT_TOF_L8CX_FREQUENCY_HZ;
    device.platform.address = VL53LMZ_DEFAULT_I2C_ADDRESS;

    status = vl53lmzPlatformInit();
    status |= vl53lmz_is_alive(&device, &alive);
    if (status != VL53LMZ_STATUS_OK || !alive)
    {
        return 0u;
    }

    status = vl53lmz_init(&device);
    if (status != VL53LMZ_STATUS_OK || device.module_type != VL53LMZ_MODULE_TYPE_L8)
    {
        return 0u;
    }

    status |= vl53lmz_set_resolution(&device, VL53LMZ_RESOLUTION_4X4);
    status |= vl53lmz_set_ranging_mode(&device, VL53LMZ_RANGING_MODE_CONTINUOUS);
    status |= vl53lmz_set_ranging_frequency_hz(&device, ALT_TOF_L8CX_FREQUENCY_HZ);
    status |= vl53lmz_start_ranging(&device);
    return (uint8_t) (status == VL53LMZ_STATUS_OK);
}

/* 时间域创新门控已统一上移到 altitudeTof facade（L1X/L8CX 共用）；
 * 本驱动只做 4x4 空间中值 + 离群融合，输出单帧候选高度。 */
uint8_t tofL8cxPoll(uint16_t *distanceMm, uint8_t *valid)
{
    uint8_t ready = 0u;
    uint8_t status = vl53lmz_check_data_ready(&device, &ready);

    if (status != VL53LMZ_STATUS_OK || !ready)
    {
        return 0u;
    }

    status = vl53lmz_get_ranging_data(&device, &results);
    uint8_t streamCount = device.streamcount;
    if (hasStreamCount)
    {
        uint8_t frameDelta = streamCount >= lastStreamCount
                                 ? (uint8_t) (streamCount - lastStreamCount)
                                 : (uint8_t) ((256u - lastStreamCount) + streamCount);
        if (frameDelta == 0u) frameDelta = 1u;
        samplePeriodS = (float) frameDelta / (float) ALT_TOF_L8CX_FREQUENCY_HZ;
    }
    lastStreamCount = streamCount;
    hasStreamCount = 1u;

    *valid = 0u;
    if (status == VL53LMZ_STATUS_OK)
    {
        uint16_t fused;
        /* 仅做 4x4 空间中值融合；时间域门控由 altitudeTof facade 统一处理。 */
        if (fuseHeight(&fused))
        {
            *distanceMm = fused;
            *valid = 1u;
        }
    }
    return 1u;
}

float tofL8cxSamplePeriodS(void)
{
    return samplePeriodS;
}
