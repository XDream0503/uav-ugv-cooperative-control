#include "tofL1x.h"

#include <string.h>

#include "VL53L1_register_map.h"
#include "configAltitudeTof.h"
#include "pinMap.h"
#include "tofBus.h"
#include "zf_common_typedef.h"
#include "zf_driver_delay.h"
#include "zf_driver_gpio.h"

/* ===== 私有类型与状态码（原 VL53L1X.h 下沉，仅本文件使用）===== */
typedef enum
{
    VL53L1X_DISTANCE_MODE_SHORT = 0u,
    VL53L1X_DISTANCE_MODE_MEDIUM,
    VL53L1X_DISTANCE_MODE_LONG,
    VL53L1X_DISTANCE_MODE_UNKNOWN,
} vl53l1x_distance_mode_enum;

typedef enum
{
    VL53L1X_STATUS_OK = 0u,
    VL53L1X_STATUS_TIMEOUT,
    VL53L1X_STATUS_INVALID_PARAM,
    VL53L1X_STATUS_NOT_DETECTED,
    VL53L1X_STATUS_NOT_INITIALIZED,
    VL53L1X_STATUS_DATA_NOT_READY,
} vl53l1x_status_enum;

#define VL53L1_RANGESTATUS_RANGE_VALID                    (0u)
#define VL53L1_RANGESTATUS_SIGMA_FAIL                     (1u)
#define VL53L1_RANGESTATUS_SIGNAL_FAIL                    (2u)
#define VL53L1_RANGESTATUS_RANGE_VALID_MIN_RANGE_CLIPPED  (3u)
#define VL53L1_RANGESTATUS_OUTOFBOUNDS_FAIL               (4u)
#define VL53L1_RANGESTATUS_HARDWARE_FAIL                  (5u)
#define VL53L1_RANGESTATUS_RANGE_VALID_NO_WRAP_CHECK_FAIL (6u)
#define VL53L1_RANGESTATUS_WRAP_TARGET_FAIL               (7u)
#define VL53L1_RANGESTATUS_PROCESSING_FAIL                (8u)
#define VL53L1_RANGESTATUS_XTALK_SIGNAL_FAIL              (9u)
#define VL53L1_RANGESTATUS_SYNCRONISATION_INT             (10u)
#define VL53L1_RANGESTATUS_RANGE_VALID_MERGED_PULSE       (11u)
#define VL53L1_RANGESTATUS_TARGET_PRESENT_LACK_OF_SIGNAL  (12u)
#define VL53L1_RANGESTATUS_MIN_RANGE_FAIL                 (13u)
#define VL53L1_RANGESTATUS_RANGE_INVALID                  (14u)
#define VL53L1_RANGESTATUS_NONE                           (255u)

typedef struct
{
    uint16 distance_mm;
    uint8 range_status;
    float peak_signal_count_rate_mcps;
    float ambient_count_rate_mcps;
    uint8 last_status;
    uint8 did_timeout;
    uint8 is_initialized;
    uint8 is_continuous_mode;
    vl53l1x_distance_mode_enum distance_mode;
    uint16 io_timeout_ms;
    uint32 intermeasurement_period_ms;
} VL53L1X_DATA;

/* 芯片控制脚 INT/XSHUT 见 pinMap.h；数据总线(P19 软件 IIC)由 tofBus 管理 */
#define VL53L1X_IIC_ADDR     (0x52u >> 1u)

#define VL53L1X_DEFAULT_TIMEOUT_MS                 (100u)
#define VL53L1X_DEFAULT_INTERMEASUREMENT_PERIOD_MS (50u)
#define VL53L1X_TIMING_GUARD_US                    (4528u)
#define VL53L1X_TARGET_RATE                        (0x0A00u)

typedef struct
{
    uint8 range_status;
    uint8 stream_count;
    uint16 dss_actual_effective_spads_sd0;
    uint16 ambient_count_rate_mcps_sd0;
    uint16 final_crosstalk_corrected_range_mm_sd0;
    uint16 peak_signal_count_rate_crosstalk_corrected_mcps_sd0;
} vl53l1x_result_buffer_struct;

typedef struct
{
    uint16 fast_osc_frequency;
    uint16 osc_calibrate_val;
    uint8 calibrated;
    uint8 saved_vhv_init;
    uint8 saved_vhv_timeout;
    uint8 is_started;
    vl53l1x_result_buffer_struct results;
} vl53l1x_context_struct;

/* ===== 私有寄存器驱动原型（static → 内部链接，仅 tofL1x* 契约对外公开）===== */
static uint8 VL53L1XInit(void);
static uint8 VL53L1XSetDistanceMode(vl53l1x_distance_mode_enum mode);
static uint32 VL53L1XGetMeasurementTimingBudget(void);
static uint8 VL53L1XSetMeasurementTimingBudget(uint32 budget_us);
static uint8 VL53L1XDataReady(void);
static uint8 VL53L1XStartContinuous(uint32 period_ms);
static uint16 VL53L1XRead(uint8 blocking);

static vl53l1x_context_struct vl53l1xContext;
static VL53L1X_DATA vl53l1xData;

static void vl53l1xWriteReg(uint16 reg, uint8 value)
{
    tofBusWriteReg16(reg, &value, 1u);
    vl53l1xData.last_status = VL53L1X_STATUS_OK;
}

static void vl53l1xWriteReg16(uint16 reg, uint16 value)
{
    uint8 buffer[2];

    buffer[0] = (uint8)(value >> 8);
    buffer[1] = (uint8)value;
    tofBusWriteReg16(reg, buffer, 2u);
    vl53l1xData.last_status = VL53L1X_STATUS_OK;
}

static void vl53l1xWriteReg32(uint16 reg, uint32 value)
{
    uint8 buffer[4];

    buffer[0] = (uint8)(value >> 24);
    buffer[1] = (uint8)(value >> 16);
    buffer[2] = (uint8)(value >> 8);
    buffer[3] = (uint8)value;
    tofBusWriteReg16(reg, buffer, 4u);
    vl53l1xData.last_status = VL53L1X_STATUS_OK;
}

static uint8 vl53l1xReadReg(uint16 reg)
{
    uint8 value = 0u;

    tofBusReadReg16(reg, &value, 1u);
    vl53l1xData.last_status = VL53L1X_STATUS_OK;
    return value;
}

static uint16 vl53l1xReadReg16(uint16 reg)
{
    uint8 read_buffer[2];

    tofBusReadReg16(reg, read_buffer, 2u);
    vl53l1xData.last_status = VL53L1X_STATUS_OK;
    return (uint16)(((uint16)read_buffer[0] << 8) | read_buffer[1]);
}

static void vl53l1xReadBlock(uint16 reg, uint8 *data, uint32 len)
{
    tofBusReadReg16(reg, data, len);
    vl53l1xData.last_status = VL53L1X_STATUS_OK;
}

static float vl53l1xCountRateFixedToFloat(uint16 count_rate_fixed)
{
    return (float)count_rate_fixed / (float)(1u << 7);
}

static uint32 vl53l1xDecodeTimeout(uint16 reg_val)
{
    return ((uint32)(reg_val & 0x00FFu) << (reg_val >> 8)) + 1u;
}

static uint16 vl53l1xEncodeTimeout(uint32 timeout_mclks)
{
    uint32 ls_byte = 0u;
    uint16 ms_byte = 0u;

    if (0u == timeout_mclks)
    {
        return 0u;
    }

    ls_byte = timeout_mclks - 1u;
    while ((ls_byte & 0xFFFFFF00u) > 0u)
    {
        ls_byte >>= 1;
        ms_byte++;
    }

    return (uint16)((ms_byte << 8) | (ls_byte & 0xFFu));
}

static uint32 vl53l1xTimeoutMclksToMicroseconds(uint32 timeout_mclks, uint32 macro_period_us)
{
    return (uint32)(((uint64)timeout_mclks * macro_period_us + 0x800u) >> 12);
}

static uint32 vl53l1xTimeoutMicrosecondsToMclks(uint32 timeout_us, uint32 macro_period_us)
{
    if (0u == macro_period_us)
    {
        return 0u;
    }

    return (((uint32)timeout_us << 12) + (macro_period_us >> 1)) / macro_period_us;
}

static uint32 vl53l1xCalcMacroPeriod(uint8 vcsel_period)
{
    uint32 pll_period_us;
    uint8 vcsel_period_pclks;
    uint32 macro_period_us;

    if (0u == vl53l1xContext.fast_osc_frequency)
    {
        return 0u;
    }

    pll_period_us = ((uint32)1u << 30) / vl53l1xContext.fast_osc_frequency;
    vcsel_period_pclks = (uint8)((vcsel_period + 1u) << 1);

    macro_period_us = 2304u * pll_period_us;
    macro_period_us >>= 6;
    macro_period_us *= vcsel_period_pclks;
    macro_period_us >>= 6;

    return macro_period_us;
}

static uint8 vl53l1xWaitForBootCompletion(void)
{
    uint16 elapsed_ms = 0u;

    while (0u == (vl53l1xReadReg(VL53L1_FIRMWARE__SYSTEM_STATUS) & 0x01u))
    {
        if ((vl53l1xData.io_timeout_ms > 0u) && (elapsed_ms >= vl53l1xData.io_timeout_ms))
        {
            vl53l1xData.did_timeout = ZF_TRUE;
            vl53l1xData.last_status = VL53L1X_STATUS_TIMEOUT;
            return ZF_FALSE;
        }

        system_delay_ms(1u);
        elapsed_ms++;
    }

    return ZF_TRUE;
}

static uint8 vl53l1xWaitForDataReady(void)
{
    uint16 elapsed_ms = 0u;

    while (ZF_FALSE == VL53L1XDataReady())
    {
        if ((vl53l1xData.io_timeout_ms > 0u) && (elapsed_ms >= vl53l1xData.io_timeout_ms))
        {
            vl53l1xData.did_timeout = ZF_TRUE;
            vl53l1xData.last_status = VL53L1X_STATUS_TIMEOUT;
            return ZF_FALSE;
        }

        system_delay_ms(1u);
        elapsed_ms++;
    }

    return ZF_TRUE;
}

static void vl53l1xSetupManualCalibration(void)
{
    vl53l1xContext.saved_vhv_init = vl53l1xReadReg(VL53L1_VHV_CONFIG__INIT);
    vl53l1xContext.saved_vhv_timeout = vl53l1xReadReg(VL53L1_VHV_CONFIG__TIMEOUT_MACROP_LOOP_BOUND);

    vl53l1xWriteReg(VL53L1_VHV_CONFIG__INIT, (uint8)(vl53l1xContext.saved_vhv_init & 0x7Fu));
    vl53l1xWriteReg(
        VL53L1_VHV_CONFIG__TIMEOUT_MACROP_LOOP_BOUND,
        (uint8)((vl53l1xContext.saved_vhv_timeout & 0x03u) + (3u << 2)));
    vl53l1xWriteReg(VL53L1_PHASECAL_CONFIG__OVERRIDE, 0x01u);
    vl53l1xWriteReg(VL53L1_CAL_CONFIG__VCSEL_START, vl53l1xReadReg(VL53L1_PHASECAL_RESULT__VCSEL_START));
}

static void vl53l1xReadResults(void)
{
    uint8 result_buffer[17];

    vl53l1xReadBlock(VL53L1_RESULT__RANGE_STATUS, result_buffer, 17u);
    vl53l1xContext.results.range_status = result_buffer[0];
    vl53l1xContext.results.stream_count = result_buffer[2];
    vl53l1xContext.results.dss_actual_effective_spads_sd0 = (uint16)(((uint16)result_buffer[3] << 8) | result_buffer[4]);
    vl53l1xContext.results.ambient_count_rate_mcps_sd0 = (uint16)(((uint16)result_buffer[7] << 8) | result_buffer[8]);
    vl53l1xContext.results.final_crosstalk_corrected_range_mm_sd0 = (uint16)(((uint16)result_buffer[13] << 8) | result_buffer[14]);
    vl53l1xContext.results.peak_signal_count_rate_crosstalk_corrected_mcps_sd0 = (uint16)(((uint16)result_buffer[15] << 8) | result_buffer[16]);
}

static void vl53l1xUpdateDss(void)
{
    uint16 spad_count = vl53l1xContext.results.dss_actual_effective_spads_sd0;

    if (0u != spad_count)
    {
        uint32 total_rate_per_spad = (uint32)vl53l1xContext.results.peak_signal_count_rate_crosstalk_corrected_mcps_sd0
                                   + vl53l1xContext.results.ambient_count_rate_mcps_sd0;

        if (total_rate_per_spad > 0xFFFFu)
        {
            total_rate_per_spad = 0xFFFFu;
        }

        total_rate_per_spad <<= 16;
        total_rate_per_spad /= spad_count;

        if (0u != total_rate_per_spad)
        {
            uint32 required_spads = ((uint32)VL53L1X_TARGET_RATE << 16) / total_rate_per_spad;

            if (required_spads > 0xFFFFu)
            {
                required_spads = 0xFFFFu;
            }

            vl53l1xWriteReg16(VL53L1_DSS_CONFIG__MANUAL_EFFECTIVE_SPADS_SELECT, (uint16)required_spads);
            return;
        }
    }

    vl53l1xWriteReg16(VL53L1_DSS_CONFIG__MANUAL_EFFECTIVE_SPADS_SELECT, 0x8000u);
}

static void vl53l1xGetRangingData(void)
{
    uint16 range = vl53l1xContext.results.final_crosstalk_corrected_range_mm_sd0;

    vl53l1xData.distance_mm = (uint16)(((uint32)range * 2011u + 0x0400u) / 0x0800u);

    switch (vl53l1xContext.results.range_status)
    {
        case 17:
        case 2:
        case 1:
        case 3:
            vl53l1xData.range_status = VL53L1_RANGESTATUS_HARDWARE_FAIL;
            break;

        case 13:
            vl53l1xData.range_status = VL53L1_RANGESTATUS_MIN_RANGE_FAIL;
            break;

        case 18:
            vl53l1xData.range_status = VL53L1_RANGESTATUS_SYNCRONISATION_INT;
            break;

        case 5:
            vl53l1xData.range_status = VL53L1_RANGESTATUS_OUTOFBOUNDS_FAIL;
            break;

        case 4:
            vl53l1xData.range_status = VL53L1_RANGESTATUS_SIGNAL_FAIL;
            break;

        case 6:
            vl53l1xData.range_status = VL53L1_RANGESTATUS_SIGMA_FAIL;
            break;

        case 7:
            vl53l1xData.range_status = VL53L1_RANGESTATUS_WRAP_TARGET_FAIL;
            break;

        case 12:
            vl53l1xData.range_status = VL53L1_RANGESTATUS_XTALK_SIGNAL_FAIL;
            break;

        case 8:
            vl53l1xData.range_status = VL53L1_RANGESTATUS_RANGE_VALID_MIN_RANGE_CLIPPED;
            break;

        case 9:
            if (0u == vl53l1xContext.results.stream_count)
            {
                vl53l1xData.range_status = VL53L1_RANGESTATUS_RANGE_VALID_NO_WRAP_CHECK_FAIL;
            }
            else
            {
                vl53l1xData.range_status = VL53L1_RANGESTATUS_RANGE_VALID;
            }
            break;

        default:
            vl53l1xData.range_status = VL53L1_RANGESTATUS_NONE;
            break;
    }

    vl53l1xData.peak_signal_count_rate_mcps = vl53l1xCountRateFixedToFloat(
        vl53l1xContext.results.peak_signal_count_rate_crosstalk_corrected_mcps_sd0);
    vl53l1xData.ambient_count_rate_mcps = vl53l1xCountRateFixedToFloat(
        vl53l1xContext.results.ambient_count_rate_mcps_sd0);
}

static void vl53l1xResetState(void)
{
    memset(&vl53l1xContext, 0, sizeof(vl53l1xContext));
    memset(&vl53l1xData, 0, sizeof(vl53l1xData));
    vl53l1xData.range_status = VL53L1_RANGESTATUS_NONE;
    vl53l1xData.distance_mode = VL53L1X_DISTANCE_MODE_UNKNOWN;
    vl53l1xData.io_timeout_ms = VL53L1X_DEFAULT_TIMEOUT_MS;
    vl53l1xData.intermeasurement_period_ms = VL53L1X_DEFAULT_INTERMEASUREMENT_PERIOD_MS;
    vl53l1xData.last_status = VL53L1X_STATUS_NOT_INITIALIZED;
}

uint8 VL53L1XInit(void)
{
    vl53l1xResetState();
    tofBusInit();
    tofBusSetAddress(VL53L1X_IIC_ADDR);
    gpio_init(VL53L1X_IIC_SHUT_PIN, GPO, GPIO_HIGH, GPO_PUSH_PULL);
    gpio_init(VL53L1X_IIC_INT_PIN, GPI, GPIO_HIGH, GPI_PULL_UP);

    gpio_low(VL53L1X_IIC_SHUT_PIN);
    system_delay_ms(2u);
    gpio_high(VL53L1X_IIC_SHUT_PIN);
    system_delay_ms(10u);

    if (0xEACCu != vl53l1xReadReg16(VL53L1_IDENTIFICATION__MODEL_ID))
    {
        vl53l1xData.last_status = VL53L1X_STATUS_NOT_DETECTED;
        return ZF_FALSE;
    }

    vl53l1xWriteReg(VL53L1_SOFT_RESET, 0x00u);
    system_delay_us(100u);
    vl53l1xWriteReg(VL53L1_SOFT_RESET, 0x01u);

    if (ZF_FALSE == vl53l1xWaitForBootCompletion())
    {
        return ZF_FALSE;
    }

    vl53l1xWriteReg(
        VL53L1_PAD_I2C_HV__EXTSUP_CONFIG,
        (uint8)(vl53l1xReadReg(VL53L1_PAD_I2C_HV__EXTSUP_CONFIG) | 0x01u));

    vl53l1xContext.fast_osc_frequency = vl53l1xReadReg16(VL53L1_OSC_MEASURED__FAST_OSC__FREQUENCY);
    vl53l1xContext.osc_calibrate_val = vl53l1xReadReg16(VL53L1_RESULT__OSC_CALIBRATE_VAL);

    vl53l1xWriteReg16(VL53L1_DSS_CONFIG__TARGET_TOTAL_RATE_MCPS, VL53L1X_TARGET_RATE);
    vl53l1xWriteReg(VL53L1_GPIO__TIO_HV_STATUS, 0x02u);
    vl53l1xWriteReg(VL53L1_SIGMA_ESTIMATOR__EFFECTIVE_PULSE_WIDTH_NS, 8u);
    vl53l1xWriteReg(VL53L1_SIGMA_ESTIMATOR__EFFECTIVE_AMBIENT_WIDTH_NS, 16u);
    vl53l1xWriteReg(VL53L1_ALGO__CROSSTALK_COMPENSATION_VALID_HEIGHT_MM, 0x01u);
    vl53l1xWriteReg(VL53L1_ALGO__RANGE_IGNORE_VALID_HEIGHT_MM, 0xFFu);
    vl53l1xWriteReg(VL53L1_ALGO__RANGE_MIN_CLIP, 0u);
    vl53l1xWriteReg(VL53L1_ALGO__CONSISTENCY_CHECK__TOLERANCE, 2u);
    vl53l1xWriteReg16(VL53L1_SYSTEM__THRESH_RATE_HIGH, 0x0000u);
    vl53l1xWriteReg16(VL53L1_SYSTEM__THRESH_RATE_LOW, 0x0000u);
    vl53l1xWriteReg(VL53L1_DSS_CONFIG__APERTURE_ATTENUATION, 0x38u);
    vl53l1xWriteReg16(VL53L1_RANGE_CONFIG__SIGMA_THRESH, 360u);
    vl53l1xWriteReg16(VL53L1_RANGE_CONFIG__MIN_COUNT_RATE_RTN_LIMIT_MCPS, 192u);
    vl53l1xWriteReg(VL53L1_SYSTEM__GROUPED_PARAMETER_HOLD_0, 0x01u);
    vl53l1xWriteReg(VL53L1_SYSTEM__GROUPED_PARAMETER_HOLD_1, 0x01u);
    vl53l1xWriteReg(VL53L1_SD_CONFIG__QUANTIFIER, 2u);
    vl53l1xWriteReg(VL53L1_SYSTEM__GROUPED_PARAMETER_HOLD, 0x00u);
    vl53l1xWriteReg(VL53L1_SYSTEM__SEED_CONFIG, 1u);
    vl53l1xWriteReg(VL53L1_SYSTEM__SEQUENCE_CONFIG, 0x8Bu);
    vl53l1xWriteReg16(VL53L1_DSS_CONFIG__MANUAL_EFFECTIVE_SPADS_SELECT, (uint16)(200u << 8));
    vl53l1xWriteReg(VL53L1_DSS_CONFIG__ROI_MODE_CONTROL, 2u);

    vl53l1xData.is_initialized = ZF_TRUE;

    if (ZF_FALSE == VL53L1XSetDistanceMode(VL53L1X_DISTANCE_MODE_LONG))
    {
        vl53l1xData.is_initialized = ZF_FALSE;
        return ZF_FALSE;
    }

    if (ZF_FALSE == VL53L1XSetMeasurementTimingBudget(50000u))
    {
        vl53l1xData.is_initialized = ZF_FALSE;
        return ZF_FALSE;
    }

    vl53l1xWriteReg16(
        VL53L1_ALGO__PART_TO_PART_RANGE_OFFSET_MM,
        (uint16)(vl53l1xReadReg16(VL53L1_MM_CONFIG__OUTER_OFFSET_MM) * 4u));

    vl53l1xData.last_status = VL53L1X_STATUS_OK;
    return ZF_TRUE;
}

void VL53L1XSetTimeout(uint16 timeout_ms)
{
    vl53l1xData.io_timeout_ms = timeout_ms;
}

uint16 VL53L1XGetTimeout(void)
{
    return vl53l1xData.io_timeout_ms;
}

uint8 VL53L1XTimeoutOccurred(void)
{
    uint8 did_timeout = vl53l1xData.did_timeout;

    vl53l1xData.did_timeout = ZF_FALSE;
    return did_timeout;
}

uint8 VL53L1XSetDistanceMode(vl53l1x_distance_mode_enum mode)
{
    uint32 budget_us;

    if (ZF_FALSE == vl53l1xData.is_initialized)
    {
        vl53l1xData.last_status = VL53L1X_STATUS_NOT_INITIALIZED;
        return ZF_FALSE;
    }

    budget_us = VL53L1XGetMeasurementTimingBudget();

    switch (mode)
    {
        case VL53L1X_DISTANCE_MODE_SHORT:
            vl53l1xWriteReg(VL53L1_RANGE_CONFIG__VCSEL_PERIOD_A, 0x07u);
            vl53l1xWriteReg(VL53L1_RANGE_CONFIG__VCSEL_PERIOD_B, 0x05u);
            vl53l1xWriteReg(VL53L1_RANGE_CONFIG__VALID_PHASE_HIGH, 0x38u);
            vl53l1xWriteReg(VL53L1_SD_CONFIG__WOI_SD0, 0x07u);
            vl53l1xWriteReg(VL53L1_SD_CONFIG__WOI_SD1, 0x05u);
            vl53l1xWriteReg(VL53L1_SD_CONFIG__INITIAL_PHASE_SD0, 6u);
            vl53l1xWriteReg(VL53L1_SD_CONFIG__INITIAL_PHASE_SD1, 6u);
            break;

        case VL53L1X_DISTANCE_MODE_MEDIUM:
            vl53l1xWriteReg(VL53L1_RANGE_CONFIG__VCSEL_PERIOD_A, 0x0Bu);
            vl53l1xWriteReg(VL53L1_RANGE_CONFIG__VCSEL_PERIOD_B, 0x09u);
            vl53l1xWriteReg(VL53L1_RANGE_CONFIG__VALID_PHASE_HIGH, 0x78u);
            vl53l1xWriteReg(VL53L1_SD_CONFIG__WOI_SD0, 0x0Bu);
            vl53l1xWriteReg(VL53L1_SD_CONFIG__WOI_SD1, 0x09u);
            vl53l1xWriteReg(VL53L1_SD_CONFIG__INITIAL_PHASE_SD0, 10u);
            vl53l1xWriteReg(VL53L1_SD_CONFIG__INITIAL_PHASE_SD1, 10u);
            break;

        case VL53L1X_DISTANCE_MODE_LONG:
            vl53l1xWriteReg(VL53L1_RANGE_CONFIG__VCSEL_PERIOD_A, 0x0Fu);
            vl53l1xWriteReg(VL53L1_RANGE_CONFIG__VCSEL_PERIOD_B, 0x0Du);
            vl53l1xWriteReg(VL53L1_RANGE_CONFIG__VALID_PHASE_HIGH, 0xB8u);
            vl53l1xWriteReg(VL53L1_SD_CONFIG__WOI_SD0, 0x0Fu);
            vl53l1xWriteReg(VL53L1_SD_CONFIG__WOI_SD1, 0x0Du);
            vl53l1xWriteReg(VL53L1_SD_CONFIG__INITIAL_PHASE_SD0, 14u);
            vl53l1xWriteReg(VL53L1_SD_CONFIG__INITIAL_PHASE_SD1, 14u);
            break;

        default:
            vl53l1xData.last_status = VL53L1X_STATUS_INVALID_PARAM;
            return ZF_FALSE;
    }

    vl53l1xData.distance_mode = mode;

    if ((0u != budget_us) && (ZF_FALSE == VL53L1XSetMeasurementTimingBudget(budget_us)))
    {
        return ZF_FALSE;
    }

    vl53l1xData.last_status = VL53L1X_STATUS_OK;
    return ZF_TRUE;
}

vl53l1x_distance_mode_enum VL53L1XGetDistanceMode(void)
{
    return vl53l1xData.distance_mode;
}

uint8 VL53L1XSetMeasurementTimingBudget(uint32 budget_us)
{
    uint32 range_config_timeout_us;
    uint32 macro_period_us;
    uint32 phasecal_timeout_mclks;

    if (ZF_FALSE == vl53l1xData.is_initialized)
    {
        vl53l1xData.last_status = VL53L1X_STATUS_NOT_INITIALIZED;
        return ZF_FALSE;
    }

    if (budget_us <= VL53L1X_TIMING_GUARD_US)
    {
        vl53l1xData.last_status = VL53L1X_STATUS_INVALID_PARAM;
        return ZF_FALSE;
    }

    range_config_timeout_us = budget_us - VL53L1X_TIMING_GUARD_US;
    if (range_config_timeout_us > 1100000u)
    {
        vl53l1xData.last_status = VL53L1X_STATUS_INVALID_PARAM;
        return ZF_FALSE;
    }

    range_config_timeout_us /= 2u;
    macro_period_us = vl53l1xCalcMacroPeriod(vl53l1xReadReg(VL53L1_RANGE_CONFIG__VCSEL_PERIOD_A));
    if (0u == macro_period_us)
    {
        vl53l1xData.last_status = VL53L1X_STATUS_INVALID_PARAM;
        return ZF_FALSE;
    }

    phasecal_timeout_mclks = vl53l1xTimeoutMicrosecondsToMclks(1000u, macro_period_us);
    if (phasecal_timeout_mclks > 0xFFu)
    {
        phasecal_timeout_mclks = 0xFFu;
    }

    vl53l1xWriteReg(VL53L1_PHASECAL_CONFIG__TIMEOUT_MACROP, (uint8)phasecal_timeout_mclks);
    vl53l1xWriteReg16(
        VL53L1_MM_CONFIG__TIMEOUT_MACROP_A,
        vl53l1xEncodeTimeout(vl53l1xTimeoutMicrosecondsToMclks(1u, macro_period_us)));
    vl53l1xWriteReg16(
        VL53L1_RANGE_CONFIG__TIMEOUT_MACROP_A,
        vl53l1xEncodeTimeout(vl53l1xTimeoutMicrosecondsToMclks(range_config_timeout_us, macro_period_us)));

    macro_period_us = vl53l1xCalcMacroPeriod(vl53l1xReadReg(VL53L1_RANGE_CONFIG__VCSEL_PERIOD_B));
    if (0u == macro_period_us)
    {
        vl53l1xData.last_status = VL53L1X_STATUS_INVALID_PARAM;
        return ZF_FALSE;
    }

    vl53l1xWriteReg16(
        VL53L1_MM_CONFIG__TIMEOUT_MACROP_B,
        vl53l1xEncodeTimeout(vl53l1xTimeoutMicrosecondsToMclks(1u, macro_period_us)));
    vl53l1xWriteReg16(
        VL53L1_RANGE_CONFIG__TIMEOUT_MACROP_B,
        vl53l1xEncodeTimeout(vl53l1xTimeoutMicrosecondsToMclks(range_config_timeout_us, macro_period_us)));

    vl53l1xData.last_status = VL53L1X_STATUS_OK;
    return ZF_TRUE;
}

uint32 VL53L1XGetMeasurementTimingBudget(void)
{
    uint32 macro_period_us;
    uint32 range_config_timeout_us;

    if (ZF_FALSE == vl53l1xData.is_initialized)
    {
        return 0u;
    }

    macro_period_us = vl53l1xCalcMacroPeriod(vl53l1xReadReg(VL53L1_RANGE_CONFIG__VCSEL_PERIOD_A));
    if (0u == macro_period_us)
    {
        return 0u;
    }

    range_config_timeout_us = vl53l1xTimeoutMclksToMicroseconds(
        vl53l1xDecodeTimeout(vl53l1xReadReg16(VL53L1_RANGE_CONFIG__TIMEOUT_MACROP_A)),
        macro_period_us);

    return (2u * range_config_timeout_us) + VL53L1X_TIMING_GUARD_US;
}

uint8 VL53L1XDataReady(void)
{
    if (ZF_FALSE == vl53l1xData.is_initialized)
    {
        return ZF_FALSE;
    }

    return (uint8)((vl53l1xReadReg(VL53L1_GPIO__TIO_HV_STATUS) & 0x01u) == 0u);
}

uint8 VL53L1XStartContinuous(uint32 period_ms)
{
    if (ZF_FALSE == vl53l1xData.is_initialized)
    {
        vl53l1xData.last_status = VL53L1X_STATUS_NOT_INITIALIZED;
        return ZF_FALSE;
    }

    if (0u == period_ms)
    {
        period_ms = vl53l1xData.intermeasurement_period_ms;
    }

    if (0u == period_ms)
    {
        period_ms = VL53L1X_DEFAULT_INTERMEASUREMENT_PERIOD_MS;
    }

    if (0u == vl53l1xContext.osc_calibrate_val)
    {
        vl53l1xData.last_status = VL53L1X_STATUS_INVALID_PARAM;
        return ZF_FALSE;
    }

    vl53l1xData.intermeasurement_period_ms = period_ms;
    vl53l1xWriteReg32(
        VL53L1_SYSTEM__INTERMEASUREMENT_PERIOD,
        period_ms * (uint32)vl53l1xContext.osc_calibrate_val);
    vl53l1xWriteReg(VL53L1_SYSTEM__INTERRUPT_CLEAR, 0x01u);
    vl53l1xWriteReg(VL53L1_SYSTEM__MODE_START, 0x40u);

    vl53l1xContext.is_started = ZF_TRUE;
    vl53l1xData.is_continuous_mode = ZF_TRUE;
    vl53l1xData.last_status = VL53L1X_STATUS_OK;
    return ZF_TRUE;
}

void VL53L1XStopContinuous(void)
{
    if (ZF_FALSE == vl53l1xData.is_initialized)
    {
        return;
    }

    vl53l1xWriteReg(VL53L1_SYSTEM__MODE_START, 0x80u);
    vl53l1xContext.calibrated = ZF_FALSE;

    if (0u != vl53l1xContext.saved_vhv_init)
    {
        vl53l1xWriteReg(VL53L1_VHV_CONFIG__INIT, vl53l1xContext.saved_vhv_init);
    }

    if (0u != vl53l1xContext.saved_vhv_timeout)
    {
        vl53l1xWriteReg(VL53L1_VHV_CONFIG__TIMEOUT_MACROP_LOOP_BOUND, vl53l1xContext.saved_vhv_timeout);
    }

    vl53l1xWriteReg(VL53L1_PHASECAL_CONFIG__OVERRIDE, 0x00u);
    vl53l1xContext.is_started = ZF_FALSE;
    vl53l1xData.is_continuous_mode = ZF_FALSE;
    vl53l1xData.last_status = VL53L1X_STATUS_OK;
}

uint16 VL53L1XRead(uint8 blocking)
{
    if (ZF_FALSE == vl53l1xData.is_initialized)
    {
        vl53l1xData.last_status = VL53L1X_STATUS_NOT_INITIALIZED;
        return 0u;
    }

    if (ZF_FALSE == vl53l1xContext.is_started)
    {
        if (ZF_FALSE == VL53L1XStartContinuous(vl53l1xData.intermeasurement_period_ms))
        {
            return 0u;
        }
    }

    if (blocking)
    {
        if (ZF_FALSE == vl53l1xWaitForDataReady())
        {
            vl53l1xData.range_status = VL53L1_RANGESTATUS_NONE;
            vl53l1xData.distance_mm = 0u;
            vl53l1xData.peak_signal_count_rate_mcps = 0.0f;
            vl53l1xData.ambient_count_rate_mcps = 0.0f;
            return 0u;
        }
    }
    else if (ZF_FALSE == VL53L1XDataReady())
    {
        vl53l1xData.last_status = VL53L1X_STATUS_DATA_NOT_READY;
        return vl53l1xData.distance_mm;
    }

    vl53l1xReadResults();

    if (ZF_FALSE == vl53l1xContext.calibrated)
    {
        vl53l1xSetupManualCalibration();
        vl53l1xContext.calibrated = ZF_TRUE;
    }

    vl53l1xUpdateDss();
    vl53l1xGetRangingData();
    vl53l1xWriteReg(VL53L1_SYSTEM__INTERRUPT_CLEAR, 0x01u);
    vl53l1xData.last_status = VL53L1X_STATUS_OK;
    return vl53l1xData.distance_mm;
}

const char *VL53L1XRangeStatusToString(uint8 status)
{
    switch (status)
    {
        case VL53L1_RANGESTATUS_RANGE_VALID:
            return "RANGE VALID";

        case VL53L1_RANGESTATUS_SIGMA_FAIL:
            return "SIGMA FAIL";

        case VL53L1_RANGESTATUS_SIGNAL_FAIL:
            return "SIGNAL FAIL";

        case VL53L1_RANGESTATUS_RANGE_VALID_MIN_RANGE_CLIPPED:
            return "RANGE VALID MIN RANGE CLIPPED";

        case VL53L1_RANGESTATUS_OUTOFBOUNDS_FAIL:
            return "OUTOFBOUNDS FAIL";

        case VL53L1_RANGESTATUS_HARDWARE_FAIL:
            return "HARDWARE FAIL";

        case VL53L1_RANGESTATUS_RANGE_VALID_NO_WRAP_CHECK_FAIL:
            return "RANGE VALID NO WRAP CHECK FAIL";

        case VL53L1_RANGESTATUS_WRAP_TARGET_FAIL:
            return "WRAP TARGET FAIL";

        case VL53L1_RANGESTATUS_PROCESSING_FAIL:
            return "PROCESSING FAIL";

        case VL53L1_RANGESTATUS_XTALK_SIGNAL_FAIL:
            return "XTALK SIGNAL FAIL";

        case VL53L1_RANGESTATUS_SYNCRONISATION_INT:
            return "SYNCRONISATION INT";

        case VL53L1_RANGESTATUS_RANGE_VALID_MERGED_PULSE:
            return "RANGE VALID MERGED PULSE";

        case VL53L1_RANGESTATUS_TARGET_PRESENT_LACK_OF_SIGNAL:
            return "TARGET PRESENT LACK OF SIGNAL";

        case VL53L1_RANGESTATUS_MIN_RANGE_FAIL:
            return "MIN RANGE FAIL";

        case VL53L1_RANGESTATUS_RANGE_INVALID:
            return "RANGE INVALID";

        case VL53L1_RANGESTATUS_NONE:
        default:
            return "NONE";
    }
}

void VL53L1XGetData(void)
{
    (void)VL53L1XRead(ZF_TRUE);
}

/* ==========================================================
 * 统一对外契约（与 tofL8cx 对齐，由 altitudeTof 调度）
 * ========================================================== */
uint8_t tofL1xInit(void)
{
    if (ZF_FALSE == VL53L1XInit())
    {
        return 0u;
    }
    if (ZF_FALSE == VL53L1XSetMeasurementTimingBudget(ALT_TOF_L1X_TIMING_BUDGET_US))
    {
        return 0u;
    }
    if (ZF_FALSE == VL53L1XStartContinuous(ALT_TOF_L1X_SAMPLE_MS))
    {
        return 0u;
    }
    return 1u;
}

uint8_t tofL1xPoll(uint16_t *distanceMm, uint8_t *valid)
{
    if (ZF_FALSE == VL53L1XDataReady())
    {
        return 0u;
    }
    *distanceMm = VL53L1XRead(0u);
    *valid = (uint8_t) (vl53l1xData.range_status == VL53L1_RANGESTATUS_RANGE_VALID ||
                        vl53l1xData.range_status == VL53L1_RANGESTATUS_RANGE_VALID_MIN_RANGE_CLIPPED ||
                        vl53l1xData.range_status == VL53L1_RANGESTATUS_RANGE_VALID_NO_WRAP_CHECK_FAIL ||
                        vl53l1xData.range_status == VL53L1_RANGESTATUS_RANGE_VALID_MERGED_PULSE);
    return 1u;
}

float tofL1xSamplePeriodS(void)
{
    return (float) ALT_TOF_L1X_SAMPLE_MS / 1000.0f;
}
