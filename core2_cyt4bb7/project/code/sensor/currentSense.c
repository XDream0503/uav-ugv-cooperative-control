#include "currentSense.h"

#include "lowPassFilter.h"
#include "zf_common_interrupt.h" /* 单一CPUIntIdx2保存/屏蔽 + __DMB */
#include "zf_driver_adc.h"

#include "configChassisPhysical.h"
#include "configChassisPolarity.h"
#include "pinMap.h"

typedef struct
{
    uint16_t rawValue;
    uint16_t zeroOffset;
    int16_t currentValue;
    LowPassFilterData filter;
} currentSenseChannelStateStruct;

typedef struct
{
    currentSenseChannelStateStruct fl;
    currentSenseChannelStateStruct fr;
    currentSenseChannelStateStruct bl;
    currentSenseChannelStateStruct br;
    uint32_t seq;
    uint8_t valid;
} currentSenseContextStruct;

static currentSenseContextStruct currentSenseContext = {
    {0u, 2048u, 0, {0}},
    {0u, 2048u, 0, {0}},
    {0u, 2048u, 0, {0}},
    {0u, 2048u, 0, {0}},
    0u,
    0u
};
static uint16_t currentSenseSampleChannel(adc_channel_enum channel, uint8_t sampleCount);

void currentSenseInit(void)
{
    adc_init(CURRENT_SENSE_FL_ADC, ADC_12BIT);
    adc_init(CURRENT_SENSE_FR_ADC, ADC_12BIT);
    adc_init(CURRENT_SENSE_BL_ADC, ADC_12BIT);
    adc_init(CURRENT_SENSE_BR_ADC, ADC_12BIT);

    lowPassFilterInit(&currentSenseContext.fl.filter, CURRENT_SENSE_LPF_ALPHA);
    lowPassFilterInit(&currentSenseContext.fr.filter, CURRENT_SENSE_LPF_ALPHA);
    lowPassFilterInit(&currentSenseContext.bl.filter, CURRENT_SENSE_LPF_ALPHA);
    lowPassFilterInit(&currentSenseContext.br.filter, CURRENT_SENSE_LPF_ALPHA);
    currentSenseContext.valid = 1u;
}

void currentSenseClearOffset(uint8_t sampleCount)
{
    uint16_t fl = currentSenseSampleChannel(CURRENT_SENSE_FL_ADC, sampleCount);
    uint16_t fr = currentSenseSampleChannel(CURRENT_SENSE_FR_ADC, sampleCount);
    uint16_t bl = currentSenseSampleChannel(CURRENT_SENSE_BL_ADC, sampleCount);
    uint16_t br = currentSenseSampleChannel(CURRENT_SENSE_BR_ADC, sampleCount);
    currentSenseContext.fl.zeroOffset = fl;
    currentSenseContext.fr.zeroOffset = fr;
    currentSenseContext.bl.zeroOffset = bl;
    currentSenseContext.br.zeroOffset = br;
}

void currentSenseSample(void)
{
    currentSenseContext.fl.rawValue = currentSenseSampleChannel(CURRENT_SENSE_FL_ADC, CURRENT_SENSE_FILTER_COUNT);
    currentSenseContext.fr.rawValue = currentSenseSampleChannel(CURRENT_SENSE_FR_ADC, CURRENT_SENSE_FILTER_COUNT);
    currentSenseContext.bl.rawValue = currentSenseSampleChannel(CURRENT_SENSE_BL_ADC, CURRENT_SENSE_FILTER_COUNT);
    currentSenseContext.br.rawValue = currentSenseSampleChannel(CURRENT_SENSE_BR_ADC, CURRENT_SENSE_FILTER_COUNT);

    /* 乘电流方向系数(configChassisPolarity.h)：前进 → +电流反馈。各轮 ±1 由开环实测辨识。 */
    currentSenseContext.fl.currentValue = (int16_t) (CURRENT_SENSE_FL_DIR * ((int16_t) currentSenseContext.fl.rawValue - (int16_t) currentSenseContext.fl.zeroOffset));
    currentSenseContext.fr.currentValue = (int16_t) (CURRENT_SENSE_FR_DIR * ((int16_t) currentSenseContext.fr.rawValue - (int16_t) currentSenseContext.fr.zeroOffset));
    currentSenseContext.bl.currentValue = (int16_t) (CURRENT_SENSE_BL_DIR * ((int16_t) currentSenseContext.bl.rawValue - (int16_t) currentSenseContext.bl.zeroOffset));
    currentSenseContext.br.currentValue = (int16_t) (CURRENT_SENSE_BR_DIR * ((int16_t) currentSenseContext.br.rawValue - (int16_t) currentSenseContext.br.zeroOffset));

    lowPassFilter(&currentSenseContext.fl.filter, (float) currentSenseContext.fl.currentValue);
    lowPassFilter(&currentSenseContext.fr.filter, (float) currentSenseContext.fr.currentValue);
    lowPassFilter(&currentSenseContext.bl.filter, (float) currentSenseContext.bl.currentValue);
    lowPassFilter(&currentSenseContext.br.filter, (float) currentSenseContext.br.currentValue);

    currentSenseContext.fl.currentValue = (int16_t) currentSenseContext.fl.filter.filteredValue;
    currentSenseContext.fr.currentValue = (int16_t) currentSenseContext.fr.filter.filteredValue;
    currentSenseContext.bl.currentValue = (int16_t) currentSenseContext.bl.filter.filteredValue;
    currentSenseContext.br.currentValue = (int16_t) currentSenseContext.br.filter.filteredValue;
    currentSenseContext.seq++;
}

void currentSenseGetSnapshot(currentSenseSnapshotStruct *out)
{
    uint32_t irqWasEnabled;

    if (0 == out) return;

    /* 采样在PIT_CH1，消费在同一CPUIntIdx2上的CH0或前台。只屏蔽该共享IRQ，
     * 一次复制四轮结果；避免在20kHz采样ISR内额外发布镜像和DMB。 */
    irqWasEnabled = NVIC_GetEnableIRQ(CPUIntIdx2_IRQn);
    NVIC_DisableIRQ(CPUIntIdx2_IRQn);
    __DMB();
    out->fl = currentSenseContext.fl.currentValue;
    out->fr = currentSenseContext.fr.currentValue;
    out->bl = currentSenseContext.bl.currentValue;
    out->br = currentSenseContext.br.currentValue;
    out->seq = currentSenseContext.seq;
    out->valid = currentSenseContext.valid;
    __DMB();
    if (irqWasEnabled != 0u) NVIC_EnableIRQ(CPUIntIdx2_IRQn);
}

static uint16_t currentSenseSampleChannel(adc_channel_enum channel, uint8_t sampleCount)
{
    if (sampleCount == 0u)
    {
        return (uint16_t) adc_convert(channel);
    }

    return (uint16_t) adc_mean_filter_convert(channel, (uint8) sampleCount);
}
