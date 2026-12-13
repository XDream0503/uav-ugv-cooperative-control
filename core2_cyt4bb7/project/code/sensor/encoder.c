#include "encoder.h"

#include "zf_driver_encoder.h"

#include "configChassisPolarity.h"
#include "pinMap.h"

void encoderInit(void)
{
    encoder_quad_init(ENCODER_FL_INDEX, ENCODER_FL_CH1, ENCODER_FL_CH2);
    encoder_quad_init(ENCODER_FR_INDEX, ENCODER_FR_CH1, ENCODER_FR_CH2);
    encoder_quad_init(ENCODER_BL_INDEX, ENCODER_BL_CH1, ENCODER_BL_CH2);
    encoder_quad_init(ENCODER_BR_INDEX, ENCODER_BR_CH1, ENCODER_BR_CH2);

    encoderClearCount();
}

encoderDataStruct encoderGetCount(void)
{
    encoderDataStruct data = {0};

    /* 乘编码器方向系数(configChassisPolarity.h)：前进 → +转速反馈。各轮 ±1 由开环实测辨识。 */
    data.flCount = (int16_t) (ENCODER_FL_DIR * encoder_get_count(ENCODER_FL_INDEX));
    data.frCount = (int16_t) (ENCODER_FR_DIR * encoder_get_count(ENCODER_FR_INDEX));
    data.blCount = (int16_t) (ENCODER_BL_DIR * encoder_get_count(ENCODER_BL_INDEX));
    data.brCount = (int16_t) (ENCODER_BR_DIR * encoder_get_count(ENCODER_BR_INDEX));

    return data;
}

encoderDataStruct encoderSample(void)
{
    encoderDataStruct data = encoderGetCount();

    encoderClearCount();

    return data;
}

void encoderClearCount(void)
{
    encoder_clear_count(ENCODER_FL_INDEX);
    encoder_clear_count(ENCODER_FR_INDEX);
    encoder_clear_count(ENCODER_BL_INDEX);
    encoder_clear_count(ENCODER_BR_INDEX);
}
