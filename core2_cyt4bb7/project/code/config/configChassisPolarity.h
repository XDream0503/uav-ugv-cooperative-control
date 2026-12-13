#ifndef _CONFIG_CHASSIS_POLARITY_H_
#define _CONFIG_CHASSIS_POLARITY_H_

/*
 * core2 极性符号单一真相源。
 * 约定：每轮物理前进 => 正占空比 + 正转速反馈 + 正电流反馈。
 */

#define MOTOR_FL_OUTPUT_DIR (+1.0f)
#define MOTOR_FR_OUTPUT_DIR (-1.0f)
#define MOTOR_BL_OUTPUT_DIR (+1.0f)
#define MOTOR_BR_OUTPUT_DIR (-1.0f)

#define ENCODER_FL_DIR (+1)
#define ENCODER_FR_DIR (-1)
#define ENCODER_BL_DIR (+1)
#define ENCODER_BR_DIR (-1)

#define CURRENT_SENSE_FL_DIR (+1)
#define CURRENT_SENSE_FR_DIR (-1)
#define CURRENT_SENSE_BL_DIR (+1)
#define CURRENT_SENSE_BR_DIR (-1)

#endif /* _CONFIG_CHASSIS_POLARITY_H_ */
