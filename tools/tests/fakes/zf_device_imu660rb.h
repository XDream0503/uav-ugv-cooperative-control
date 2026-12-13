#ifndef ZF_DEVICE_IMU660RB_H
#define ZF_DEVICE_IMU660RB_H

#include <stdint.h>

extern int16_t imu660rb_gyro_x;
extern int16_t imu660rb_gyro_y;
extern int16_t imu660rb_gyro_z;
extern int16_t imu660rb_acc_x;
extern int16_t imu660rb_acc_y;
extern int16_t imu660rb_acc_z;

uint8_t imu660rb_init(void);
void imu660rb_get_acc(void);
void imu660rb_get_gyro(void);
float imu660rb_acc_transition(int16_t value);
float imu660rb_gyro_transition(int16_t value);

#endif
