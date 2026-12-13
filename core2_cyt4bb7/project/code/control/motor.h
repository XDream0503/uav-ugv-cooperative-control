#ifndef _MOTOR_H_
#define _MOTOR_H_

void motorInit(void);
void motorSetSpeed(float flSpeed, float frSpeed, float blSpeed, float brSpeed);
void motorStopAll(void);

#endif
