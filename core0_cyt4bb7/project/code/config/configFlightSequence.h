#ifndef _CONFIG_FLIGHT_SEQUENCE_H_
#define _CONFIG_FLIGHT_SEQUENCE_H_

/*
 * core0 自动起飞与断联缓降时序默认值。
 *
 * 这些值不改变 ISR 调度，当前不进 flightParams，可后续再菜单化。
 */

#define TAKEOFF_WAIT_MS        (5000u)
#define TAKEOFF_RAMP_MS        (2000u)
#define TAKEOFF_APEX_BEEP_MS   (800u)
#define TAKEOFF_CRUISE_BEEP_MS (3000u)

#define LAND_DESCEND_RATE_MM_S (200.0f)
#define LAND_TOUCHDOWN_MM      (100.0f)
#define LAND_FLOOR_MM          (0.0f)

#endif /* _CONFIG_FLIGHT_SEQUENCE_H_ */
