#ifndef _MODE_FLIGHT_H_
#define _MODE_FLIGHT_H_

#include "zf_common_typedef.h"

typedef enum
{
    SAFETY_STATE_DISARMED = 0,
    SAFETY_STATE_CLOSED_LOOP = 1,
    SAFETY_STATE_PROTECTED = 2
} safetyStateEnum;

typedef struct
{
    uint32_t seq;
    uint32_t transitionSeq;
    uint32_t launchAcceptedSeq;
    uint32_t disarmAcceptedSeq;
    uint32_t protectAcceptedSeq;
    safetyStateEnum state;
    uint8_t postureSafe;
    uint8_t tofHealthy;
    uint8_t valid;
    uint8_t configUpdateActive;
} flightSafetySnapshotStruct;

/* cm_7_0 定高飞控安全状态机（无 LCD，显示由 cm_7_1 负责）
 * launchRequested: 1=本拍收到 cm_7_1 发车指令边沿（DISARMED/PROTECTED→CLOSED_LOOP）。
 * disarmRequested: 1=本拍收到回待机/断联缓降落地请求（CLOSED_LOOP→DISARMED，core0Loop 下发）。 */
void modeFlightRequestLaunch(void);
void modeFlightRequestDisarm(void);
void modeFlightRequestProtection(void);
uint8_t modeFlightTryBeginConfigUpdate(void);
void modeFlightEndConfigUpdate(void);
void modeFlightApplyParams(void);
void modeFlightSafetyTick(void);
void modeFlightGetSnapshot(flightSafetySnapshotStruct *out);

#endif /* _MODE_FLIGHT_H_ */
