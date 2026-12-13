#ifndef _BEACON_NAVIGATOR_H_
#define _BEACON_NAVIGATOR_H_

#include <stdint.h>

#include "beaconSourceId.h"
#include "beaconTargetContinuity.h"
#include "core0PoseSupervisor.h"
#include "coreDataTransfer.h"

/* navigator 只负责把已资格化的连续性候选整形为一份 plan，不再持有
 * track selector、来源仲裁或旧双源搜索状态。 */
typedef enum
{
    BEACON_NAV_IDLE = CORE1_PLAN_STATE_IDLE,
    BEACON_NAV_TRACK = CORE1_PLAN_STATE_TRACK,
    BEACON_NAV_STARTUP_FORWARD = CORE1_PLAN_STATE_STARTUP_FORWARD,
    BEACON_NAV_SEARCH = CORE1_PLAN_STATE_SEARCH
} beaconNavigatorStateEnum;

typedef struct
{
    float planningKpVx;
    float planningKpVy;
    float core3PlanningKpVx;
    float core3PlanningKpVy;
    float core3PlanningKpWz;
    float core4PlanningKpVx;
    float core4PlanningKpVy;
    float core4PlanningKpWz;
    float planningVxMax;
    float planningVyMax;
    float planningWzMax;
    float planningVxMin;
    float planningVyMin;
    float planningWzMin;
    float planningVxSlewPerS;
    float planningVySlewPerS;
    float planningWzSlewPerS;
    float planningDeadzoneEnterPx;
    float planningDeadzoneExitPx;
    float planningTdRvx;
    float planningTdRvy;
    float planningTdRwz;
    float planningTdN;
    float planningSearchWz;
    float planningFirstBeaconForwardSpeed;
    int8_t planningVxSign;
    int8_t planningVySign;
    int8_t planningWzSign;
    int8_t core3PlanningVxSign;
    int8_t core3PlanningVySign;
    int8_t core3PlanningWzSign;
    int8_t core4PlanningVxSign;
    int8_t core4PlanningVySign;
    int8_t core4PlanningWzSign;
    uint8_t planningSearchEnable;
    uint8_t planningTdVxEnable;
    uint8_t planningTdVyEnable;
    uint8_t planningTdWzEnable;
    uint8_t planningFirstBeaconForwardEnable;
} beaconNavigatorParamViewStruct;

typedef struct
{
    uint8_t state;
    uint8_t valid;
    uint8_t beaconCount;
    uint8_t sourceId;
    uint8_t targetValid;
    uint8_t targetFresh;
    uint8_t targetHolding;
    uint8_t padding0;
    uint16_t controlX;
    uint16_t controlY;
    uint16_t targetSize;
    uint16_t targetTrackId;
    uint32_t targetSession;
    float errX;
    float errY;
    float vx;
    float vy;
    float wz;
    float cmdVx;
    float cmdVy;
    float cmdWz;
    float activeCenterX;
    float activeCenterY;
    float poseHeadingRad;
    uint8_t poseValid;
    uint8_t poseHolding;
    uint8_t poseHeadingValid;
    uint8_t poseHeadingHolding;
    uint8_t poseLinkAlive;
    uint8_t poseFlags;
    uint8_t poseEpoch;
    uint8_t poseConfidenceQ8;
    uint16_t poseHoldMs;
    uint16_t poseHeadingHoldMs;
    float poseRawX;
    float poseRawY;
    float errFwd;
    float errRight;
} beaconNavigatorSnapshotStruct;

typedef enum
{
    BEACON_NAV_COMMAND_BARRIER = 0u,
    BEACON_NAV_COMMAND_STARTUP_FORWARD,
    BEACON_NAV_COMMAND_CANDIDATE,
    BEACON_NAV_COMMAND_INVALID
} beaconNavigatorCommandKindEnum;

typedef struct
{
    float dtS;
    uint8_t kind;
    uint8_t qualifiedCount;
    uint8_t searchActive;
    int8_t searchDirection;
    const core0PoseSupervisorSnapshot *pose;
    const beaconControlCandidate *candidate;
} beaconNavigatorCommandStruct;

typedef struct
{
    beaconNavigatorSnapshotStruct snapshot;
    planToLinkStruct plan;
} beaconNavigatorOutputStruct;

void beaconNavigatorInit(void);
void beaconNavigatorResetForRejoin(void);
void beaconNavigatorApplyParams(const beaconNavigatorParamViewStruct *params);
void beaconNavigatorStep(const beaconNavigatorCommandStruct *command,
    beaconNavigatorOutputStruct *output);
void beaconNavigatorGetSnapshot(beaconNavigatorSnapshotStruct *out);

#endif
