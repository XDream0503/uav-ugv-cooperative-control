#include <assert.h>
#include <math.h>
#include <string.h>

#include "chassisApplication.h"
#include "motorControl.h"

static imuSnapshotStruct testImu;
static wheelSpeedStruct lastMotorTarget;
static unsigned stopCount;
static uint8_t testImuReadable = 1u;

uint8_t IMUTryGetSnapshot(imuSnapshotStruct *out)
{
    if (testImuReadable == 0u) return 0u;
    *out = testImu;
    return 1u;
}
encoderDataStruct encoderSample(void)
{
    const encoderDataStruct value = {0};
    return value;
}
wheelSpeedStruct motorControlUpdateSpeedFeedback(encoderDataStruct data)
{
    const wheelSpeedStruct value = {0.0f, 0.0f, 0.0f, 0.0f};
    (void) data;
    return value;
}
void motorControlSetWheelSpeed(wheelSpeedStruct target) { lastMotorTarget = target; }
void motorControlStopAll(void)
{
    memset(&lastMotorTarget, 0, sizeof(lastMotorTarget));
    stopCount++;
}

static void publishImu(uint32_t seq, float yaw, float yawRate)
{
    testImuReadable = 1u;
    memset(&testImu, 0, sizeof(testImu));
    testImu.q0 = 1.0f;
    testImu.yawAngle = yaw;
    testImu.yawRate = yawRate;
    testImu.seq = seq;
    testImu.fresh = 1u;
    testImu.healthy = 1u;
    testImu.valid = 1u;
    chassisApplicationUpdateFeedback();
}

static void stageImu(uint32_t seq, uint8_t valid, uint32_t faultSeq)
{
    testImuReadable = 1u;
    memset(&testImu, 0, sizeof(testImu));
    testImu.q0 = 1.0f;
    testImu.seq = seq;
    testImu.valid = valid;
    testImu.faultSeq = faultSeq;
}

static chassisApplicationParamViewStruct params(void)
{
    const chassisApplicationParamViewStruct value = {
        1.0f, 0.0f, 0.0f, 0.0f, 2.0f, 1.0f, 10.0f};
    return value;
}

int main(void)
{
    chassisApplicationParamViewStruct view = params();
    chassisApplicationSnapshotStruct snapshot;
    chassisMotionCommandStruct command = {0.0f, 0.0f, 0.0f};
    const chassisMotionCommandStruct faultCommand = {0.5f, 0.2f, 0.4f};
    wheelSpeedStruct base = {10.0f, 10.0f, 10.0f, 10.0f};
    wheelSpeedStruct rotationalCorrection = {-2.0f, 2.0f, -2.0f, 2.0f};
    unsigned stopsBefore;

    assert(chassisApplicationApplyParams(&view) == 0u);
    publishImu(1u, 0.0f, 0.0f);
    chassisApplicationGetSnapshot(&snapshot);
    assert(snapshot.attitudeDataFresh == 1u);
    /* 运行期姿态无效只形成上游诊断，不撤销底盘运行。 */
    stageImu(2u, 0u, 0u);
    chassisApplicationUpdateFeedback();
    chassisApplicationGetSnapshot(&snapshot);
    assert(snapshot.attitudeFaultActive == 1u);
    stopsBefore = stopCount;
    stageImu(3u, 1u, 0u);
    chassisApplicationUpdateFeedback();
    chassisApplicationSetYawRateEnable(1u);
    chassisApplicationApplyCommandWithLimit(faultCommand, 2.0f, 5.0f);
    chassisApplicationYawRateTick();
    assert(stopCount == stopsBefore);
    assert(fabsf(lastMotorTarget.fl) > 1.0e-6f ||
        fabsf(lastMotorTarget.fr) > 1.0e-6f ||
        fabsf(lastMotorTarget.bl) > 1.0e-6f ||
        fabsf(lastMotorTarget.br) > 1.0e-6f);
    chassisApplicationSetYawRateEnable(0u);

    /* 当前授权拍无效同样不停车，故障事实保持到700个健康IMU样本。 */
    stageImu(4u, 0u, 0u);
    chassisApplicationUpdateFeedback();
    chassisApplicationSetYawRateEnable(1u);
    chassisApplicationApplyCommandWithLimit(faultCommand, 2.0f, 5.0f);
    chassisApplicationYawRateTick();
    assert(stopCount == stopsBefore);
    chassisApplicationGetSnapshot(&snapshot);
    assert(snapshot.yawCorrection == 0.0f);
    assert(fabsf(lastMotorTarget.fl) > 1.0e-6f ||
        fabsf(lastMotorTarget.fr) > 1.0e-6f ||
        fabsf(lastMotorTarget.bl) > 1.0e-6f ||
        fabsf(lastMotorTarget.br) > 1.0e-6f);
    for (uint32_t seq = 5u; seq < 704u; seq++)
    {
        stageImu(seq, 1u, 0u);
        chassisApplicationUpdateFeedback();
    }
    chassisApplicationGetSnapshot(&snapshot);
    assert(snapshot.attitudeFaultActive == 1u);
    stageImu(704u, 1u, 0u);
    chassisApplicationUpdateFeedback();
    chassisApplicationGetSnapshot(&snapshot);
    assert(snapshot.attitudeFaultActive == 0u);
    chassisApplicationSetYawRateEnable(0u);

    stopsBefore = stopCount;
    testImuReadable = 0u;
    for (unsigned i = 0u; i < 20u; i++) chassisApplicationUpdateFeedback();
    chassisApplicationGetSnapshot(&snapshot);
    assert(snapshot.attitudeDataFresh == 0u);
    assert(snapshot.attitudeHealthy == 1u);
    assert(stopCount == stopsBefore); /* 未授权时停帧只撤销显示资格，不制造控制故障。 */
    publishImu(705u, 0.0f, 0.0f);
    chassisApplicationGetSnapshot(&snapshot);
    assert(snapshot.attitudeDataFresh == 1u);
    chassisApplicationSetYawRateEnable(1u);
    chassisApplicationApplyCommandWithLimit(command, 2.0f, 5.0f);
    chassisApplicationYawRateTick();

    testImuReadable = 0u;
    stopsBefore = stopCount;
    chassisApplicationUpdateFeedback();
    chassisApplicationGetSnapshot(&snapshot);
    assert(stopCount == stopsBefore); /* 单拍发布碰撞不得制造姿态故障或停车。 */
    assert(snapshot.imu.seq == 705u);
    assert(snapshot.imu.faultSeq == testImu.faultSeq);
    assert(fabsf(snapshot.imu.yawAngle) < 1.0e-6f);
    assert(snapshot.imu.fresh == 0u);
    assert(snapshot.attitudeHealthy == 1u);

    publishImu(706u, 0.5f, 0.0f);
    chassisApplicationYawRateTick();
    chassisApplicationApplyCommandWithLimit(command, 2.0f, 5.0f);
    chassisApplicationGetSnapshot(&snapshot);
    assert(snapshot.yawControlMode == CHASSIS_YAW_HEADING);
    assert(fabsf(snapshot.headingReference) < 1.0e-6f);
    assert(snapshot.headingError < -0.49f && snapshot.headingError > -0.51f);
    assert(snapshot.headingRateTarget == -1.0f);
    assert(snapshot.yawCorrection == -1.0f);
    assert(lastMotorTarget.fl > 0.0f && lastMotorTarget.fr < 0.0f);

    command.wz = 0.4f;
    chassisApplicationSetMotionCommand(command);
    publishImu(707u, 0.55f, 0.0f);
    chassisApplicationYawRateTick();
    chassisApplicationApplyCommandWithLimit(command, 2.0f, 5.0f);
    chassisApplicationGetSnapshot(&snapshot);
    assert(snapshot.yawControlMode == CHASSIS_YAW_RATE);
    assert(fabsf(snapshot.headingRateTarget - 0.4f) < 1.0e-6f);

    command.wz = 0.0f;
    chassisApplicationSetMotionCommand(command);
    publishImu(708u, 0.6f, 0.0f);
    chassisApplicationYawRateTick();
    chassisApplicationApplyCommandWithLimit(command, 2.0f, 5.0f);
    chassisApplicationGetSnapshot(&snapshot);
    assert(snapshot.yawControlMode == CHASSIS_YAW_HEADING);
    assert(fabsf(snapshot.headingReference - 0.6f) < 1.0e-6f);
    assert(fabsf(snapshot.headingError) < 1.0e-6f);

    chassisApplicationApplyReplayWheelTarget(base, rotationalCorrection, 0.0f);
    assert(fabsf(lastMotorTarget.fl - 10.0f) < 1.0e-6f);
    assert(fabsf(lastMotorTarget.fr - 10.0f) < 1.0e-6f);
    assert(fabsf(lastMotorTarget.bl - 10.0f) < 1.0e-6f);
    assert(fabsf(lastMotorTarget.br - 10.0f) < 1.0e-6f);

    stopsBefore = stopCount;
    testImuReadable = 0u;
    chassisApplicationUpdateFeedback();
    chassisApplicationUpdateFeedback();
    chassisApplicationUpdateFeedback();
    chassisApplicationUpdateFeedback();
    assert(stopCount == stopsBefore);
    chassisApplicationUpdateFeedback();
    assert(stopCount == stopsBefore); /* 任意时长TryRead碰撞不伪造姿态故障或停车。 */
    chassisApplicationGetSnapshot(&snapshot);
    assert(snapshot.attitudeFaultActive == 0u);
    publishImu(709u, 0.7f, 0.0f);
    chassisApplicationApplyCommandWithLimit(command, 2.0f, 5.0f);
    chassisApplicationGetSnapshot(&snapshot);
    assert(snapshot.attitudeHealthy == 1u);

    chassisApplicationSetYawRateEnable(0u);
    publishImu(710u, 0.75f, 0.0f);
    chassisApplicationSetYawRateEnable(1u);
    chassisApplicationSetMotionCommand(command);
    chassisApplicationYawRateTick();
    chassisApplicationApplyCommandWithLimit(command, 2.0f, 5.0f);
    chassisApplicationGetSnapshot(&snapshot);
    assert(snapshot.attitudeHealthy == 1u);
    assert(fabsf(snapshot.headingReference - 0.75f) < 1.0e-6f);

    /* faultSeq推进形成独立上游故障：同拍清旧yaw修正，但非零运动仍执行。 */
    command = faultCommand;
    publishImu(710u, 0.75f, 0.0f);
    chassisApplicationSetMotionCommand(command);
    chassisApplicationYawRateTick();
    chassisApplicationApplyCommandWithLimit(command, 2.0f, 5.0f);
    chassisApplicationGetSnapshot(&snapshot);
    assert(snapshot.yawCorrection > 0.39f && snapshot.yawCorrection < 0.41f);
    stopsBefore = stopCount;
    stageImu(711u, 1u, 1u);
    chassisApplicationUpdateFeedback();
    chassisApplicationApplyCommandWithLimit(command, 2.0f, 5.0f);
    chassisApplicationYawRateTick();
    chassisApplicationGetSnapshot(&snapshot);
    assert(snapshot.attitudeFaultActive == 1u);
    assert(snapshot.yawCorrection == 0.0f);
    assert(fabsf(lastMotorTarget.fl) > 1.0e-6f ||
        fabsf(lastMotorTarget.fr) > 1.0e-6f ||
        fabsf(lastMotorTarget.bl) > 1.0e-6f ||
        fabsf(lastMotorTarget.br) > 1.0e-6f);
    assert(stopCount == stopsBefore);
    for (uint32_t seq = 712u; seq < 1411u; seq++)
    {
        stageImu(seq, 1u, 1u);
        chassisApplicationUpdateFeedback();
    }
    chassisApplicationGetSnapshot(&snapshot);
    assert(snapshot.attitudeFaultActive == 1u);
    stageImu(1411u, 1u, 1u);
    chassisApplicationUpdateFeedback();
    chassisApplicationGetSnapshot(&snapshot);
    assert(snapshot.attitudeFaultActive == 0u);

    /* 非有限yaw只上报诊断并清yaw闭环；遥测值必须保持有限，底盘平移/旋转前馈继续。 */
    stageImu(1412u, 1u, 1u);
    testImu.yawRate = NAN;
    chassisApplicationUpdateFeedback();
    chassisApplicationApplyCommandWithLimit(faultCommand, 2.0f, 5.0f);
    chassisApplicationGetSnapshot(&snapshot);
    assert(snapshot.attitudeFaultActive == 1u);
    assert(snapshot.yawCorrection == 0.0f);
    assert(isfinite(snapshot.actualSpeed.wz));
    assert(stopCount == stopsBefore);

    /* 碰撞不累计停帧；成功读取同一旧seq持续到门限才置独立故障，仍不停车。 */
    stageImu(2112u, 1u, 1u);
    chassisApplicationUpdateFeedback();
    for (unsigned i = 0u; i < 19u; i++) chassisApplicationUpdateFeedback();
    chassisApplicationGetSnapshot(&snapshot);
    assert(snapshot.attitudeFaultActive == 0u);
    chassisApplicationUpdateFeedback();
    chassisApplicationGetSnapshot(&snapshot);
    assert(snapshot.attitudeFaultActive == 1u);
    assert(snapshot.yawCorrection == 0.0f);
    chassisApplicationApplyCommandWithLimit(faultCommand, 2.0f, 5.0f);
    assert(stopCount == stopsBefore);
    return 0;
}
