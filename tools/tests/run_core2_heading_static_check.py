from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]


def text(path: str) -> str:
    return (ROOT / path).read_text(encoding="utf-8")


app = text("core2_cyt4bb7/project/code/control/chassisApplication.c")
loop = text("core2_cyt4bb7/project/code/app/core0Loop.c")
menu_render = text("core2_cyt4bb7/project/code/app/chassisMenuRender.c")
nav = text("core2_cyt4bb7/project/code/comm/loraNavControl.c")
imu = text("core2_cyt4bb7/project/code/sensor/IMU.c")
ewp0 = text("core2_cyt4bb7/project/iar/project_config/cyt4bb7_cm_7_0.ewp")
ewp1 = text("core2_cyt4bb7/project/iar/project_config/cyt4bb7_cm_7_1.ewp")

assert "targetCommand.wz == 0.0f" in app
assert "headingReference =\n                chassisApplicationContext.imu.yawAngle" in app
assert "attitudeFaultLatched" not in app
assert "chassisApplicationCanDrive" not in loop
assert "CHASSIS_ATTITUDE_FAULT_HOLD_SAMPLES (700u)" in app
assert "CHASSIS_IMU_PRODUCER_STALE_FEEDBACK_LIMIT (20u)" in app
assert "imuProducerStaleFeedbackCount" in app
assert "isfinite(imuSnapshot.yawRate) ? imuSnapshot.yawRate : 0.0f" in app
assert "attitudeFaultActive" in app
rs485_loop = loop[loop.index("static void rs485ControlRunSpeedLoop"):
                  loop.index("#endif", loop.index("static void rs485ControlRunSpeedLoop"))]
assert rs485_loop.index("chassisApplicationUpdateFeedback();") < \
       rs485_loop.index("chassisApplicationSetYawRateEnable(1u);") < \
       rs485_loop.index("chassisApplicationApplyCommandWithLimit(")
lora_pit = nav[nav.index("void loraNavControlPit500us"):
               nav.index("void loraNavControlWhile")]
lora_speed = lora_pit[lora_pit.index("/* 速度环 @ 2ms */"):]
assert lora_speed.index("chassisApplicationUpdateFeedback();") < \
       lora_speed.index("chassisApplicationSetYawRateEnable(1u);") < \
       lora_speed.index("navApplyRemoteCommand();")
assert "IMUProcess();" in loop
pit = loop[loop.index("void pitProcess0"):loop.index("void whileProcess")]
assert "IMUUpdate();" in pit and "IMUProcess();" not in pit

assert '"YAWrad"' in menu_render
assert "chassisSnapshot.imu.yawAngle, yawValid" in menu_render
assert "yawValid = (uint8_t) ((chassisSnapshot.valid != 0u) &&\n        (chassisSnapshot.attitudeHealthy != 0u) &&\n        (chassisSnapshot.attitudeDataFresh != 0u));" in menu_render
assert "yawValid = (uint8_t) (motionValid" not in menu_render
assert "chassisSnapshot.imu.yawRate, motionValid" not in menu_render
assert "CHASSIS_IMU_DISPLAY_STALE_FEEDBACK_LIMIT" in app
assert "snapshot.attitudeDataFresh = chassisApplicationPublished.attitudeDataFresh" in app

projection = nav.index("rotationProjection = (-loraNavContext.status.flError")
error_limit = nav.index("if (absf(loraNavContext.status.flError) > errorLimit")
assert projection < error_limit
assert "if (navShouldRunOutput(loraNavContext.status.state))" in nav
replay_branch = nav[nav.index("else if (loraNavContext.status.state == LORA_NAV_REPLAYING)"):]
replay_branch = replay_branch[:replay_branch.index("else if (navIsManualDriveState")]
assert "chassisApplicationCanDrive" not in replay_branch
assert "navApplyReplayFrame();" in replay_branch
record_edge = nav[nav.index("if (loraRemoteRecordEdge())"):nav.index("/* S3 单按上升沿")]
assert "else if (loraNavContext.status.state != LORA_NAV_ERROR)" in record_edge

status_block = loop[loop.index("/* 授权位只反映基础运行门"):loop.index("if (chassisLinkIsAlive()) status")]
assert "chassisApplicationCanDrive" not in status_block
assert "CHASSIS_LINK_STATUS_ESTOP" in status_block
assert "CHASSIS_LINK_STATUS_ATTITUDE_FAULT" in status_block

assert "static int16_t imuMapGyroX(void) { return imu660rb_gyro_z; }" in imu
assert "static int16_t imuMapGyroY(void) { return imu660rb_gyro_x; }" in imu
assert "static int16_t imuMapGyroZ(void) { return (int16_t) -imu660rb_gyro_y; }" in imu
assert "#define IMU_SAMPLE_QUEUE_SIZE (64u)" in imu
assert "uint8_t IMUTryGetSnapshot(imuSnapshotStruct *out)" in imu
assert "snapshotRead = IMUTryGetSnapshot(&imuSnapshot);" in app
assert "imuSnapshotStruct imuSnapshot = chassisApplicationContext.imu;" in app
assert "memset(out, 0, sizeof(*out))" not in imu
assert "if (snapshotRead != 0u)" in app
assert "code\\sensor\\chassisAttitude.c" in ewp0
assert "code\\sensor\\chassisAttitude.c" not in ewp1

print("Core2 heading static checks PASS")
