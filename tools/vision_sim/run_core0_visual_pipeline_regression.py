#!/usr/bin/env python3
"""core0 视觉定点链路的轻量静态与数值回归检查。"""

from pathlib import Path
import re
import sys


ROOT = Path(__file__).resolve().parents[2]
CODE = ROOT / "core0_cyt4bb7" / "project" / "code"
SIM_DIR = ROOT / "tools" / "vision_sim"
sys.path.insert(0, str(SIM_DIR))

from run_tip_orientation_stress import CORE0_DEFAULT_HU
from vision_sim import VisionSimConfig, contour_detect, generate_chevron_image, run_canny


def read(path: Path) -> str:
    return path.read_text(encoding="utf-8")


def require(condition: bool, message: str) -> None:
    if not condition:
        raise AssertionError(message)


def macro_float(text: str, name: str) -> float:
    match = re.search(
        rf"^\s*#define\s+{re.escape(name)}\s+\(([-+0-9.eE]+)f?\)",
        text,
        re.MULTILINE,
    )
    require(match is not None, f"缺少宏 {name}")
    return float(match.group(1))


def macro_int(text: str, name: str) -> int:
    match = re.search(
        rf"^\s*#define\s+{re.escape(name)}\s+\(\s*(0x[0-9A-Fa-f]+|[0-9]+)\s*u?\s*\)",
        text,
        re.MULTILINE,
    )
    require(match is not None, f"缺少宏 {name}")
    return int(match.group(1), 0)


def lowpass(samples: list[float], alpha: float) -> list[float]:
    output: list[float] = []
    last = 0.0
    first = True
    for sample in samples:
        if first:
            last = sample
            first = False
        filtered = alpha * sample + (1.0 - alpha) * last
        output.append(filtered)
        last = filtered
    return output


def assert_low_confidence_target_valid() -> None:
    gray, _ = generate_chevron_image(
        width=188,
        height=120,
        angle_deg=12.0,
        arm_length=36,
        thickness=4,
        noise_sigma=0.0,
        center=(80, 55),
        seed=17,
    )
    cfg = VisionSimConfig(
        sigma=0.75,
        canny_low=170,
        canny_high=220,
        size_min=15,
        size_max=5000,
        centroid_feature=-1,
        eccentricity_min=1.5,
        vision_center_x=80,
        vision_center_y=55,
        hu_template=CORE0_DEFAULT_HU,
        shape_weight=1.0,
        hu_lost_threshold=15.0,
        brightness_max=255,
        orientation_method="ray_balance",
        orientation_confidence_min=1.1,
    )
    _, edges = run_canny(gray, cfg)
    result = contour_detect(edges, cfg, gray=gray)
    require(result.contours, "低置信测试样本必须产生有效轮廓候选")
    selected = result.contours[result.selectedIndex]
    require(
        selected.orientationConfidence < cfg.orientation_confidence_min,
        "测试样本必须命中低朝向置信度条件",
    )
    require(not result.targetLost, "低朝向置信度不得导致 targetLost")


def main() -> int:
    camera_header = read(ROOT / "core0_cyt4bb7" / "libraries" / "zf_device" / "zf_device_mt9v03x.h")
    vision_config = read(CODE / "config" / "configVision.h")
    flight_defaults = read(CODE / "config" / "configFlightControlDefaults.h")
    altitude_tof_config = read(CODE / "config" / "configAltitudeTof.h")
    morph_config = read(CODE / "vision" / "openMorph_config.h")
    morph_header = read(CODE / "vision" / "openMorph.h")
    contour_source = read(CODE / "vision" / "om_contour.c")
    tracking_helpers = read(CODE / "vision" / "om_tracking_internal.h")
    contour_geometry = read(CODE / "vision" / "om_contour_geometry_impl.h")
    contour = "\n".join((contour_source, tracking_helpers, contour_geometry))
    binarycc_source = read(CODE / "vision" / "om_binarycc.c")
    binarycc = "\n".join((binarycc_source, tracking_helpers))
    image = read(CODE / "vision" / "image.c")
    menu_persistence = read(CODE / "app" / "menuPersistence.c")
    core0_loop = read(CODE / "app" / "core0Loop.c")
    core1 = read(CODE / "app" / "core1Loop.c")
    cross_link = read(CODE / "comm" / "crossCoreLink.c")
    transfer = read(CODE / "comm" / "coreDataTransfer.h")
    controller = read(CODE / "flight" / "pidFlightController.c")
    controller_header = read(CODE / "flight" / "pidFlightController.h")
    flight_params = read(CODE / "flight" / "flightParams.c")
    flight_sequence = read(CODE / "flight" / "flightSequenceCoordinator.c")

    require(macro_int(camera_header, "MT9V03X_W") == 188, "core0 相机宽度必须为 188")
    require(macro_int(camera_header, "MT9V03X_H") == 120, "core0 相机高度必须为 120")
    require(macro_int(camera_header, "MT9V03X_FPS_DEF") <= 110, "188x120 默认 FPS 不得超过完整帧上限")
    require(macro_int(morph_config, "OM_IMAGE_MAX_WIDTH") == 188, "openMorph 宽度容量必须同步 188")
    require(macro_int(morph_config, "OM_IMAGE_MAX_HEIGHT") == 120, "openMorph 高度容量必须同步 120")
    require(macro_int(morph_config, "OM_ORIENTATION_MIN_SIZE") == 8,
            "分辨率迁移不得顺手改变朝向最小面积门")
    require(macro_int(vision_config, "VISION_TARGET_CENTER_X") == 80, "core0 默认目标中心 X 必须为 80")
    require(macro_int(vision_config, "VISION_TARGET_CENTER_Y") == 70, "core0 默认目标中心 Y 必须为 70")
    require(macro_float(vision_config, "VISION_ERR_X_SIGN") == -1.0,
            "core0 默认视觉 X 误差极性必须为 -1")
    require(macro_float(vision_config, "VISION_ERR_Y_SIGN") == 1.0,
            "core0 默认视觉 Y 误差极性必须为 +1")
    require(macro_float(vision_config, "VISION_YAW_ERR_SIGN") == 1.0,
            "core0 默认视觉偏航误差极性必须为 +1")
    require(macro_float(vision_config, "VISION_DEADZONE_ENTER_PCT_DEFAULT") == 40.0,
            "Core0 当前 Vision DZ Enter 默认必须为 40%")
    require(macro_float(vision_config, "VISION_DEADZONE_EXIT_PCT_DEFAULT") == 20.0,
            "Core0 当前 Vision DZ Exit 默认必须为 20%")
    require(macro_int(vision_config, "VISION_BINARYCC_LOW_DEFAULT") == 210,
            "Core0 v42 BinaryCC low 默认必须为 210")
    require(macro_int(vision_config, "VISION_BINARYCC_AREA_MIN_DEFAULT") == 15,
            "Core0 v37 BinaryCC areaMin 默认必须为 15")
    require(macro_int(vision_config, "VISION_BINARYCC_AREA_MAX_DEFAULT") == 3000,
            "Core0 v37 BinaryCC areaMax 默认必须为 3000")
    require(macro_float(vision_config, "VISION_BINARYCC_HU_MAX_DEFAULT") == 32.0,
            "Core0 v37 BinaryCC HuMax 默认必须为 32")
    require(macro_int(vision_config, "VISION_BINARYCC_ORI_BRIGHT_MIN_DEFAULT") == 100,
            "Core0 v37 OriBright 默认必须为 100")
    require(macro_float(vision_config, "VISION_BINARYCC_ORI_CONF_MIN_DEFAULT") == 0.05,
            "Core0 v37 OriConf 默认必须为 0.05")
    for macro, expected, description in (
        ("PID_FLIGHT_BASE_THROTTLE_PCT", 19.0, "Base Thr"),
        ("PID_FLIGHT_THROTTLE_PCT_MIN", 1.0, "Thr Min"),
        ("PID_FLIGHT_THROTTLE_PCT_MAX", 85.0, "Thr Max"),
        ("PID_FLIGHT_PITCH_REF_RAD", 0.0, "Pitch Ref"),
        ("PID_FLIGHT_ROLL_REF_RAD", 0.0, "Roll Ref"),
        ("PID_FLIGHT_PITCH_ANGLE_KP", 5.5, "P Ang Kp"),
        ("PID_FLIGHT_PITCH_ANGLE_KI", 0.0, "P Ang Ki"),
        ("PID_FLIGHT_PITCH_ANGLE_KD", 0.0, "P Ang Kd"),
        ("PID_FLIGHT_PITCH_ANGLE_INTEGRAL_MAX", 1.0, "P Ang Imax"),
        ("PID_FLIGHT_ROLL_ANGLE_KP", 5.5, "R Ang Kp"),
        ("PID_FLIGHT_ROLL_ANGLE_KI", 0.0, "R Ang Ki"),
        ("PID_FLIGHT_ROLL_ANGLE_KD", 0.0, "R Ang Kd"),
        ("PID_FLIGHT_ROLL_ANGLE_INTEGRAL_MAX", 1.0, "R Ang Imax"),
        ("PID_FLIGHT_RATE_CMD_LIMIT_PITCH", 1000.0, "RateLim P"),
        ("PID_FLIGHT_RATE_CMD_LIMIT_ROLL", 1000.0, "RateLim R"),
        ("PID_FLIGHT_POS_ATT_COMP_X_GAIN_PX_PER_RAD", 180.722222, "AttComp X"),
        ("PID_FLIGHT_POS_ATT_COMP_Y_GAIN_PX_PER_RAD", -180.722222, "AttComp Y"),
        ("PID_FLIGHT_PITCH_RATE_KP", 3.80000019, "P Rate Kp"),
        ("PID_FLIGHT_PITCH_RATE_KI", 0.00899999961, "P Rate Ki"),
        ("PID_FLIGHT_PITCH_RATE_KD", 14.0, "P Rate Kd"),
        ("PID_FLIGHT_PITCH_RATE_INTEGRAL_MAX", 5.5, "P Rate Imax"),
        ("PID_FLIGHT_ROLL_RATE_KP", 3.80000019, "R Rate Kp"),
        ("PID_FLIGHT_ROLL_RATE_KI", 0.00899999961, "R Rate Ki"),
        ("PID_FLIGHT_ROLL_RATE_KD", 14.0, "R Rate Kd"),
        ("PID_FLIGHT_ROLL_RATE_INTEGRAL_MAX", 5.5, "R Rate Imax"),
        ("PID_FLIGHT_CTRL_LIMIT_PCT_PITCH", 30.0, "CtrlLim P"),
        ("PID_FLIGHT_CTRL_LIMIT_PCT_ROLL", 30.0, "CtrlLim R"),
        ("PID_FLIGHT_PITCH_RATE_FF", 0.0, "P RateFF"),
        ("PID_FLIGHT_ROLL_RATE_FF", 0.0, "R RateFF"),
        ("PID_FLIGHT_YAW_RATE_KP", 15.0, "Y Rate Kp"),
        ("PID_FLIGHT_YAW_RATE_KI", 0.0, "Y Rate Ki"),
        ("PID_FLIGHT_YAW_RATE_KD", 0.0, "Y Rate Kd"),
        ("PID_FLIGHT_YAW_RATE_INTEGRAL_MAX", 5.0, "Y Rate Imax"),
        ("PID_FLIGHT_YAW_RATE_REF_RAD_S", 0.0, "Y Rate Ref"),
        ("PID_FLIGHT_CTRL_LIMIT_PCT_YAW", 15.0, "CtrlLim Y"),
        ("GYRO_LPF_ALPHA", 1.0, "Gyro LPF"),
        ("PID_FLIGHT_POS_X_KP", 0.007, "PosX Kp"),
        ("PID_FLIGHT_POS_X_KI", 0.0, "PosX Ki"),
        ("PID_FLIGHT_POS_X_KD", 0.0, "PosX Kd"),
        ("PID_FLIGHT_POS_Y_KP", 0.007, "PosY Kp"),
        ("PID_FLIGHT_POS_Y_KI", 0.0, "PosY Ki"),
        ("PID_FLIGHT_POS_Y_KD", 0.0, "PosY Kd"),
        ("PID_FLIGHT_POS_VEL_CMD_LIMIT", 4.0, "PosVelLim"),
        ("PID_FLIGHT_POS_ANGLE_LIMIT_RAD", 1.0, "PosAngLim"),
        ("PID_FLIGHT_POS_VX_KP", 0.91, "PVx Kp"),
        ("PID_FLIGHT_POS_VX_KI", 0.0, "PVx Ki"),
        ("PID_FLIGHT_POS_VX_KD", 1.6, "PVx Kd"),
        ("PID_FLIGHT_POS_VX_INTEGRAL_MAX", 0.1, "PVx Imax"),
        ("PID_FLIGHT_POS_VY_KP", 0.91, "PVy Kp"),
        ("PID_FLIGHT_POS_VY_KI", 0.0, "PVy Ki"),
        ("PID_FLIGHT_POS_VY_KD", 1.6, "PVy Kd"),
        ("PID_FLIGHT_POS_VY_INTEGRAL_MAX", 0.1, "PVy Imax"),
        ("PID_FLIGHT_YAW_ANGLE_KP", 5.6, "YAng Kp"),
        ("PID_FLIGHT_YAW_ANGLE_KI", 0.0, "YAng Ki"),
        ("PID_FLIGHT_YAW_ANGLE_KD", 0.0, "YAng Kd"),
        ("PID_FLIGHT_YAW_RATE_CMD_LIMIT", 3.0, "YRateCmdLim"),
        ("ALTITUDE_HOLD_POS_KP", 0.85, "AltPos Kp"),
        ("ALTITUDE_HOLD_POS_KI", 0.0, "AltPos Ki"),
        ("ALTITUDE_HOLD_POS_KD", 0.0, "AltPos Kd"),
        ("ALTITUDE_HOLD_VEL_KP", 0.016, "AltVel Kp"),
        ("ALTITUDE_HOLD_VEL_KI", 0.000299999985, "AltVel Ki"),
        ("ALTITUDE_HOLD_VEL_KD", 0.016, "AltVel Kd"),
        ("ALTITUDE_HOLD_VEL_INTEGRAL_MAX", 15.0, "AltVel Imax"),
        ("ALTITUDE_HOLD_VEL_FF", 0.0, "AltVelFF"),
        ("ALTITUDE_HOLD_OFFSET_LIMIT_PCT", 25.0, "OffsetLim"),
        ("ALTITUDE_HOLD_VEL_LPF_ALPHA", 0.1, "VelLpf a"),
        ("ALTITUDE_HOLD_VEL_CMD_LIMIT", 500000.0, "VelCmdLim"),
        ("POSTURE_SAFE_PITCH_MIN_RAD", -1.5, "PitchMin"),
        ("POSTURE_SAFE_PITCH_MAX_RAD", 1.5, "PitchMax"),
        ("POSTURE_SAFE_ROLL_MIN_RAD", -1.5, "RollMin"),
        ("POSTURE_SAFE_ROLL_MAX_RAD", 1.5, "RollMax"),
        ("POSTURE_SAFE_GYRO_MAX_RAD_S", 50.0, "GyroMax"),
        ("FLIGHT_MOTION_VEL_FF_VX_TO_FWD", 0.396000117, "VFF Vx>Fwd"),
        ("FLIGHT_MOTION_VEL_FF_VY_TO_RIGHT", 0.396000117, "VFF Vy>Rgt"),
        ("FLIGHT_MOTION_VEL_FF_VY_TO_RIGHT_SIGN", -1.0, "VFF Vy sign"),
        ("FLIGHT_MOTION_FF_VX_TO_PITCH", 0.0294999965, "FF Vx>Pit"),
        ("FLIGHT_MOTION_FF_VY_TO_ROLL", 0.0294999965, "FF Vy>Rol"),
        ("FLIGHT_MOTION_FF_WZ_TO_YAW", 0.456, "FF Wz>Yaw"),
        ("FLIGHT_MOTION_FF_VX_DIFF_LIMIT_MPS2", 10.0, "Vx dLim"),
        ("FLIGHT_MOTION_FF_VY_DIFF_LIMIT_MPS2", 10.0, "Vy dLim"),
        ("FLIGHT_MOTION_FF_VX_DIFF_LPF_ALPHA", 0.1, "Vx dLpf"),
        ("FLIGHT_MOTION_FF_VY_DIFF_LPF_ALPHA", 0.1, "Vy dLpf"),
        ("FLIGHT_MOTION_YAW_ORBIT_OFFSET_FWD_M", 0.0, "Orb FwdM"),
        ("FLIGHT_MOTION_YAW_ORBIT_OFFSET_RIGHT_M", 0.0, "Orb RgtM"),
    ):
        require(macro_float(flight_defaults, macro) == expected,
                f"Core0 当前 {description} 默认不匹配")
    for macro, expected, description in (
        ("ALTITUDE_HOLD_TARGET_MM", 1700, "Target mm"),
        ("ALTITUDE_HOLD_DIST_MIN_MM", 50, "Dist Min"),
        ("ALTITUDE_HOLD_DIST_MAX_MM", 4000, "Dist Max"),
        ("ALTITUDE_HOLD_TIMEOUT_MS", 1000, "Timeout ms"),
    ):
        require(macro_int(flight_defaults, macro) == expected,
                f"Core0 v37 {description} 图片默认不匹配")
    require(macro_int(altitude_tof_config, "ALT_TOF_MAX_SPEED_MM_S") == 4000,
            "Core0 v37 TofMaxV 图片默认不匹配")
    require(macro_int(flight_defaults, "FLIGHT_VISION_POS_ERR_ENABLE") == 1,
            "Core0 v37 VisPosErr 图片默认不匹配")
    for token in (
        "p->altTargetMm = (float) ALTITUDE_HOLD_TARGET_MM",
        "p->motionVelFfVxToFwd = FLIGHT_MOTION_VEL_FF_VX_TO_FWD",
        "p->motionVelFfVyToRight = FLIGHT_MOTION_VEL_FF_VY_TO_RIGHT",
        "p->motionFfVxToPitch = FLIGHT_MOTION_FF_VX_TO_PITCH",
        "p->motionFfVyToRoll = FLIGHT_MOTION_FF_VY_TO_ROLL",
        "p->motionFfWzToYaw = FLIGHT_MOTION_FF_WZ_TO_YAW",
    ):
        require(token in flight_params, f"Core0 v37 默认装载链缺少 {token}")
    require("altitudeHoldApplyParams();" in core0_loop and
            "flightSequenceApplyParams();" in core0_loop,
            "Core0参数事务必须同时刷新定高与序列owner")
    for token in (
        "sequenceContext.cruiseAltitudeMm = sequenceParams.altTargetMm",
        "altitudeHoldSetTargetMm(output->altitudeTargetMm)",
        "sequenceParams.motionVelFfVxToFwd",
        "sequenceParams.motionVelFfVyToRight",
        "sequenceParams.motionFfVxToPitch",
        "sequenceParams.motionFfVyToRoll",
        "sequenceParams.motionFfWzToYaw",
    ):
        require(token in flight_sequence, f"Core0 v37 真实消费者链缺少 {token}")
    require("MT9V03X_W - 1u" in cross_link and "MT9V03X_H - 1u" in cross_link,
            "CORE0_POSE 数值范围必须由相机尺寸宏派生")

    require(
        macro_float(morph_config, "OM_POSITION_ALPHA") == 1.0,
        "质心位置默认必须不过滤",
    )
    require(
        macro_float(morph_config, "OM_VELOCITY_ALPHA") == 0.1,
        "速度低通系数必须为 0.1",
    )

    for token in (
        "velocityXFilter",
        "velocityYFilter",
        "lastRawCenterX",
        "lastRawCenterY",
        "velocityPrimed",
    ):
        require(token in morph_header, f"轮廓检测器缺少速度状态 {token}")

    require("sampleDtS" in contour, "视觉库必须使用真实图像样本间隔")
    require("contourCandidateReferenceDistSq" in contour, "候选选择必须使用跟踪连续性")
    require(
        re.search(
            r"static\s+uint32_t\s+contourCandidateReferenceDistSq\s*\([^;]*\)\s*\{",
            contour_source,
            re.DOTALL,
        ) is not None,
        "候选连续性函数必须保留实体定义，不能只剩前置声明",
    )
    require(
        "contourCandidateReferenceDistSq(obj, contourCount - 1u)" in contour,
        "非 Hu early-stop 也必须服从跟踪连续性",
    )
    require("lowPassFilter(&obj->velocityXFilter" in contour, "X 速度必须调用通用低通")
    require("lowPassFilter(&obj->velocityYFilter" in contour, "Y 速度必须调用通用低通")
    for helper in (
        "omTrackingLowPass",
        "omTrackingAngleLowPass",
        "omTrackingUpdateVelocity",
        "omTrackingResetVelocity",
    ):
        require(helper in contour_source, f"Legacy contour 必须复用跟踪助手 {helper}")
        require(helper in binarycc_source, f"BinaryCC 必须复用跟踪助手 {helper}")
        require(helper in binarycc, f"BinaryCC 组合检查文本缺少跟踪助手 {helper}")
    require("contourComputeRayBalanceOrientation" in contour, "尖端朝向必须使用 ray_balance 几何判据")
    require("contourRayBalanceSideScore" in contour, "ray_balance 必须比较主轴两侧几何分数")
    require("OM_RAY_BALANCE_CONFIDENCE_MIN" in morph_config, "必须定义 ray_balance 朝向置信度阈值")
    require("OM_M3_CONFIDENCE_MIN" not in morph_config + contour, "不得继续使用三阶矩置信度作为尖端判据")
    low_conf_match = re.search(
        r"if\s*\([^)]*selOrientConf\s*<\s*OM_RAY_BALANCE_CONFIDENCE_MIN[^)]*\)\s*\{(?P<body>.*?)\}",
        contour,
        re.DOTALL,
    )
    require(low_conf_match is not None, "必须保留低朝向置信度朝向样本门")
    low_conf_body = low_conf_match.group("body")
    require(
        "obj->targetLost" not in low_conf_body and "detected = 0u" not in low_conf_body
        and "contourHandleLostSample" not in low_conf_body,
        "低朝向置信度不得改变 targetLost/detected 或进入丢失状态机",
    )
    reject_match = re.search(r"if\s*\(!acceptSample\)\s*\{(?P<body>.*?)\n\s*\}\n\s*else", contour, re.DOTALL)
    require(reject_match is not None, "必须显式处理朝向样本拒绝路径")
    reject_body = reject_match.group("body")
    require("omTrackingUpdateVelocity" in reject_body, "朝向样本拒绝时仍必须更新目标位置速度链")
    require(
        "obj->targetLost" not in reject_body and "contourHandleLostSample" not in reject_body,
        "朝向样本拒绝不得导致 targetLost 或进入丢失状态机",
    )
    require("contourHandleLostSample(obj, 0u)" not in contour, "朝向跳变拒绝不得进入丢失状态机")
    require("contourHandleLostSample(obj, 1u)" in contour, "普通丢失必须重置朝向保护态")

    require("imageFrameBuffer" in image, "图像处理必须使用私有快照缓冲")
    require("imageCameraSystemIntControl" in image, "图像快照必须只控制相机系统中断源")
    require("tcpwm_0_interrupts_59_IRQn" in image, "图像快照必须锁定MT9V03X的TCPWM59源")
    require("IMAGE_CAMERA_INT_VALID_MASK" in image and "savedIntControl" in image,
            "图像快照必须保存并恢复相机源原使能状态")
    require("__DSB" in image, "相机源屏蔽和恢复后必须有屏障")
    require("interrupt_global_disable" not in image, "图像快照不应关全局中断阻塞飞控 PIT")
    require("interrupt_global_enable" not in image, "图像快照不应调用逐飞全局临界区恢复")
    require("timer_get" in image, "图像差分必须使用实测帧间隔")
    require(macro_int(menu_persistence, "MENU_FLASH_VERSION") == 42,
            "Core0菜单Flash必须为v42")
    require("sizeof(menuFlashBlobStruct) == 648u" in menu_persistence,
            "Core0 v42 blob必须保持648B ABI")
    require("blob->version == MENU_FLASH_VERSION" in menu_persistence,
            "Core0 Flash只允许exact-current版本")
    load_body_match = re.search(
        r"void\s+menuFlashLoad\s*\(void\)\s*\{(?P<body>.*?)\n\}\n\nvoid\s+menuFlashSave",
        menu_persistence,
        re.DOTALL,
    )
    require(load_body_match is not None, "必须能定位menuFlashLoad实体")
    load_body = load_body_match.group("body")
    require(load_body.count("menuFlashSave();") == 0,
            "五槽owner加载不得回退到旧单页直接写回")
    require("paramSlotStoreInit" in load_body and "paramSlotStoreReadRuntime" in load_body,
            "Core0加载必须由五槽owner恢复runtime或源码默认")
    require("if (valid)" in load_body and "return;" in load_body,
            "有效runtime加载成功后不得再次写回默认")
    require(re.search(r"applyV[0-9]+", menu_persistence) is None,
            "Core0 v42不得恢复历史窄迁移函数")
    for token, description in (
        ("PID_FLIGHT_POS_X_KP           (0.007f)", "PosX Kp=0.007"),
        ("PID_FLIGHT_POS_Y_KP           (0.007f)", "PosY Kp=0.007"),
        ("PID_FLIGHT_POS_VX_KP           (0.91f)", "PVx Kp=0.91"),
        ("PID_FLIGHT_POS_VX_KD           (1.6f)", "PVx Kd=1.6"),
        ("PID_FLIGHT_POS_VY_KP           (0.91f)", "PVy Kp=0.91"),
        ("PID_FLIGHT_POS_VY_KD           (1.6f)", "PVy Kd=1.6"),
        ("PID_FLIGHT_POS_ATT_COMP_X_GAIN_PX_PER_RAD (180.722222f)", "AttComp X=180.722222"),
        ("PID_FLIGHT_POS_ATT_COMP_Y_GAIN_PX_PER_RAD (-180.722222f)", "AttComp Y=-180.722222"),
        ("FLIGHT_MOTION_VEL_FF_VX_TO_FWD   (0.396000117f)", "VFF Vx>Fwd=0.396000117"),
        ("FLIGHT_MOTION_VEL_FF_VY_TO_RIGHT (0.396000117f)", "VFF Vy>Rgt=0.396000117"),
        ("FLIGHT_MOTION_FF_VX_TO_PITCH (0.0294999965f)", "FF Vx>Pit=0.0294999965"),
        ("FLIGHT_MOTION_FF_VY_TO_ROLL  (0.0294999965f)", "FF Vy>Rol=0.0294999965"),
        ("FLIGHT_MOTION_FF_WZ_TO_YAW   (0.456f)", "FF Wz>Yaw=0.456"),
        ("FLIGHT_MOTION_FF_VX_DIFF_LIMIT_MPS2 (10.0f)", "Vx dLim=10"),
        ("FLIGHT_MOTION_FF_VY_DIFF_LIMIT_MPS2 (10.0f)", "Vy dLim=10"),
        ("ALTITUDE_HOLD_TARGET_MM   (1700u)", "Alt target=1700mm"),
        ("ALTITUDE_HOLD_VEL_KI           (0.000299999985f)", "AltVel Ki=0.000299999985"),
        ("ALTITUDE_HOLD_VEL_INTEGRAL_MAX (15.0f)", "AltVel Imax=15"),
    ):
        require(token in flight_defaults, f"Core0 v37完赛基线缺少{description}")

    require("visionVelX" in transfer and "visionVelY" in transfer, "跨核帧必须发布视觉速度")
    require(
        "trackingState == OM_TRACK_LOCKED" in image and "observation->valid" in core1,
        "图像owner必须只把LOCKED观测标为有效，发布端必须消费聚合valid事实",
    )
    require(
        "orientationFresh" in image and "orientRejectFrameCount == 0u" in image,
        "方向新鲜度必须由已建立基线且本帧未被拒绝共同裁决",
    )
    require(
        "dbg.orientationFresh = observation->orientationFresh;" in core1
        and "uint8_t  orientationFresh" in transfer,
        "方向新鲜度必须原位穿过44字节跨核调试DTO",
    )
    require(
        "UART_LINK_POSE_FLAG_POSITION_FRESH" in cross_link
        and "UART_LINK_POSE_FLAG_HEADING_FRESH" in cross_link,
        "CORE0_POSE必须独立发布位置与方向新鲜资格",
    )
    require("visionVelX" in core1 and "visionVelY" in core1, "发布端必须写入低通视觉速度")

    for stale_token in (
        "posVelXLpf",
        "posVelYLpf",
        "posLastRawErrX",
        "posLastRawErrY",
        "visionSampleDtS",
        "visionSampleSeq",
        "PID_FLIGHT_RATE_LOOP_DT_S",
    ):
        require(
            stale_token not in controller and stale_token not in controller_header,
            f"飞控中残留旧差分/低通状态 {stale_token}",
        )
    require("float physicalPitch = imu->physicalPitch;" in controller, "位置环必须从同拍IMU snapshot读取物理 pitch")
    require("float physicalRoll = imu->physicalRoll;" in controller, "位置环必须从同拍IMU snapshot读取物理 roll")
    require(
        re.search(
            r"float\s+errCompX\s*=\s*rawErrX\s*-\s*"
            r"pidConfig\.posAttCompXGainPxPerRad\s*\*\s*physicalRoll",
            controller,
        )
        is not None,
        "X 位置误差必须扣除 roll 姿态投影",
    )
    require(
        re.search(
            r"float\s+errCompY\s*=\s*rawErrY\s*-\s*"
            r"pidConfig\.posAttCompYGainPxPerRad\s*\*\s*physicalPitch",
            controller,
        )
        is not None,
        "Y 位置误差必须扣除 pitch 姿态投影",
    )

    position = lowpass([10.0, 20.0, 20.0], 1.0)
    require(position == [10.0, 20.0, 20.0], "alpha=1.0 质心位置应直接跟随")

    raw_center = [0.0, 1.0, 3.0]
    dt = [0.01, 0.02]
    raw_velocity = [
        (raw_center[index + 1] - raw_center[index]) / dt[index]
        for index in range(2)
    ]
    velocity = lowpass(raw_velocity, 0.1)
    require(
        velocity == [100.0, 100.0],
        "速度必须先按真实 dt 差分原始质心，再做 alpha=0.1 低通",
    )
    assert_low_confidence_target_valid()

    print("core0 visual pipeline regression: PASS")
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except AssertionError as error:
        print(f"core0 visual pipeline regression: FAIL: {error}", file=sys.stderr)
        raise SystemExit(1)
