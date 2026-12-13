from pathlib import Path
import re
ROOT=Path(__file__).resolve().parents[2]
def text(p): return (ROOT/p).read_text(encoding="utf-8")
nav=text("core1_cyt4bb7/project/code/planning/beaconNavigator.c")
navh=text("core1_cyt4bb7/project/code/planning/beaconNavigator.h")
loop=text("core1_cyt4bb7/project/code/app/core1Loop.c")
core0_loop=text("core1_cyt4bb7/project/code/app/core0Loop.c")
identity_edge=loop[loop.index("static void core1ContinuityObserveIdentity"):loop.index("static uint16_t adaptObserverTracks")]
assert "core1ContinuityIdentityApply" in identity_edge
assert "&runtimeTargetContinuity" in identity_edge
assert "&runtimeContext.rejoinBarrierPending" in identity_edge
assert "&runtimeContext.planForceStep" in identity_edge
assert "core1NavigationDecisionSelect" in loop
assert "navigationDecisionInput.searchActive = continuityOutput.searchActive;" in loop
assert "core1TakeoffEpochIdentityStep" in core0_loop
assert "plan.producerBootGeneration" in core0_loop
assert "takeoffMotionBaselineEpoch" not in core0_loop
params=text("core1_cyt4bb7/project/code/vision/visionParams.c")
menu=text("core1_cyt4bb7/project/code/app/menuRender.c")
menu_model=text("core1_cyt4bb7/project/code/app/menuModel.c")
planning_config=text("core1_cyt4bb7/project/code/config/configBeaconPlanning.h")
fusion_config=text("core1_cyt4bb7/project/code/config/configBeaconFusion.h")
h1=text("core1_cyt4bb7/project/code/comm/observerLinkProtocol.h")
h3=text("core3_cyt4bb7/project/code/comm/observerLinkProtocol.h")
h4=text("core4_cyt4bb7/project/code/comm/observerLinkProtocol.h")
c1=text("core1_cyt4bb7/project/code/comm/observerLinkProtocol.c")
c3=text("core3_cyt4bb7/project/code/comm/observerLinkProtocol.c")
c4=text("core4_cyt4bb7/project/code/comm/observerLinkProtocol.c")
assert h1==h3==h4 and c1==c3==c4
core0_uart_h=text("core0_cyt4bb7/project/code/comm/uartLinkProto.h")
core1_uart_h=text("core1_cyt4bb7/project/code/comm/uartLinkProto.h")
core0_uart_c=text("core0_cyt4bb7/project/code/comm/uartLinkProto.c")
core1_uart_c=text("core1_cyt4bb7/project/code/comm/uartLinkProto.c")
assert core0_uart_h==core1_uart_h and core0_uart_c==core1_uart_c
for flag in (
    "UART_LINK_POSE_FLAG_POSITION_NUMERIC_VALID",
    "UART_LINK_POSE_FLAG_POSITION_FRESH",
    "UART_LINK_POSE_FLAG_HEADING_FRESH",
):
    assert flag in core0_uart_h
assert re.search(r"#define\s+OBSERVER_LINK_PROTOCOL_MAJOR\s+\(3u\)", h1)
assert re.search(r"#define\s+OBSERVER_LINK_PROTOCOL_MINOR\s+\(2u\)", h1)
assert "OBSERVER_LINK_MSG_TRACK_FRAGMENT" not in h1
assert "observerLinkTrackSnapshot" not in h1
assert "remoteShadow" not in h1 and "shadowFlags" not in h1
assert "BEACON_NAV_COMMAND_SOURCE" not in navh
assert "BEACON_NAV_COMMAND_CANDIDATE" in navh
apply_output=nav[nav.index("static void applyOutput"):nav.index("static void applyCandidate")]
assert apply_output.index("vx * intentScale") < apply_output.index("nav.cmdVx =")
assert apply_output.index("nav.cmdVx =") < apply_output.index("trackingDifferentiatorUpdate")
assert apply_output.index("trackingDifferentiatorUpdate") < apply_output.index("if (!finiteFloat(nav.vx)")
assert apply_output.index("if (!finiteFloat(nav.vx)") < apply_output.index("nav.vx = clampf")
assert apply_output.index("nav.vx = clampf") < apply_output.index("applyPlanarMinimum(&nav.vx")
assert apply_output.index("applyPlanarMinimum(&nav.vx") < apply_output.index("nav.wz = applyMinimum")
assert "if ((vxMinimum == 0.0f) || (vyMinimum == 0.0f))" in nav
assert "if ((*vx == 0.0f) && (*vy == 0.0f)) return;" in nav
step=nav[nav.index("void beaconNavigatorStep"):]
assert step.index("copyPose(command->pose)") < step.index("switch (command->kind)")
assert "command->pose->motionPermitted == 0u" in step
assert "(float) wzSign * kpWz * ey" in nav
assert "atan2f(nav.errRight, nav.errFwd)" not in nav
assert "candidate->sourceId == BEACON_SOURCE_CORE1) hardZeroYaw();" in nav
assert "out->sourceId = (nav.state == (uint8_t) BEACON_NAV_TRACK)" in nav
assert "candidate->sourceId == BEACON_SOURCE_CORE3" in nav
assert "candidate->sourceId == BEACON_SOURCE_CORE4" in nav
assert "static uint8_t yawDynamicsCanContinue" in nav
assert "static uint8_t sameSourceSessionChanged" in nav
assert "previousSource == candidate->sourceId" in nav
assert "sourceUsesTrackYaw(previousSource)" in nav
assert "previousTrackId != candidate->trackId" in nav
assert "previousSession != candidate->session" in nav
hard_zero=nav[nav.index("static void hardZero(void)"):nav.index("static void clearCandidate")]
assert "schmittReset(&navigatorContext.deadzone, 0u);" in hard_zero
assert "core1PlanMotionSemanticsValid(&plan)" in core0_loop
assert "core1PlanExtractMotion(&plan, &vx, &vy, &wz)" in core0_loop
assert "core1PlanSearchStateMustMatch" in loop
assert "BEACON_SOURCE_GEOMETRY_OBSERVER_HEADING" in loop
assert "sourceViews[1].profile.bodyHeadingRad = poseSnapshot.headingRad;" not in loop
assert "sourceViews[2].profile.bodyHeadingRad = poseSnapshot.headingRad;" in loop
core3_profile=loop[loop.index("sourceViews[1].profile.centerX"):loop.index("sourceViews[2].sourceId")]
assert "BEACON_SOURCE_GEOMETRY_OBSERVER_FIXED" in core3_profile
assert "BEACON_SOURCE_GEOMETRY_OBSERVER_HEADING" not in core3_profile
assert "sourceViews[0].observationSeq = runtimeContext.observation.frameSeq;" in loop
assert "link->health.ownerSession != link->localSession" in loop
assert "link->health.ownerSession != link->peerSession" not in loop
adapt=loop[loop.index("static uint16_t adaptObserverTracks"):loop.index("static uint8_t sourceCalibrationValid")]
assert "wire->truncated" not in adapt
assert "runtimeLocalObservationRevision == params.sharedConfigRevision" in loop
assert "runtimeLocalObservationHash == params.sharedConfigHash" in loop
assert "runtimeLocalObservationDetectMode == params.detectMode" in loop
assert "poseSnapshot.stage == CORE0_POSE_STAGE_WAIT_FIRST" in loop
assert "poseSnapshot.positionValid == 0u" not in loop
overlay=loop[loop.index("static void publishObserverViewOverlay"):loop.index("void processInit")]
assert "bodyHeadingToObserverRad" not in loop
assert "observerOverlayPoseMap(" in overlay
assert "bodyErrorToObserverPixel(&profile" in overlay
assert "profile->geometryMode = BEACON_SOURCE_GEOMETRY_OBSERVER_FIXED;" in loop
assert "profile->geometryMode = BEACON_SOURCE_GEOMETRY_OBSERVER_HEADING;" in loop
assert "if (profile.geometryMode == BEACON_SOURCE_GEOMETRY_OBSERVER_HEADING)" in overlay
pose_supervisor=text("core1_cyt4bb7/project/code/planning/core0PoseSupervisor.c")
assert "POSE_WAIT_FIRST_MS" not in pose_supervisor
unqualified=pose_supervisor[pose_supervisor.index("else if (g_pose.episodePositionQualified == 0u)"):]
unqualified=unqualified[:unqualified.index("else\n    {")]
assert "CORE0_POSE_STAGE_WAIT_FIRST" in unqualified
assert "CORE0_POSE_STAGE_FAULT" not in unqualified
assert "runtimePlanTx.planTimeoutMs = params.planningPlanTimeoutMs;" in loop
assert "beaconTargetSelector" not in loop
for field in (
    "trackMaxAssocDist", "trackSizeRatioMax", "planningKpVx",
    "planningKpVy", "planningDeadzoneEnterPx", "planningDeadzoneExitPx"):
    assignment=params[params.index("visionParams.%s =" % field):]
    assignment=assignment[:assignment.index(";")]
    assert "sanitizeFloat" in assignment, field
assert "params.planningCenterX" not in menu and "params.planningCenterY" not in menu
assert re.search(r"#define\s+CORE3_PLANNING_KP_WZ_DEFAULT\s+\(0\.025f\)", planning_config)
assert re.search(r"#define\s+CORE4_PLANNING_KP_WZ_DEFAULT\s+\(0\.025f\)", fusion_config)
assert re.search(r"#define\s+PLANNING_KP_WZ_STEP_SHORT\s+\(0\.001f\)", planning_config)
assert re.search(r"#define\s+PLANNING_KP_WZ_STEP_LONG\s+\(0\.010f\)", planning_config)
assert len(re.findall(
    r'addPageOptionDecimal\(pg, &i, "KpWz", &core[34]PlanningKpWzF, '
    r'PLANNING_KP_WZ_STEP_SHORT, PLANNING_KP_WZ_STEP_LONG, 3u\);',
    menu_model)) == 2
print("core1/core3 pose static checks passed")
