$ErrorActionPreference = 'Stop'

$repoRoot = (Resolve-Path (Join-Path $PSScriptRoot '..\..')).Path
$poseExe = Join-Path $env:TEMP 'core1_pose_observation_test.exe'
$continuityExe = Join-Path $env:TEMP 'beacon_target_continuity_test.exe'
$resetExe = Join-Path $env:TEMP 'vision_params_v46_reset_test.exe'
$overlayExe = Join-Path $env:TEMP 'core3_view_overlay_protocol_test.exe'
$overlayMappingExe = Join-Path $env:TEMP 'observer_overlay_pose_mapping_test.exe'
$supervisorExe = Join-Path $env:TEMP 'core0_pose_supervisor_test.exe'
$finiteParamsExe = Join-Path $env:TEMP 'vision_params_finite_sanitize_test.exe'
$identityExe = Join-Path $env:TEMP 'core1_continuity_identity_test.exe'
$navigationDecisionExe = Join-Path $env:TEMP 'core1_navigation_decision_test.exe'
$trackerExes = @()
$includes = @(
    '-Itools/tests/fakes',
    '-Icore1_cyt4bb7/project/code/planning',
    '-Icore1_cyt4bb7/project/code/vision',
    '-Icore1_cyt4bb7/project/code/comm',
    '-Icore1_cyt4bb7/project/code/app',
    '-Icore1_cyt4bb7/project/code/config',
    '-Icore1_cyt4bb7/project/code/util',
    '-Icore1_cyt4bb7/project/code',
    '-Icore1_cyt4bb7/libraries/zf_common'
)

Push-Location $repoRoot
try {
    foreach ($target in @('core1', 'core3', 'core4')) {
        $targetDir = "${target}_cyt4bb7"
        $trackerExe = Join-Path $env:TEMP "${target}_beacon_track_border_test.exe"
        $trackerExes += $trackerExe
        & gcc -std=c11 -Wall -Wextra -Werror `
            "-I${targetDir}/project/code/vision" `
            "-I${targetDir}/project/code/config" `
            "-I${targetDir}/project/code" `
            "-I${targetDir}/libraries/zf_common" `
            tools/tests/beacon_track_border_test.c `
            "${targetDir}/project/code/vision/beaconTrack.c" `
            -lm -o $trackerExe
        if ($LASTEXITCODE -ne 0) { throw "$target tracker border test build failed: $LASTEXITCODE" }
        & $trackerExe
        if ($LASTEXITCODE -ne 0) { throw "$target tracker border test failed: $LASTEXITCODE" }
    }

    & gcc -std=c11 -Wall -Wextra -Werror -Wno-unknown-pragmas @includes `
        tools/tests/core1_pose_observation_test.c `
        core1_cyt4bb7/project/code/app/core1NavigationDecision.c `
        core1_cyt4bb7/project/code/planning/beaconNavigator.c `
        core1_cyt4bb7/project/code/planning/beaconTargetContinuity.c `
        core1_cyt4bb7/project/code/util/trackingDifferentiator.c `
        core1_cyt4bb7/project/code/util/schmitt.c `
        -lm -o $poseExe
    if ($LASTEXITCODE -ne 0) { throw "Core1 pose test build failed: $LASTEXITCODE" }
    & $poseExe
    if ($LASTEXITCODE -ne 0) { throw "Core1 pose test failed: $LASTEXITCODE" }

    & gcc -std=c11 -Wall -Wextra -Werror @includes `
        tools/tests/beacon_target_continuity_test.c `
        core1_cyt4bb7/project/code/planning/beaconTargetContinuity.c `
        -lm -o $continuityExe
    if ($LASTEXITCODE -ne 0) { throw "Beacon continuity test build failed: $LASTEXITCODE" }
    & $continuityExe
    if ($LASTEXITCODE -ne 0) { throw "Beacon continuity test failed: $LASTEXITCODE" }

    & gcc -std=c11 -Wall -Wextra -Werror @includes `
        tools/tests/core1_continuity_identity_test.c `
        core1_cyt4bb7/project/code/app/core1ContinuityIdentity.c `
        core1_cyt4bb7/project/code/planning/beaconTargetContinuity.c `
        -lm -o $identityExe
    if ($LASTEXITCODE -ne 0) { throw "Continuity identity test build failed: $LASTEXITCODE" }
    & $identityExe
    if ($LASTEXITCODE -ne 0) { throw "Continuity identity test failed: $LASTEXITCODE" }

    & gcc -std=c11 -Wall -Wextra -Werror @includes `
        tools/tests/core1_navigation_decision_test.c `
        core1_cyt4bb7/project/code/app/core1NavigationDecision.c `
        -o $navigationDecisionExe
    if ($LASTEXITCODE -ne 0) { throw "Navigation decision test build failed: $LASTEXITCODE" }
    & $navigationDecisionExe
    if ($LASTEXITCODE -ne 0) { throw "Navigation decision test failed: $LASTEXITCODE" }

    & gcc -std=c11 -Wall -Wextra -Werror @includes `
        tools/tests/core0_pose_supervisor_test.c `
        core1_cyt4bb7/project/code/planning/core0PoseSupervisor.c `
        -o $supervisorExe
    if ($LASTEXITCODE -ne 0) { throw "Core0 pose supervisor test build failed: $LASTEXITCODE" }
    & $supervisorExe
    if ($LASTEXITCODE -ne 0) { throw "Core0 pose supervisor test failed: $LASTEXITCODE" }

    & gcc -std=c11 -Wall -Wextra -Werror -ffunction-sections -fdata-sections @includes `
        tools/tests/vision_params_finite_sanitize_test.c `
        core1_cyt4bb7/project/code/vision/visionParams.c `
        '-Wl,--gc-sections' -lm -o $finiteParamsExe
    if ($LASTEXITCODE -ne 0) { throw "Vision finite sanitize test build failed: $LASTEXITCODE" }
    & $finiteParamsExe
    if ($LASTEXITCODE -ne 0) { throw "Vision finite sanitize test failed: $LASTEXITCODE" }

    & gcc -std=c11 -Wall -Wextra -Werror @includes `
        tools/tests/vision_params_v46_reset_test.c `
        core1_cyt4bb7/project/code/vision/visionParamsPersistence.c `
        core1_cyt4bb7/project/code/vision/visionParamSlotStore.c `
        core1_cyt4bb7/project/code/util/crc32Ieee.c `
        -o $resetExe
    if ($LASTEXITCODE -ne 0) { throw "Vision v46 reset test build failed: $LASTEXITCODE" }
    & $resetExe
    if ($LASTEXITCODE -ne 0) { throw "Vision v46 reset test failed: $LASTEXITCODE" }

    & gcc -std=c11 -Wall -Wextra -Werror `
        -Icore1_cyt4bb7/project/code/comm `
        -Icore1_cyt4bb7/project/code/util `
        tools/tests/core3_view_overlay_protocol_test.c `
        core1_cyt4bb7/project/code/comm/observerLinkProtocol.c `
        core1_cyt4bb7/project/code/util/crc32Ieee.c `
        -o $overlayExe
    if ($LASTEXITCODE -ne 0) { throw "Core3 overlay protocol test build failed: $LASTEXITCODE" }
    & $overlayExe
    if ($LASTEXITCODE -ne 0) { throw "Core3 overlay protocol test failed: $LASTEXITCODE" }

    & gcc -std=c11 -Wall -Wextra -Werror `
        -Icore1_cyt4bb7/project/code/app `
        tools/tests/observer_overlay_pose_mapping_test.c `
        -lm -o $overlayMappingExe
    if ($LASTEXITCODE -ne 0) { throw "Observer overlay mapping test build failed: $LASTEXITCODE" }
    & $overlayMappingExe
    if ($LASTEXITCODE -ne 0) { throw "Observer overlay mapping test failed: $LASTEXITCODE" }

    & python tools/tests/run_core1_core3_pose_static_check.py
    if ($LASTEXITCODE -ne 0) { throw "Core1/Core3 pose static check failed: $LASTEXITCODE" }
}
finally {
    Pop-Location
    Remove-Item -LiteralPath $poseExe, $continuityExe, $resetExe, $overlayExe, $overlayMappingExe, `
        $supervisorExe, $finiteParamsExe, $identityExe, $navigationDecisionExe `
        -Force -ErrorAction SilentlyContinue
    Remove-Item -LiteralPath $trackerExes -Force -ErrorAction SilentlyContinue
}
