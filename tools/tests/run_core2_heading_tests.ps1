$ErrorActionPreference = 'Stop'

$repoRoot = (Resolve-Path (Join-Path $PSScriptRoot '..\..')).Path
$attitudeExe = Join-Path $env:TEMP 'chassis_attitude_test.exe'
$sanitizeExe = Join-Path $env:TEMP 'chassis_params_v9_sanitize_test.exe'
$resetExe = Join-Path $env:TEMP 'chassis_params_v9_reset_test.exe'
$controlExe = Join-Path $env:TEMP 'chassis_heading_control_test.exe'
$imuSnapshotExe = Join-Path $env:TEMP 'imu_snapshot_tryread_test.exe'

Push-Location $repoRoot
try {
    & gcc -std=c11 -Wall -Wextra -Werror `
        -Icore2_cyt4bb7/project/code/sensor `
        tools/tests/chassis_attitude_test.c `
        core2_cyt4bb7/project/code/sensor/chassisAttitude.c `
        -lm -o $attitudeExe
    if ($LASTEXITCODE -ne 0) { throw "Chassis attitude test build failed: $LASTEXITCODE" }
    & $attitudeExe
    if ($LASTEXITCODE -ne 0) { throw "Chassis attitude test failed: $LASTEXITCODE" }

    & gcc -std=c11 -Wall -Wextra -Werror -ffunction-sections -fdata-sections `
        -Itools/tests/fakes `
        -Icore2_cyt4bb7/project/code/config `
        -Icore2_cyt4bb7/project/code/app `
        tools/tests/chassis_params_v9_sanitize_test.c `
        core2_cyt4bb7/project/code/config/chassisParams.c `
        '-Wl,--gc-sections' -lm -o $sanitizeExe
    if ($LASTEXITCODE -ne 0) { throw "Chassis params sanitize test build failed: $LASTEXITCODE" }
    & $sanitizeExe
    if ($LASTEXITCODE -ne 0) { throw "Chassis params sanitize test failed: $LASTEXITCODE" }

    & gcc -std=c11 -Wall -Wextra -Werror `
        -Itools/tests/fakes `
        -Icore2_cyt4bb7/project/code/config `
        -Icore2_cyt4bb7/project/code/util `
        tools/tests/chassis_params_v9_reset_test.c `
        core2_cyt4bb7/project/code/config/chassisParamsPersistence.c `
        core2_cyt4bb7/project/code/config/chassisParamSlotStore.c `
        core2_cyt4bb7/project/code/util/crc32Ieee.c `
        -o $resetExe
    if ($LASTEXITCODE -ne 0) { throw "Chassis params v9 reset test build failed: $LASTEXITCODE" }
    & $resetExe
    if ($LASTEXITCODE -ne 0) { throw "Chassis params v9 reset test failed: $LASTEXITCODE" }

    & gcc -std=c11 -Wall -Wextra -Werror `
        -Itools/tests/fakes `
        -Icore2_cyt4bb7/project/code/control `
        -Icore2_cyt4bb7/project/code/sensor `
        -Icore2_cyt4bb7/project/code/config `
        -Icore2_cyt4bb7/project/code/util `
        tools/tests/chassis_heading_control_test.c `
        core2_cyt4bb7/project/code/control/chassisApplication.c `
        core2_cyt4bb7/project/code/control/chassisMecanum.c `
        core2_cyt4bb7/project/code/control/PID.c `
        core2_cyt4bb7/project/code/util/lowPassFilter.c `
        -lm -o $controlExe
    if ($LASTEXITCODE -ne 0) { throw "Chassis heading control test build failed: $LASTEXITCODE" }
    & $controlExe
    if ($LASTEXITCODE -ne 0) { throw "Chassis heading control test failed: $LASTEXITCODE" }

    & gcc -std=c11 -Wall -Wextra -Werror -ffunction-sections -fdata-sections `
        -DCORE2_IMU_HOST_TEST `
        -Itools/tests/fakes `
        -Icore2_cyt4bb7/project/code/sensor `
        -Icore2_cyt4bb7/project/code/config `
        tools/tests/imu_snapshot_tryread_test.c `
        core2_cyt4bb7/project/code/sensor/IMU.c `
        '-Wl,--gc-sections' -o $imuSnapshotExe
    if ($LASTEXITCODE -ne 0) { throw "IMU snapshot try-read test build failed: $LASTEXITCODE" }
    & $imuSnapshotExe
    if ($LASTEXITCODE -ne 0) { throw "IMU snapshot try-read test failed: $LASTEXITCODE" }

    & python tools/tests/run_core2_heading_static_check.py
    if ($LASTEXITCODE -ne 0) { throw "Core2 heading static check failed: $LASTEXITCODE" }

    Write-Host 'Core2 heading host tests PASS'
}
finally {
    Pop-Location
    Remove-Item $attitudeExe, $sanitizeExe, $resetExe, $controlExe, $imuSnapshotExe -Force -ErrorAction SilentlyContinue
}
