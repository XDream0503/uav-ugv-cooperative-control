$ErrorActionPreference = 'Stop'

$repoRoot = (Resolve-Path (Join-Path $PSScriptRoot '..\..')).Path
$core1Exe = Join-Path $env:TEMP 'core1_menu_kvm_home_test.exe'
$core1ParamUiExe = Join-Path $env:TEMP 'core1_menu_param_sync_ui_test.exe'
$core3Exe = Join-Path $env:TEMP 'core3_menu_kvm_home_test.exe'
$core4Exe = Join-Path $env:TEMP 'core4_menu_kvm_home_test.exe'
$core0LockExe = Join-Path $env:TEMP 'core0_menu_param_sync_lock_test.exe'
$core0KeyDiscardExe = Join-Path $env:TEMP 'core0_menu_key_discard_test.exe'

Push-Location $repoRoot
try {
    & gcc -std=c11 -Wall -Wextra -Werror -ffunction-sections -fdata-sections `
        -Itools/tests/fakes `
        -Icore1_cyt4bb7/project/code/app `
        -Icore1_cyt4bb7/project/code/config `
        -Icore1_cyt4bb7/project/code `
        -Icore1_cyt4bb7/libraries/zf_device `
        -Icore1_cyt4bb7/libraries/zf_common `
        tools/tests/core1_menu_kvm_home_test.c `
        core1_cyt4bb7/project/code/app/menu.c `
        '-Wl,--gc-sections' -o $core1Exe
    if ($LASTEXITCODE -ne 0) { throw "Core1 KVM menu test build failed: $LASTEXITCODE" }
    & $core1Exe
    if ($LASTEXITCODE -ne 0) { throw "Core1 KVM menu test failed: $LASTEXITCODE" }

    & gcc -std=c11 -Wall -Wextra -Werror -ffunction-sections -fdata-sections `
        -Itools/tests/fakes `
        -Icore1_cyt4bb7/project/code/app `
        -Icore1_cyt4bb7/project/code/config `
        -Icore1_cyt4bb7/project/code/comm `
        -Icore1_cyt4bb7/project/code/vision `
        -Icore1_cyt4bb7/project/code `
        -Icore1_cyt4bb7/libraries/zf_device `
        -Icore1_cyt4bb7/libraries/zf_common `
        tools/tests/core1_menu_param_sync_ui_test.c `
        '-Wl,--gc-sections' -o $core1ParamUiExe
    if ($LASTEXITCODE -ne 0) { throw "Core1 parameter UI test build failed: $LASTEXITCODE" }
    & $core1ParamUiExe
    if ($LASTEXITCODE -ne 0) { throw "Core1 parameter UI test failed: $LASTEXITCODE" }

    & gcc -std=c11 -Wall -Wextra -Werror -ffunction-sections -fdata-sections `
        -Itools/tests/fakes `
        -Icore0_cyt4bb7/project/code/app `
        -Icore0_cyt4bb7/project/code/comm `
        -Icore0_cyt4bb7/project/code/config `
        -Icore0_cyt4bb7/project/code/flight `
        -Icore0_cyt4bb7/project/code/util `
        -Icore0_cyt4bb7/project/code/vision `
        -Icore0_cyt4bb7/project/code `
        -Icore0_cyt4bb7/libraries/zf_device `
        -Icore0_cyt4bb7/libraries/zf_common `
        tools/tests/core0_menu_param_sync_lock_test.c `
        '-Wl,--gc-sections' -o $core0LockExe
    if ($LASTEXITCODE -ne 0) { throw "Core0 parameter lock menu test build failed: $LASTEXITCODE" }
    & $core0LockExe
    if ($LASTEXITCODE -ne 0) { throw "Core0 parameter lock menu test failed: $LASTEXITCODE" }

    & gcc -std=c11 -Wall -Wextra -Werror `
        -Icore0_cyt4bb7/project/code/app `
        tools/tests/core0_menu_key_discard_test.c `
        -o $core0KeyDiscardExe
    if ($LASTEXITCODE -ne 0) { throw "Core0 menu key discard test build failed: $LASTEXITCODE" }
    & $core0KeyDiscardExe
    if ($LASTEXITCODE -ne 0) { throw "Core0 menu key discard test failed: $LASTEXITCODE" }

    foreach ($target in @('core3', 'core4')) {
        $upper = $target.ToUpperInvariant()
        $exe = if ($target -eq 'core3') { $core3Exe } else { $core4Exe }
        & gcc -std=c11 -Wall -Wextra -Werror `
            "-DTEST_${upper}_MENU" `
            "-I${target}_cyt4bb7/project/code/app" `
            "-I${target}_cyt4bb7/project/code/config" `
            "-I${target}_cyt4bb7/project/code/comm" `
            tools/tests/observer_menu_kvm_home_test.c `
            "${target}_cyt4bb7/project/code/app/${target}Menu.c" `
            -o $exe
        if ($LASTEXITCODE -ne 0) { throw "$target KVM menu test build failed: $LASTEXITCODE" }
        & $exe
        if ($LASTEXITCODE -ne 0) { throw "$target KVM menu test failed: $LASTEXITCODE" }
    }

    foreach ($target in @('core3', 'core4')) {
        & gcc -std=c11 -Wall -Wextra -Werror -fsyntax-only `
            "-I${target}_cyt4bb7/project/code/app" `
            "-I${target}_cyt4bb7/project/code/config" `
            "-I${target}_cyt4bb7/project/code/comm" `
            "-I${target}_cyt4bb7/project/code/util" `
            "${target}_cyt4bb7/project/code/comm/paramSyncOwnerService.c"
        if ($LASTEXITCODE -ne 0) { throw "$target parameter owner syntax check failed: $LASTEXITCODE" }
    }
    & python tools/tests/run_kvm_menu_home_static_check.py
    if ($LASTEXITCODE -ne 0) { throw "KVM menu HOME static check failed: $LASTEXITCODE" }
    & python tools/tests/run_param_request_identity_static_check.py
    if ($LASTEXITCODE -ne 0) { throw "Parameter requester identity static check failed: $LASTEXITCODE" }
}
finally {
    Pop-Location
    Remove-Item -LiteralPath $core1Exe, $core1ParamUiExe, $core3Exe, $core4Exe, `
        $core0LockExe, $core0KeyDiscardExe `
        -Force -ErrorAction SilentlyContinue
}
