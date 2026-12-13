$ErrorActionPreference = 'Stop'

$repoRoot = (Resolve-Path (Join-Path $PSScriptRoot '..\..')).Path
$defaultExe = Join-Path $env:TEMP 'flight_sequence_coordinator_test.exe'
$customExe = Join-Path $env:TEMP 'flight_sequence_custom_policy_test.exe'
$visionDebugExe = Join-Path $env:TEMP 'core_data_vision_debug_test.exe'
$flightSnapshotExe = Join-Path $env:TEMP 'core0_flight_snapshot_transaction_test.exe'
$statusFreshnessExe = Join-Path $env:TEMP 'cross_core_status_freshness_test.exe'
$bootSessionExe = Join-Path $env:TEMP 'uart_link_boot_session_test.exe'
$core3KvmWrapExe = Join-Path $env:TEMP 'core3_kvm_sequence_wrap_test.exe'
$core4KvmWrapExe = Join-Path $env:TEMP 'core4_kvm_sequence_wrap_test.exe'
$core1KvmRouterExe = Join-Path $env:TEMP 'core1_kvm_router_sequence_test.exe'
$core1PeerRearmExe = Join-Path $env:TEMP 'core1_peer_rearm_test.exe'
$motionFenceExe = Join-Path $env:TEMP 'core1_motion_tx_fence_test.exe'
$takeoffEpochIdentityExe = Join-Path $env:TEMP 'core1_takeoff_epoch_identity_test.exe'
$chassisReplyDecodeExe = Join-Path $env:TEMP 'core1_chassis_reply_decode_test.exe'
$includes = @(
    '-Icore0_cyt4bb7/project/code/flight',
    '-Icore0_cyt4bb7/project/code/comm',
    '-Icore0_cyt4bb7/project/code/config',
    '-Icore0_cyt4bb7/project/code/util',
    '-Icore0_cyt4bb7/project/code',
    '-Icore0_cyt4bb7/libraries/zf_common'
)

Push-Location $repoRoot
try {
    & gcc -std=c11 -Wall -Wextra -Werror @includes `
        tools/tests/flight_sequence_coordinator_test.c `
        core0_cyt4bb7/project/code/flight/flightSequenceCoordinator.c `
        core0_cyt4bb7/project/code/flight/flightSequencePolicy.c `
        -o $defaultExe
    if ($LASTEXITCODE -ne 0) { throw "default Policy build failed: $LASTEXITCODE" }
    & $defaultExe
    if ($LASTEXITCODE -ne 0) { throw "default Policy test failed: $LASTEXITCODE" }

    & gcc -std=c11 -Wall -Wextra -Werror @includes `
        tools/tests/flight_sequence_custom_policy_test.c `
        core0_cyt4bb7/project/code/flight/flightSequenceCoordinator.c `
        -o $customExe
    if ($LASTEXITCODE -ne 0) { throw "custom Policy build failed: $LASTEXITCODE" }
    & $customExe
    if ($LASTEXITCODE -ne 0) { throw "custom Policy test failed: $LASTEXITCODE" }

    & gcc -std=c11 -Wall -Wextra -Werror -Wno-unknown-pragmas `
        -Itools/tests/fakes @includes `
        tools/tests/core_data_vision_debug_test.c `
        core0_cyt4bb7/project/code/comm/coreDataTransfer.c `
        -o $visionDebugExe
    if ($LASTEXITCODE -ne 0) { throw "visionDebug transaction build failed: $LASTEXITCODE" }
    & $visionDebugExe
    if ($LASTEXITCODE -ne 0) { throw "visionDebug transaction test failed: $LASTEXITCODE" }

    & gcc -std=c11 -Wall -Wextra -Werror -Wno-unknown-pragmas `
        -Itools/tests/fakes @includes `
        tools/tests/core0_flight_snapshot_transaction_test.c `
        core0_cyt4bb7/project/code/comm/coreDataTransfer.c `
        -o $flightSnapshotExe
    if ($LASTEXITCODE -ne 0) { throw "flight snapshot transaction build failed: $LASTEXITCODE" }
    & $flightSnapshotExe
    if ($LASTEXITCODE -ne 0) { throw "flight snapshot transaction test failed: $LASTEXITCODE" }

    & gcc -std=c11 -Wall -Wextra -Werror -ffunction-sections -fdata-sections `
        -Itools/tests/fakes @includes `
        tools/tests/cross_core_status_freshness_test.c `
        '-Wl,--gc-sections' -o $statusFreshnessExe
    if ($LASTEXITCODE -ne 0) { throw "STATUS freshness build failed: $LASTEXITCODE" }
    & $statusFreshnessExe
    if ($LASTEXITCODE -ne 0) { throw "STATUS freshness test failed: $LASTEXITCODE" }

    & gcc -std=c11 -Wall -Wextra -Werror `
        -Icore0_cyt4bb7/project/code/comm `
        tools/tests/uart_link_boot_session_test.c `
        core0_cyt4bb7/project/code/comm/uartLinkProto.c `
        -o $bootSessionExe
    if ($LASTEXITCODE -ne 0) { throw "UART boot session codec build failed: $LASTEXITCODE" }
    & $bootSessionExe
    if ($LASTEXITCODE -ne 0) { throw "UART boot session codec test failed: $LASTEXITCODE" }

    & gcc -std=c11 -Wall -Wextra -Werror -ffunction-sections -fdata-sections `
        -Itools/tests/fakes `
        -Icore1_cyt4bb7/project/code/comm `
        -Icore1_cyt4bb7/project/code `
        tools/tests/core1_peer_rearm_test.c `
        '-Wl,--gc-sections' -o $core1PeerRearmExe
    if ($LASTEXITCODE -ne 0) { throw "Core1 peer rearm build failed: $LASTEXITCODE" }
    & $core1PeerRearmExe
    if ($LASTEXITCODE -ne 0) { throw "Core1 peer rearm test failed: $LASTEXITCODE" }

    & gcc -std=c11 -Wall -Wextra -Werror `
        -Icore1_cyt4bb7/project/code/app `
        tools/tests/core1_motion_tx_fence_test.c `
        core1_cyt4bb7/project/code/app/core1MotionTxFence.c `
        -o $motionFenceExe
    if ($LASTEXITCODE -ne 0) { throw "Core1 motion TX fence build failed: $LASTEXITCODE" }
    & $motionFenceExe
    if ($LASTEXITCODE -ne 0) { throw "Core1 motion TX fence test failed: $LASTEXITCODE" }

    & gcc -std=c11 -Wall -Wextra -Werror `
        -Icore1_cyt4bb7/project/code/app `
        tools/tests/core1_takeoff_epoch_identity_test.c `
        core1_cyt4bb7/project/code/app/core1TakeoffEpochIdentity.c `
        -o $takeoffEpochIdentityExe
    if ($LASTEXITCODE -ne 0) { throw "Core1 takeoff epoch identity build failed: $LASTEXITCODE" }
    & $takeoffEpochIdentityExe
    if ($LASTEXITCODE -ne 0) { throw "Core1 takeoff epoch identity test failed: $LASTEXITCODE" }

    & gcc -std=c11 -Wall -Wextra -Werror -ffunction-sections -fdata-sections `
        -Icore1_cyt4bb7/project/code/comm `
        tools/tests/core1_chassis_reply_decode_test.c `
        core1_cyt4bb7/project/code/comm/chassisLink.c `
        '-Wl,--gc-sections' -o $chassisReplyDecodeExe
    if ($LASTEXITCODE -ne 0) { throw "Core1 chassis reply decode build failed: $LASTEXITCODE" }
    & $chassisReplyDecodeExe
    if ($LASTEXITCODE -ne 0) { throw "Core1 chassis reply decode test failed: $LASTEXITCODE" }

    & gcc -std=c11 -Wall -Wextra -Werror `
        -Icore3_cyt4bb7/project/code/comm `
        -Icore3_cyt4bb7/project/code/app `
        tools/tests/kvm_sequence_wrap_test.c `
        core3_cyt4bb7/project/code/app/observerKvmBindingGuard.c `
        -o $core3KvmWrapExe
    if ($LASTEXITCODE -ne 0) { throw "Core3 KVM sequence wrap build failed: $LASTEXITCODE" }
    & $core3KvmWrapExe
    if ($LASTEXITCODE -ne 0) { throw "Core3 KVM sequence wrap test failed: $LASTEXITCODE" }

    & gcc -std=c11 -Wall -Wextra -Werror -DTEST_CORE4_KVM `
        -Icore4_cyt4bb7/project/code/comm `
        -Icore4_cyt4bb7/project/code/app `
        tools/tests/kvm_sequence_wrap_test.c `
        core4_cyt4bb7/project/code/app/observerKvmBindingGuard.c `
        -o $core4KvmWrapExe
    if ($LASTEXITCODE -ne 0) { throw "Core4 KVM sequence wrap build failed: $LASTEXITCODE" }
    & $core4KvmWrapExe
    if ($LASTEXITCODE -ne 0) { throw "Core4 KVM sequence wrap test failed: $LASTEXITCODE" }

    & gcc -std=c11 -Wall -Wextra -Werror `
        -Icore1_cyt4bb7/project/code/app `
        -Icore1_cyt4bb7/project/code/comm `
        tools/tests/core1_kvm_router_sequence_test.c `
        -o $core1KvmRouterExe
    if ($LASTEXITCODE -ne 0) { throw "Core1 KVM router sequence build failed: $LASTEXITCODE" }
    & $core1KvmRouterExe
    if ($LASTEXITCODE -ne 0) { throw "Core1 KVM router sequence test failed: $LASTEXITCODE" }

    & python tools/tests/run_core0_fault_page_static_check.py
    if ($LASTEXITCODE -ne 0) { throw "Core0 fault page static check failed: $LASTEXITCODE" }
}
finally {
    Pop-Location
    Remove-Item -LiteralPath $defaultExe, $customExe, $visionDebugExe, $flightSnapshotExe, $statusFreshnessExe, $bootSessionExe, `
        $core3KvmWrapExe, $core4KvmWrapExe, $core1KvmRouterExe, $core1PeerRearmExe, $motionFenceExe, `
        $takeoffEpochIdentityExe, $chassisReplyDecodeExe `
        -Force -ErrorAction SilentlyContinue
}
