$ErrorActionPreference = "Stop"

$tempRoot = Join-Path $env:TEMP "core-param-sync-tests"
New-Item -ItemType Directory -Force -Path $tempRoot | Out-Null

$globalHeaders = @(
    "core0_cyt4bb7/project/code/comm/paramSyncGlobal.h",
    "core1_cyt4bb7/project/code/comm/paramSyncGlobal.h",
    "core2_cyt4bb7/project/code/comm/paramSyncGlobal.h",
    "core3_cyt4bb7/project/code/comm/paramSyncGlobal.h",
    "core4_cyt4bb7/project/code/comm/paramSyncGlobal.h"
)
$mailboxHeaders = @(
    "core0_cyt4bb7/project/code/comm/paramSyncMailbox.h",
    "core1_cyt4bb7/project/code/comm/paramSyncMailbox.h",
    "core2_cyt4bb7/project/code/comm/paramSyncMailbox.h",
    "core3_cyt4bb7/project/code/comm/paramSyncMailbox.h",
    "core4_cyt4bb7/project/code/comm/paramSyncMailbox.h"
)
foreach ($group in @($globalHeaders, $mailboxHeaders)) {
    $hashes = $group | ForEach-Object { (Get-FileHash $_ -Algorithm SHA256).Hash }
    if (($hashes | Select-Object -Unique).Count -ne 1) {
        throw "parameter protocol header mirrors are not byte-identical"
    }
}

function Invoke-C11Test([string]$Name, [string[]]$Arguments) {
    $exe = Join-Path $tempRoot "$Name.exe"
    & gcc -std=c11 -Wall -Wextra -Werror -Wno-unknown-pragmas @Arguments -o $exe
    if ($LASTEXITCODE -ne 0) { throw "$Name build failed" }
    & $exe
    if ($LASTEXITCODE -ne 0) { throw "$Name failed" }
}

Invoke-C11Test "param_sync_global_protocol" @(
    "tools/tests/param_sync_global_protocol_test.c")
Invoke-C11Test "core1_param_global_uart" @(
    "-Icore1_cyt4bb7/project/code/comm",
    "tools/tests/core1_param_global_uart_test.c",
    "core1_cyt4bb7/project/code/comm/uartLinkProto.c")
Invoke-C11Test "core1_param_global_shared_bridge" @(
    "-Itools/tests/fakes", "-Icore1_cyt4bb7/project/code/comm",
    "tools/tests/core1_param_global_shared_bridge_test.c",
    "core1_cyt4bb7/project/code/comm/coreDataTransfer.c")
Invoke-C11Test "param_sync_gateway_transaction" @(
    "-Itools/tests/fakes", "-Icore1_cyt4bb7/project/code/comm",
    "-Icore1_cyt4bb7/project/code",
    "tools/tests/param_sync_gateway_transaction_test.c")
Invoke-C11Test "param_sync_observer_router" @(
    "-Icore1_cyt4bb7/project/code/comm",
    "tools/tests/param_sync_observer_router_test.c")
Invoke-C11Test "param_sync_core2_owner_runtime" @(
    "-ffunction-sections", "-fdata-sections", "-Itools/tests/fakes",
    "-Icore2_cyt4bb7/project/code/app",
    "-Icore2_cyt4bb7/project/code/config",
    "-Icore2_cyt4bb7/project/code/comm",
    "-Icore2_cyt4bb7/project/code/util", "-Icore2_cyt4bb7/project/code",
    "tools/tests/param_sync_core2_owner_runtime_test.c",
    "-Wl,--gc-sections")
Invoke-C11Test "param_sync_core2_bridge_boot" @(
    "-ffunction-sections", "-fdata-sections", "-Itools/tests/fakes",
    "-Icore2_cyt4bb7/project/code/app",
    "-Icore2_cyt4bb7/project/code/config",
    "-Icore2_cyt4bb7/project/code/comm",
    "-Icore2_cyt4bb7/project/code/util", "-Icore2_cyt4bb7/project/code",
    "tools/tests/param_sync_core2_bridge_boot_test.c",
    "-Wl,--gc-sections")

& python tools/tests/run_param_runtime_read_static_check.py
if ($LASTEXITCODE -ne 0) { throw "runtime read-only surface check failed" }
& python tools/tests/run_core1_param_gateway_uart_static_check.py
if ($LASTEXITCODE -ne 0) { throw "Core1 gateway UART check failed" }
& python tools/tests/run_core2_param_buzzer_gate_static_check.py
if ($LASTEXITCODE -ne 0) { throw "Core2 buzzer gate check failed" }
& python tools/tests/run_justfloat_removed_static_check.py
if ($LASTEXITCODE -ne 0) { throw "JustFloat removal check failed" }

Remove-Item -LiteralPath $tempRoot -Recurse -Force -ErrorAction SilentlyContinue
