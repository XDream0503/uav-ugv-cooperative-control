$ErrorActionPreference = 'Stop'

$repoRoot = (Resolve-Path (Join-Path $PSScriptRoot '..\..')).Path
$protocolHeaderCore1 = Join-Path $repoRoot 'core1_cyt4bb7\project\code\comm\observerLinkProtocol.h'
$protocolSourceCore1 = Join-Path $repoRoot 'core1_cyt4bb7\project\code\comm\observerLinkProtocol.c'
$protocolHeaderCore3 = Join-Path $repoRoot 'core3_cyt4bb7\project\code\comm\observerLinkProtocol.h'
$protocolSourceCore3 = Join-Path $repoRoot 'core3_cyt4bb7\project\code\comm\observerLinkProtocol.c'
$protocolHeaderCore4 = Join-Path $repoRoot 'core4_cyt4bb7\project\code\comm\observerLinkProtocol.h'
$protocolSourceCore4 = Join-Path $repoRoot 'core4_cyt4bb7\project\code\comm\observerLinkProtocol.c'
$testExe = Join-Path $env:TEMP 'observer_link_protocol_test.exe'
$configIdentityExe = Join-Path $env:TEMP 'observer_config_identity_test.exe'
$receiverCore1Exe = Join-Path $env:TEMP 'observer_receiver_core1_test.exe'
$receiverCore3Exe = Join-Path $env:TEMP 'observer_receiver_core3_test.exe'
$receiverCore4Exe = Join-Path $env:TEMP 'observer_receiver_core4_test.exe'
$sharedCore3Exe = Join-Path $env:TEMP 'observer_shared_core3_test.exe'
$sharedCore4Exe = Join-Path $env:TEMP 'observer_shared_core4_test.exe'
$paramSharedCore3Exe = Join-Path $env:TEMP 'observer_param_shared_core3_test.exe'
$paramSharedCore4Exe = Join-Path $env:TEMP 'observer_param_shared_core4_test.exe'

$requiredFiles = @(
    $protocolHeaderCore1,
    $protocolSourceCore1,
    $protocolHeaderCore3,
    $protocolSourceCore3,
    $protocolHeaderCore4,
    $protocolSourceCore4
)

foreach ($path in $requiredFiles) {
    if (-not (Test-Path -LiteralPath $path)) {
        throw "Observer Link V3 production API is not landed yet: $path"
    }
}

$core1HeaderHash = (Get-FileHash -LiteralPath $protocolHeaderCore1 -Algorithm SHA256).Hash
$core3HeaderHash = (Get-FileHash -LiteralPath $protocolHeaderCore3 -Algorithm SHA256).Hash
$core1SourceHash = (Get-FileHash -LiteralPath $protocolSourceCore1 -Algorithm SHA256).Hash
$core3SourceHash = (Get-FileHash -LiteralPath $protocolSourceCore3 -Algorithm SHA256).Hash
$core4HeaderHash = (Get-FileHash -LiteralPath $protocolHeaderCore4 -Algorithm SHA256).Hash
$core4SourceHash = (Get-FileHash -LiteralPath $protocolSourceCore4 -Algorithm SHA256).Hash
if (($core1HeaderHash -ne $core3HeaderHash) -or ($core1HeaderHash -ne $core4HeaderHash) -or
    ($core1SourceHash -ne $core3SourceHash) -or ($core1SourceHash -ne $core4SourceHash)) {
    throw 'Core1/Core3/Core4 observerLinkProtocol codec copies differ'
}

Push-Location $repoRoot
try {
    & gcc -std=c11 -Wall -Wextra -Werror `
        -Icore1_cyt4bb7/project/code/comm `
        -Icore1_cyt4bb7/project/code/util `
        tools/tests/observer_link_protocol_test.c `
        core1_cyt4bb7/project/code/comm/observerLinkProtocol.c `
        core1_cyt4bb7/project/code/util/crc32Ieee.c `
        -o $testExe
    if ($LASTEXITCODE -ne 0) {
        throw "Observer Link V3 codec test build failed: $LASTEXITCODE"
    }
    & $testExe
    if ($LASTEXITCODE -ne 0) {
        throw "Observer Link V3 codec test failed: $LASTEXITCODE"
    }
    & gcc -std=c11 -Wall -Wextra -Werror -Wno-unknown-pragmas `
        -DTEST_CORE1_ENDPOINT -Itools/tests/fakes `
        -Icore1_cyt4bb7/project/code/comm `
        -Icore1_cyt4bb7/project/code/util `
        -Icore1_cyt4bb7/project/code `
        tools/tests/observer_receiver_state_test.c `
        core1_cyt4bb7/project/code/comm/observerLinkProtocol.c `
        core1_cyt4bb7/project/code/util/crc32Ieee.c `
        -o $receiverCore1Exe
    if ($LASTEXITCODE -ne 0) { throw "Core1 observer receiver test build failed: $LASTEXITCODE" }
    & $receiverCore1Exe
    if ($LASTEXITCODE -ne 0) { throw "Core1 observer receiver test failed: $LASTEXITCODE" }

    & gcc -std=c11 -Wall -Wextra -Werror -Wno-unknown-pragmas `
        -Itools/tests/fakes `
        -Icore3_cyt4bb7/project/code/comm `
        -Icore3_cyt4bb7/project/code/util `
        -Icore3_cyt4bb7/project/code `
        tools/tests/observer_receiver_state_test.c `
        core3_cyt4bb7/project/code/comm/core3CoreDataTransfer.c `
        core3_cyt4bb7/project/code/comm/paramSyncMailbox.c `
        core3_cyt4bb7/project/code/comm/observerLinkProtocol.c `
        core3_cyt4bb7/project/code/util/crc32Ieee.c `
        -o $receiverCore3Exe
    if ($LASTEXITCODE -ne 0) { throw "Core3 observer receiver test build failed: $LASTEXITCODE" }
    & $receiverCore3Exe
    if ($LASTEXITCODE -ne 0) { throw "Core3 observer receiver test failed: $LASTEXITCODE" }

    & gcc -std=c11 -Wall -Wextra -Werror -Wno-unknown-pragmas `
        -DTEST_CORE4_RECEIVER -Itools/tests/fakes `
        -Icore4_cyt4bb7/project/code/comm `
        -Icore4_cyt4bb7/project/code/util `
        -Icore4_cyt4bb7/project/code `
        tools/tests/observer_receiver_state_test.c `
        core4_cyt4bb7/project/code/comm/core4CoreDataTransfer.c `
        core4_cyt4bb7/project/code/comm/paramSyncMailbox.c `
        core4_cyt4bb7/project/code/comm/observerLinkProtocol.c `
        core4_cyt4bb7/project/code/util/crc32Ieee.c `
        -o $receiverCore4Exe
    if ($LASTEXITCODE -ne 0) { throw "Core4 observer receiver test build failed: $LASTEXITCODE" }
    & $receiverCore4Exe
    if ($LASTEXITCODE -ne 0) { throw "Core4 observer receiver test failed: $LASTEXITCODE" }

    & gcc -std=c11 -Wall -Wextra -Werror -Wno-unknown-pragmas `
        -Itools/tests/fakes `
        -Icore3_cyt4bb7/project/code/comm `
        -Icore3_cyt4bb7/project/code/util `
        -Icore3_cyt4bb7/project/code `
        tools/tests/observer_shared_queue_rebind_test.c `
        core3_cyt4bb7/project/code/comm/core3CoreDataTransfer.c `
        -o $sharedCore3Exe
    if ($LASTEXITCODE -ne 0) { throw "Core3 observer shared queue test build failed: $LASTEXITCODE" }
    & $sharedCore3Exe
    if ($LASTEXITCODE -ne 0) { throw "Core3 observer shared queue test failed: $LASTEXITCODE" }

    & gcc -std=c11 -Wall -Wextra -Werror -Wno-unknown-pragmas `
        -DTEST_CORE4_SHARED -Itools/tests/fakes `
        -Icore4_cyt4bb7/project/code/comm `
        -Icore4_cyt4bb7/project/code/util `
        -Icore4_cyt4bb7/project/code `
        tools/tests/observer_shared_queue_rebind_test.c `
        core4_cyt4bb7/project/code/comm/core4CoreDataTransfer.c `
        -o $sharedCore4Exe
    if ($LASTEXITCODE -ne 0) { throw "Core4 observer shared queue test build failed: $LASTEXITCODE" }
    & $sharedCore4Exe
    if ($LASTEXITCODE -ne 0) { throw "Core4 observer shared queue test failed: $LASTEXITCODE" }

    & gcc -std=c11 -Wall -Wextra -Werror -Wno-unknown-pragmas `
        -ffunction-sections -fdata-sections `
        -Icore3_cyt4bb7/project/code/comm `
        -Icore3_cyt4bb7/project/code/config `
        -Icore3_cyt4bb7/project/code `
        tools/tests/observer_param_shared_freshness_test.c `
        '-Wl,--gc-sections' -o $paramSharedCore3Exe
    if ($LASTEXITCODE -ne 0) { throw "Core3 parameter shared freshness test build failed: $LASTEXITCODE" }
    & $paramSharedCore3Exe
    if ($LASTEXITCODE -ne 0) { throw "Core3 parameter shared freshness test failed: $LASTEXITCODE" }

    & gcc -std=c11 -Wall -Wextra -Werror -Wno-unknown-pragmas `
        -DTEST_CORE4_SHARED_PARAM -ffunction-sections -fdata-sections `
        -Icore4_cyt4bb7/project/code/comm `
        -Icore4_cyt4bb7/project/code/config `
        -Icore4_cyt4bb7/project/code `
        tools/tests/observer_param_shared_freshness_test.c `
        '-Wl,--gc-sections' -o $paramSharedCore4Exe
    if ($LASTEXITCODE -ne 0) { throw "Core4 parameter shared freshness test build failed: $LASTEXITCODE" }
    & $paramSharedCore4Exe
    if ($LASTEXITCODE -ne 0) { throw "Core4 parameter shared freshness test failed: $LASTEXITCODE" }

    & python tools/tests/run_observer_health_static_check.py
    if ($LASTEXITCODE -ne 0) {
        throw "Observer HEALTH end-to-end static check failed: $LASTEXITCODE"
    }
    & gcc -std=c11 -Wall -Wextra -Werror `
        -Icore1_cyt4bb7/project/code/comm `
        -Icore1_cyt4bb7/project/code/vision `
        -Icore1_cyt4bb7/project/code/config `
        -Icore1_cyt4bb7/project/code/util `
        -Icore1_cyt4bb7/project/code/planning `
        tools/tests/observer_config_identity_test.c `
        core1_cyt4bb7/project/code/comm/observerLinkConfigCore1.c `
        core1_cyt4bb7/project/code/comm/observerLinkProtocol.c `
        core1_cyt4bb7/project/code/util/crc32Ieee.c `
        -o $configIdentityExe
    if ($LASTEXITCODE -ne 0) {
        throw "Observer config identity test build failed: $LASTEXITCODE"
    }
    & $configIdentityExe
    if ($LASTEXITCODE -ne 0) {
        throw "Observer config identity test failed: $LASTEXITCODE"
    }
    Write-Output 'observer C3/C4 config identity tests passed'
}
finally {
    Pop-Location
    Remove-Item -LiteralPath $testExe, $configIdentityExe, $receiverCore1Exe, `
        $receiverCore3Exe, $receiverCore4Exe, $sharedCore3Exe, $sharedCore4Exe, `
        $paramSharedCore3Exe, $paramSharedCore4Exe `
        -Force -ErrorAction SilentlyContinue
}
