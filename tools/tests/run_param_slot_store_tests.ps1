
$ErrorActionPreference = 'Stop'
$repo = Split-Path -Parent (Split-Path -Parent $PSScriptRoot)
$out = Join-Path $PSScriptRoot 'out_param_slot_store'
New-Item -ItemType Directory -Force -Path $out | Out-Null
$exe = Join-Path $out 'param_slot_store_test.exe'
& gcc -std=c11 -Wall -Wextra -Werror `
    -I (Join-Path $PSScriptRoot 'fakes') `
    -I (Join-Path $repo 'core0_cyt4bb7/project/code/util') `
    (Join-Path $PSScriptRoot 'param_slot_store_test.c') `
    (Join-Path $repo 'core0_cyt4bb7/project/code/util/paramSlotStore.c') `
    (Join-Path $repo 'core0_cyt4bb7/project/code/util/crc32Ieee.c') `
    -o $exe
if ($LASTEXITCODE -ne 0) { throw "Param slot store test build failed: $LASTEXITCODE" }
& $exe
if ($LASTEXITCODE -ne 0) { throw "Param slot store test failed: $LASTEXITCODE" }

$journalExe = Join-Path $out 'param_sync_coordinator_journal_test.exe'
& gcc -std=c11 -Wall -Wextra -Werror `
    -I (Join-Path $PSScriptRoot 'fakes') `
    -I (Join-Path $repo 'core0_cyt4bb7/project/code/util') `
    -I (Join-Path $repo 'core1_cyt4bb7/project/code/comm') `
    (Join-Path $PSScriptRoot 'param_sync_coordinator_journal_test.c') `
    (Join-Path $repo 'core1_cyt4bb7/project/code/comm/paramSyncCoordinatorJournal.c') `
    (Join-Path $repo 'core0_cyt4bb7/project/code/util/crc32Ieee.c') `
    -o $journalExe
if ($LASTEXITCODE -ne 0) { throw "Coordinator journal test build failed: $LASTEXITCODE" }
& $journalExe
if ($LASTEXITCODE -ne 0) { throw "Coordinator journal test failed: $LASTEXITCODE" }

foreach ($observer in @('core3', 'core4')) {
    $path = Join-Path $repo "${observer}_cyt4bb7/project/code/config/${observer}VisionParamsPersistence.c"
    $source = Get-Content -LiteralPath $path -Raw
    foreach ($required in @(
        'g_selectorUncertain',
        'committedInvalid',
        'resolveSelectorUncertainty',
        'reconcileSelectorWrite',
        'recoverPendingSelector() != 0u')) {
        if (-not $source.Contains($required)) {
            throw "$observer selector uncertainty guard missing: $required"
        }
    }
}
Write-Output 'Core3/Core4 selector uncertainty static checks PASS'

foreach ($observer in @('core3', 'core4')) {
    $upper = $observer.ToUpperInvariant()
    $selectorExe = Join-Path $out "${observer}_selector_uncertainty_test.exe"
    & gcc -std=c11 -Wall -Wextra -Werror -ffunction-sections -fdata-sections `
        "-DTEST_${upper}_SELECTOR" `
        -I (Join-Path $PSScriptRoot 'fakes') `
        -I (Join-Path $repo "${observer}_cyt4bb7/project/code/config") `
        -I (Join-Path $repo "${observer}_cyt4bb7/project/code/util") `
        (Join-Path $PSScriptRoot 'observer_param_selector_uncertainty_test.c') `
        (Join-Path $repo "${observer}_cyt4bb7/project/code/config/${observer}VisionParamsBlob.c") `
        (Join-Path $repo "${observer}_cyt4bb7/project/code/config/${observer}VisionParams.c") `
        (Join-Path $repo "${observer}_cyt4bb7/project/code/util/crc32Ieee.c") `
        '-Wl,--gc-sections' -o $selectorExe
    if ($LASTEXITCODE -ne 0) { throw "$observer selector test build failed: $LASTEXITCODE" }
    & $selectorExe
    if ($LASTEXITCODE -ne 0) { throw "$observer selector test failed: $LASTEXITCODE" }
}
