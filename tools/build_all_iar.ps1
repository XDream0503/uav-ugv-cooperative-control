[CmdletBinding()]
param(
    [string]$IarBuild = "D:\iarApp\common\bin\IarBuild.exe"
)

$ErrorActionPreference = "Stop"
$repoRoot = (Resolve-Path (Join-Path $PSScriptRoot "..")).Path
$logRoot = Join-Path $repoRoot ".open-source-validation\iar"
New-Item -ItemType Directory -Path $logRoot -Force | Out-Null

$entries = @(
    @{ Name = "Core0-Debug"; Project = "core0_cyt4bb7/project/iar/project_config/cyt4bb7_cm_7_1.ewp"; Config = "Debug" },
    @{ Name = "Core1-Debug"; Project = "core1_cyt4bb7/project/iar/project_config/cyt4bb7_cm_7_1.ewp"; Config = "Debug" },
    @{ Name = "Core2-Debug"; Project = "core2_cyt4bb7/project/iar/project_config/cyt4bb7_cm_7_1.ewp"; Config = "Debug" },
    @{ Name = "Core3-Debug"; Project = "core3_cyt4bb7/project/iar/project_config/cyt4bb7_cm_7_1.ewp"; Config = "Debug" },
    @{ Name = "Core3-Release"; Project = "core3_cyt4bb7/project/iar/project_config/cyt4bb7_cm_7_1.ewp"; Config = "Release" },
    @{ Name = "Core4-Debug"; Project = "core4_cyt4bb7/project/iar/project_config/cyt4bb7_cm_7_1.ewp"; Config = "Debug" },
    @{ Name = "Core4-Release"; Project = "core4_cyt4bb7/project/iar/project_config/cyt4bb7_cm_7_1.ewp"; Config = "Release" },
    @{ Name = "CoreT3-cm7_0-Debug"; Project = "coreT3_cyt4bb7/project/iar/project_config/cyt4bb7_cm_7_0.ewp"; Config = "Debug" },
    @{ Name = "CoreT3-cm7_1-Debug"; Project = "coreT3_cyt4bb7/project/iar/project_config/cyt4bb7_cm_7_1.ewp"; Config = "Debug" }
)

$failures = @()
foreach ($entry in $entries) {
    $project = Join-Path $repoRoot $entry.Project
    $log = Join-Path $logRoot "$($entry.Name).log"
    Write-Host "BUILD $($entry.Name)"
    & $IarBuild $project -make $entry.Config -log warnings 2>&1 | Tee-Object -FilePath $log
    if ($LASTEXITCODE -ne 0) {
        $failures += "$($entry.Name): exit $LASTEXITCODE"
    }
}

if ($failures.Count -gt 0) {
    $failures | ForEach-Object { Write-Host "ERROR: $_" -ForegroundColor Red }
    exit 2
}
Write-Host "All 9 top-level IAR build entries passed; these cover 12 EWP and 16 configuration units through linked builds."
