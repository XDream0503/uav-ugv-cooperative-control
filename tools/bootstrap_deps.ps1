[CmdletBinding()]
param(
    [string]$BundleRoot = "",
    [switch]$VerifyOnly
)

$ErrorActionPreference = "Stop"
$repoRoot = (Resolve-Path (Join-Path $PSScriptRoot "..")).Path
$lockPath = Join-Path $repoRoot "third_party\dependencies.lock.json"
$lock = Get-Content -Raw -LiteralPath $lockPath | ConvertFrom-Json

if ([string]::IsNullOrWhiteSpace($BundleRoot)) {
    $BundleRoot = Join-Path $repoRoot "third_party\cache"
}
$BundleRoot = [IO.Path]::GetFullPath($BundleRoot)

function Get-TreeSha256([string]$Root) {
    $resolved = (Resolve-Path -LiteralPath $Root).Path
    $records = @(
        Get-ChildItem -LiteralPath $resolved -Recurse -File | ForEach-Object {
            $relative = $_.FullName.Substring($resolved.Length).TrimStart([char]92).Replace([char]92, [char]47)
            [pscustomobject]@{
                Relative = $relative
                Hash = (Get-FileHash -Algorithm SHA256 -LiteralPath $_.FullName).Hash.ToLowerInvariant()
            }
        } | Sort-Object Relative
    )
    $body = ($records | ForEach-Object { "$($_.Relative)`t$($_.Hash)`n" }) -join ""
    $sha = [Security.Cryptography.SHA256]::Create()
    try {
        return ([BitConverter]::ToString($sha.ComputeHash([Text.Encoding]::UTF8.GetBytes($body)))).Replace("-", "").ToLowerInvariant()
    } finally {
        $sha.Dispose()
    }
}

function Copy-TreeWithoutOverwrite([string]$Source, [string]$Destination) {
    if (Test-Path -LiteralPath $Destination) {
        $existing = @(Get-ChildItem -LiteralPath $Destination -Recurse -File -ErrorAction SilentlyContinue)
        if ($existing.Count -gt 0) {
            throw "Destination already contains files; refusing to overwrite: $Destination"
        }
    } else {
        New-Item -ItemType Directory -Path $Destination | Out-Null
    }
    Copy-Item -Path (Join-Path $Source "*") -Destination $Destination -Recurse
}

function Copy-OverlayWithoutMismatch([string]$Source, [string]$Destination) {
    New-Item -ItemType Directory -Path $Destination -Force | Out-Null
    foreach ($file in Get-ChildItem -LiteralPath $Source -Recurse -File) {
        $relative = $file.FullName.Substring($Source.Length).TrimStart([char]92)
        $target = Join-Path $Destination $relative
        $targetParent = Split-Path $target -Parent
        New-Item -ItemType Directory -Path $targetParent -Force | Out-Null
        if (Test-Path -LiteralPath $target) {
            $sourceHash = (Get-FileHash -Algorithm SHA256 -LiteralPath $file.FullName).Hash
            $targetHash = (Get-FileHash -Algorithm SHA256 -LiteralPath $target).Hash
            if ($sourceHash -ne $targetHash) {
                throw "Destination file differs; refusing to overwrite: $target"
            }
        } elseif (-not $VerifyOnly) {
            Copy-Item -LiteralPath $file.FullName -Destination $target
        }
    }
}

$failures = @()
foreach ($package in $lock.packages) {
    if ($package.destinationMode -eq "tracked-verify") {
        $destination = Join-Path $repoRoot $package.destinations[0]
        foreach ($artifact in $package.artifacts) {
            $trackedFile = Join-Path $destination $artifact.relativePath
            if (-not (Test-Path -LiteralPath $trackedFile)) {
                $failures += "Missing tracked dependency file '$($package.id)': $trackedFile"
                continue
            }
            $trackedHash = (Get-FileHash -Algorithm SHA256 -LiteralPath $trackedFile).Hash.ToLowerInvariant()
            if ($trackedHash -ne $artifact.sha256) {
                $failures += "Tracked dependency digest mismatch '$($package.id)/$($artifact.relativePath)'"
            }
        }
        Write-Host "Verified tracked dependency $($package.id) $($package.version)"
        continue
    }
    $source = Join-Path $BundleRoot $package.cacheSubdir
    if (-not (Test-Path -LiteralPath $source)) {
        $failures += "Missing package '$($package.id)' at $source"
        continue
    }
    $actual = Get-TreeSha256 $source
    if ($actual -ne $package.treeSha256) {
        $failures += "Digest mismatch for '$($package.id)': expected $($package.treeSha256), got $actual"
        continue
    }
    Write-Host "Verified $($package.id) $($package.version)"
    if (-not $VerifyOnly) {
        foreach ($relativeDestination in $package.destinations) {
            $destination = Join-Path $repoRoot $relativeDestination
            if ($package.destinationMode -eq "tree") {
                Copy-TreeWithoutOverwrite $source $destination
            } elseif ($package.destinationMode -eq "overlay") {
                Copy-OverlayWithoutMismatch $source $destination
            } else {
                throw "Unsupported destination mode '$($package.destinationMode)'"
            }
            Write-Host "Restored $($package.id) -> $relativeDestination"
        }
    }
}

$wifiExample = Join-Path $repoRoot "coreT3_cyt4bb7\project\code\config\configWifiSpiLocal.example.h"
$wifiLocal = Join-Path $repoRoot "coreT3_cyt4bb7\project\code\config\configWifiSpiLocal.h"
if (-not $VerifyOnly -and -not (Test-Path -LiteralPath $wifiLocal)) {
    Copy-Item -LiteralPath $wifiExample -Destination $wifiLocal
    Write-Host "Created local CoreT3 WiFi configuration from the safe example."
}

if ($failures.Count -gt 0) {
    $failures | ForEach-Object { Write-Error $_ }
    exit 2
}

Write-Host "Dependency bootstrap completed successfully."
