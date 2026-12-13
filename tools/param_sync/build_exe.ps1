param(
    [string]$PythonExe = ''
)

$ErrorActionPreference = 'Stop'
$toolDir = Split-Path -Parent $MyInvocation.MyCommand.Path

if ([string]::IsNullOrWhiteSpace($PythonExe)) {
    $pythonLauncher = Get-Command py -ErrorAction SilentlyContinue
    if ($null -ne $pythonLauncher) {
        $resolvedPython = & $pythonLauncher.Source -3 -c "import sys; print(sys.executable)"
        if ($LASTEXITCODE -ne 0) {
            throw 'Windows Python Launcher could not resolve a Python 3 interpreter'
        }
        $PythonExe = ([string]$resolvedPython).Trim()
    } else {
        $pythonCommand = Get-Command python -ErrorAction SilentlyContinue
        if ($null -eq $pythonCommand) {
            throw 'Python 3 was not found; install it or pass -PythonExe explicitly'
        }
        $PythonExe = $pythonCommand.Source
    }
}

if (-not (Test-Path -LiteralPath $PythonExe -PathType Leaf)) {
    throw "Python interpreter not found: $PythonExe"
}
$PythonExe = (Resolve-Path -LiteralPath $PythonExe).Path

function Invoke-PythonChecked {
    & $script:PythonExe @args
    if ($LASTEXITCODE -ne 0) {
        throw "$script:PythonExe $($args -join ' ') failed with exit code $LASTEXITCODE"
    }
}
Push-Location $toolDir
try {
    $packageVersions = & $PythonExe -c `
        "import PyInstaller, serial; print(f'PyInstaller={PyInstaller.__version__} pyserial={serial.__version__}')"
    if ($LASTEXITCODE -ne 0) {
        throw "Packaging dependencies are missing from $PythonExe; run: $PythonExe -m pip install -r requirements-dev.txt"
    }
    if ($packageVersions -ne 'PyInstaller=6.21.0 pyserial=3.5') {
        throw "Packaging dependency mismatch: $packageVersions; install requirements-dev.txt"
    }
    $pythonVersion = & $PythonExe -c "import platform; print(platform.python_version())"
    if ($LASTEXITCODE -ne 0) {
        throw "Unable to query Python version from $PythonExe"
    }
    Write-Host "Packaging with Python=$pythonVersion $packageVersions"

    Invoke-PythonChecked generate_schemas.py
    Invoke-PythonChecked audit_schema.py
    Invoke-PythonChecked -m unittest discover -s tests -p "test_*.py"
    Invoke-PythonChecked -m PyInstaller --noconfirm --clean CoreParamSync.spec

    $exePath = Join-Path $toolDir 'dist\CoreParamSync.exe'
    $exe = Get-Item -LiteralPath $exePath
    $exeHash = Get-FileHash -LiteralPath $exePath -Algorithm SHA256
    Write-Host "Built $exePath ($($exe.Length) bytes) SHA256=$($exeHash.Hash)"
} finally {
    Pop-Location
}
