param(
    [string]$Out = "native_binarycc.exe"
)

$ErrorActionPreference = "Stop"
$root = Split-Path -Parent $MyInvocation.MyCommand.Path
$src = Join-Path $root "app\main.c"
$outPath = Join-Path $root $Out

if (Get-Command gcc -ErrorAction SilentlyContinue) {
    & gcc -std=c99 -O2 -Wall -Wextra -pedantic $src -o $outPath -lm
    exit $LASTEXITCODE
}

if (Get-Command clang -ErrorAction SilentlyContinue) {
    & clang -std=c99 -O2 -Wall -Wextra -pedantic $src -o $outPath
    exit $LASTEXITCODE
}

if (Get-Command cl -ErrorAction SilentlyContinue) {
    Push-Location $root
    try {
        & cl /nologo /O2 /W4 /Fe:$Out app\main.c
        exit $LASTEXITCODE
    } finally {
        Pop-Location
    }
}

throw "No C compiler found. Install gcc, clang, or run from a Developer Command Prompt with cl.exe available."
