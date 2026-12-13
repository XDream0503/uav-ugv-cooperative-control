param(
    [string]$Out = "native_canny.exe"
)

$ErrorActionPreference = "Stop"
$root = Split-Path -Parent $MyInvocation.MyCommand.Path
$main = Join-Path $root "app\main.c"
$canny = Join-Path $root "src\om_canny.c"
$include = Join-Path $root "include"
$outPath = Join-Path $root $Out

if (Get-Command gcc -ErrorAction SilentlyContinue) {
    & gcc -std=c99 -O2 -Wall -Wextra -Werror -pedantic "-Wl,--no-insert-timestamp" -I $include $main $canny -o $outPath -lm
    exit $LASTEXITCODE
}

if (Get-Command clang -ErrorAction SilentlyContinue) {
    & clang -std=c99 -O2 -Wall -Wextra -Werror -pedantic -I $include $main $canny -o $outPath
    exit $LASTEXITCODE
}

throw "No C compiler found. Install gcc or clang."
