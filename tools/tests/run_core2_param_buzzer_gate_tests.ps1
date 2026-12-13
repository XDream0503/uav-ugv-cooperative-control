$ErrorActionPreference = "Stop"
$exe = Join-Path $env:TEMP "core2_buzzer_priority_test.exe"

python tools/tests/run_core2_param_buzzer_gate_static_check.py
if ($LASTEXITCODE -ne 0) { throw "Core2 parameter buzzer gate static check failed" }

& gcc -std=c11 -Wall -Wextra -Werror `
    -Icore2_cyt4bb7/project/code/app `
    -Icore2_cyt4bb7/project/code/config `
    -Icore2_cyt4bb7/project/code/comm `
    -Icore2_cyt4bb7/libraries/zf_driver `
    tools/tests/core2_buzzer_priority_test.c -o $exe
if ($LASTEXITCODE -ne 0) { throw "Core2 buzzer priority test build failed" }
& $exe
if ($LASTEXITCODE -ne 0) { throw "Core2 buzzer priority test failed" }

Remove-Item -LiteralPath $exe -Force -ErrorAction SilentlyContinue
Write-Output "Core2 parameter buzzer gate tests PASS"
