$ErrorActionPreference = "Stop"
$exe = Join-Path $env:TEMP "core2_thvd_rx_ring_test.exe"

& gcc -std=c11 -Wall -Wextra -Werror `
    -Icore2_cyt4bb7/libraries/zf_device `
    -Icore2_cyt4bb7/libraries/zf_driver `
    tools/tests/core2_thvd_rx_ring_test.c `
    -o $exe
if ($LASTEXITCODE -ne 0) { throw "Core2 THVD1450 RX ring test build failed" }

& $exe
if ($LASTEXITCODE -ne 0) { throw "Core2 THVD1450 RX ring test failed" }
