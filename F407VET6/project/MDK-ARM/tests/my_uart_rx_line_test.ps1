$ErrorActionPreference = 'Stop'
$moduleRoot = Split-Path -Parent $PSScriptRoot
$testSource = Join-Path $PSScriptRoot 'my_uart_rx_line_test.c'
$buildRoot = Join-Path ([IO.Path]::GetTempPath()) ('uart-rx-line-test-' + [guid]::NewGuid().ToString('N'))
$binaryPath = Join-Path $buildRoot 'test.exe'
New-Item -ItemType Directory -Path $buildRoot | Out-Null

& gcc -std=c99 -Wall -Wextra $testSource -o $binaryPath
if ($LASTEXITCODE -ne 0) { throw 'UART framing test compile failed' }
& $binaryPath
if ($LASTEXITCODE -ne 0) { throw 'UART framing test failed' }
