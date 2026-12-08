$ErrorActionPreference = 'Stop'
$testSource = Join-Path $PSScriptRoot 'pid_test_protocol_test.c'
$buildRoot = Join-Path ([IO.Path]::GetTempPath()) ('pid-test-protocol-' + [guid]::NewGuid().ToString('N'))
$binaryPath = Join-Path $buildRoot 'test.exe'
New-Item -ItemType Directory -Path $buildRoot | Out-Null

$pidModule = Join-Path (Split-Path -Parent $PSScriptRoot) 'Task\pid_test.c'
$compileArgs = @('-std=c99', '-Wall', '-Wextra', $testSource, '-lm', '-o', $binaryPath)
if (Test-Path -LiteralPath $pidModule) { $compileArgs = @('-DPID_TEST_MODULE_AVAILABLE') + $compileArgs }
& gcc @compileArgs
if ($LASTEXITCODE -ne 0) { throw 'PID test protocol compile failed' }
& $binaryPath
if ($LASTEXITCODE -ne 0) { throw 'PID test protocol failed' }
