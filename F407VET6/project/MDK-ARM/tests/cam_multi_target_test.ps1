# 编译并运行真实 CAM 和串口接收状态机的无硬件测试。
$ErrorActionPreference = 'Stop'
$testBuildDir = [System.IO.Path]::GetFullPath((Join-Path $PSScriptRoot '../build'))
$coreIncludeDir = [System.IO.Path]::GetFullPath((Join-Path $PSScriptRoot '../../Core/Inc'))
$exePath = Join-Path $testBuildDir 'cam_multi_target_test.exe'
[System.IO.Directory]::CreateDirectory($testBuildDir) | Out-Null
try {
    & gcc -std=c99 -Wall -Wextra -Werror "-I$coreIncludeDir" (Join-Path $PSScriptRoot 'cam_multi_target_test.c') -o $exePath
    if ($LASTEXITCODE -ne 0) { throw 'CAM 多目标协议测试编译失败。' }
    & $exePath
    if ($LASTEXITCODE -ne 0) { throw 'CAM 多目标协议测试失败。' }
} finally {
    Remove-Item -LiteralPath $exePath -Force -ErrorAction SilentlyContinue
}
