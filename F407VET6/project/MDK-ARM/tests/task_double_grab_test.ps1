param([switch]$SingleBlockRetryOnly, [switch]$EmptyClawOnly, [switch]$OrangeWallOnly)
# 提取实际寻物状态机，使用主机编译器执行无硬件回归测试。
$ErrorActionPreference = 'Stop'
$taskDir = Join-Path $PSScriptRoot '../Task'
$testBuildDir = [System.IO.Path]::GetFullPath((Join-Path $PSScriptRoot '../build'))
$functionPath = Join-Path $testBuildDir 'task_double_grab_function.inc'
$exePath = Join-Path $testBuildDir 'task_double_grab_check.exe'
$sourceText = Get-Content -Raw -Encoding UTF8 (Join-Path $taskDir 'Task.c')
$startIdx = $sourceText.IndexOf('void Task_FineTarget(void)')
$endIdx = $sourceText.IndexOf('/**', $startIdx + 1)
if ($startIdx -lt 0 -or $endIdx -le $startIdx) { throw '找不到寻物状态机函数边界。' }
$helperStart = $sourceText.IndexOf('static uint8_t Task_TargetTake(')
$helperEnd = $sourceText.IndexOf('/**', $helperStart + 1)
$radarHelperStart = $sourceText.IndexOf('static void Task_RadarToCenter(')
$pointMotionStart = $sourceText.IndexOf('static uint8_t Task_MoveToRadarPoint(')
$radarHelperEnd = $sourceText.IndexOf('/**', $pointMotionStart + 1)
$sensorStart = $sourceText.IndexOf('void Task_Sensor(void)')
$sensorEnd = $sourceText.IndexOf('void Task_Test(void)', $sensorStart)
if ($radarHelperStart -lt 0 -or $radarHelperEnd -le $radarHelperStart -or
    $helperStart -lt 0 -or $helperEnd -le $helperStart -or
    $sensorStart -lt 0 -or $sensorEnd -le $sensorStart) { throw '找不到雷达、目标读取、传感器或测试函数边界。' }
$restartInput = @'
static uint8_t task_restart_wait_flag, task_restart_value, task_restart_fresh_flag;
uint8_t Cam_Reset_Take(uint8_t *value) { (void)value; return 0U; }
'@
$testFunctions = $restartInput + "`n" + $sourceText.Substring($radarHelperStart, $radarHelperEnd - $radarHelperStart) +
    $sourceText.Substring($helperStart, $helperEnd - $helperStart) +
    $sourceText.Substring($startIdx, $endIdx - $startIdx) +
    $sourceText.Substring($sensorStart, $sensorEnd - $sensorStart)
if ($SingleBlockRetryOnly -or $EmptyClawOnly -or $OrangeWallOnly) {
    $testFunctions = $testFunctions.Replace('static uint8_t state = 0U;', 'static uint8_t state = 100U;')
    $testFunctions = $testFunctions.Replace('static uint8_t green_flag = 0U;', 'static uint8_t green_flag = 1U;')
}
if ($SingleBlockRetryOnly -or $EmptyClawOnly) {
    $testFunctions = $testFunctions.Replace('static uint8_t grab_count;', 'static uint8_t grab_count = 1U;')
}
# 此回归同时检查首圈橙色模式的分档速度，固定提取副本的起始圈。
$roundPattern = [regex]::new('static uint8_t search_round = [12]U;')
if ($roundPattern.Matches($testFunctions).Count -ne 1) { throw '找不到唯一的搜索圈数初值。' }
$testFunctions = $roundPattern.Replace($testFunctions, 'static uint8_t search_round = 1U;')
[System.IO.Directory]::CreateDirectory($testBuildDir) | Out-Null
try {
    [System.IO.File]::WriteAllText($functionPath, $testFunctions, [System.Text.UTF8Encoding]::new($false))
    $compileArgs = @('-std=c99', '-Wall', '-Wextra', '-Werror', '-Wno-unused-function', "-I$taskDir", "-I$testBuildDir")
    if ($SingleBlockRetryOnly) { $compileArgs += '-DTASK_SINGLE_BLOCK_RETRY_ONLY' }
    if ($EmptyClawOnly) { $compileArgs += '-DTASK_EMPTY_CLAW_ONLY' }
    if ($OrangeWallOnly) { $compileArgs += '-DTASK_ORANGE_WALL_ONLY' }
    $compileArgs += @((Join-Path $PSScriptRoot 'task_double_grab_test.c'), '-lm', '-o', $exePath)
    & gcc @compileArgs
    if ($LASTEXITCODE -ne 0) { throw '双物块抓取测试编译失败。' }
    & $exePath
    if ($LASTEXITCODE -ne 0) { throw '双物块抓取测试失败。' }
} finally {
    Remove-Item -LiteralPath $functionPath, $exePath -Force -ErrorAction SilentlyContinue
}
