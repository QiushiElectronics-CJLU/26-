# 提取实际任务函数，用独立进程检查全色和首圈橙色两种搜索模式。
param([string[]]$Scenarios = @(
    'entry', 'order0', 'order1', 'order2', 'order3', 'order4', 'order5',
    'zeros', 'axis_x', 'axis_y', 'safe10', 'safe11', 'safe20', 'safe21',
    'speed', 'wall_flag', 'wall_no_radar', 'loss', 'black_black', 'black_green', 'green_green', 'green_black',
    'circle_target', 'circle_home', 'delivery_speed', 'round_priority'
), [switch]$Legacy)
$ErrorActionPreference = 'Stop'
$taskDir = Join-Path $PSScriptRoot '../Task'
$testBuildDir = [System.IO.Path]::GetFullPath((Join-Path $PSScriptRoot '../build'))
$functionPath = Join-Path $testBuildDir 'task_nearest_search_function.inc'
$exePath = Join-Path $testBuildDir 'task_nearest_search_check.exe'
$sourceText = Get-Content -Raw -Encoding UTF8 (Join-Path $taskDir 'Task.c')
$helperStart = $sourceText.IndexOf('static uint8_t Task_TargetTake(')
$radarHelperStart = $sourceText.IndexOf('static void Task_RadarToCenter(')
$pointMotionStart = $sourceText.IndexOf('static uint8_t Task_MoveToRadarPoint(')
$radarHelperEnd = $sourceText.IndexOf('/**', $pointMotionStart + 1)
$taskStart = $sourceText.IndexOf('void Task_FineTarget(void)')
$taskEnd = $sourceText.IndexOf('/**', $taskStart + 1)
$sensorStart = $sourceText.IndexOf('void Task_Sensor(void)')
$sensorEnd = $sourceText.IndexOf('void Task_Test(void)', $sensorStart)
if ($helperStart -lt 0 -or $radarHelperStart -lt 0 -or $radarHelperEnd -le $radarHelperStart -or
    $taskStart -le $helperStart -or $taskEnd -le $taskStart -or $sensorStart -lt 0 -or $sensorEnd -le $sensorStart) {
    throw '找不到目标读取、寻物状态机或传感器函数边界。'
}
$restartInput = @'
static uint8_t task_restart_wait_flag, task_restart_value, task_restart_fresh_flag;
uint8_t Cam_Reset_Take(uint8_t *value) { (void)value; return 0U; }
'@
$testFunctions = $restartInput + "`n" + $sourceText.Substring($radarHelperStart, $radarHelperEnd - $radarHelperStart) +
    $sourceText.Substring($helperStart, $taskEnd - $helperStart) + $sourceText.Substring($sensorStart, $sensorEnd - $sensorStart)
$roundPattern = [regex]::new('static uint8_t search_round = [12]U;')
if ($roundPattern.Matches($testFunctions).Count -ne 1) { throw '找不到唯一的搜索圈数初值。' }
$startRound = if ($Legacy) { 1 } else { 2 }
$testFunctions = $roundPattern.Replace($testFunctions, "static uint8_t search_round = ${startRound}U;")
if ($Legacy) { $Scenarios = @('legacy') }
[System.IO.Directory]::CreateDirectory($testBuildDir) | Out-Null
try {
    [System.IO.File]::WriteAllText($functionPath, $testFunctions, [System.Text.UTF8Encoding]::new($false))
    & gcc -std=c99 -Wall -Wextra -Werror -Wno-unused-function "-I$taskDir" "-I$testBuildDir" (Join-Path $PSScriptRoot 'task_nearest_search_test.c') -lm -o $exePath
    if ($LASTEXITCODE -ne 0) { throw '最近目标搜索测试编译失败。' }
    foreach ($scenario in $Scenarios) {
        & $exePath $scenario
        if ($LASTEXITCODE -ne 0) { throw "最近目标搜索场景失败：$scenario" }
    }
} finally {
    Remove-Item -LiteralPath $functionPath, $exePath -Force -ErrorAction SilentlyContinue
}
