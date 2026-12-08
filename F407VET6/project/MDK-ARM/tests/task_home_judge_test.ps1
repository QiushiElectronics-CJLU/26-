# 提取实际寻物和回家状态机，验证安全区旋转前的判断与重整衔接。
param([switch]$LossOnly, [switch]$FinalOnly, [switch]$PlacementOnly)
$ErrorActionPreference = 'Stop'
$taskDir = Join-Path $PSScriptRoot '../Task'
$buildDir = [System.IO.Path]::GetFullPath((Join-Path $PSScriptRoot '../build'))
$source = Get-Content -Raw -Encoding UTF8 (Join-Path $taskDir 'Task.c')
$functions = @'
static uint8_t task_restart_wait_flag, task_restart_value, task_restart_fresh_flag;
uint8_t Cam_Reset_Take(uint8_t *value) { (void)value; return 0U; }

'@ + "`n"
foreach ($signature in @('static void Task_RadarToCenter(', 'static uint8_t Task_MoveToRadarPoint(')) {
    $start = $source.IndexOf($signature)
    $end = $source.IndexOf('/**', $start + 1)
    if ($start -lt 0 -or $end -le $start) { throw "找不到函数：$signature" }
    $functions += $source.Substring($start, $end - $start)
}
foreach ($signature in @('static uint8_t Task_TargetTake(', 'void Task_FineTarget(void)')) {
    $start = $source.IndexOf($signature)
    $end = $source.IndexOf('/**', $start + 1)
    if ($start -lt 0 -or $end -le $start) { throw "找不到函数：$signature" }
    $functions += $source.Substring($start, $end - $start)
}
$sensorStart = $source.IndexOf('void Task_Sensor(void)')
$sensorEnd = $source.IndexOf('void Task_Test(void)', $sensorStart)
if ($sensorStart -lt 0 -or $sensorEnd -le $sensorStart) { throw '找不到传感器函数边界。' }
$functions += $source.Substring($sensorStart, $sensorEnd - $sensorStart)
$homeStart = $source.IndexOf('void Task_FindHome(void)')
$homeHelperStart = $source.IndexOf('static uint8_t Task_HomeJudgeValid(')
if ($homeHelperStart -ge 0) { $homeStart = $homeHelperStart }
$homeFunction = $source.IndexOf('void Task_FindHome(void)', $homeStart)
$homeEnd = $source.IndexOf('/**', $homeFunction + 1)
$homeTimeout = [regex]::Match($source, '(?m)^#define TASK_HOME_RADAR_TIMEOUT_MS [^\r\n]+').Value
[System.IO.Directory]::CreateDirectory($buildDir) | Out-Null
$functionPath = Join-Path $buildDir 'task_double_grab_function.inc'
$homePath = Join-Path $buildDir 'task_home_judge_function.inc'
$exePath = Join-Path $buildDir 'task_home_judge_check.exe'
try {
    [System.IO.File]::WriteAllText($functionPath, $functions, [System.Text.UTF8Encoding]::new($false))
    [System.IO.File]::WriteAllText($homePath, $homeTimeout + "`n" + $source.Substring($homeStart, $homeEnd - $homeStart), [System.Text.UTF8Encoding]::new($false))
    & gcc -std=c99 -Wall -Wextra -Werror -Wno-unused-function "-I$taskDir" "-I$buildDir" "-I$(Join-Path $PSScriptRoot '../Code')" (Join-Path $PSScriptRoot 'task_home_judge_test.c') (Join-Path $PSScriptRoot '../Code/PID.c') (Join-Path $PSScriptRoot '../Code/pid_data.c') -lm -o $exePath
    if ($LASTEXITCODE -ne 0) { throw '安全区 judge 测试编译失败。' }
    if ($PlacementOnly) {
        foreach ($scenario in @('final-black-push-sequence', 'final-green-push-sequence', 'final-no-black-placement')) {
            & $exePath $scenario
            if ($LASTEXITCODE -ne 0) { throw "放置推进序列测试失败：$scenario" }
        }
        return
    }
    foreach ($scenario in @('safe-zone-loss', 'safe-zone-precision-loss')) {
        & $exePath $scenario
        if ($LASTEXITCODE -ne 0) { throw "安全区视觉丢失测试失败：$scenario" }
    }
    if ($LossOnly) { return }
    foreach ($scenario in @('final-blue', 'final-empty-center', 'final-either-side', 'final-green-black-limit-right', 'final-right-blue', 'final-first-green-right-blue', 'final-return-handoff', 'final-black-inner', 'final-black-outer', 'final-orange-inner', 'final-orange-outer', 'final-black-green-over-three', 'final-valid')) {
        & $exePath $scenario
        if ($LASTEXITCODE -ne 0) { throw "第二次转正复核测试失败：$scenario" }
    }
    if ($FinalOnly) {
        & $exePath first-delivered
        if ($LASTEXITCODE -ne 0) { throw '首绿送达阶段切换测试失败。' }
        return
    }
    # 抓取末尾为单黑时，停车和前进复核均允许空爪继续回家。
    foreach ($moving in @(0, 1)) {
        & $exePath rule $moving 0 1 0 16
        if ($LASTEXITCODE -ne 0) { throw '单黑之后空爪继续回家测试失败。' }
    }
    # 后续阶段即使与原来的单绿判断不同，合法的单黑也必须放行。
    & $exePath rule 1 16 1 0
    if ($LASTEXITCODE -ne 0) { throw '安全区合法组合变化测试失败。' }
    # 同时验证停车与前进、首绿与后续阶段，覆盖空爪、橙色混抓、蓝色及越界数量。
    $values = @(0, 1, 2, 16, 32, 48, 64, 256, 512, 768, 1024, 272, 288, 528, 544, 784, 1040, 1088, 17, 257, 273, 4096, 4097, 4112, 4352, 32768, 5, 80, 1280, 65535)
    $ordinaryValid = @(1, 16, 32, 48, 256, 512, 768, 272, 288, 528)
    $caseCount = 0
    foreach ($moving in @(0, 1)) {
        foreach ($firstGreen in @(0, 1)) {
            foreach ($value in $values) {
                $valid = if ($firstGreen -eq 1) { [int]($value -eq 256) } else { [int]($ordinaryValid -contains $value) }
                & $exePath rule $moving $value $valid $firstGreen
                if ($LASTEXITCODE -ne 0) { throw "组合规则失败：moving=$moving firstGreen=$firstGreen value=$value" }
                $caseCount++
            }
        }
    }
    Write-Output "PASS: $caseCount safety-zone combination cases"
    # 单黑例外不能放宽蓝色、橙色混抓及数量越界规则。
    foreach ($moving in @(0, 1)) {
        foreach ($value in $values) {
            $valid = [int]($value -eq 0 -or $ordinaryValid -contains $value)
            & $exePath rule $moving $value $valid 0 16
            if ($LASTEXITCODE -ne 0) { throw "单黑后续组合规则失败：moving=$moving value=$value" }
        }
        foreach ($previousJudge in @(1, 32, 272)) {
            & $exePath rule $moving 0 0 0 $previousJudge
            if ($LASTEXITCODE -ne 0) { throw '单黑以外的历史判断不应允许空爪。' }
        }
        & $exePath rule $moving 0 0 1 16
        if ($LASTEXITCODE -ne 0) { throw '首绿阶段不应适用单黑空爪例外。' }
    }
    Write-Output 'PASS: single-black empty-claw exception and rejection boundaries'
    & $exePath first-delivered
    if ($LASTEXITCODE -ne 0) { throw '首绿送达阶段切换测试失败。' }
    foreach ($scenario in @('forward-different', 'center-different', 'lost-different', 'forward-same', 'forward-timeout', 'forward-unstable', 'same', 'different', 'timeout', 'unstable')) {
        & $exePath $scenario
        if ($LASTEXITCODE -ne 0) { throw "安全区 judge 测试失败：$scenario" }
    }
} finally {
    Remove-Item -LiteralPath $functionPath, $homePath, $exePath -Force -ErrorAction SilentlyContinue
}
