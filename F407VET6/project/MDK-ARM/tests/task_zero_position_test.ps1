# 提取真实状态分支运行坐标丢失回归；分支采用 C/C# 共通语法，完整 C 模块另行编译。
$ErrorActionPreference = 'Stop'
$source = Get-Content -Raw -Encoding UTF8 (Join-Path $PSScriptRoot '../Task/Task.c')
$fineStart = $source.IndexOf('void Task_FineTarget(void)')
$homeStart = $source.IndexOf('void Task_FindHome(void)')
$fine = $source.Substring($fineStart, $homeStart - $fineStart)
$homeSource = $source.Substring($homeStart, $source.IndexOf('void Task_Main(void)', $homeStart) - $homeStart)
function Get-StateBody([string]$functionSource, [int]$state, [int]$nextState) {
    $start = $functionSource.IndexOf("case ${state}:")
    $end = $functionSource.IndexOf("case ${nextState}:", $start)
    if ($start -lt 0 -or $end -le $start) { throw "找不到状态 $state" }
    return $functionSource.Substring($start, $end - $start)
}
# 状态和坐标均用有符号整型承载，去掉 C 的无符号字面量后缀以适配 C# 赋值。
$home32 = (Get-StateBody $homeSource 32 40) -replace '(?<=\d)[uU]\b', ''
$fine33 = (Get-StateBody $fine 33 34) -replace '(?<=\d)[uU]\b', ''
$fine41 = (Get-StateBody $fine 41 42) -replace '(?<=\d)[uU]\b', ''
$fine100 = (Get-StateBody $fine 100 200) -replace '(?<=\d)[uU]\b', ''
$bodies = "$home32`n$fine33`n$fine41`n$fine100"
$header = Get-Content -Raw -Encoding UTF8 (Join-Path $PSScriptRoot '../Task/task_data.h')
$constants = ''
foreach ($name in ([regex]::Matches($bodies, '\b[A-Z][A-Z0-9_]+\b').Value | Sort-Object -Unique)) {
    $match = [regex]::Match($header, "(?m)^#define\s+$name\s+([0-9]+(?:\.[0-9]+)?[fFuU]?)\s*$")
    if (-not $match.Success) { throw "找不到分支常量 $name" }
    $value = $match.Groups[1].Value
    $type = if ($value -match '[fF]$') { 'float' } elseif ($value -match '[uU]$') { 'uint' } else { 'int' }
    $constants += "const $type $name = $value;`n"
}
Add-Type -TypeDefinition @"
using System;
public static class TaskZeroPositionRegression
{
    $constants
    public static int target_x, target_y, target_kind, state, right_count, temp_side, swing_target_x;
    public static int grab_count, first_colour, task_target_idx, target_colour, mode_state;
    public static int temp_x = -1, approach_target_x = 385;
    public static float motor_x, motor_y, motor_w;
    static int abs(int value) { return Math.Abs(value); }
    static bool Task_Delay(int value) { return true; }
    static void Task_Motor_Flag(float x, float y, float w) { motor_x=x; motor_y=y; motor_w=w; }
    public static void Home32() { switch(state) { $home32 } }
    public static void Fine33() { switch(state) { $fine33 } }
    public static void Fine41() { switch(state) { $fine41 } }
    public static void Fine100() { switch(state) { $fine100 } }
}
"@
# 已进入横纵同时运动时，丢失不能覆盖任何速度，也不能累计到位。
[TaskZeroPositionRegression]::state = 32
[TaskZeroPositionRegression]::target_kind = 2
[TaskZeroPositionRegression]::right_count = 12
[TaskZeroPositionRegression]::motor_x = 300
[TaskZeroPositionRegression]::motor_y = -200
[TaskZeroPositionRegression]::motor_w = 0
[TaskZeroPositionRegression]::Home32()
if ([TaskZeroPositionRegression]::motor_x -ne 300 -or [TaskZeroPositionRegression]::motor_y -ne -200 -or [TaskZeroPositionRegression]::right_count -ne 0 -or [TaskZeroPositionRegression]::state -ne 32) {
    throw 'FAIL: lost safety zone must retain full velocity and reset alignment count'
}
# 有效目标恢复后必须重新计算速度；单轴为零仍是有效坐标。
[TaskZeroPositionRegression]::target_x = 495
[TaskZeroPositionRegression]::target_y = 230
[TaskZeroPositionRegression]::Home32()
if ([TaskZeroPositionRegression]::motor_x -ne 0 -or [TaskZeroPositionRegression]::motor_y -ne 0 -or [TaskZeroPositionRegression]::right_count -ne 1) {
    throw 'FAIL: recovered valid target must resume alignment'
}
[TaskZeroPositionRegression]::target_x = 0
[TaskZeroPositionRegression]::Home32()
if ([TaskZeroPositionRegression]::motor_x -ge 0 -or [TaskZeroPositionRegression]::right_count -ne 0) {
    throw 'FAIL: zero X alone must remain a valid target'
}
[TaskZeroPositionRegression]::target_x = 495
[TaskZeroPositionRegression]::target_y = 0
[TaskZeroPositionRegression]::Home32()
if ([TaskZeroPositionRegression]::motor_y -le 0) { throw 'FAIL: zero Y alone must remain a valid target' }
[TaskZeroPositionRegression]::target_kind = 0
[TaskZeroPositionRegression]::Home32()
if ([TaskZeroPositionRegression]::motor_x -ne 0 -or [TaskZeroPositionRegression]::motor_y -ne 0) {
    throw 'FAIL: invalid target kind must not use an uninitialized alignment target'
}
# 摆头时零坐标不能覆盖抓取到位时保存的右侧位置。
[TaskZeroPositionRegression]::target_x = 0
[TaskZeroPositionRegression]::target_y = 0
foreach ($state in @(33, 41)) {
    [TaskZeroPositionRegression]::state = $state
    [TaskZeroPositionRegression]::swing_target_x = 450
    [TaskZeroPositionRegression]::temp_side = 0
    if ($state -eq 33) { [TaskZeroPositionRegression]::Fine33() } else { [TaskZeroPositionRegression]::Fine41() }
    if ([TaskZeroPositionRegression]::motor_w -ge 0 -or [TaskZeroPositionRegression]::temp_side -ne 1) {
        throw "FAIL: lost target must retain last valid swing side at state=$state"
    }
    # 恢复的左侧有效目标应覆盖旧右侧依据，不能锁死缓存方向。
    [TaskZeroPositionRegression]::state = $state
    [TaskZeroPositionRegression]::target_x = 100
    [TaskZeroPositionRegression]::target_y = 200
    if ($state -eq 33) { [TaskZeroPositionRegression]::Fine33() } else { [TaskZeroPositionRegression]::Fine41() }
    if ([TaskZeroPositionRegression]::motor_w -le 0 -or [TaskZeroPositionRegression]::temp_side -ne 2) {
        throw "FAIL: valid new target must update swing side at state=$state"
    }
    [TaskZeroPositionRegression]::target_x = 0
    [TaskZeroPositionRegression]::target_y = 0
}
# 补抓无目标直接回家时，仍须携带物资类型，不能把零类型交给中心对准。
[TaskZeroPositionRegression]::state = 100
[TaskZeroPositionRegression]::target_kind = 0
[TaskZeroPositionRegression]::grab_count = 1
[TaskZeroPositionRegression]::first_colour = 2
[TaskZeroPositionRegression]::Fine100()
if ([TaskZeroPositionRegression]::target_kind -ne 2) { throw 'FAIL: delivery must preserve carried black/green type' }
[TaskZeroPositionRegression]::state = 100
[TaskZeroPositionRegression]::target_kind = 1
[TaskZeroPositionRegression]::grab_count = 0
[TaskZeroPositionRegression]::Fine100()
if ([TaskZeroPositionRegression]::target_kind -ne 1) { throw 'FAIL: orange delivery must retain its original type' }
Write-Output 'PASS: zero-position hold, both swing branches and carried-target type'
