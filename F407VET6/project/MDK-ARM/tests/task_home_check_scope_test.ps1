# 提取真实状态机的两项检查条件，验证检查止于绝对航向转向之前。
$ErrorActionPreference = 'Stop'
$source = Get-Content -Raw -Encoding UTF8 (Join-Path $PSScriptRoot '../Task/Task.c')
$startIdx = $source.IndexOf('void Task_FindHome(void)')
$endIdx = $source.IndexOf('/* 仅在接近阶段处理安全区丢失', $startIdx)
if ($startIdx -lt 0 -or $endIdx -le $startIdx) { throw '找不到回家检查范围。' }
$prefix = $source.Substring($startIdx, $endIdx - $startIdx)
$conditions = [regex]::Matches($prefix, 'if\s*\((state\s*(?:>=|==)[^\r\n]*)\)')
if ($conditions.Count -ne 2) { throw '预期取得航向检查和物块复核两个条件。' }
$headingCondition = $conditions[0].Groups[1].Value
$judgeCondition = $conditions[1].Groups[1].Value
Add-Type -TypeDefinition @"
public static class TaskHomeCheckScopeRegression
{
    public static bool Heading(uint state) { return $headingCondition; }
    public static bool Judge(uint state) { return $judgeCondition; }
}
"@
foreach ($state in @(0, 10, 20, 21, 22, 30, 31, 32, 40, 41, 42, 43, 50)) {
    $expected = $state -eq 20
    if ([TaskHomeCheckScopeRegression]::Heading($state) -ne $expected) {
        throw "FAIL: heading check scope at state=$state"
    }
    if ([TaskHomeCheckScopeRegression]::Judge($state) -ne $expected) {
        throw "FAIL: live judge check scope at state=$state"
    }
}
Write-Output 'PASS: 26 heading/judge scope cases'
