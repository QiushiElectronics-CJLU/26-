# 检查真实回家状态机按流程递增编号，且各状态转移仍连接原动作。
$ErrorActionPreference = 'Stop'
$source = Get-Content -Raw -Encoding UTF8 (Join-Path $PSScriptRoot '../Task/Task.c')
$startIdx = $source.IndexOf('void Task_FindHome(void)')
$endIdx = if ($startIdx -ge 0) { $source.IndexOf('/**', $startIdx) } else { -1 }
if ($startIdx -lt 0 -or $endIdx -le $startIdx) { throw '找不到回家状态机。' }
$homeSource = $source.Substring($startIdx, $endIdx - $startIdx)
$cases = [regex]::Matches($homeSource, 'case\s+(\d+)[uU]?\s*:')
$expected = @(0, 10, 11, 20, 30, 31, 32, 33, 40, 41, 42, 50, 90, 91, 92)
$transitions = @{
    0 = @(10)
    10 = @(11)
    11 = @(20)
    20 = @(30)
    30 = @(31, 33, 40, 90)
    31 = @(32)
    32 = @(20)
    33 = @(91)
    40 = @(41)
    41 = @(42)
    42 = @(50)
    92 = @(0)
}
$actual = @($cases | ForEach-Object { [int]$_.Groups[1].Value })
if (($actual -join ',') -ne ($expected -join ',')) {
    throw "FAIL: expected states=$($expected -join ',') actual=$($actual -join ',')"
}
for ($idx = 0; $idx -lt $cases.Count; $idx++) {
    $start = $cases[$idx].Index
    $end = if ($idx + 1 -lt $cases.Count) { $cases[$idx + 1].Index } else { $homeSource.Length }
    $body = $homeSource.Substring($start, $end - $start)
    foreach ($nextState in $transitions[$actual[$idx]]) {
        if ($body -notmatch "\bhome_state\s*=\s*${nextState}U\s*;") {
            throw "FAIL: missing transition $($actual[$idx]) -> $nextState"
        }
    }
}
Write-Output 'PASS: 15 ordered home states and transitions'
