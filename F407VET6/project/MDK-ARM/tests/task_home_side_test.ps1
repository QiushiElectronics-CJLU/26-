# 从真实任务代码提取左右判定语句，验证零坐标不会覆盖最后有效方向。
# 该判定仅使用 C 与 C# 共通语法，借助系统 C# 编译器运行，无需单片机硬件。
$ErrorActionPreference = 'Stop'
$source = Get-Content -Raw -Encoding UTF8 (Join-Path $PSScriptRoot '../Task/Task.c')
$startIdx = $source.IndexOf('/* 实时记录安全区相对图像中心的位置。 */')
$endIdx = $source.IndexOf('/* 根据安全区模式选择回家目标航向。 */', $startIdx)
if ($startIdx -lt 0 -or $endIdx -le $startIdx) { throw '找不到转向阶段的左右判定代码。' }
$decision = $source.Substring($startIdx, $endIdx - $startIdx)
$centerMatch = [regex]::Match((Get-Content -Raw -Encoding UTF8 (Join-Path $PSScriptRoot '../Task/task_data.h')), '(?m)^#define\s+CAM_SAFETY_X1\s+(\d+)')
if (-not $centerMatch.Success) { throw '找不到安全区横向参考值。' }
$center = $centerMatch.Groups[1].Value
Add-Type -TypeDefinition @"
public static class TaskHomeSideRegression
{
    public static byte Evaluate(uint target_x, uint target_y, byte safe_zone_side_flag)
    {
        const uint CAM_SAFETY_X1 = $center;
        $decision
        return safe_zone_side_flag;
    }
}
"@
$cases = @(
    @(100, 200, 0, 1),
    @(500, 200, 0, 2),
    @(0, 0, 1, 1),
    @(0, 0, 2, 2),
    @(0, 0, 0, 0),
    @(500, 200, 1, 2),
    @(100, 200, 2, 1),
    @(0, 200, 2, 1),
    @(500, 0, 1, 2),
    @([int]$center, 200, 1, 2)
)
foreach ($case in $cases) {
    $actual = [TaskHomeSideRegression]::Evaluate($case[0], $case[1], $case[2])
    if ($actual -ne $case[3]) {
        throw "FAIL: x=$($case[0]) y=$($case[1]) previous=$($case[2]) expected=$($case[3]) actual=$actual"
    }
}
Write-Output "PASS: $($cases.Count) safety-zone side cases"
