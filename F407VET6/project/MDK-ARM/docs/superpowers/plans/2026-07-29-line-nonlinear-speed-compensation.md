# 直线循迹非线性速度补偿 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 将直线循迹的单侧轮速补偿改为可由宏调节的反比例曲线，使小偏移修正柔和、外侧偏移修正快速增强。

**Architecture:** 保持 `Line` 模块的公开接口和现有状态机不变，在 `Code/Line.c` 内新增一个只负责计算补偿量的静态函数。`Line_CalculateStraightSpeed()` 继续计算基础降速和左右轮方向，只把原线性补偿表达式替换为该函数调用。

**Tech Stack:** C11、MinGW GCC 主机测试、Keil MDK-ARM 工程构建。

---

## 文件结构

- 修改：`Code/Line.c`——定义反比例系数宏、实现内部补偿函数并接入直线速度计算。
- 检查：`Code/Line.h`——确认无需新增公开接口，保持不变。
- 不修改：`tests/*.c`——遵守一次只处理 `Line.c/Line.h` 一对源码文件的约束；测试代码通过标准输入交给 GCC，不写入其他 `.c/.h` 文件。

### Task 1: 建立反比例补偿的失败测试

**Files:**
- Test target: `Code/Line.c`
- Inspect: `Code/Line.h`

- [ ] **Step 1: 运行期望的新补偿曲线测试**

在 PowerShell 中运行以下命令。测试直接包含真实的 `Code/Line.c`，并调用期望新增的内部函数：

```powershell
$lineCurveTestSource = @'
#include <stdint.h>
#include <stdio.h>

uint8_t Gray_GetDigital(uint8_t channel)
{
    (void)channel;
    return 0U;
}

float HWT101_GetYaw(void)
{
    return 0.0f;
}

#define __GRAY_H
#define __HWT101_H
#define __MY_UART_H
#include "Code/Line.c"

int main(void)
{
    static const int16_t offsets[] = {0, 1, 3, 5, 7};
    static const int16_t expected[] = {0, 3, 5, 8, 25};
    uint8_t index;

    for (index = 0U; index < 5U; index++)
    {
        if (Line_CalculateSpeedDifference(offsets[index]) != expected[index])
        {
            printf("offset %d failed\n", offsets[index]);
            return 1;
        }
    }

    printf("ok\n");
    return 0;
}
'@
$lineCurveTestSource | gcc -std=c11 -Werror=implicit-function-declaration -I. -ICode -x c - -o "$env:TEMP\line_speed_curve_test.exe"
if ($LASTEXITCODE -eq 0) {
    & "$env:TEMP\line_speed_curve_test.exe"
    exit $LASTEXITCODE
}
exit $LASTEXITCODE
```

Expected: FAIL，编译器报告 `Line_CalculateSpeedDifference` 尚未声明或链接时找不到该函数。该失败必须来自功能尚未实现，而不是测试代码拼写或包含路径错误。

### Task 2: 实现最小反比例补偿

**Files:**
- Modify: `Code/Line.c:11`
- Modify: `Code/Line.c:143-169`
- Inspect: `Code/Line.h`

- [ ] **Step 1: 将线性补偿宏改为反比例系数宏**

把原宏：

```c
#define LINE_SPEED_DIFFERENCE (25) /* 偏离中心时单侧轮速相对基础速度的最大补偿量。 */
```

替换为：

```c
#define LINE_SPEED_DIFFERENCE_COEFFICIENT (25) /* 反比例补偿系数，同时限定最外侧偏移时的最大单侧补偿量。 */
```

- [ ] **Step 2: 新增内部补偿计算函数**

在 `Line_LimitSpeed()` 后、`Line_CalculateStraightSpeed()` 前加入：

```c
/**
 * @brief 根据绝对偏移计算反比例单侧轮速补偿量。
 * @param location_abs 黑线位置的绝对偏移，范围为 0～LINE_POSITION_MAX_ABS。
 * @return 单侧轮速补偿量。
 */
static int16_t Line_CalculateSpeedDifference(int16_t location_abs)
{
    /* 黑线居中时不进行左右轮差速补偿。 */
    if (location_abs == 0)
    {
        return 0;
    }

    /* 偏移越靠近阵列外侧，分母越小，补偿量增长越快。 */
    return LINE_SPEED_DIFFERENCE_COEFFICIENT /
           (LINE_POSITION_MAX_ABS + 1 - location_abs);
}
```

- [ ] **Step 3: 在直线速度计算中调用新函数**

保留基础速度降低表达式，将原线性补偿表达式替换为：

```c
line_speed_dif = Line_CalculateSpeedDifference(location_abs);
```

- [ ] **Step 4: 重新运行 Task 1 的曲线测试**

```powershell
$lineCurveTestSource = @'
#include <stdint.h>
#include <stdio.h>

uint8_t Gray_GetDigital(uint8_t channel)
{
    (void)channel;
    return 0U;
}

float HWT101_GetYaw(void)
{
    return 0.0f;
}

#define __GRAY_H
#define __HWT101_H
#define __MY_UART_H
#include "Code/Line.c"

int main(void)
{
    static const int16_t offsets[] = {0, 1, 3, 5, 7};
    static const int16_t expected[] = {0, 3, 5, 8, 25};
    uint8_t index;

    for (index = 0U; index < 5U; index++)
    {
        if (Line_CalculateSpeedDifference(offsets[index]) != expected[index])
        {
            printf("offset %d failed\n", offsets[index]);
            return 1;
        }
    }

    printf("ok\n");
    return 0;
}
'@
$lineCurveTestSource | gcc -std=c11 -Werror=implicit-function-declaration -I. -ICode -x c - -o "$env:TEMP\line_speed_curve_test.exe"
if ($LASTEXITCODE -eq 0) {
    & "$env:TEMP\line_speed_curve_test.exe"
    exit $LASTEXITCODE
}
exit $LASTEXITCODE
```

Expected: 编译退出码为 0，程序输出 `ok`。

### Task 3: 验证左右轮完整输出与限幅

**Files:**
- Test target: `Code/Line.c`
- Inspect: `Code/Line.h`

- [ ] **Step 1: 运行直线模式左右轮速度测试**

```powershell
$lineOutputTestSource = @'
#include <stdint.h>
#include <stdio.h>

uint8_t Gray_GetDigital(uint8_t channel)
{
    (void)channel;
    return 0U;
}

float HWT101_GetYaw(void)
{
    return 0.0f;
}

#define __GRAY_H
#define __HWT101_H
#define __MY_UART_H
#include "Code/Line.c"

typedef struct
{
    int8_t location;
    int16_t left_speed;
    int16_t right_speed;
} LineSpeedCase_t;

int main(void)
{
    static const LineSpeedCase_t cases[] = {
        { 0, 90, 90},
        {-1, 85, 91},
        {-3, 77, 87},
        {-5, 68, 84},
        {-7, 50, 95},
        { 7, 95, 50}
    };
    uint8_t index;

    for (index = 0U; index < (uint8_t)(sizeof(cases) / sizeof(cases[0])); index++)
    {
        line_location = cases[index].location;
        Line_CalculateStraightSpeed();
        if ((line_speed_left != cases[index].left_speed) ||
            (line_speed_right != cases[index].right_speed))
        {
            printf("location %d: left=%d right=%d\n",
                   line_location, line_speed_left, line_speed_right);
            return 1;
        }
    }

    printf("ok\n");
    return 0;
}
'@
$lineOutputTestSource | gcc -std=c11 -I. -ICode -x c - -o "$env:TEMP\line_speed_output_test.exe"
if ($LASTEXITCODE -eq 0) {
    & "$env:TEMP\line_speed_output_test.exe"
    exit $LASTEXITCODE
}
exit $LASTEXITCODE
```

Expected: 编译退出码为 0，程序输出 `ok`。偏移 `-7` 时左轮计算值低于下限，因此最终限幅为 `50`；偏移方向反转时左右轮速度交换。

- [ ] **Step 2: 构建 Keil 工程**

```powershell
& 'D:\Academy\Keil\UV4\UV4.exe' -b 'project.uvprojx' -j0 -o "$env:TEMP\line_nonlinear_build.log"
Get-Content -Raw "$env:TEMP\line_nonlinear_build.log"
```

Expected: 构建日志包含 `0 Error(s)`；若工程原本存在警告，确认本次改动没有新增与 `Line.c` 有关的警告。

### Task 4: 核对改动范围

**Files:**
- Verify: `Code/Line.c`
- Verify unchanged: `Code/Line.h`

- [ ] **Step 1: 检查格式和源码差异**

```powershell
git diff --check -- 'Code/Line.c' 'Code/Line.h'
git diff -- 'Code/Line.c' 'Code/Line.h'
git status --short
```

Expected:

- `git diff --check` 无错误。
- `Code/Line.c` 保留用户已有的 `LINE_SPEED_BASE (90)`、`LINE_SPEED_REDUCTION (20)` 和补偿系数值 `25`。
- 新增差异仅涉及宏命名、反比例补偿函数和调用点。
- `Code/Line.h` 无需新增接口时保持不变。
- 工作区原有的 `main.c`、`Task.c`、`Task.h`、`Task_Communication.c` 改动保持原样。

- [ ] **Step 2: 不自动提交源码改动**

`Code/Line.c` 在本任务开始前已有用户未提交的速度参数调整，自动提交会把用户改动一并纳入提交。因此实现完成后保留工作区差异，交由用户决定何时提交。
