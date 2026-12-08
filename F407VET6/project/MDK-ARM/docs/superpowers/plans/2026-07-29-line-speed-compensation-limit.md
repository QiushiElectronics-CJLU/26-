# 循迹补偿系数与上限分离 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 将反比例补偿系数和单侧轮速补偿上限拆为独立宏。

**Architecture:** 保持 `Line_CalculateSpeedDifference()` 作为内部计算单元。它先用系数计算反比例原始补偿，再在返回前限制到独立最大值；直线速度、方向和最终电机速度限幅均不变。

**Tech Stack:** C11、GCC 标准输入主机测试。

---

### Task 1: 验证上限缺失并实现独立限幅

**Files:**
- Modify: `Code/Line.c:11,163-174`
- Inspect unchanged: `Code/Line.h`
- Test target: `Code/Line.c`

- [ ] **Step 1: 运行失败测试**

将以下测试源码通过 PowerShell 标准输入交给 GCC；它直接包含真实 `Code/Line.c`：

```powershell
$lineLimitTestSource = @'
#include <stdint.h>
#include <stdio.h>
uint8_t Gray_GetDigital(uint8_t channel) { (void)channel; return 0U; }
float HWT101_GetYaw(void) { return 0.0f; }
#define __GRAY_H
#define __HWT101_H
#define __MY_UART_H
#include "Code/Line.c"
int main(void)
{
    static const int16_t offsets[] = {0, 1, 3, 5, 7};
    static const int16_t expected[] = {0, 4, 6, 10, 25};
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
$lineLimitTestSource | gcc -std=c11 -Wall -Wextra -Werror -I. -ICode -x c - -o "$env:TEMP\line_speed_limit_test.exe"
if ($LASTEXITCODE -eq 0) { & "$env:TEMP\line_speed_limit_test.exe"; exit $LASTEXITCODE }
exit $LASTEXITCODE
```

Expected: FAIL；当前系数为 30 时，偏移 7 返回 30，尚未受独立上限 25 限制。

- [ ] **Step 2: 添加独立上限宏**

在现有系数宏后加入：

```c
#define LINE_SPEED_DIFFERENCE_MAX         (25) /* 单侧轮速补偿上限，限制反比例计算后的最大补偿量。 */
```

- [ ] **Step 3: 在内部函数中限制原始补偿量**

将整个函数替换为：

```c
/**
 * @brief 根据绝对偏移计算反比例单侧轮速补偿量。
 * @param location_abs 黑线位置的绝对偏移，范围为 0～LINE_POSITION_MAX_ABS。
 * @return 单侧轮速补偿量。
 */
static int16_t Line_CalculateSpeedDifference(int16_t location_abs)
{
    int16_t speed_difference;

    /* 黑线居中时不进行左右轮差速补偿。 */
    if (location_abs == 0)
    {
        return 0;
    }

    /* 偏移越靠近阵列外侧，分母越小，补偿量增长越快。 */
    speed_difference = LINE_SPEED_DIFFERENCE_COEFFICIENT /
                       (LINE_POSITION_MAX_ABS + 1 - location_abs);

    /* 独立限制单侧补偿量，避免系数调大后外侧差速过大。 */
    if (speed_difference > LINE_SPEED_DIFFERENCE_MAX)
    {
        return LINE_SPEED_DIFFERENCE_MAX;
    }

    return speed_difference;
}
```

- [ ] **Step 4: 重新运行通过测试**

```powershell
$lineLimitTestSource = @'
#include <stdint.h>
#include <stdio.h>
uint8_t Gray_GetDigital(uint8_t channel) { (void)channel; return 0U; }
float HWT101_GetYaw(void) { return 0.0f; }
#define __GRAY_H
#define __HWT101_H
#define __MY_UART_H
#include "Code/Line.c"
int main(void)
{
    static const int16_t offsets[] = {0, 1, 3, 5, 7};
    static const int16_t expected[] = {0, 4, 6, 10, 25};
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
$lineLimitTestSource | gcc -std=c11 -Wall -Wextra -Werror -I. -ICode -x c - -o "$env:TEMP\line_speed_limit_test.exe"
if ($LASTEXITCODE -eq 0) { & "$env:TEMP\line_speed_limit_test.exe"; exit $LASTEXITCODE }
exit $LASTEXITCODE
```

Expected: 输出 `ok`；偏移 `0、1、3、5、7` 分别返回 `0、4、6、10、25`。

- [ ] **Step 5: 轻量核对**

```powershell
git diff --check -- 'Code/Line.c' 'Code/Line.h'
git diff -- 'Code/Line.c' 'Code/Line.h'
```

Expected: 无格式错误；仅 `Code/Line.c` 新增独立上限宏和内部限幅逻辑。按用户要求不运行完整 Keil 构建，也不修改测试文件。
