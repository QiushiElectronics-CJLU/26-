# 归一化反比例循迹补偿 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 用归一化反比例位置映射计算单侧补偿量，使系数控制曲线陡峭程度、最大补偿量控制最终幅值。

**Architecture:** `Line_CalculateSpeedDifference()` 以绝对偏移生成 0～1 的整数比例，再乘 `LINE_SPEED_DIFFERENCE_MAX`。中心位置直接返回零；最外侧位置自然得到最大补偿量，无需额外除零分支。

**Tech Stack:** C11、GCC 标准输入主机测试。

---

### Task 1: 替换为归一化反比例映射

**Files:**
- Modify: `Code/Line.c:163-190`
- Inspect unchanged: `Code/Line.h`
- Test target: `Code/Line.c`

- [ ] **Step 1: 运行失败测试**

```powershell
$lineNormalizedTestSource = @'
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
    static const int16_t offsets[] = {0, 1, 3, 5, 6, 7};
    static const int16_t expected[] = {0, 0, 0, 2, 5, 50};
    uint8_t index;
    for (index = 0U; index < 6U; index++)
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
$lineNormalizedTestSource | gcc -std=c11 -Wall -Wextra -Werror -I. -ICode -x c - -o "$env:TEMP\line_normalized_test.exe"
if ($LASTEXITCODE -eq 0) { & "$env:TEMP\line_normalized_test.exe"; exit $LASTEXITCODE }
exit $LASTEXITCODE
```

Expected: FAIL；旧公式在偏移 1 时返回 8，而归一化反比例曲线期望为 0。

- [ ] **Step 2: 替换补偿函数的非零计算逻辑**

在 `Line_CalculateSpeedDifference()` 顶部声明：

```c
int32_t denominator;
```

保留居中返回零，删除旧的最外侧直接返回和旧的上限比较分支，使用：

```c
    /* 将位置映射为 0～1 的反比例曲线，系数越大时中心补偿越小。 */
    denominator = (int32_t)location_abs +
                  (int32_t)LINE_SPEED_DIFFERENCE_COEFFICIENT *
                  (LINE_POSITION_MAX_ABS - location_abs);

    /* 先乘最大补偿量再除分母，得到映射后的单侧补偿量。 */
    return (int16_t)(((int32_t)LINE_SPEED_DIFFERENCE_MAX * location_abs) /
                     denominator);
```

函数完整保留 `@brief/@param/@return` 中文注释；`location_abs == 0` 时必须先返回零。

- [ ] **Step 3: 重新运行通过测试**

```powershell
$lineNormalizedTestSource = @'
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
    static const int16_t offsets[] = {0, 1, 3, 5, 6, 7};
    static const int16_t expected[] = {0, 0, 0, 2, 5, 50};
    uint8_t index;
    for (index = 0U; index < 6U; index++)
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
$lineNormalizedTestSource | gcc -std=c11 -Wall -Wextra -Werror -I. -ICode -x c - -o "$env:TEMP\line_normalized_test.exe"
if ($LASTEXITCODE -eq 0) { & "$env:TEMP\line_normalized_test.exe"; exit $LASTEXITCODE }
exit $LASTEXITCODE
```

Expected: 输出 `ok`。

- [ ] **Step 4: 轻量核对**

```powershell
git diff --check -- 'Code/Line.c' 'Code/Line.h'
git diff -- 'Code/Line.c' 'Code/Line.h'
```

Expected: 无格式错误；仅 `Code/Line.c` 的补偿函数变化，不运行完整 Keil 构建。
