# 循迹反比例偏移公式 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 将单侧增幅改为 `s = k / (7 - now)`，并在最外侧偏移时使用独立最大补偿量。

**Architecture:** `Line_CalculateSpeedDifference()` 继续接收绝对偏移。中心返回零；最外侧先返回最大补偿以避免除零；其余偏移按新分母计算并继续受独立最大补偿量限制。

**Tech Stack:** C11、GCC 标准输入主机测试。

---

### Task 1: 替换反比例分母并处理最外侧偏移

**Files:**
- Modify: `Code/Line.c:163-184`
- Inspect unchanged: `Code/Line.h`
- Test target: `Code/Line.c`

- [ ] **Step 1: 运行失败测试**

```powershell
$lineFormulaTestSource = @'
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
    static const int16_t expected[] = {0, 1, 2, 5, 10, 100};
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
$lineFormulaTestSource | gcc -std=c11 -Wall -Wextra -Werror -I. -ICode -x c - -o "$env:TEMP\line_formula_test.exe"
if ($LASTEXITCODE -eq 0) { & "$env:TEMP\line_formula_test.exe"; exit $LASTEXITCODE }
exit $LASTEXITCODE
```

Expected: FAIL；当前分母为 `8 - now`，偏移 `5` 的结果为 `3`，而新公式期望为 `5`。

- [ ] **Step 2: 更新内部函数**

将 `Line_CalculateSpeedDifference()` 中计算原始补偿量前的逻辑更新为：

```c
    /* 最外侧偏移使用独立上限，避免分母为零。 */
    if (location_abs >= LINE_POSITION_MAX_ABS)
    {
        return LINE_SPEED_DIFFERENCE_MAX;
    }

    /* 按剩余偏移距离计算反比例补偿量。 */
    speed_difference = LINE_SPEED_DIFFERENCE_COEFFICIENT /
                       (LINE_POSITION_MAX_ABS - location_abs);
```

保留居中返回零、既有 `speed_difference > LINE_SPEED_DIFFERENCE_MAX` 限制和其余函数内容。

- [ ] **Step 3: 重新运行通过测试**

```powershell
$lineFormulaTestSource = @'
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
    static const int16_t expected[] = {0, 1, 2, 5, 10, 100};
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
$lineFormulaTestSource | gcc -std=c11 -Wall -Wextra -Werror -I. -ICode -x c - -o "$env:TEMP\line_formula_test.exe"
if ($LASTEXITCODE -eq 0) { & "$env:TEMP\line_formula_test.exe"; exit $LASTEXITCODE }
exit $LASTEXITCODE
```

Expected: 输出 `ok`。

- [ ] **Step 4: 轻量核对**

```powershell
git diff --check -- 'Code/Line.c' 'Code/Line.h'
git diff -- 'Code/Line.c' 'Code/Line.h'
```

Expected: 无格式错误；仅 `Code/Line.c` 的补偿函数变化，不运行完整 Keil 构建。
