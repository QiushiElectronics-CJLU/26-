# 线性循迹补偿恢复 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 删除反比例补偿逻辑，恢复最大单侧补偿量为 50 的线性循迹差速。

**Architecture:** `Line_CalculateStraightSpeed()` 直接依据绝对偏移计算线性 `line_speed_dif`。不保留补偿函数、反比例系数宏或独立反比例上限宏；既有基础速度、方向和最终速度限幅继续生效。

**Tech Stack:** C11、GCC 标准输入主机测试。

---

### Task 1: 恢复线性单侧补偿

**Files:**
- Modify: `Code/Line.c:11,163-191`
- Inspect unchanged: `Code/Line.h`
- Test target: `Code/Line.c`

- [ ] **Step 1: 运行失败测试**

```powershell
$lineLinearTestSource = @'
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
    line_location = -1;
    Line_CalculateStraightSpeed();
    if ((line_speed_left != 81) || (line_speed_right != 95))
    {
        printf("linear output failed: %d/%d\n", line_speed_left, line_speed_right);
        return 1;
    }
    printf("ok\n");
    return 0;
}
'@
$lineLinearTestSource | gcc -std=c11 -Wall -Wextra -Werror -I. -ICode -x c - -o "$env:TEMP\line_linear_test.exe"
if ($LASTEXITCODE -eq 0) { & "$env:TEMP\line_linear_test.exe"; exit $LASTEXITCODE }
exit $LASTEXITCODE
```

Expected: FAIL；当前反比例逻辑在偏移 -1 时不产生线性 7 的单侧补偿，无法得到 81/95。

- [ ] **Step 2: 恢复线性宏和速度计算**

将两个反比例宏替换为：

```c
#define LINE_SPEED_DIFFERENCE (50) /* 偏离中心时单侧轮速相对基础速度的最大补偿量。 */
```

删除完整的 `Line_CalculateSpeedDifference()` 静态函数。在 `Line_CalculateStraightSpeed()` 中保留基础速度计算，使用：

```c
line_speed_dif = (LINE_SPEED_DIFFERENCE * location_abs) / LINE_POSITION_MAX_ABS;
```

- [ ] **Step 3: 重新运行通过测试**

```powershell
$lineLinearTestSource = @'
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
    line_location = -1;
    Line_CalculateStraightSpeed();
    if ((line_speed_left != 81) || (line_speed_right != 95))
    {
        printf("linear output failed: %d/%d\n", line_speed_left, line_speed_right);
        return 1;
    }
    printf("ok\n");
    return 0;
}
'@
$lineLinearTestSource | gcc -std=c11 -Wall -Wextra -Werror -I. -ICode -x c - -o "$env:TEMP\line_linear_test.exe"
if ($LASTEXITCODE -eq 0) { & "$env:TEMP\line_linear_test.exe"; exit $LASTEXITCODE }
exit $LASTEXITCODE
```

Expected: 输出 `ok`。

- [ ] **Step 4: 轻量核对**

```powershell
git diff --check -- 'Code/Line.c' 'Code/Line.h'
rg -n "LINE_SPEED_DIFFERENCE|Line_CalculateSpeedDifference|line_speed_dif =" 'Code/Line.c'
```

Expected: 无格式错误；只存在 `LINE_SPEED_DIFFERENCE (50)`，不存在 `Line_CalculateSpeedDifference()` 和反比例宏；不运行完整 Keil 构建。
