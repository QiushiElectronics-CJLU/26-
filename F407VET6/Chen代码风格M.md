# 嵌入式 C 模块代码风格手册（折中建议规范）

适用范围：`Cam`、`GraySensor`、`My_Uart_Rx`、`Task` 等模块。本手册只规定代码组织、命名、注释和数据流约定；不改变既有协议、硬件配置或接口语义。

## 1. 规范级别

- **必须**：各模块已经稳定采用或直接影响可维护性、接口一致性的共识。
- **推荐**：历史实现存在差异、可在维护时逐步统一的写法；新代码优先采用。

## 2. C/.h 模块结构

**必须**按“一对 `.c` / `.h` 文件”组织一个独立模块：头文件只公开宏、类型和外部接口，C 文件保存私有数据、私有宏及私有函数。

**必须**在每个 C 文件中按以下顺序组织内容：

1. 变量；
2. 宏定义；
3. 函数。

**推荐**将 `#include`、文件说明放在上述内容之前；同一分类内，先放私有内容、再放公开函数实现。只被本 C 文件使用的变量与函数使用 `static`，不放入头文件。

```c
/*
 * Cam.h：视觉坐标模块公开接口。
 * 职责：向任务层提供已完成解析的目标坐标快照。
 */
#ifndef CAM_H
#define CAM_H

#include <stddef.h>
#include <stdint.h>

#define CAM_AXIS_X  1U
#define CAM_AXIS_Y  2U

//解析已接收的视觉坐标包
void Cam_ReadXY(void);
//原子读取并消费一次新坐标快照
uint8_t Cam_TakeXY(uint16_t *x, uint16_t *y);

#endif
```

```c
/*
 * Cam.c：视觉坐标模块私有实现。
 * 职责：解析接收包、保存坐标，并向任务层交付一次性数据快照。
 */
#include "Cam.h"

/* 一、变量 */
static uint16_t cam_target_x;
static uint16_t cam_target_y;
static uint8_t cam_flag;

/* 二、宏定义 */
#define CAM_PACKET_TAG  "cam"
#define CAM_PACKET_MAX_LEN  64U  /* 私有文本包副本容量，包含结尾 NUL 字节 */

/* 三、函数 */
```

## 3. 中文注释与函数注释

**必须**使用 UTF-8 编码保存中文注释。每个模块**必须**有简短文件头说明，说明模块职责、数据来源或主要用途。

**必须**为函数定义使用 Doxygen 注释，完整保留 `@brief`、`@param`、`@return`；无参数或无返回值也要明确写“无”。函数声明处**必须**使用一句简短中文说明功能。

**必须**在函数内部每一个功能段前写一次中文注释，例如“检测完整帧”“解析字段”“保存结果”“更新标志”。不要为每一条显而易见的赋值重复注释。

```c
/**
 * @brief 原子读取并消费一次新坐标快照
 * @param x 用于接收 X 坐标的有效指针
 * @param y 用于接收 Y 坐标的有效指针
 * @return 1 表示成功取得新坐标；0 表示没有新坐标或参数无效
 */
uint8_t Cam_TakeXY(uint16_t *x, uint16_t *y)
{
    /* 拒绝无效输出指针 */
    if ((x == NULL) || (y == NULL))
    {
        return 0U;
    }

    /* 原子复制关联数据并消费本次通知 */
    EnterCritical();
    if (cam_flag == 0U)
    {
        ExitCritical();
        return 0U;
    }

    *x = cam_target_x;
    *y = cam_target_y;
    cam_flag = 0U;
    ExitCritical();
    return 1U;
}
```

## 4. 宏、函数与变量命名

**必须**为公开宏、公开类型和公开函数加模块前缀，例如 `CAM_`、`GRAYSENSOR_`、`MY_UART_RX_`、`Task_`。宏使用全大写加下划线；布尔/选择类宏使用 `0U`、`1U` 或已有项目约定的明确值。

**推荐**让函数名以动词开头并表达职责：`ProcessByte`（逐字节处理）、`ReadXY`（解析数据包）、`TakeXY`（原子读取并消费快照）、`GetData`（读取稳定数据）、`Task_Process`（任务消费）。

**必须**让数据和状态变量表达含义：

- 新数据通知使用 `*_flag`，如 `cam_flag`、`gray_data_flag`；
- 接收索引、计数器使用 `*_idx`、`*_count`；
- 状态机状态使用 `*_state`，状态枚举使用模块前缀；
- 已解析结果使用模块语义名称，如 `cam_target_x`、`gray_data.digital`；
- 私有模块变量**推荐**使用小写加下划线，并使用 `static` 限制可见性。

## 5. 逐字节帧状态机范式

对于串口中断、DMA 回调或轮询得到的原始字节流，**必须**采用“同步帧头 → 收集载荷 → 校验帧尾 → 保存结果”的状态机解析；不得假设一次收到的字节恰好是一帧。

**必须**在帧头异常或帧尾处理后回到同步状态。帧尾错误时静默丢弃本帧，不能更新旧数据，也不能置新数据标志。**推荐**将状态、索引和缓冲区设为模块私有变量。

```c
/**
 * @brief 逐字节解析灰度传感器二进制帧
 * @param byte 当前接收的原始字节
 * @return 无
 */
void GraySensor_ProcessByte(uint8_t byte)
{
    /* 根据当前状态同步、收集或校验帧数据 */
    switch (gs_state)
    {
    case GS_WAIT_HEAD:
        /* 等待帧头；异常字节直接丢弃并保持同步等待 */
        if (byte == GRAYSENSOR_FRAME_HEAD)
        {
            gs_idx = 0U;
            gs_state = GS_COLLECT;
        }
        break;

    case GS_COLLECT:
        /* 按顺序收集固定长度的载荷字节 */
        gs_buf[gs_idx++] = byte;
        if (gs_idx >= GRAYSENSOR_PAYLOAD_LEN)
        {
            gs_state = GS_WAIT_TAIL;
        }
        break;

    case GS_WAIT_TAIL:
        /* 无论帧尾是否正确都先恢复同步状态 */
        gs_state = GS_WAIT_HEAD;

        /* 仅在完整帧校验成功后保存数据并通知调用方 */
        if (byte == GRAYSENSOR_FRAME_TAIL)
        {
            gray_digital = gs_buf[0];
            gray_data_flag = 1U;
        }
        break;

    default:
        /* 状态异常时重新同步 */
        gs_state = GS_WAIT_HEAD;
        break;
    }
}
```

## 6. 完整包文本解析范式

对于 `My_Uart_Rx` 已通知“收到完整包”的文本协议，**必须**指定唯一的接收标志消费者。推荐由对应协议模块（例如 `Cam`）调用 `My_Uart_RxTakePacket()`：在临界区内检查完整包标志、受限复制至调用方的私有可写缓冲区、明确写入 NUL 终止符，然后清除/确认接收标志。该接口返回后，原始接收缓冲区不再参与本帧解析。

文本协议**必须**采用保留空字段的分割方式；不得使用会折叠连续分隔符的 `strtok` 解析需要验证空字段的协议。解析副本必须可写、已在容量内 NUL 结尾，并且必须严格验证字段数恰好为 3、每个字段非空；解析失败不得覆盖已保存的有效数据，也不得置模块新数据标志。

数值转换**必须**使用 `strtol` 或等价接口，并验证：无转换错误、尾字符已到字符串结尾、数值非负且处于目标类型范围内。不得使用 `atoi` 后直接赋给 `uint16_t`。使用下例时**必须**包含 `<string.h>`、`<stdlib.h>`、`<errno.h>` 与 `<stdint.h>`。

```c
#include <errno.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

/**
 * @brief 解析一帧视觉坐标文本包并保存坐标
 * @param 无
 * @return 无
 */
void Cam_ReadXY(void)
{
    char packet[CAM_PACKET_MAX_LEN];
    char *field[3];
    char *cursor;
    char *separator;
    char *end;
    uint8_t field_idx;
    long x_value;
    long y_value;

    /* 唯一消费方原子取得完整包副本，并在接口内确认接收标志 */
    if (My_Uart_RxTakePacket(packet, sizeof(packet)) == 0U)
    {
        return;
    }

    /* 手工查找分隔符，保留连续逗号产生的空字段 */
    cursor = packet;
    for (field_idx = 0U; field_idx < 3U; field_idx++)
    {
        field[field_idx] = cursor;
        separator = strchr(cursor, ',');

        /* 前两个字段必须各自以一个逗号结束 */
        if (field_idx < 2U)
        {
            if (separator == NULL)
            {
                return;
            }

            *separator = '\0';
            cursor = separator + 1;
        }
        /* 第三个字段后不得再有额外分隔符或字段 */
        else if (separator != NULL)
        {
            return;
        }
    }

    /* 严格确认恰好三个非空字段且标签正确 */
    if ((field[0][0] == '\0') || (field[1][0] == '\0') ||
        (field[2][0] == '\0') || (strcmp(field[0], "cam") != 0))
    {
        return;
    }

    /* 验证 X 字段的转换结果、尾字符和 uint16_t 范围 */
    errno = 0;
    x_value = strtol(field[1], &end, 10);
    if ((errno != 0) || (*end != '\0') || (x_value < 0L) || (x_value > UINT16_MAX))
    {
        return;
    }

    /* 验证 Y 字段的转换结果、尾字符和 uint16_t 范围 */
    errno = 0;
    y_value = strtol(field[2], &end, 10);
    if ((errno != 0) || (*end != '\0') || (y_value < 0L) || (y_value > UINT16_MAX))
    {
        return;
    }

    /* 在临界区内保存完整结果并发布一次性新数据通知 */
    EnterCritical();
    cam_target_x = (uint16_t)x_value;
    cam_target_y = (uint16_t)y_value;
    cam_flag = 1U;
    ExitCritical();
}
```

`My_Uart_RxTakePacket()` **必须**执行受限复制：目标容量小于等于 1 时失败；源包长度达到目标容量时失败；成功时复制有效字节并在 `packet[length]` 写入 `\0`。其清除接收标志的时点为“副本完整建立后、退出临界区前”。

## 7. 新数据标志与对外读取

**必须**只在“解析成功且已保存完整结果”后置 `*_flag = 1U`。当生产者可能在 ISR、DMA 回调或另一执行上下文中更新数据时，消费者**必须**使用一次性 `Take` 接口：在同一临界区内检查标志、复制全部关联数据、清除标志，再返回快照。这样不能出现“先 `GetFlag()`、再多次 Getter”的竞态。

只有生产者与消费者明确处于同一单线程、且不会被中断/回调重入时，**推荐**才使用普通 Getter 加标志；其他情况必须使用临界区或平台等价的原子同步机制。对外读取仍**必须**通过模块接口，不让外部直接访问私有变量。

```c
/**
 * @brief 原子读取并消费一次新坐标快照
 * @param x 用于接收 X 坐标的有效指针
 * @param y 用于接收 Y 坐标的有效指针
 * @return 1 表示成功取得新坐标；0 表示没有新坐标或参数无效
 */
uint8_t Cam_TakeXY(uint16_t *x, uint16_t *y)
{
    /* 拒绝无效输出指针 */
    if ((x == NULL) || (y == NULL))
    {
        return 0U;
    }

    /* 原子复制关联数据并消费本次通知 */
    EnterCritical();
    if (cam_flag == 0U)
    {
        ExitCritical();
        return 0U;
    }

    *x = cam_target_x;
    *y = cam_target_y;
    cam_flag = 0U;
    ExitCritical();
    return 1U;
}
```

## 8. 定时器与任务协作

**必须**让定时器中断/回调只完成轻量操作，例如递增计数或置 `task_*_flag`；协议解析、数据计算和执行动作由 `Task` 中的任务函数消费。

任务函数**必须**在确认标志后清零，再执行本次处理，避免同一周期被重复处理。跨 ISR/主循环的任务标志也**必须**由原子 Take 接口或临界区消费；`volatile` 只保证访问不被优化，不能替代原子性或完整数据快照。

```c
/**
 * @brief 定时器周期到达回调
 * @param 无
 * @return 无
 */
void Task_TimerTick(void)
{
    /* 通知主任务执行一次周期处理 */
    task_period_flag = 1U;
}

/**
 * @brief 消费周期任务标志并处理新坐标
 * @param 无
 * @return 无
 */
void Task_Process(void)
{
    uint16_t target_x;
    uint16_t target_y;

    /* 原子读取并消费周期任务通知 */
    if (Task_TakePeriodFlag() == 0U)
    {
        return;
    }

    /* 一次性取得同一时刻的完整坐标快照并执行任务 */
    if (Cam_TakeXY(&target_x, &target_y) != 0U)
    {
        Task_HandleTarget(target_x, target_y);
    }
}
```

## 9. 最小 `.c` / `.h` 模板

```c
/*
 * Xxx.h：Xxx 模块公开接口，UTF-8 编码。
 * 职责：声明原始输入处理和已解析数据快照读取接口。
 */
#ifndef XXX_H
#define XXX_H

#include <stddef.h>
#include <stdint.h>

#define XXX_VALUE_INVALID  0U

//处理一个原始接收字节
void Xxx_ProcessByte(uint8_t byte);
//原子读取并消费一次新数据快照
uint8_t Xxx_TakeValue(uint16_t *value);

#endif
```

```c
/*
 * Xxx.c：Xxx 模块私有实现，UTF-8 编码。
 * 职责：解析原始输入、保存完整结果，并原子交付新数据快照。
 */
#include "Xxx.h"

/* 一、变量 */
static uint16_t xxx_value;
static uint8_t xxx_flag;

/* 二、宏定义 */
#define XXX_FRAME_HEAD  0x75U

/* 三、函数 */
/**
 * @brief 原子读取并消费一次新数据快照
 * @param value 用于接收数据的有效指针
 * @return 1 表示取得新数据；0 表示没有新数据或参数无效
 */
uint8_t Xxx_TakeValue(uint16_t *value)
{
    /* 拒绝无效输出指针 */
    if (value == NULL)
    {
        return 0U;
    }

    /* 在临界区内复制数据并消费新数据通知 */
    EnterCritical();
    if (xxx_flag == 0U)
    {
        ExitCritical();
        return 0U;
    }

    *value = xxx_value;
    xxx_flag = 0U;
    ExitCritical();
    return 1U;
}
```

## 10. 标准数据流示例

下列流程适用于 `Cam` 的完整包解析和 `GraySensor` 的逐字节解析；区别仅在“接收”和“解析”的入口。

```text
串口接收（原始字节 / 完整文本包）
        ↓
模块解析（状态机 / 字段解析）
        ↓  仅成功帧
保存模块私有结果
        ↓
置 *_flag = 1U
        ↓
Task 周期检查或定时器通知后消费
        ↓
TakeData() / TakeXY() 在临界区复制完整快照并清零通知
        ↓
执行控制、计算或下一步任务
```

**必须**保持上述顺序：接收 → 解析 → 保存 → 置标志 → 读取 → 任务消费。跨执行上下文时，“读取”必须是原子 Take：复制完整快照与清除标志不可分开；任务不得绕过模块接口直接读取私有数据。

## 11. 提交前检查

- **必须**确认 `.c`、`.h` 的公开接口与私有实现边界清晰；
- **必须**确认中文注释为 UTF-8，函数定义含完整 Doxygen 字段；
- **必须**确认每个功能段有中文说明，成功解析后才置新数据标志；
- **必须**确认完整包由唯一消费者受限复制、NUL 终止并确认接收标志；
- **必须**确认跨 ISR/主循环的数据通过原子 Take 接口复制完整快照并清除标志；
- **推荐**在新增或修改模块时顺带将旧命名、返回值和注释风格向本手册靠拢，避免为统一格式进行无关重构。
