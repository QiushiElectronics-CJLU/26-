/* 解析 USART6 摄像头协议，发布目标、三区物块计数、雷达和复位数据。 */
#include "Cam.h"
#include <ctype.h>
#include <stddef.h>
#include <string.h>
#include "My_Uart.h"
#include "../Task/task_data.h"

static uint16_t cam_positions[10U][CAM_POSITION_SIZE];
static uint8_t cam_position_flag[10U];
static uint16_t cam_judge;
static uint8_t cam_judge_flag;
static uint16_t cam_judge2;
static uint8_t cam_judge2_flag;
static uint16_t cam_judge_right;
static uint8_t cam_judge_regions_flag;
static uint8_t cam_reset;
static uint8_t cam_reset_flag;
static char cam_packet[UART_RX_PACKET_SIZE];
static volatile char cam_rx_packets[2U][UART_RX_PACKET_SIZE];
static volatile uint8_t cam_rx_write_idx;
static volatile uint8_t cam_rx_ready_flag;
static uint16_t cam_rx_byte_count;
static uint8_t cam_rx_state;

/* 摄像头接收状态：等待帧头。 */
#define CAM_RX_WAIT_START 0U
/* 摄像头接收状态：收集载荷并等待帧尾。 */
#define CAM_RX_COLLECT 1U
/* 保存九组视觉目标及一组雷达坐标。 */
#define CAM_TARGET_COUNT 10U
/* 雷达在坐标缓存中的索引。 */
#define CAM_RADAR_TARGET_IDX (CAM_TARGET_COUNT - 1U)
/* 判断值位于载荷的第十九项。 */
#define CAM_JUDGE_IDX 18U
/* 复位标志位于载荷的第二十二项。 */
#define CAM_RESET_IDX 21U
/* 第二个判断值位于载荷的第二十三项。 */
#define CAM_JUDGE2_IDX 22U
/* 区域二判断值位于载荷的第二十四项。 */
#define CAM_JUDGE_RIGHT_IDX 23U
/* 旧帧没有区域二，只发布旧接口数据。 */
#define CAM_LEGACY_FRAME_DATA_SIZE 23U

/**
 * @brief 原子读取同一帧的三区物块计数。
 * @param regions 接收左侧、右侧及中央区域的快照。
 * @return 一表示已复制并消费新帧，零表示缺帧或输出为空。
 */
uint8_t Cam_JudgeRegions_Take(Cam_JudgeRegions *regions)
{
    uint32_t irq_state;
    uint8_t taken_flag = 0U;

    /* 在同一临界区检查标志、复制三个区域并清除通知。 */
    if (regions == NULL) return 0U;
    irq_state = __get_PRIMASK();
    __disable_irq();
    if (cam_judge_regions_flag != 0U)
    {
        regions->left = cam_judge2;
        regions->right = cam_judge_right;
        regions->center = cam_judge;
        cam_judge_regions_flag = 0U;
        taken_flag = 1U;
    }
    __set_PRIMASK(irq_state);
    return taken_flag;
}

/**
 * @brief 从 USART6 接收一个字节，收到帧尾后交付完整文本。
 * @param byte 当前接收的字节。
 * @return 无。
 */
void Cam_ProcessByte(uint8_t byte)
{
    /* 帧头重新同步，已完成帧仍可由任务读取。 */
    if (byte == '[')
    {
        cam_rx_byte_count = 0U;
        cam_rx_state = CAM_RX_COLLECT;
        return;
    }
    if (cam_rx_state != CAM_RX_COLLECT) return;

    /* 完整帧以 NUL 结尾，交换缓冲区后接收下一帧。 */
    if (byte == ']')
    {
        cam_rx_packets[cam_rx_write_idx][cam_rx_byte_count] = '\0';
        cam_rx_write_idx ^= 1U;
        cam_rx_ready_flag = 1U;
        cam_rx_state = CAM_RX_WAIT_START;
        return;
    }

    /* 超长或含 NUL 的帧失效，等待下一帧头。 */
    if (cam_rx_byte_count >= sizeof(cam_packet) - 1U || byte == '\0')
    {
        cam_rx_state = CAM_RX_WAIT_START;
        return;
    }
    cam_rx_packets[cam_rx_write_idx][cam_rx_byte_count++] = (char)byte;
}

/**
 * @brief 在同一临界区消费完整包标志并受限复制串口文本。
 * @param 无。
 * @return 一表示取得完整且带终止符的文本，零表示未取得。
 */
static uint8_t Cam_CopyPacket(void)
{
    uint32_t irq_state;
    uint16_t byte_idx;
    uint8_t read_idx;
    uint8_t copied_flag = 0U;

    /* 禁止串口中断在检查标志与复制期间修改共享缓冲区。 */
    irq_state = __get_PRIMASK();
    __disable_irq();
    if (cam_rx_ready_flag != 0U)
    {
        read_idx = cam_rx_write_idx ^ 1U;
        cam_rx_ready_flag = 0U;
        for (byte_idx = 0U; byte_idx < sizeof(cam_packet); byte_idx++)
        {
            cam_packet[byte_idx] = cam_rx_packets[read_idx][byte_idx];
            if (cam_packet[byte_idx] == '\0')
            {
                copied_flag = 1U;
                break;
            }
        }
        cam_packet[sizeof(cam_packet) - 1U] = '\0';
    }
    __set_PRIMASK(irq_state);
    return copied_flag;
}

/**
 * @brief 严格解析帧内的二十三或二十四个非负整数。
 * @param packet 带终止符的私有文本。
 * @param values 暂存全部字段的数组。
 * @return 有效帧的字段数量，零表示字段、分隔符或范围无效。
 */
static uint8_t Cam_ParseFrame(const char *packet, uint16_t *values)
{
    uint8_t field_idx;
    uint8_t field_count;
    uint32_t value;
    const char *cursor = packet;

    /* 每项必须包含数字，拒绝空字段、符号、溢出与字段内杂字符。 */
    for (field_idx = 0U; field_idx < CAM_FRAME_DATA_SIZE; field_idx++)
    {
        while (isspace((unsigned char)*cursor)) cursor++;
        if (*cursor < '0' || *cursor > '9') return 0U;
        value = 0U;
        do
        {
            value = value * 10U + (uint32_t)(*cursor - '0');
            if (value > UINT16_MAX) return 0U;
            cursor++;
        } while (*cursor >= '0' && *cursor <= '9');
        values[field_idx] = (uint16_t)value;
        while (isspace((unsigned char)*cursor)) cursor++;
        if (*cursor == '\0') break;
        if (*cursor != ',' || field_idx + 1U == CAM_FRAME_DATA_SIZE) return 0U;
        cursor++;
    }
    /* 仅接收完整的新旧帧，异常状态限定为正常、脱困或复位。 */
    field_count = field_idx + 1U;
    if (field_count < CAM_LEGACY_FRAME_DATA_SIZE) return 0U;
    if (values[CAM_RESET_IDX] > CAM_STATUS_RESET) return 0U;

    /* 每个区域的每种颜色均最多四个，拒绝非法半字节数量。 */
    for (field_idx = 0U; field_idx < 16U; field_idx += 4U)
    {
        if (CAM_JUDGE_COUNT(values[CAM_JUDGE_IDX], field_idx) > CAM_JUDGE_MAX_COUNT) return 0U;
        if (CAM_JUDGE_COUNT(values[CAM_JUDGE2_IDX], field_idx) > CAM_JUDGE_MAX_COUNT) return 0U;
        if (field_count == CAM_FRAME_DATA_SIZE &&
            CAM_JUDGE_COUNT(values[CAM_JUDGE_RIGHT_IDX], field_idx) > CAM_JUDGE_MAX_COUNT) return 0U;
    }
    return field_count;
}

/**
 * @brief 发布有效数据或清除各字段的新数据通知。
 * @param values 已验证的字段。
 * @param field_count 已验证字段数量，零表示没有有效新帧。
 * @return 无。
 */
static void Cam_UpdateData(const uint16_t *values, uint8_t field_count)
{
    uint8_t target_idx;
    uint32_t irq_state;
    const uint16_t *position;
    uint8_t valid_flag;

    /* 缺帧或坏帧只清通知，保留各字段最近的有效值。 */
    irq_state = __get_PRIMASK();
    __disable_irq();
    if (field_count == 0U)
    {
        memset(cam_position_flag, 0, sizeof(cam_position_flag));
        cam_judge_flag = 0U;
        cam_reset_flag = 0U;
        cam_judge2_flag = 0U;
        cam_judge_regions_flag = 0U;
        __set_PRIMASK(irq_state);
        return;
    }

    /* 双零表示无目标，雷达还需满足场地边界。 */
    for (target_idx = 0U; target_idx < CAM_TARGET_COUNT; target_idx++)
    {
        position = &values[target_idx * CAM_POSITION_SIZE];
        if (target_idx == CAM_RADAR_TARGET_IDX)
            position = &values[CAM_JUDGE_IDX + 1U];
        valid_flag = (position[0] != 0U || position[1] != 0U) ? 1U : 0U;
        if (target_idx == CAM_RADAR_TARGET_IDX &&
            (position[0] > TASK_FIELD_SIZE_MM || position[1] > TASK_FIELD_SIZE_MM))
            valid_flag = 0U;
        if (valid_flag != 0U)
        {
            cam_positions[target_idx][0] = position[0];
            cam_positions[target_idx][1] = position[1];
        }
        cam_position_flag[target_idx] = valid_flag;
    }

    /* 判断值和异常状态允许为零，各自发布新数据通知。 */
    cam_judge = values[CAM_JUDGE_IDX];
    cam_reset = (uint8_t)values[CAM_RESET_IDX];
    cam_judge2 = values[CAM_JUDGE2_IDX];
    cam_judge_flag = 1U;
    cam_reset_flag = 1U;
    cam_judge2_flag = 1U;

    /* 完整三区帧才发布联合快照，旧帧不能沿用上次区域二。 */
    cam_judge_regions_flag = 0U;
    if (field_count == CAM_FRAME_DATA_SIZE)
    {
        cam_judge_right = values[CAM_JUDGE_RIGHT_IDX];
        cam_judge_regions_flag = 1U;
    }
    __set_PRIMASK(irq_state);
}

/**
 * @brief 原子复制指定目标的新坐标快照。
 * @param target_idx 私有目标索引。
 * @param position 接收两个坐标的数组。
 * @param consume_flag 一表示复制后清除通知，零表示保留通知。
 * @return 一表示已复制，零表示没有新数据或输出为空。
 */
static uint8_t Cam_CopyPosition(uint8_t target_idx, uint16_t *position, uint8_t consume_flag)
{
    uint32_t irq_state;
    uint8_t taken_flag = 0U;

    /* 在同一临界区内检查通知、复制坐标并按需清除通知。 */
    if (position == NULL) return 0U;
    irq_state = __get_PRIMASK();
    __disable_irq();
    if (cam_position_flag[target_idx] != 0U)
    {
        position[0] = cam_positions[target_idx][0];
        position[1] = cam_positions[target_idx][1];
        if (consume_flag != 0U)
            cam_position_flag[target_idx] = 0U;
        taken_flag = 1U;
    }
    __set_PRIMASK(irq_state);
    return taken_flag;
}

/**
 * @brief 原子消费指定目标的新坐标快照。
 * @param target_idx 私有目标索引。
 * @param position 接收两个坐标的数组。
 * @return 一表示已复制并清除通知，零表示没有新数据或输出为空。
 */
static uint8_t Cam_TakePosition(uint8_t target_idx, uint16_t *position)
{
    /* 目标原有消费者在取得坐标时清除通知。 */
    return Cam_CopyPosition(target_idx, position, 1U);
}

/**
 * @brief 兼容旧接口，消费新数据并返回是否存在非零目标。
 * @param target_idx 私有目标索引。
 * @return 一表示新帧内目标坐标非零，零表示无新数据或目标丢失。
 */
static uint8_t Cam_GetPositionFlag(uint8_t target_idx)
{
    uint16_t position[CAM_POSITION_SIZE];

    /* 与 Take 共享消费标志，避免同一目标被重复消费。 */
    return Cam_TakePosition(target_idx, position);
}

/**
 * @brief 唯一消费者读取并解析完整摄像头包，错误包保留有效数据。
 * @param 无。
 * @return 无。
 */
void Cam_ReadPositoion(void)
{
    uint16_t values[CAM_FRAME_DATA_SIZE];
    uint8_t field_count = 0U;

    /* 先复制到私有缓冲区，再在临界区外解析和校验。 */
    if (Cam_CopyPacket() != 0U)
        field_count = Cam_ParseFrame(cam_packet, values);
    Cam_UpdateData(values, field_count);
}

/**
 * @brief 原子清空全部摄像头数据及标志。
 * @param 无。
 * @return 无。
 */
void Cam_ClearData(void)
{
    uint32_t irq_state;

    /* 清空共享快照时禁止消费者或串口回调并发访问。 */
    irq_state = __get_PRIMASK();
    __disable_irq();
    memset(cam_positions, 0, sizeof(cam_positions));
    memset(cam_position_flag, 0, sizeof(cam_position_flag));
    cam_judge = 0U;
    cam_judge_flag = 0U;
    cam_judge2 = 0U;
    cam_judge_right = 0U;
    cam_judge_regions_flag = 0U;
    cam_judge2_flag = 0U;
    cam_reset = 0U;
    cam_reset_flag = 0U;
    __set_PRIMASK(irq_state);
}
/**
 * @brief 消费安全区新数据并判断目标是否存在。
 * @param 无。
 * @return 一表示非零目标新数据，零表示没有新目标。
 */
uint8_t Cam_SafeZone_GetFlag(void)
{
    /* 兼容旧的目标存在标志语义。 */
    return Cam_GetPositionFlag(0U);
}

/**
 * @brief 读取安全区最近保存的坐标。
 * @param 无。
 * @return 两元素坐标数组；跨上下文消费请改用 Take 接口。
 */
const uint16_t *Cam_SafeZone_GetData(void)
{
    /* 保留指针读取接口，供主循环内同步使用。 */
    return cam_positions[0U];
}

/**
 * @brief 原子取得安全区新坐标快照并清除标志。
 * @param position 接收横纵坐标的两元素数组。
 * @return 一表示已取得新快照，零表示没有新数据或参数为空。
 */
uint8_t Cam_SafeZone_Take(uint16_t position[CAM_POSITION_SIZE])
{
    /* 同一临界区内检查、复制和消费对应目标。 */
    return Cam_TakePosition(0U, position);
}
/**
 * @brief 消费绿色一号新数据并判断目标是否存在。
 * @param 无。
 * @return 一表示非零目标新数据，零表示没有新目标。
 */
uint8_t Cam_Green1_GetFlag(void)
{
    /* 兼容旧的目标存在标志语义。 */
    return Cam_GetPositionFlag(1U);
}

/**
 * @brief 读取绿色一号最近保存的坐标。
 * @param 无。
 * @return 两元素坐标数组；跨上下文消费请改用 Take 接口。
 */
const uint16_t *Cam_Green1_GetData(void)
{
    /* 保留指针读取接口，供主循环内同步使用。 */
    return cam_positions[1U];
}

/**
 * @brief 原子取得绿色一号新坐标快照并清除标志。
 * @param position 接收横纵坐标的两元素数组。
 * @return 一表示已取得新快照，零表示没有新数据或参数为空。
 */
uint8_t Cam_Green1_Take(uint16_t position[CAM_POSITION_SIZE])
{
    /* 同一临界区内检查、复制和消费对应目标。 */
    return Cam_TakePosition(1U, position);
}
/**
 * @brief 消费绿色二号新数据并判断目标是否存在。
 * @param 无。
 * @return 一表示非零目标新数据，零表示没有新目标。
 */
uint8_t Cam_Green2_GetFlag(void)
{
    /* 兼容旧的目标存在标志语义。 */
    return Cam_GetPositionFlag(2U);
}

/**
 * @brief 读取绿色二号最近保存的坐标。
 * @param 无。
 * @return 两元素坐标数组；跨上下文消费请改用 Take 接口。
 */
const uint16_t *Cam_Green2_GetData(void)
{
    /* 保留指针读取接口，供主循环内同步使用。 */
    return cam_positions[2U];
}

/**
 * @brief 原子取得绿色二号新坐标快照并清除标志。
 * @param position 接收横纵坐标的两元素数组。
 * @return 一表示已取得新快照，零表示没有新数据或参数为空。
 */
uint8_t Cam_Green2_Take(uint16_t position[CAM_POSITION_SIZE])
{
    /* 同一临界区内检查、复制和消费对应目标。 */
    return Cam_TakePosition(2U, position);
}
/**
 * @brief 消费绿色三号新数据并判断目标是否存在。
 * @param 无。
 * @return 一表示非零目标新数据，零表示没有新目标。
 */
uint8_t Cam_Green3_GetFlag(void)
{
    /* 兼容旧的目标存在标志语义。 */
    return Cam_GetPositionFlag(3U);
}

/**
 * @brief 读取绿色三号最近保存的坐标。
 * @param 无。
 * @return 两元素坐标数组；跨上下文消费请改用 Take 接口。
 */
const uint16_t *Cam_Green3_GetData(void)
{
    /* 保留指针读取接口，供主循环内同步使用。 */
    return cam_positions[3U];
}

/**
 * @brief 原子取得绿色三号新坐标快照并清除标志。
 * @param position 接收横纵坐标的两元素数组。
 * @return 一表示已取得新快照，零表示没有新数据或参数为空。
 */
uint8_t Cam_Green3_Take(uint16_t position[CAM_POSITION_SIZE])
{
    /* 同一临界区内检查、复制和消费对应目标。 */
    return Cam_TakePosition(3U, position);
}
/**
 * @brief 消费黑色一号新数据并判断目标是否存在。
 * @param 无。
 * @return 一表示非零目标新数据，零表示没有新目标。
 */
uint8_t Cam_Black1_GetFlag(void)
{
    /* 兼容旧的目标存在标志语义。 */
    return Cam_GetPositionFlag(4U);
}

/**
 * @brief 读取黑色一号最近保存的坐标。
 * @param 无。
 * @return 两元素坐标数组；跨上下文消费请改用 Take 接口。
 */
const uint16_t *Cam_Black1_GetData(void)
{
    /* 保留指针读取接口，供主循环内同步使用。 */
    return cam_positions[4U];
}

/**
 * @brief 原子取得黑色一号新坐标快照并清除标志。
 * @param position 接收横纵坐标的两元素数组。
 * @return 一表示已取得新快照，零表示没有新数据或参数为空。
 */
uint8_t Cam_Black1_Take(uint16_t position[CAM_POSITION_SIZE])
{
    /* 同一临界区内检查、复制和消费对应目标。 */
    return Cam_TakePosition(4U, position);
}
/**
 * @brief 消费黑色二号新数据并判断目标是否存在。
 * @param 无。
 * @return 一表示非零目标新数据，零表示没有新目标。
 */
uint8_t Cam_Black2_GetFlag(void)
{
    /* 兼容旧的目标存在标志语义。 */
    return Cam_GetPositionFlag(5U);
}

/**
 * @brief 读取黑色二号最近保存的坐标。
 * @param 无。
 * @return 两元素坐标数组；跨上下文消费请改用 Take 接口。
 */
const uint16_t *Cam_Black2_GetData(void)
{
    /* 保留指针读取接口，供主循环内同步使用。 */
    return cam_positions[5U];
}

/**
 * @brief 原子取得黑色二号新坐标快照并清除标志。
 * @param position 接收横纵坐标的两元素数组。
 * @return 一表示已取得新快照，零表示没有新数据或参数为空。
 */
uint8_t Cam_Black2_Take(uint16_t position[CAM_POSITION_SIZE])
{
    /* 同一临界区内检查、复制和消费对应目标。 */
    return Cam_TakePosition(5U, position);
}
/**
 * @brief 消费黑色三号新数据并判断目标是否存在。
 * @param 无。
 * @return 一表示非零目标新数据，零表示没有新目标。
 */
uint8_t Cam_Black3_GetFlag(void)
{
    /* 兼容旧的目标存在标志语义。 */
    return Cam_GetPositionFlag(6U);
}

/**
 * @brief 读取黑色三号最近保存的坐标。
 * @param 无。
 * @return 两元素坐标数组；跨上下文消费请改用 Take 接口。
 */
const uint16_t *Cam_Black3_GetData(void)
{
    /* 保留指针读取接口，供主循环内同步使用。 */
    return cam_positions[6U];
}

/**
 * @brief 原子取得黑色三号新坐标快照并清除标志。
 * @param position 接收横纵坐标的两元素数组。
 * @return 一表示已取得新快照，零表示没有新数据或参数为空。
 */
uint8_t Cam_Black3_Take(uint16_t position[CAM_POSITION_SIZE])
{
    /* 同一临界区内检查、复制和消费对应目标。 */
    return Cam_TakePosition(6U, position);
}
/**
 * @brief 消费橙色新数据并判断目标是否存在。
 * @param 无。
 * @return 一表示非零目标新数据，零表示没有新目标。
 */
uint8_t Cam_Orange_GetFlag(void)
{
    /* 兼容旧的目标存在标志语义。 */
    return Cam_GetPositionFlag(7U);
}

/**
 * @brief 读取橙色最近保存的坐标。
 * @param 无。
 * @return 两元素坐标数组；跨上下文消费请改用 Take 接口。
 */
const uint16_t *Cam_Orange_GetData(void)
{
    /* 保留指针读取接口，供主循环内同步使用。 */
    return cam_positions[7U];
}

/**
 * @brief 原子取得橙色新坐标快照并清除标志。
 * @param position 接收横纵坐标的两元素数组。
 * @return 一表示已取得新快照，零表示没有新数据或参数为空。
 */
uint8_t Cam_Orange_Take(uint16_t position[CAM_POSITION_SIZE])
{
    /* 同一临界区内检查、复制和消费对应目标。 */
    return Cam_TakePosition(7U, position);
}
/**
 * @brief 消费蓝色新数据并判断目标是否存在。
 * @param 无。
 * @return 一表示非零目标新数据，零表示没有新目标。
 */
uint8_t Cam_Blue_GetFlag(void)
{
    /* 兼容旧的目标存在标志语义。 */
    return Cam_GetPositionFlag(8U);
}

/**
 * @brief 读取蓝色最近保存的坐标。
 * @param 无。
 * @return 两元素坐标数组；跨上下文消费请改用 Take 接口。
 */
const uint16_t *Cam_Blue_GetData(void)
{
    /* 保留指针读取接口，供主循环内同步使用。 */
    return cam_positions[8U];
}

/**
 * @brief 原子取得蓝色新坐标快照并清除标志。
 * @param position 接收横纵坐标的两元素数组。
 * @return 一表示已取得新快照，零表示没有新数据或参数为空。
 */
uint8_t Cam_Blue_Take(uint16_t position[CAM_POSITION_SIZE])
{
    /* 同一临界区内检查、复制和消费对应目标。 */
    return Cam_TakePosition(8U, position);
}
/**
 * @brief 消费雷达新数据并判断目标是否存在。
 * @param 无。
 * @return 一表示非零目标新数据，零表示没有新目标。
 */
uint8_t Cam_Radar_GetFlag(void)
{
    /* 兼容旧的目标存在标志语义。 */
    return Cam_GetPositionFlag(CAM_RADAR_TARGET_IDX);
}

/**
 * @brief 读取雷达最近保存的坐标。
 * @param 无。
 * @return 两元素坐标数组；跨上下文消费请改用 Take 接口。
 */
const uint16_t *Cam_Radar_GetData(void)
{
    /* 保留指针读取接口，供主循环内同步使用。 */
    return cam_positions[CAM_RADAR_TARGET_IDX];
}

/**
 * @brief 原子取得雷达新坐标快照并清除标志。
 * @param position 接收横纵坐标的两元素数组。
 * @return 一表示已取得新快照，零表示没有新数据或参数为空。
 */
uint8_t Cam_Radar_Take(uint16_t position[CAM_POSITION_SIZE])
{
    /* 同一临界区内检查、复制和消费对应目标。 */
    return Cam_TakePosition(CAM_RADAR_TARGET_IDX, position);
}

/**
 * @brief 原子查看待消费的雷达坐标快照。
 * @param position 接收两个坐标的数组。
 * @return 一表示复制到有效坐标，零表示没有新数据或输出为空。
 */
uint8_t Cam_Radar_Peek(uint16_t position[CAM_POSITION_SIZE])
{
    /* 留下原有通知供位置控制状态消费。 */
    return Cam_CopyPosition(CAM_RADAR_TARGET_IDX, position, 0U);
}

/**
 * @brief 原子取得新的异常状态并清除新数据通知。
 * @param value 接收异常状态的地址，零为正常、一为脱困、二为复位。
 * @return 一表示取得新值，零表示无新数据或输出为空。
 */
uint8_t Cam_Reset_Take(uint8_t *value)
{
    uint32_t irq_state;
    uint8_t taken_flag = 0U;

    /* 同一临界区内检查通知、复制异常状态并清除通知。 */
    if (value == NULL) return 0U;
    irq_state = __get_PRIMASK();
    __disable_irq();
    if (cam_reset_flag != 0U)
    {
        *value = cam_reset;
        cam_reset_flag = 0U;
        taken_flag = 1U;
    }
    __set_PRIMASK(irq_state);
    return taken_flag;
}
/**
 * @brief 消费绿色一号兼容新数据并判断目标是否存在。
 * @param 无。
 * @return 一表示非零目标新数据，零表示没有新目标。
 */
uint8_t Cam_Green_GetFlag(void)
{
    /* 兼容旧的目标存在标志语义。 */
    return Cam_GetPositionFlag(1U);
}

/**
 * @brief 读取绿色一号兼容最近保存的坐标。
 * @param 无。
 * @return 两元素坐标数组；跨上下文消费请改用 Take 接口。
 */
const uint16_t *Cam_Green_GetData(void)
{
    /* 保留指针读取接口，供主循环内同步使用。 */
    return cam_positions[1U];
}

/**
 * @brief 原子取得绿色一号兼容新坐标快照并清除标志。
 * @param position 接收横纵坐标的两元素数组。
 * @return 一表示已取得新快照，零表示没有新数据或参数为空。
 */
uint8_t Cam_Green_Take(uint16_t position[CAM_POSITION_SIZE])
{
    /* 同一临界区内检查、复制和消费对应目标。 */
    return Cam_TakePosition(1U, position);
}
/**
 * @brief 消费黑色一号兼容新数据并判断目标是否存在。
 * @param 无。
 * @return 一表示非零目标新数据，零表示没有新目标。
 */
uint8_t Cam_Black_GetFlag(void)
{
    /* 兼容旧的目标存在标志语义。 */
    return Cam_GetPositionFlag(4U);
}

/**
 * @brief 读取黑色一号兼容最近保存的坐标。
 * @param 无。
 * @return 两元素坐标数组；跨上下文消费请改用 Take 接口。
 */
const uint16_t *Cam_Black_GetData(void)
{
    /* 保留指针读取接口，供主循环内同步使用。 */
    return cam_positions[4U];
}

/**
 * @brief 原子取得黑色一号兼容新坐标快照并清除标志。
 * @param position 接收横纵坐标的两元素数组。
 * @return 一表示已取得新快照，零表示没有新数据或参数为空。
 */
uint8_t Cam_Black_Take(uint16_t position[CAM_POSITION_SIZE])
{
    /* 同一临界区内检查、复制和消费对应目标。 */
    return Cam_TakePosition(4U, position);
}
/**
 * @brief 原子取得指定判断值并清除对应标志。
 * @param judge 保存判断值的地址。
 * @param judge_flag 对应的新数据标志地址。
 * @param value 接收判断编号的地址。
 * @return 一表示取得新编号，零表示无新数据或参数为空。
 */
static uint8_t Cam_TakeJudge(const uint16_t *judge, uint8_t *judge_flag, uint16_t *value)
{
    uint32_t irq_state;
    uint8_t taken_flag = 0U;

    /* 判断编号零同样属于有效新数据。 */
    if (value == NULL) return 0U;
    irq_state = __get_PRIMASK();
    __disable_irq();
    if (*judge_flag != 0U)
    {
        *value = *judge;
        *judge_flag = 0U;
        taken_flag = 1U;
    }
    __set_PRIMASK(irq_state);
    return taken_flag;
}

/**
 * @brief 原子取得原爪内判断值并清除标志。
 * @param value 接收判断值的地址。
 * @return 一表示取得新数据，零表示无新数据或参数为空。
 */
uint8_t Cam_Judge_Take(uint16_t *value)
{
    /* 消费第十九项对应的判断标志。 */
    return Cam_TakeJudge(&cam_judge, &cam_judge_flag, value);
}

/**
 * @brief 原子取得第二个爪内判断值并清除标志。
 * @param value 接收判断值的地址。
 * @return 一表示取得新数据，零表示无新数据或参数为空。
 */
uint8_t Cam_Judge2_Take(uint16_t *value)
{
    /* 消费第二十三项对应的判断标志。 */
    return Cam_TakeJudge(&cam_judge2, &cam_judge2_flag, value);
}

/**
 * @brief 消费爪内判断编号的新数据标志。
 * @param 无。
 * @return 一表示有新判断编号，零表示没有。
 */
uint8_t Cam_Judge_GetFlag(void)
{
    uint16_t value;

    /* 与原子 Take 共享同一判断标志。 */
    return Cam_Judge_Take(&value);
}

/**
 * @brief 读取最近保存的爪内判断编号。
 * @param 无。
 * @return 十六位颜色数量编码，每种颜色占四位。
 */
uint16_t Cam_Judge_GetData(void)
{
    /* 保留原判断编号读取接口。 */
    return cam_judge;
}

/**
 * @brief 使用原接口读取雷达坐标。
 * @param 无。
 * @return 两元素雷达坐标数组。
 */
const uint16_t *Cam_Current_GetData(void)
{
    /* 与新增雷达接口指向相同的最近坐标。 */
    return Cam_Radar_GetData();
}
