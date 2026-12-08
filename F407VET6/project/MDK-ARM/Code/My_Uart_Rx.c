/**
 * @file    My_Uart_Rx.c
 * @brief   串口接收数据包解析模块，识别 USART1 蓝牙命令。
 * @note    按字节解析串口接收数据，以 '[' 作为起始符，以 ']' 作为结束符。
 */

#include "My_Uart_Rx.h"

#include "Cam.h"
#include "imu_m0.h"
#include "../Task/pid_test.h"

static volatile Uart_RxBleCommand uart_rx_ble_command;

/* 蓝牙命令名缓存容量，包含 NUL 终止符。 */
#define UART_RX_BLE_NAME_SIZE 16U

/**
 * @brief 识别已经由串口接收状态机终止的蓝牙正文。
 * @param packet USART1 的完整包正文，含 NUL 终止符。
 * @return 已识别命令，格式错误或未知命令返回 UART_RX_BLE_NONE。
 */
static Uart_RxBleCommand Uart_RxDecodeBleCommand(const volatile char *packet)
{
    static const struct
    {
        const char *name;
        Uart_RxBleCommand command;
    } commands[] =
    {
        {"start", UART_RX_BLE_START},
        {"red", UART_RX_BLE_SIDE_LEFT},
        {"blue", UART_RX_BLE_SIDE_RIGHT},
        {"1", UART_RX_BLE_START_ZONE_1},
        {"2", UART_RX_BLE_START_ZONE_2},
        {"3", UART_RX_BLE_START_ZONE_3},
        {"4", UART_RX_BLE_START_ZONE_4},
        {"stop", UART_RX_BLE_STOP},
        {"free", UART_RX_BLE_FREE},
        {"open", UART_RX_BLE_OPEN},
        {"close", UART_RX_BLE_CLOSE}
    };
    char name[UART_RX_BLE_NAME_SIZE];
    size_t name_idx = 0U;
    size_t command_idx;

    /* 验证标签为 key，允许字段首尾有空格。 */
    while (*packet == ' ') packet++;
    if (packet[0] != 'k' || packet[1] != 'e' || packet[2] != 'y')
        return UART_RX_BLE_NONE;
    packet += 3;
    while (*packet == ' ') packet++;
    if (*packet != ',')
        return UART_RX_BLE_NONE;

    /* 只复制命令名，验证其后是包尾或唯一的可选事件字段。 */
    packet++;
    while (*packet == ' ') packet++;
    while (*packet != '\0' && *packet != ',' && *packet != ' ')
    {
        if (name_idx == sizeof(name) - 1U)
            return UART_RX_BLE_NONE;
        name[name_idx++] = *packet++;
    }
    name[name_idx] = '\0';
    while (*packet == ' ') packet++;
    if (*packet == ',')
    {
        while (*++packet != '\0')
        {
            if (*packet == ',')
                return UART_RX_BLE_NONE;
        }
    }
    if (*packet != '\0')
        return UART_RX_BLE_NONE;

    /* 按完整命令名匹配，未知命令不交给主循环。 */
    for (command_idx = 0U; command_idx < sizeof(commands) / sizeof(commands[0]); command_idx++)
    {
        if (strcmp(name, commands[command_idx].name) == 0)
            return commands[command_idx].command;
    }
    return UART_RX_BLE_NONE;
}

/**
 * @brief 在同一临界区取走 USART1 已识别的命令。
 * @param 无。
 * @return 最新命令，未收到或未识别时返回 UART_RX_BLE_NONE。
 */
Uart_RxBleCommand Uart_RxTakeBleCommand(void)
{
    Uart_RxBleCommand command = UART_RX_BLE_NONE;
    uint32_t primask;

    /* 读取并清除原接收标志，复用帧头撤销旧包的语义。 */
    primask = __get_PRIMASK();
    __disable_irq();
    if (Uart_GetRxFlag(&huart1) != 0U)
    {
        command = uart_rx_ble_command;
        uart_rx_ble_command = UART_RX_BLE_NONE;
    }
    __set_PRIMASK(primask);
    return command;
}

/**
 * @brief 分发串口接收字节到对应解析模块
 * @param huart 串口 HAL 句柄
 * @return 无
 */
void Uart_RxDispatch(UART_HandleTypeDef *huart)
{
    /* rxState: 0 等待帧，1 接收帧。 */
    static uint8_t rxState[UART_RX_UART_COUNT];
    /* rxPktIdx: 当前串口接收到 Uart_RxPacket 的字符下标。 */
    static uint8_t rxPktIdx[UART_RX_UART_COUNT];
    uint8_t uartIndex;
    uint8_t byte;

    uartIndex = Uart_GetUartIndex(huart);
    if (uartIndex >= UART_RX_UART_COUNT)
    {
        return;
    }

    byte = Uart_GetRxByte(uartIndex);
    Uart_RxData[uartIndex] = byte;

    /* M0 陀螺仪协议使用独立的逐字节解析器。 */
    if (huart == &huart5)
    {
        IMU_M0_ProcessByte(byte);
        return;
    }

    /* CAM 协议使用独立的 USART6 逐字节接收状态机。 */
    if (huart == &huart6)
    {
        Cam_ProcessByte(byte);
        return;
    }

    /* 蓝牙 USART1 使用 AI PID 换行协议，逐字节交给调试接收状态机。 */
//    if (huart == &huart1)
//    {
//        PID_Test_Bluetooth_Rx(byte);
//        return;
//    }

    if (rxState[uartIndex] == 0)
    {
        if (byte == '[')
        {
            /* 新帧开始即撤销旧完成标志，禁止消费者取得正在写入的半包。 */
            Uart_RxFlag[uartIndex] = 0U;
            rxState[uartIndex] = 1;
            rxPktIdx[uartIndex] = 0;
            Uart_RxPacket[uartIndex][0] = '\0';
        }
    }
    else
    {
        if (byte == ']')
        {
            /* 终止完整包并在发布完成标志前识别 USART1 命令。 */
            Uart_RxPacket[uartIndex][rxPktIdx[uartIndex]] = '\0';
            if (huart == &huart1)
                uart_rx_ble_command = Uart_RxDecodeBleCommand(Uart_RxPacket[uartIndex]);
            Uart_RxFlag[uartIndex] = 1U;
            rxState[uartIndex] = 0;
        }
        else if (byte == '[')
        {
            /* 重新同步帧头时同样丢弃旧完成状态。 */
            Uart_RxFlag[uartIndex] = 0U;
            rxPktIdx[uartIndex] = 0;
            Uart_RxPacket[uartIndex][0] = '\0';
        }
        else
        {
            if (rxPktIdx[uartIndex] < (uint8_t)(sizeof(Uart_RxPacket[uartIndex]) - 1U))
            {
                Uart_RxPacket[uartIndex][rxPktIdx[uartIndex]] = (char)byte;
                rxPktIdx[uartIndex]++;
                Uart_RxPacket[uartIndex][rxPktIdx[uartIndex]] = '\0';
            }
            else
            {
                /* 超长包无效，不能保留旧包的完成通知。 */
                Uart_RxFlag[uartIndex] = 0U;
                rxState[uartIndex] = 0;
                Uart_RxPacket[uartIndex][0] = '\0';
            }
        }
    }
}
