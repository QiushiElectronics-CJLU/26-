/* CAM 二十三及二十四字段协议回归测试，替代串口与中断寄存器。 */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef struct { uint8_t unused; } UART_HandleTypeDef;
static UART_HandleTypeDef huart1;
static UART_HandleTypeDef huart6;
static UART_HandleTypeDef huart5;
/* 使用真实串口缓存大小，替代外设头文件。 */
#define __USART_H__
#include "../Code/My_Uart.h"
volatile uint8_t Uart_RxData[UART_RX_UART_COUNT];
volatile uint8_t Uart_RxFlag[UART_RX_UART_COUNT];
volatile char Uart_RxPacket[UART_RX_UART_COUNT][UART_RX_PACKET_SIZE];
static uint8_t test_rx_byte;
static uint32_t irq_mask;
/* 测试替身仅提供接收字节及临界区操作。 */
#define Uart_GetUartIndex(uart) ((void)(uart), 5U)
#define Uart_GetRxByte(idx) ((void)(idx), test_rx_byte)
#define Uart_GetRxFlag(uart) ((void)(uart), 0U)
#define IMU_M0_H
#define IMU_M0_ProcessByte(byte) ((void)(byte))
#define __get_PRIMASK() (irq_mask)
#define __disable_irq() (irq_mask = 1U)
#define __set_PRIMASK(value) (irq_mask = (value))
#include "../Code/My_Uart_Rx.c"
#include "../Code/Cam.c"

/**
 * @brief 检查测试条件，失败时终止。
 * @param condition 预期条件。
 * @param message 失败说明。
 * @return 无。
 */
static void check(int condition, const char *message)
{
    /* 明确报告第一个失败断言。 */
    if (!condition) { puts(message); exit(1); }
}

/**
 * @brief 通过真实串口状态机输入字节串。
 * @param bytes 原始串口数据。
 * @return 无。
 */
static void feed_bytes(const char *bytes)
{
    /* 单字节输入与中断分发一致。 */
    while (*bytes != '\0')
    {
        test_rx_byte = (uint8_t)*bytes++;
        Uart_RxDispatch(&huart6);
    }
}

/**
 * @brief 通过串口分发向 CAM 提交带方括号的完整帧并执行任务解析。
 * @param packet 帧内文本载荷。
 * @return 无。
 */
static void feed(const char *packet)
{
    /* 模拟串口接收完整帧后执行解析任务。 */
    feed_bytes("[");
    feed_bytes(packet);
    feed_bytes("]");
    Cam_ReadPositoion();
    check(irq_mask == 0U, "FAIL: interrupt mask not restored");
}

/**
 * @brief 验证字段映射、兼容接口、原子消费和错误包保护。
 * @param 无。
 * @return 零表示通过，非零表示失败。
 */
int main(void)
{
    Cam_JudgeRegions regions;
    uint16_t region_judge;

    /* 独立的旧接口消费不影响同帧三区快照。 */
    feed("1,2,11,12,21,22,31,32,41,42,51,52,61,62,71,72,81,82,256,91,92,1,4096,16");
    check(Cam_Judge_Take(&region_judge) == 1U && region_judge == 256U, "FAIL: center legacy take");
    check(Cam_JudgeRegions_Take(NULL) == 0U, "FAIL: null regions output");
    irq_mask = 1U;
    check(Cam_JudgeRegions_Take(&regions) == 1U && irq_mask == 1U &&
          regions.left == 4096U && regions.right == 16U && regions.center == 256U,
          "FAIL: three-region field mapping or interrupt mask");
    irq_mask = 0U;
    check(Cam_JudgeRegions_Take(&regions) == 0U, "FAIL: three-region snapshot taken twice");
    feed("1,2,11,12,21,22,31,32,41,42,51,52,61,62,71,72,81,82,256,91,92,1,4096");
    check(Cam_JudgeRegions_Take(&regions) == 0U, "FAIL: legacy packet must not publish three regions");

    /* 区域三为绿块，第二十四项的蓝块必须保留在右侧。 */
    feed("1,2,11,12,21,22,31,32,41,42,51,52,61,62,71,72,81,82,256,91,92,0,0,4096");
    check(Cam_JudgeRegions_Take(&regions) == 1U &&
          regions.left == 0U && regions.right == 4096U && regions.center == 256U,
          "FAIL: right-side blue field");

    /* 每组坐标各不相同，避免字段错位被相同数据掩盖。 */
    feed("1,2,11,12,21,22,31,32,41,42,51,52,61,62,71,72,81,82,256,91,92,1,4096");
    check(Cam_Green_GetData()[0] == 11U && Cam_Black_GetData()[0] == 41U,
          "FAIL: new protocol field mapping");
    check(Cam_Current_GetData()[0] == 91U && Cam_Judge_GetData() == 256U,
          "FAIL: radar and judge mapping");
    {
        uint16_t xy[2];
        uint16_t judge_value;
        uint8_t reset;
        char oversized_packet[UART_RX_PACKET_SIZE + 20U];
        const char *bad_packets[] = {
            "1,2,99,12,21,22,31,32,41,42,51,52,61,62,71,72,81,82,256,91,93",
            "1,2,99,12,21,22,31,32,41,42,51,52,61,62,71,72,81,82,256,91,93,1",
            "1,2,99,12,21,22,31,32,41,42,51,52,61,62,71,72,81,82,256,91,93,1,0,0,0",
            "1,2,99,12,21,22,31,32,41,42,51,52,61,62,71,72,81,82,256,91,93,3,0",
            "1,2,11,,21,22,31,32,41,42,51,52,61,62,71,72,81,82,256,91,92,0,0",
            "1,2,11x,12,21,22,31,32,41,42,51,52,61,62,71,72,81,82,256,91,92,0,0",
            "1,2,-1,12,21,22,31,32,41,42,51,52,61,62,71,72,81,82,256,91,92,0,0",
            "1,2,65536,12,21,22,31,32,41,42,51,52,61,62,71,72,81,82,256,91,92,0,0",
            "1,2,11,12,21,22,31,32,41,42,51,52,61,62,71,72,81,82,5,91,92,0,0",
            "1,2,11,12,21,22,31,32,41,42,51,52,61,62,71,72,81,82,80,91,92,0,0",
            "1,2,11,12,21,22,31,32,41,42,51,52,61,62,71,72,81,82,1280,91,92,0,0",
            "1,2,11,12,21,22,31,32,41,42,51,52,61,62,71,72,81,82,20480,91,92,0,0",
            "1,2,99,12,21,22,31,32,41,42,51,52,61,62,71,72,81,82,0,91,93,0,5",
            "1,2,99,12,21,22,31,32,41,42,51,52,61,62,71,72,81,82,0,91,93,0,80",
            "1,2,99,12,21,22,31,32,41,42,51,52,61,62,71,72,81,82,0,91,93,0,1280",
            "1,2,99,12,21,22,31,32,41,42,51,52,61,62,71,72,81,82,0,91,93,0,20480",
            "1,2,99,12,21,22,31,32,41,42,51,52,61,62,71,72,81,82,0,91,93,0,65536",
            "1,2,99,12,21,22,31,32,41,42,51,52,61,62,71,72,81,82,256,91,93,0,0,80"
        };
        size_t packet_idx;
        /* 三组目标分别读取，消费互不影响，别名共享第一组。 */
        check(Cam_Green1_Take(xy) == 1U && xy[0] == 11U && xy[1] == 12U, "FAIL: green1");
        check(Cam_Green_GetFlag() == 0U, "FAIL: green alias consumption");
        check(Cam_Green2_Take(xy) == 1U && xy[0] == 21U && xy[1] == 22U, "FAIL: green2");
        check(Cam_Green3_Take(xy) == 1U && xy[0] == 31U && xy[1] == 32U, "FAIL: green3");
        check(Cam_Black1_Take(xy) == 1U && xy[0] == 41U, "FAIL: black1");
        check(Cam_Black2_Take(xy) == 1U && xy[0] == 51U, "FAIL: black2");
        check(Cam_Black3_Take(xy) == 1U && xy[0] == 61U, "FAIL: black3");
        check(Cam_SafeZone_Take(xy) == 1U && xy[0] == 1U, "FAIL: safe zone");
        check(Cam_Orange_Take(xy) == 1U && xy[0] == 71U, "FAIL: orange");
        check(Cam_Blue_Take(xy) == 1U && xy[0] == 81U, "FAIL: blue");
        check(Cam_Radar_Peek(NULL) == 0U, "FAIL: null radar preview");
        check(Cam_Radar_Peek(xy) == 1U && xy[0] == 91U && xy[1] == 92U, "FAIL: radar preview");
        check(Cam_Radar_Take(xy) == 1U && xy[0] == 91U && xy[1] == 92U, "FAIL: radar");
        check(Cam_Radar_Peek(xy) == 0U, "FAIL: radar preview after take");
        check(Cam_Judge_Take(&judge_value) == 1U && judge_value == 256U, "FAIL: judge take");
        /* 第二个判断值的通知独立，空指针不消费标志。 */
        check(Cam_Judge2_Take(NULL) == 0U, "FAIL: null judge2 output");
        irq_mask = 1U;
        check(Cam_Judge2_Take(&judge_value) == 1U && judge_value == 4096U && irq_mask == 1U,
              "FAIL: judge2 value, independent flag or interrupt mask");
        irq_mask = 0U;
        check(Cam_Judge2_Take(&judge_value) == 0U, "FAIL: judge2 flag taken twice");
        check(Cam_Green1_Take(xy) == 0U && Cam_Green1_Take(NULL) == 0U, "FAIL: empty take");
        /* 空指针不消费复位标志，原子读取后清除通知。 */
        check(Cam_Reset_Take(NULL) == 0U, "FAIL: null reset output");
        irq_mask = 1U;
        check(Cam_Reset_Take(&reset) == 1U && reset == 1U && irq_mask == 1U, "FAIL: reset field or interrupt mask");
        irq_mask = 0U;
        check(Cam_Reset_Take(&reset) == 0U, "FAIL: reset flag taken twice");
        /* 无效包不得覆盖有效数据，也不得重新置位已消费的标志。 */
        for (packet_idx = 0U; packet_idx < sizeof(bad_packets) / sizeof(bad_packets[0]); packet_idx++)
        {
            feed(bad_packets[packet_idx]);
            check(Cam_Green1_GetData()[0] == 11U && Cam_Radar_GetData()[1] == 92U,
                  "FAIL: invalid frame overwrote data");
            check(Cam_Green1_Take(xy) == 0U && Cam_Judge_Take(&judge_value) == 0U,
                  "FAIL: invalid frame set flag");
            check(Cam_Reset_Take(&reset) == 0U, "FAIL: invalid frame published reset");
            check(Cam_Judge_GetData() == 256U && Cam_Judge2_Take(&judge_value) == 0U,
                  "FAIL: invalid frame published judge data");
        }
        /* 复位值二与脱困值一在新旧帧中保持独立。 */
        feed("1,2,11,12,21,22,31,32,41,42,51,52,61,62,71,72,81,82,256,91,92,2,4096");
        check(Cam_Reset_Take(&reset) == 1U && reset == 2U, "FAIL: legacy restart value 2");
        feed("1,2,11,12,21,22,31,32,41,42,51,52,61,62,71,72,81,82,256,91,92,2,4096,16");
        check(Cam_Reset_Take(&reset) == 1U && reset == 2U, "FAIL: full frame restart value 2");
        /* 双零和越界坐标撤销待消费通知，并保留最近一次有效值。 */
        feed("1,2,11,12,21,22,31,32,41,42,51,52,61,62,71,72,81,82,256,91,92,1,4096");
        feed("0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0");
        check(Cam_Green1_Take(xy) == 0U && Cam_Green1_GetData()[0] == 11U, "FAIL: zero snapshot published");
        check(Cam_Radar_Take(xy) == 0U && Cam_Radar_GetData()[1] == 92U, "FAIL: zero radar published");
        check(Cam_Black_GetFlag() == 0U, "FAIL: zero presence flag");
        check(Cam_Judge_Take(&judge_value) == 1U && judge_value == 0U, "FAIL: zero judge");
        check(Cam_Judge2_Take(&judge_value) == 1U && judge_value == 0U, "FAIL: zero judge2");
        check(Cam_Reset_Take(&reset) == 1U && reset == 0U, "FAIL: zero reset value");
        /* 所有坐标最大值的整包超过旧缓存长度，仍必须完整解析。 */
        feed("65535,65535,65535,65535,65535,65535,65535,65535,65535,65535,65535,65535,65535,65535,65535,65535,65535,65535,17476,65535,65535,1,17476");
        check(Cam_Judge_GetData() == 0x4444U, "FAIL: four blocks per colour truncated");
        check(Cam_Judge2_Take(&judge_value) == 1U && judge_value == 0x4444U, "FAIL: maximum judge2");
        irq_mask = 1U;
        check(Cam_Radar_Take(xy) == 0U && irq_mask == 1U, "FAIL: out-of-range radar or nested critical section");
        irq_mask = 0U;
        feed("0,2,11,12,21,22,31,32,41,42,51,52,61,62,71,72,81,82,0,3000,0,0,0");
        check(Cam_Radar_Take(xy) == 1U && xy[0] == 3000U && xy[1] == 0U, "FAIL: radar boundary or single zero");
        check(Cam_SafeZone_Take(xy) == 1U && xy[0] == 0U && xy[1] == 2U, "FAIL: vision single zero");
        Cam_ReadPositoion();
        check(Cam_Green1_Take(xy) == 0U && Cam_Green1_GetData()[0] == 11U,
              "FAIL: missing frame must clear pending coordinates and keep last valid value");
        check(Cam_Judge_Take(&judge_value) == 0U, "FAIL: missing frame must clear pending judge");
        /* 下一帧未完成时，仍应能取得上一帧的完整快照。 */
        feed_bytes("[62, 396, 288, 120, 171, 118, 323, 118, 385, 142, 335, 155, 209, 130, 394, 122, 189, 115, 0, 0, 0, 0, 0]");
        check(Uart_RxFlag[5U] == 0U, "FAIL: CAM entered shared UART packet buffer");
        feed_bytes("[1,2,11,12,21,22,31,32,41,42,51,52,61,62,71,72,81,82,256,91,92,1,4096");
        Cam_ReadPositoion();
        check(Cam_Green1_Take(xy) == 1U && xy[0] == 288U && xy[1] == 120U,
              "FAIL: new header lost previous complete CAM frame");
        feed_bytes("]");
        Cam_ReadPositoion();
        check(Cam_Green1_GetData()[0] == 11U, "FAIL: UART frame not published after tail");
        feed_bytes("[65535,65535,65535,65535,65535,65535,65535,65535,65535,65535,65535,65535,65535,65535,65535,65535,65535,65535,17476,65535,65535,1,17476]");
        Cam_ReadPositoion();
        check(Cam_Radar_GetData()[1] == 92U && Cam_Radar_Take(xy) == 0U, "FAIL: UART out-of-range radar published");
        check(Cam_Green1_Take(xy) == 1U && xy[0] == 65535U, "FAIL: UART maximum frame flag");
        /* 超长包不得置完成标志，下一完整包必须恢复同步。 */
        memset(oversized_packet, '1', sizeof(oversized_packet));
        oversized_packet[0] = '[';
        oversized_packet[sizeof(oversized_packet) - 2U] = ']';
        oversized_packet[sizeof(oversized_packet) - 1U] = '\0';
        feed_bytes(oversized_packet);
        Cam_ReadPositoion();
        check(Cam_Green1_Take(xy) == 0U, "FAIL: UART oversized frame published");
        feed_bytes("[junk[1,2,11,12,21,22,31,32,41,42,51,52,61,62,71,72,81,82,256,91,92,1,4096]");
        Cam_ReadPositoion();
        check(Cam_Radar_GetData()[1] == 92U, "FAIL: UART resynchronization");
        Cam_ClearData();
        check(Cam_Green2_Take(xy) == 0U && Cam_Black3_GetData()[0] == 0U, "FAIL: clear data");
        check(Cam_Reset_Take(&reset) == 0U, "FAIL: clear reset flag");
        check(Cam_Judge2_Take(&judge_value) == 0U, "FAIL: clear judge2 flag");
    }
    puts("PASS: CAM 23/24 fields, three-region atomic take, reset, invalid and maximum frames");
    return 0;
}
