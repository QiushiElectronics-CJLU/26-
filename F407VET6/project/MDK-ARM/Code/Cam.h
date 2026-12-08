/* 摄像头协议接口，提供目标坐标、三区物块计数、雷达坐标及复位标志。 */
#ifndef __CAM_H
#define __CAM_H
#include <stdint.h>

/* 每组目标包含横纵两个坐标。 */
#define CAM_POSITION_SIZE 2U
/* 九组视觉坐标、三区判断值、雷达坐标及复位标志，共二十四项。 */
#define CAM_FRAME_DATA_SIZE 24U
/* 异常字段为零时表示正常。 */
#define CAM_STATUS_NORMAL 0U
/* 异常字段为一时请求小车主动脱困。 */
#define CAM_STATUS_STUCK 1U
/* 异常字段为二时请求执行复位流程。 */
#define CAM_STATUS_RESET 2U
/* 每种颜色占四位，分别记录零至四个物块。 */
#define CAM_JUDGE_COUNT_MASK 0x0FU
/* 每种颜色允许的最大物块数量。 */
#define CAM_JUDGE_MAX_COUNT 4U
/* 橙色数量位移。 */
#define CAM_JUDGE_ORANGE_SHIFT 0U
/* 黑色数量位移。 */
#define CAM_JUDGE_BLACK_SHIFT 4U
/* 绿色数量位移。 */
#define CAM_JUDGE_GREEN_SHIFT 8U
/* 蓝色数量位移。 */
#define CAM_JUDGE_BLUE_SHIFT 12U
/* 从十六位编码提取指定颜色数量。 */
#define CAM_JUDGE_COUNT(value, shift) (((uint16_t)(value) >> (shift)) & CAM_JUDGE_COUNT_MASK)

/* 同一帧的三个物块区域，每个值按颜色保存数量。 */
typedef struct
{
    uint16_t left;
    uint16_t right;
    uint16_t center;
} Cam_JudgeRegions;

// 原子取得三区判断快照并清除其新数据标志。
uint8_t Cam_JudgeRegions_Take(Cam_JudgeRegions *regions);

// 在 USART6 接收回调中逐字节收集摄像头文本帧。
void Cam_ProcessByte(uint8_t byte);
// 在任务中解析完整摄像头帧，无有效新帧时清除新数据通知。
void Cam_ReadPositoion(void);
// 清空全部摄像头数据与新数据标志。
void Cam_ClearData(void);
// 消费安全区新数据标志，取得有效新坐标时返回一。
uint8_t Cam_SafeZone_GetFlag(void);
// 读取安全区最近坐标；跨上下文读取应使用 Take。
const uint16_t *Cam_SafeZone_GetData(void);
// 原子取得安全区有效新坐标并清标志。
uint8_t Cam_SafeZone_Take(uint16_t position[CAM_POSITION_SIZE]);
// 消费绿色一号新数据标志，取得有效新坐标时返回一。
uint8_t Cam_Green1_GetFlag(void);
// 读取绿色一号最近坐标；跨上下文读取应使用 Take。
const uint16_t *Cam_Green1_GetData(void);
// 原子取得绿色一号有效新坐标并清标志。
uint8_t Cam_Green1_Take(uint16_t position[CAM_POSITION_SIZE]);
// 消费绿色二号新数据标志，取得有效新坐标时返回一。
uint8_t Cam_Green2_GetFlag(void);
// 读取绿色二号最近坐标；跨上下文读取应使用 Take。
const uint16_t *Cam_Green2_GetData(void);
// 原子取得绿色二号有效新坐标并清标志。
uint8_t Cam_Green2_Take(uint16_t position[CAM_POSITION_SIZE]);
// 消费绿色三号新数据标志，取得有效新坐标时返回一。
uint8_t Cam_Green3_GetFlag(void);
// 读取绿色三号最近坐标；跨上下文读取应使用 Take。
const uint16_t *Cam_Green3_GetData(void);
// 原子取得绿色三号有效新坐标并清标志。
uint8_t Cam_Green3_Take(uint16_t position[CAM_POSITION_SIZE]);
// 消费黑色一号新数据标志，取得有效新坐标时返回一。
uint8_t Cam_Black1_GetFlag(void);
// 读取黑色一号最近坐标；跨上下文读取应使用 Take。
const uint16_t *Cam_Black1_GetData(void);
// 原子取得黑色一号有效新坐标并清标志。
uint8_t Cam_Black1_Take(uint16_t position[CAM_POSITION_SIZE]);
// 消费黑色二号新数据标志，取得有效新坐标时返回一。
uint8_t Cam_Black2_GetFlag(void);
// 读取黑色二号最近坐标；跨上下文读取应使用 Take。
const uint16_t *Cam_Black2_GetData(void);
// 原子取得黑色二号有效新坐标并清标志。
uint8_t Cam_Black2_Take(uint16_t position[CAM_POSITION_SIZE]);
// 消费黑色三号新数据标志，取得有效新坐标时返回一。
uint8_t Cam_Black3_GetFlag(void);
// 读取黑色三号最近坐标；跨上下文读取应使用 Take。
const uint16_t *Cam_Black3_GetData(void);
// 原子取得黑色三号有效新坐标并清标志。
uint8_t Cam_Black3_Take(uint16_t position[CAM_POSITION_SIZE]);
// 消费橙色新数据标志，取得有效新坐标时返回一。
uint8_t Cam_Orange_GetFlag(void);
// 读取橙色最近坐标；跨上下文读取应使用 Take。
const uint16_t *Cam_Orange_GetData(void);
// 原子取得橙色有效新坐标并清标志。
uint8_t Cam_Orange_Take(uint16_t position[CAM_POSITION_SIZE]);
// 消费蓝色新数据标志，取得有效新坐标时返回一。
uint8_t Cam_Blue_GetFlag(void);
// 读取蓝色最近坐标；跨上下文读取应使用 Take。
const uint16_t *Cam_Blue_GetData(void);
// 原子取得蓝色有效新坐标并清标志。
uint8_t Cam_Blue_Take(uint16_t position[CAM_POSITION_SIZE]);
// 消费雷达新数据标志，取得有效新坐标时返回一。
uint8_t Cam_Radar_GetFlag(void);
// 读取雷达最近坐标；跨上下文读取应使用 Take。
const uint16_t *Cam_Radar_GetData(void);
// 原子取得雷达有效新坐标并清标志。
uint8_t Cam_Radar_Take(uint16_t position[CAM_POSITION_SIZE]);
// 原子查看待消费的雷达坐标，保留原消费者的新数据通知。
uint8_t Cam_Radar_Peek(uint16_t position[CAM_POSITION_SIZE]);
// 原子读取并消费第 22 项异常状态，零为正常、一为脱困、二为复位。
uint8_t Cam_Reset_Take(uint8_t *value);
// 消费绿色一号兼容新数据标志，取得有效新坐标时返回一。
uint8_t Cam_Green_GetFlag(void);
// 读取绿色一号兼容最近坐标；跨上下文读取应使用 Take。
const uint16_t *Cam_Green_GetData(void);
// 原子取得绿色一号兼容有效新坐标并清标志。
uint8_t Cam_Green_Take(uint16_t position[CAM_POSITION_SIZE]);
// 消费黑色一号兼容新数据标志，取得有效新坐标时返回一。
uint8_t Cam_Black_GetFlag(void);
// 读取黑色一号兼容最近坐标；跨上下文读取应使用 Take。
const uint16_t *Cam_Black_GetData(void);
// 原子取得黑色一号兼容有效新坐标并清标志。
uint8_t Cam_Black_Take(uint16_t position[CAM_POSITION_SIZE]);
// 消费爪内判断编号的新数据标志。
uint8_t Cam_Judge_GetFlag(void);
// 读取最近的爪内判断编号。
uint16_t Cam_Judge_GetData(void);
// 原子取得爪内判断编号并清标志。
uint8_t Cam_Judge_Take(uint16_t *value);
// 原子取得第 23 项判断值并独立清除其新数据标志。
uint8_t Cam_Judge2_Take(uint16_t *value);
// 兼容原雷达坐标读取接口，元素零为横坐标，元素一为纵坐标。
const uint16_t *Cam_Current_GetData(void);
#endif
