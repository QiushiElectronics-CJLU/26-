/* 路径执行器：将 A* 格子路径转换为三个 PID 的底盘速度命令。 */
#ifndef NAV_EXECUTOR_H
#define NAV_EXECUTOR_H

#include <stdint.h>

/* 路径执行状态。 */
typedef enum
{
    NAV_EXECUTOR_RESULT_RUNNING = 0U, /* 路径仍在执行。 */
    NAV_EXECUTOR_RESULT_ARRIVED = 1U, /* 终点位置和航向均进入死区。 */
    NAV_EXECUTOR_RESULT_ERROR = 2U    /* 输入路径或位姿无效。 */
} NavExecutor_Result_t;

/* 执行器返回的车体坐标系速度命令。 */
typedef struct
{
    float body_x;
    float body_y;
    float angular;
} NavExecutor_Command_t;

/* 根据格子路径和雷达位姿更新 PID 并计算底盘速度。 */
NavExecutor_Result_t NavExecutor_Update(const uint8_t *path_cell_ids,
                                        uint8_t path_count,
                                        float radar_x_mm,
                                        float radar_y_mm,
                                        float yaw_deg,
                                        NavExecutor_Command_t *command);

#endif
