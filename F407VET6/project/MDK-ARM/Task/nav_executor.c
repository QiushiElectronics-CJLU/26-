/* 路径执行器：消费格子编号路径和单帧雷达位姿并生成车体速度。 */
#include "nav_executor.h"

#include <math.h>
#include <stddef.h>

#include "pid_data.h"

/* 地图边长、格子尺寸和角度换算常量。 */
/* 地图的行数与列数均为十格。 */
#define NAV_EXECUTOR_MAP_SIDE (10U)
/* 地图格子总数。 */
#define NAV_EXECUTOR_CELL_COUNT (100U)
/* 地图中每个格子的物理边长。 */
#define NAV_EXECUTOR_CELL_SIZE_MM (300.0f)
/* 格子中心相对左上角的偏移量。 */
#define NAV_EXECUTOR_HALF_CELL_MM (150.0f)
/* 圆周率，用于度数转换弧度。 */
#define NAV_EXECUTOR_PI (3.14159265358979323846f)
/* 角度转弧度的比例系数。 */
#define NAV_EXECUTOR_DEG_TO_RAD (NAV_EXECUTOR_PI / 180.0f)

/* 将 PID 的动态历史清零，避免更换目标时继承上一段状态。 */
static void NavExecutor_ResetPidHistory(PID_t *pid);
/* 依据相邻格子编号获取唯一的基数航向。 */
static float NavExecutor_GetHeading(uint8_t from_id, uint8_t to_id);
/* 将测量航向展开到最接近目标角度的等价值。 */
static float NavExecutor_GetNearestYaw(float yaw_deg, float target_deg);
/* 验证整条路径均由有效且四邻接的格子构成。 */
static uint8_t NavExecutor_IsPathValid(const uint8_t *path_cell_ids,
                                      uint8_t path_count);

/**
 * @brief 清除 PID 的积分、误差、微分和上次测量历史。
 * @param pid 待清理的 PID 控制器。
 * @return 无。
 */
static void NavExecutor_ResetPidHistory(PID_t *pid)
{
    pid->error_current = 0.0f;
    pid->error_past = 0.0f;
    pid->error_int = 0.0f;
    pid->dif_out = 0.0f;
    pid->actual_past = 0.0f;
    pid->out = 0.0f;
}

/**
 * @brief 按地图行优先坐标计算两个相邻格间的基数航向。
 * @param from_id 起始格编号。
 * @param to_id 相邻目标格编号。
 * @return 向右为零、向下为九十、向上为负九十、向左为一百八十度。
 */
static float NavExecutor_GetHeading(uint8_t from_id, uint8_t to_id)
{
    uint8_t from_x;
    uint8_t from_y;
    uint8_t to_x;
    uint8_t to_y;

    from_x = (uint8_t)(from_id % NAV_EXECUTOR_MAP_SIDE);
    from_y = (uint8_t)(from_id / NAV_EXECUTOR_MAP_SIDE);
    to_x = (uint8_t)(to_id % NAV_EXECUTOR_MAP_SIDE);
    to_y = (uint8_t)(to_id / NAV_EXECUTOR_MAP_SIDE);
    if (to_x > from_x)
    {
        return 0.0f;
    }
    if (to_x < from_x)
    {
        return 180.0f;
    }
    return (to_y > from_y) ? 90.0f : -90.0f;
}

/**
 * @brief 将测量航向换算为最接近指定目标的等价值。
 * @param yaw_deg 当前测量航向角。
 * @param target_deg 基数目标航向角。
 * @return 与测量角等价且最靠近目标角的航向。
 */
static float NavExecutor_GetNearestYaw(float yaw_deg, float target_deg)
{
    return yaw_deg +
           (360.0f * roundf((target_deg - yaw_deg) / 360.0f));
}

/**
 * @brief 检查路径编号范围并验证相邻项严格四邻接。
 * @param path_cell_ids 行优先路径编号数组。
 * @param path_count 路径中的格子数量。
 * @return 路径有效返回一，否则返回零。
 */
static uint8_t NavExecutor_IsPathValid(const uint8_t *path_cell_ids,
                                       uint8_t path_count)
{
    uint8_t path_idx;

    if ((path_cell_ids == NULL) || (path_count == 0U) ||
        (path_count > NAV_EXECUTOR_CELL_COUNT))
    {
        return 0U;
    }
    for (path_idx = 0U; path_idx < path_count; path_idx++)
    {
        uint8_t current_id;

        current_id = path_cell_ids[path_idx];
        if (current_id >= NAV_EXECUTOR_CELL_COUNT)
        {
            return 0U;
        }
        if (path_idx > 0U)
        {
            uint8_t previous_id;
            uint8_t previous_x;
            uint8_t previous_y;
            uint8_t current_x;
            uint8_t current_y;
            uint8_t delta_x;
            uint8_t delta_y;

            previous_id = path_cell_ids[path_idx - 1U];
            previous_x = (uint8_t)(previous_id % NAV_EXECUTOR_MAP_SIDE);
            previous_y = (uint8_t)(previous_id / NAV_EXECUTOR_MAP_SIDE);
            current_x = (uint8_t)(current_id % NAV_EXECUTOR_MAP_SIDE);
            current_y = (uint8_t)(current_id / NAV_EXECUTOR_MAP_SIDE);
            delta_x = (current_x > previous_x) ?
                      (uint8_t)(current_x - previous_x) :
                      (uint8_t)(previous_x - current_x);
            delta_y = (current_y > previous_y) ?
                      (uint8_t)(current_y - previous_y) :
                      (uint8_t)(previous_y - current_y);
            if ((uint8_t)(delta_x + delta_y) != 1U)
            {
                return 0U;
            }
        }
    }
    return 1U;
}

/**
 * @brief 根据当前雷达位姿推进格子路径并生成三个 PID 的速度命令。
 * @param path_cell_ids 从起点到终点排列的格子编号数组。
 * @param path_count 路径格子数量，范围为一至一百。
 * @param radar_x_mm 当前雷达地图 X 坐标，单位毫米。
 * @param radar_y_mm 当前雷达地图 Y 坐标，单位毫米。
 * @param yaw_deg 当前雷达航向角，单位度。
 * @param command 接收车体坐标系 X、Y 和角速度命令的结构体。
 * @return 路径运行中、终点到达或输入错误状态。
 */
NavExecutor_Result_t NavExecutor_Update(const uint8_t *path_cell_ids,
                                        uint8_t path_count,
                                        float radar_x_mm,
                                        float radar_y_mm,
                                        float yaw_deg,
                                        NavExecutor_Command_t *command)
{
    uint8_t current_x_idx;
    uint8_t current_y_idx;
    uint8_t current_id;
    uint8_t matched_idx = 0U;
    uint8_t matched_flag = 0U;
    uint8_t target_idx;
    uint8_t final_cell_flag;
    uint8_t path_idx;
    float target_x_mm;
    float target_y_mm;
    float heading_deg;
    float yaw_rad;
    float map_x_out;
    float map_y_out;
    NavExecutor_Result_t result;

    /* 错误结果的速度命令始终为零。 */
    if (command == NULL)
    {
        return NAV_EXECUTOR_RESULT_ERROR;
    }
    command->body_x = 0.0f;
    command->body_y = 0.0f;
    command->angular = 0.0f;

    /* 在访问 PID 对象前完整验证路径和本帧输入。 */
    if ((NavExecutor_IsPathValid(path_cell_ids, path_count) == 0U) ||
        (!isfinite(radar_x_mm)) || (!isfinite(radar_y_mm)) ||
        (!isfinite(yaw_deg)) || (radar_x_mm < 0.0f) ||
        (radar_y_mm < 0.0f) ||
        (radar_x_mm >= NAV_EXECUTOR_MAP_SIDE * NAV_EXECUTOR_CELL_SIZE_MM) ||
        (radar_y_mm >= NAV_EXECUTOR_MAP_SIDE * NAV_EXECUTOR_CELL_SIZE_MM))
    {
        return NAV_EXECUTOR_RESULT_ERROR;
    }

    /* 按雷达所在格查找路径中最靠后的匹配位置。 */
    current_x_idx = (uint8_t)(radar_x_mm / NAV_EXECUTOR_CELL_SIZE_MM);
    current_y_idx = (uint8_t)(radar_y_mm / NAV_EXECUTOR_CELL_SIZE_MM);
    current_id = (uint8_t)(current_y_idx * NAV_EXECUTOR_MAP_SIDE +
                           current_x_idx);
    for (path_idx = 0U; path_idx < path_count; path_idx++)
    {
        if (path_cell_ids[path_idx] == current_id)
        {
            matched_idx = path_idx;
            matched_flag = 1U;
        }
    }
    if (matched_flag == 0U)
    {
        return NAV_EXECUTOR_RESULT_ERROR;
    }

    /* 进入中间格立即瞄准下一格；终点则保持目标在终点中心。 */
    final_cell_flag = (matched_idx == (uint8_t)(path_count - 1U)) ? 1U : 0U;
    target_idx = final_cell_flag != 0U ? matched_idx :
                 (uint8_t)(matched_idx + 1U);
    target_x_mm = (float)(path_cell_ids[target_idx] %
                          NAV_EXECUTOR_MAP_SIDE) *
                  NAV_EXECUTOR_CELL_SIZE_MM + NAV_EXECUTOR_HALF_CELL_MM;
    target_y_mm = (float)(path_cell_ids[target_idx] /
                          NAV_EXECUTOR_MAP_SIDE) *
                  NAV_EXECUTOR_CELL_SIZE_MM + NAV_EXECUTOR_HALF_CELL_MM;

    /* 朝选中目标格前进；终点保持最后一段的进入方向。 */
    if (path_count == 1U)
    {
        heading_deg = 0.0f;
    }
    else if (matched_idx < (uint8_t)(path_count - 1U))
    {
        heading_deg = NavExecutor_GetHeading(path_cell_ids[matched_idx],
                                             path_cell_ids[matched_idx + 1U]);
    }
    else
    {
        heading_deg = NavExecutor_GetHeading(
            path_cell_ids[path_count - 2U], path_cell_ids[path_count - 1U]);
    }

    /* 目标变化时清理 PID 历史，再更新本帧测量和控制输出。 */
    if (PID_radar_x.target != target_x_mm)
    {
        NavExecutor_ResetPidHistory(&PID_radar_x);
        PID_radar_x.target = target_x_mm;
    }
    if (PID_radar_y.target != target_y_mm)
    {
        NavExecutor_ResetPidHistory(&PID_radar_y);
        PID_radar_y.target = target_y_mm;
    }
    if (PID_angle.target != heading_deg)
    {
        NavExecutor_ResetPidHistory(&PID_angle);
        PID_angle.target = heading_deg;
    }
    PID_radar_x.actual_current = radar_x_mm;
    PID_radar_y.actual_current = radar_y_mm;
    PID_angle.actual_current = NavExecutor_GetNearestYaw(yaw_deg, heading_deg);
    PID_Update(&PID_radar_x);
    PID_Update(&PID_radar_y);
    PID_Update(&PID_angle);

    /* 将地图坐标控制量旋转到车体坐标，并采用任务中既有角速度符号。 */
    yaw_rad = yaw_deg * NAV_EXECUTOR_DEG_TO_RAD;
    map_x_out = PID_radar_x.out;
    map_y_out = PID_radar_y.out;
    command->body_x = -map_x_out * sinf(yaw_rad) +
                      map_y_out * cosf(yaw_rad);
    command->body_y = map_x_out * cosf(yaw_rad) +
                      map_y_out * sinf(yaw_rad);
    command->angular = -PID_angle.out;

    /* 仅在终点且三个 PID 同帧均进入死区时报告到达。 */
    result = NAV_EXECUTOR_RESULT_RUNNING;
    if ((final_cell_flag != 0U) &&
        (PID_IsWithinDeadzone(&PID_radar_x) != 0U) &&
        (PID_IsWithinDeadzone(&PID_radar_y) != 0U) &&
        (PID_IsWithinDeadzone(&PID_angle) != 0U))
    {
        result = NAV_EXECUTOR_RESULT_ARRIVED;
    }
    return result;
}
