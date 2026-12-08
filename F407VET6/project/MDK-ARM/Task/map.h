/* 地图模块：按格子编号管理场地并生成两个安全区的 A* 路径。 */
#ifndef MAP_H
#define MAP_H

#include <stdint.h>

/* 地图行数。 */
#define MAP_ROWS (10U)
/* 地图列数。 */
#define MAP_COLS (10U)
/* 每个格子的边长，单位毫米。 */
#define MAP_CELL_SIZE_MM (300U)
/* 地图格子总数，也是路径数组最大长度。 */
#define MAP_CELL_COUNT (100U)
/* 第一个安全区前方终点的选择编号。 */
#define MAP_GOAL_SAFE_ZONE_A (0U)
/* 第二个安全区前方终点的选择编号。 */
#define MAP_GOAL_SAFE_ZONE_B (1U)

/* 地图规划执行结果。 */
typedef enum
{
    MAP_RESULT_OK = 0U,    /* 规划成功。 */
    MAP_RESULT_ERROR = 1U  /* 参数错误、配置错误或无可行路径。 */
} Map_Result_t;

/* 地图坐标 X 向右、Y 向下；格子编号为 y_idx * 10 + x_idx，范围 0..99。 */
/* 雷达坐标有效范围为 0..2999 mm；每个格子的中心坐标为索引 * 300 + 150 mm。 */
/* 规划路径按起点到终点排列，包含起点和终点，数组元素为格子编号。 */
/* 障碍起点只允许作为路径首格离开；目标格必须可通行，失败时长度清零且不改路径数组。 */
/*
 * 完整使用流程（在任务层调用，本模块不直接控制底盘）：
 * 1. 用当前雷达坐标调用 Map_Plan 一次，把路径编号和长度保存到持续有效的数组。
 * 2. 每收到一帧新的雷达坐标和航向，调用 NavExecutor_Update(path, count, x, y, yaw, &command)。
 * 3. RUNNING 时由任务层把 command.body_x/body_y/angular 交给 Task_Motor_Flag；
 *    ARRIVED 或 ERROR 时由任务层调用 Task_Motor_Flag(0, 0, 0) 并结束本次路径。
 * 4. 不要每帧重新调用 Map_Plan；地图障碍配置改变或需要重新规划时才重新规划。
 * 5. 使用 NavExecutor_Update 前需配置 PID_radar_x/y 的增益、输出限幅和死区；
 *    执行器与其他任务不能同时更新共享的 PID_angle。
 *
 * 调用示意（任务层需包含 map.h/nav_executor.h，并把静态变量放在任务状态中）：
 *   static uint8_t path[MAP_CELL_COUNT];
 *   static uint8_t path_count;
 *   static uint8_t path_ready_flag;
 *   NavExecutor_Command_t command;
 *   NavExecutor_Result_t executor_result;
 *
 *   // 仅在收到一次路径启动请求时规划，安全区选择使用 A 或 B 常量。
 *   if ((path_start_flag != 0U) && (path_ready_flag == 0U))
 *   {
 *       path_start_flag = 0U;
 *       if (Map_Plan(radar_x_mm, radar_y_mm, MAP_GOAL_SAFE_ZONE_A,
 *                    path, MAP_CELL_COUNT, &path_count) == MAP_RESULT_OK)
 *       {
 *           path_ready_flag = 1U;
 *       }
 *       else
 *       {
 *           Task_Motor_Flag(0.0f, 0.0f, 0.0f);
 *       }
 *   }
 *
 *   // 只消费完整的新雷达帧；错误和到达都停车并清除本次路径状态。
 *   if ((path_ready_flag != 0U) && (radar_fresh_flag != 0U))
 *   {
 *       radar_fresh_flag = 0U;
 *       executor_result = NavExecutor_Update(path, path_count,
 *           radar_x_mm, radar_y_mm, yaw_deg, &command);
 *       if (executor_result == NAV_EXECUTOR_RESULT_RUNNING)
 *       {
 *           Task_Motor_Flag(command.body_x, command.body_y, command.angular);
 *       }
 *       else
 *       {
 *           Task_Motor_Flag(0.0f, 0.0f, 0.0f);
 *           path_ready_flag = 0U;
 *       }
 *   }
 */
/* 按雷达位置和选择的安全区规划并输出格子编号路径。 */
Map_Result_t Map_Plan(uint16_t radar_x_mm,
                      uint16_t radar_y_mm,
                      uint8_t goal_id,
                      uint8_t *path_cell_ids,
                      uint8_t path_capacity,
                      uint8_t *path_count);

#endif
