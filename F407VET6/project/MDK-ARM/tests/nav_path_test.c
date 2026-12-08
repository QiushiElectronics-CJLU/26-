/* 十乘十编号地图 A* 规划器的主机回归测试。 */
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "../Task/map.h"

/* 输出失败用例名称并终止当前测试。 */
#define TEST_CHECK(condition, name) \
    do \
    { \
        if (!(condition)) \
        { \
            printf("FAIL: %s\n", name); \
            return 1; \
        } \
    } while (0)

/* 路径缓冲区用于覆盖整张地图的最多 100 个格子。 */
#define TEST_PATH_CAPACITY (MAP_CELL_COUNT)

#if !defined(MAP_TEST_MODE)
/**
 * @brief 验证生产配置未填写目标时拒绝规划。
 * @param 无。
 * @return 配置保护检查通过时返回零，否则返回一。
 */
static int Test_ProductionConfigurationGuard(void)
{
    uint8_t path[TEST_PATH_CAPACITY];
    uint8_t path_count = 9U;

    /* 未编辑内部目标编号时不得使用猜测位置输出路径。 */
    TEST_CHECK(Map_Plan(150U, 150U, MAP_GOAL_SAFE_ZONE_A, path,
                        TEST_PATH_CAPACITY, &path_count) == MAP_RESULT_ERROR,
               "reject unconfigured production goal");
    TEST_CHECK(path_count == 0U, "clear count for unconfigured goal");
    return 0;
}
#else
/**
 * @brief 验证格子编号、障碍绕行、双目标和错误处理。
 * @param 无。
 * @return 全部检查通过时返回零，否则返回一。
 */
static int Test_NumberedGridPlanner(void)
{
    static const uint8_t blocked_ids[] =
    {
        0U, 1U, 11U, 21U, 45U, 54U, 56U, 65U
    };
    uint8_t path[TEST_PATH_CAPACITY];
    uint8_t unchanged_path[TEST_PATH_CAPACITY];
    uint8_t path_count = 0U;
    uint8_t path_idx;
    uint8_t obstacle_idx;

    /* ID 按行优先排列，ID 2 到 ID 3 是一格直线路径。 */
    TEST_CHECK(Map_Plan(750U, 150U, MAP_GOAL_SAFE_ZONE_A, path,
                        TEST_PATH_CAPACITY, &path_count) == MAP_RESULT_OK,
               "plan direct path by cell IDs");
    TEST_CHECK((path_count == 2U) && (path[0] == 2U) && (path[1] == 3U),
               "emit row-major start and goal IDs");

    /* 障碍 ID 21 挡住直线路径，规划结果应从其下方绕过。 */
    TEST_CHECK(Map_Plan(150U, 750U, MAP_GOAL_SAFE_ZONE_B, path,
                        TEST_PATH_CAPACITY, &path_count) == MAP_RESULT_OK,
               "route around configured obstacle");
    TEST_CHECK((path[0] == 20U) && (path[path_count - 1U] == 23U),
               "select second configured goal ID");
    TEST_CHECK(path_count == 6U, "return shortest detour path");
    for (path_idx = 0U; path_idx < path_count; path_idx++)
    {
        for (obstacle_idx = 0U;
             obstacle_idx < (uint8_t)(sizeof(blocked_ids) /
                                      sizeof(blocked_ids[0]));
             obstacle_idx++)
        {
            TEST_CHECK(path[path_idx] != blocked_ids[obstacle_idx],
                       "never include blocked cell IDs");
        }
        if (path_idx > 0U)
        {
            uint8_t previous_x;
            uint8_t previous_y;
            uint8_t current_x;
            uint8_t current_y;
            uint8_t delta_x;
            uint8_t delta_y;

            previous_x = (uint8_t)(path[path_idx - 1U] % MAP_COLS);
            previous_y = (uint8_t)(path[path_idx - 1U] / MAP_COLS);
            current_x = (uint8_t)(path[path_idx] % MAP_COLS);
            current_y = (uint8_t)(path[path_idx] / MAP_COLS);
            delta_x = (current_x > previous_x) ?
                      (uint8_t)(current_x - previous_x) :
                      (uint8_t)(previous_x - current_x);
            delta_y = (current_y > previous_y) ?
                      (uint8_t)(current_y - previous_y) :
                      (uint8_t)(previous_y - current_y);
            TEST_CHECK((uint8_t)(delta_x + delta_y) == 1U,
                       "consecutive path IDs are four-neighbor cells");
        }
    }

    /* 出发格即使在障碍编号表中，也只能作为路径首格离开。 */
    TEST_CHECK(Map_Plan(150U, 150U, MAP_GOAL_SAFE_ZONE_A, path,
                        TEST_PATH_CAPACITY, &path_count) == MAP_RESULT_OK,
               "leave blocked departure cell");
    TEST_CHECK((path[0] == 0U) && (path[1] == 10U),
               "blocked start exits through open neighbor");
    for (path_idx = 1U; path_idx < path_count; path_idx++)
    {
        TEST_CHECK(path[path_idx] != 0U,
                   "blocked departure cell is not re-entered");
    }

    /* 起点位于封闭区域时，规划器必须报告无路径且保留旧数组。 */
    memset(path, 0x3C, sizeof(path));
    memcpy(unchanged_path, path, sizeof(path));
    TEST_CHECK(Map_Plan(1650U, 1650U, MAP_GOAL_SAFE_ZONE_A, path,
                        TEST_PATH_CAPACITY, &path_count) == MAP_RESULT_ERROR,
               "report unreachable goal from isolated cell");
    TEST_CHECK(path_count == 0U, "clear count when no route exists");
    TEST_CHECK(memcmp(path, unchanged_path, sizeof(path)) == 0,
               "preserve path array when goal is unreachable");

    /* 错误输入、非法终点编号和容量不足不得写入结果数组。 */
    memset(path, 0x5A, sizeof(path));
    memcpy(unchanged_path, path, sizeof(path));
    path_count = 99U;
    TEST_CHECK(Map_Plan(3000U, 0U, MAP_GOAL_SAFE_ZONE_A, path,
                        TEST_PATH_CAPACITY, &path_count) == MAP_RESULT_ERROR,
               "reject radar coordinate outside field");
    TEST_CHECK(path_count == 0U, "clear count for invalid radar coordinate");
    TEST_CHECK(Map_Plan(150U, 150U, 2U, path,
                        TEST_PATH_CAPACITY, &path_count) == MAP_RESULT_ERROR,
               "reject invalid goal selector");
    TEST_CHECK(Map_Plan(750U, 150U, MAP_GOAL_SAFE_ZONE_A, path,
                        1U, &path_count) == MAP_RESULT_ERROR,
               "reject short path buffer");
    TEST_CHECK(path_count == 0U, "clear count after capacity error");
    TEST_CHECK(memcmp(path, unchanged_path, sizeof(path)) == 0,
               "preserve output buffer on errors");
    TEST_CHECK(Map_Plan(150U, 150U, MAP_GOAL_SAFE_ZONE_A, NULL,
                        TEST_PATH_CAPACITY, &path_count) == MAP_RESULT_ERROR,
               "reject null path buffer");
    TEST_CHECK(Map_Plan(150U, 150U, MAP_GOAL_SAFE_ZONE_A, path,
                        TEST_PATH_CAPACITY, NULL) == MAP_RESULT_ERROR,
               "reject null path count");
    return 0;
}
#endif

/**
 * @brief 运行编号地图规划器的主机回归测试。
 * @param 无。
 * @return 全部检查通过时返回零，否则返回一。
 */
int main(void)
{
#if !defined(MAP_TEST_MODE)
    if (Test_ProductionConfigurationGuard() != 0)
    {
        return 1;
    }
    printf("production map configuration guard passed\n");
#else
    if (Test_NumberedGridPlanner() != 0)
    {
        return 1;
    }
    printf("numbered grid A* planner tests passed\n");
#endif
    return 0;
}
