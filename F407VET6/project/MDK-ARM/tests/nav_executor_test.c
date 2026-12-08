/* 格子路径执行器的主机回归测试。 */
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "../Code/PID.h"
#include "../Task/nav_executor.h"

/* 测试用 PID 全局对象由测试程序提供，PID_Update 使用项目真实实现。 */
PID_t PID_radar_x;
PID_t PID_radar_y;
PID_t PID_angle;

/* 输出失败项并终止当前测试函数。 */
#define TEST_CHECK(condition, name) \
    do \
    { \
        if (!(condition)) \
        { \
            printf("FAIL: %s\n", name); \
            return 1; \
        } \
    } while (0)

/* 将三个控制器设为可验证的单位比例控制器。 */
/**
 * @brief 初始化三个假 PID 控制器用于路径执行器测试。
 * @param 无。
 * @return 无。
 */
static void Test_ResetPids(void)
{
    memset(&PID_radar_x, 0, sizeof(PID_radar_x));
    memset(&PID_radar_y, 0, sizeof(PID_radar_y));
    memset(&PID_angle, 0, sizeof(PID_angle));
    PID_radar_x.kp = 1.0f;
    PID_radar_y.kp = 1.0f;
    PID_angle.kp = 1.0f;
    PID_radar_x.mode_p = PID_PMODE_ENABLE;
    PID_radar_y.mode_p = PID_PMODE_ENABLE;
    PID_angle.mode_p = PID_PMODE_ENABLE;
    PID_radar_x.out_deadzone = 0.01f;
    PID_radar_y.out_deadzone = 0.01f;
    PID_angle.out_deadzone = 0.01f;
    PID_radar_x.outmax = 1000.0f;
    PID_radar_x.outmin = -1000.0f;
    PID_radar_y.outmax = 1000.0f;
    PID_radar_y.outmin = -1000.0f;
    PID_angle.outmax = 360.0f;
    PID_angle.outmin = -360.0f;
}

/**
 * @brief 检查下一格中心目标与最终格三 PID 同帧到位。
 * @param 无。
 * @return 检查通过返回零，否则返回一。
 */
static int Test_FinalArrival(void)
{
    const uint8_t path[] = {1U, 2U};
    NavExecutor_Command_t command;

    Test_ResetPids();
    TEST_CHECK(NavExecutor_Update(path, 2U, 450.0f, 150.0f, 0.0f,
                                 &command) == NAV_EXECUTOR_RESULT_RUNNING,
               "start route remains running");
    TEST_CHECK((PID_radar_x.target == 750.0f) &&
               (PID_radar_y.target == 150.0f),
               "target next cell center");
    TEST_CHECK(NavExecutor_Update(path, 2U, 751.0f, 150.0f, 0.0f,
                                 &command) == NAV_EXECUTOR_RESULT_RUNNING,
               "final arrival waits for X position deadzone");
    TEST_CHECK(NavExecutor_Update(path, 2U, 750.0f, 150.0f, 10.0f,
                                 &command) == NAV_EXECUTOR_RESULT_RUNNING,
               "final arrival waits for angle deadzone");
    TEST_CHECK(NavExecutor_Update(path, 2U, 750.0f, 150.0f, 0.0f,
                                 &command) == NAV_EXECUTOR_RESULT_ARRIVED,
               "arrive when all three final PIDs enter deadzone");
    return 0;
}

/**
 * @brief 检查单格路径使用零度目标并可在当前格完成。
 * @param 无。
 * @return 检查通过返回零，否则返回一。
 */
static int Test_SingleCellPath(void)
{
    const uint8_t path[] = {55U};
    NavExecutor_Command_t command;

    Test_ResetPids();
    TEST_CHECK(NavExecutor_Update(path, 1U, 1650.0f, 1650.0f, 0.0f,
                                 &command) == NAV_EXECUTOR_RESULT_ARRIVED,
               "single cell route arrives at its center");
    TEST_CHECK(PID_angle.target == 0.0f,
               "single cell route uses zero degree heading");
    return 0;
}

/**
 * @brief 检查跳过路径帧时按最远匹配格推进目标。
 * @param 无。
 * @return 检查通过返回零，否则返回一。
 */
static int Test_SkippedCellProgression(void)
{
    const uint8_t path[] = {10U, 11U, 12U, 22U};
    NavExecutor_Command_t command;

    Test_ResetPids();
    TEST_CHECK(NavExecutor_Update(path, 4U, 750.0f, 750.0f, 0.0f,
                                 &command) == NAV_EXECUTOR_RESULT_RUNNING,
               "skipped frame remains running");
    TEST_CHECK((PID_radar_x.target == 750.0f) &&
               (PID_radar_y.target == 750.0f),
               "skipped ahead cell selects following target");
    TEST_CHECK(PID_angle.target == 90.0f,
               "southbound segment selects 90 degree heading");
    return 0;
}

/**
 * @brief 检查进入中间格后立即将目标切换到下一格中心。
 * @param 无。
 * @return 检查通过返回零，否则返回一。
 */
static int Test_IntermediateProgression(void)
{
    const uint8_t path[] = {1U, 2U, 3U};
    NavExecutor_Command_t command;

    Test_ResetPids();
    TEST_CHECK(NavExecutor_Update(path, 3U, 750.0f, 150.0f, 0.0f,
                                 &command) == NAV_EXECUTOR_RESULT_RUNNING,
               "entered intermediate cell remains running");
    TEST_CHECK((PID_radar_x.target == 1050.0f) &&
               (PID_radar_y.target == 150.0f),
               "intermediate entry advances target immediately");
    return 0;
}

/**
 * @brief 检查地图坐标控制量按当前航向旋转到车体坐标。
 * @param 无。
 * @return 检查通过返回零，否则返回一。
 */
static int Test_BodyFrameConversion(void)
{
    const uint8_t path[] = {1U, 2U};
    NavExecutor_Command_t command;

    Test_ResetPids();
    (void)NavExecutor_Update(path, 2U, 450.0f, 150.0f, 0.0f, &command);
    TEST_CHECK((fabsf(command.body_x) < 0.01f) &&
               (fabsf(command.body_y - 300.0f) < 0.01f),
               "rotate map X output at zero yaw");
    Test_ResetPids();
    (void)NavExecutor_Update(path, 2U, 450.0f, 150.0f, 90.0f, &command);
    TEST_CHECK((fabsf(command.body_x + 300.0f) < 0.01f) &&
               (fabsf(command.body_y) < 0.01f),
               "rotate map X output at ninety degree yaw");
    return 0;
}

/**
 * @brief 检查四方向航向选择及角度跨界处理。
 * @param 无。
 * @return 检查通过返回零，否则返回一。
 */
static int Test_CardinalHeadings(void)
{
    const uint8_t east_path[] = {44U, 45U};
    const uint8_t west_path[] = {45U, 44U};
    const uint8_t south_path[] = {44U, 54U};
    const uint8_t north_path[] = {54U, 44U};
    NavExecutor_Command_t command;

    Test_ResetPids();
    (void)NavExecutor_Update(east_path, 2U, 1350.0f, 1350.0f, 0.0f,
                             &command);
    TEST_CHECK(PID_angle.target == 0.0f, "east heading is zero");
    (void)NavExecutor_Update(west_path, 2U, 1650.0f, 1350.0f, 0.0f,
                             &command);
    TEST_CHECK(PID_angle.target == 180.0f, "west heading is 180");
    (void)NavExecutor_Update(south_path, 2U, 1350.0f, 1350.0f, 0.0f,
                             &command);
    TEST_CHECK(PID_angle.target == 90.0f, "south heading is 90");
    (void)NavExecutor_Update(north_path, 2U, 1350.0f, 1650.0f, 0.0f,
                             &command);
    TEST_CHECK(PID_angle.target == -90.0f, "north heading is -90");

    (void)NavExecutor_Update(west_path, 2U, 1650.0f, 1350.0f, -179.0f,
                             &command);
    TEST_CHECK(fabsf(PID_angle.actual_current - 181.0f) < 0.01f,
               "wrap yaw to nearest equivalent angle");
    return 0;
}

/**
 * @brief 检查无效路径与坐标产生零速度错误结果。
 * @param 无。
 * @return 检查通过返回零，否则返回一。
 */
static int Test_InvalidInputs(void)
{
    const uint8_t non_adjacent_path[] = {1U, 3U};
    const uint8_t invalid_id_path[] = {1U, 100U};
    const uint8_t valid_path[] = {1U, 2U};
    NavExecutor_Command_t command;

    Test_ResetPids();
    command.body_x = 1.0f;
    command.body_y = 1.0f;
    command.angular = 1.0f;
    TEST_CHECK(NavExecutor_Update(non_adjacent_path, 2U, 450.0f, 150.0f,
                                 0.0f, &command) ==
                   NAV_EXECUTOR_RESULT_ERROR,
               "reject non-adjacent path");
    TEST_CHECK((command.body_x == 0.0f) && (command.body_y == 0.0f) &&
               (command.angular == 0.0f),
               "zero output on route error");
    TEST_CHECK(NavExecutor_Update(invalid_id_path, 2U, 450.0f, 150.0f,
                                 0.0f, &command) ==
                   NAV_EXECUTOR_RESULT_ERROR,
               "reject invalid cell ID");
    TEST_CHECK(NavExecutor_Update(valid_path, 2U, 3000.0f, 150.0f,
                                 0.0f, &command) ==
                   NAV_EXECUTOR_RESULT_ERROR,
               "reject coordinate outside map");
    TEST_CHECK(NavExecutor_Update(valid_path, 2U, 150.0f, 450.0f,
                                 0.0f, &command) ==
                   NAV_EXECUTOR_RESULT_ERROR,
               "reject current cell outside route");
    TEST_CHECK(NavExecutor_Update(NULL, 2U, 450.0f, 150.0f, 0.0f,
                                 &command) == NAV_EXECUTOR_RESULT_ERROR,
               "reject null path");
    return 0;
}

/**
 * @brief 运行路径执行器主机回归测试。
 * @param 无。
 * @return 全部检查通过返回零，否则返回一。
 */
int main(void)
{
    if ((Test_FinalArrival() != 0) ||
        (Test_SingleCellPath() != 0) ||
        (Test_SkippedCellProgression() != 0) ||
        (Test_IntermediateProgression() != 0) ||
        (Test_BodyFrameConversion() != 0) ||
        (Test_CardinalHeadings() != 0) ||
        (Test_InvalidInputs() != 0))
    {
        return 1;
    }
    printf("grid path executor tests passed\n");
    return 0;
}
