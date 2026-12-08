/* 双物块抓取状态机回归测试，运动与视觉由测试数据替代。 */
#include <stdint.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "task_data.h"
#define PI (3.1415926f)
#include "../Code/Cam.h"

static uint16_t target_x, target_y, test_flag2, test_flag3;
static uint8_t target_colour, target_kind, mode_state, mode_safe_angle;
static uint8_t task_servo_arm_flag;
static float angle;
static float motor_x, motor_y, motor_w;
static float speed_x, speed_y;
static uint8_t orange_ready, black_ready, green_ready, circle_ready;
static uint8_t target_matrix_enabled;
static uint8_t target_ready[4][4];
static uint16_t target_coordinates[4][4][CAM_POSITION_SIZE];
static uint8_t target_take_count[4][4];
static uint8_t radar_ready;
static uint16_t radar_coordinates[CAM_POSITION_SIZE];
static uint16_t judge_flag, judge_value = 256U;
static uint8_t judge_ready = 1U;
static const uint16_t test_coordinates[2] = {380U, 380U};
static uint8_t last_black_idx, last_green_idx;
static uint8_t task_target_idx = 1U, sensor_timer_flag;
static uint8_t task_target_fresh_flag;
static uint8_t task_home_realign_flag;
static uint8_t task_home_search_flag;
static uint8_t task_home_first_green_flag;
static uint16_t test_second_coordinates[2] = {600U, 200U};
static uint16_t test_third_coordinates[2] = {650U, 150U};

/**
 * @brief 提供带编号区别的视觉快照测试数据。
 * @param colour 目标颜色。
 * @param target_idx 同色编号。
 * @param position 接收完整坐标的数组。
 * @return 一表示有新快照，零表示没有。
 */
static uint8_t test_take(uint8_t colour, uint8_t target_idx, uint16_t *position)
{
    uint8_t ready;
    const uint16_t *data;
    if (target_matrix_enabled != 0U)
    {
        target_take_count[colour][target_idx]++;
        if (target_ready[colour][target_idx] == 0U) return 0U;
        if (target_coordinates[colour][target_idx][0] == 0U &&
            target_coordinates[colour][target_idx][1] == 0U) return 0U;
        position[0] = target_coordinates[colour][target_idx][0];
        position[1] = target_coordinates[colour][target_idx][1];
        return 1U;
    }
    data = (target_idx == 3U) ? test_third_coordinates :
           ((target_idx == 2U) ? test_second_coordinates : test_coordinates);
    /* 为各编号提供不同坐标，检测搜索和持续跟踪是否读取正确来源。 */
    if (colour == 2U) last_black_idx = target_idx;
    if (colour == 3U) last_green_idx = target_idx;
    ready = (colour == 1U) ? orange_ready : ((colour == 2U) ? black_ready : green_ready);
    if (ready == 0U || (data[0] == 0U && data[1] == 0U)) return 0U;
    position[0] = data[0]; position[1] = data[1];
    return 1U;
}

/**
 * @brief 查看一帧雷达坐标测试数据。
 * @param position 接收雷达横纵坐标的数组。
 * @return 一表示取得新坐标，零表示没有新坐标。
 */
uint8_t Cam_Radar_Peek(uint16_t position[CAM_POSITION_SIZE])
{
    if (radar_ready == 0U) return 0U;
    position[0] = radar_coordinates[0];
    position[1] = radar_coordinates[1];
    return 1U;
}

/**
 * @brief 消费一帧雷达测试坐标。
 * @param position 接收雷达横纵坐标的数组。
 * @return 一表示取得新坐标，零表示没有新坐标。
 */
static uint8_t test_radar_take(uint16_t *position)
{
    const uint8_t taken_flag = Cam_Radar_Peek(position);
    radar_ready = 0U;
    return taken_flag;
}

/* 替代硬件输入输出，保留实际状态机和所有控制参数。 */
#define Cam_Orange_GetFlag() (orange_ready)
#define Cam_Black_GetFlag() (black_ready)
#define Cam_Green_GetFlag() (green_ready)
#define Cam_Orange_GetData() (test_coordinates)
#define Cam_Black_GetData() (last_black_idx = 1U, test_coordinates)
#define Cam_Green_GetData() (last_green_idx = 1U, test_coordinates)
#define Cam_Judge_GetFlag() (judge_ready)
#define Cam_Judge_GetData() (judge_value)
#define Cam_Judge_Take(value) (judge_ready ? (*(value) = judge_value, 1U) : 0U)
#define IMU_M0_IsTurnOneCircle() (circle_ready)
#define IMU_M0_SetTurnOneCircleBase() ((void)0)
#define Task_Motor_Flag(x, y, w) (speed_x = (x), speed_y = (y), motor_x = speed_x, motor_y = speed_y, motor_w = (w))
#define Task_Delay(time) ((void)(time), 1U)
/* 用编号快照替代实际 CAM 输入，并保留真实 Task_Sensor。 */
#define Cam_Orange_Take(position) test_take(1U, 1U, position)
#define Cam_Black1_Take(position) test_take(2U, 1U, position)
#define Cam_Black2_Take(position) test_take(2U, 2U, position)
#define Cam_Black3_Take(position) test_take(2U, 3U, position)
#define Cam_Green1_Take(position) test_take(3U, 1U, position)
#define Cam_Green2_Take(position) test_take(3U, 2U, position)
#define Cam_Green3_Take(position) test_take(3U, 3U, position)
#define Cam_Radar_Take(position) test_radar_take(position)
#define Cam_SafeZone_Take(position) test_take(4U, 1U, position)
#define Cam_ReadPositoion() ((void)0)
#define IMU_M0_GetYaw() (angle)
#define Uart_Printf(...) ((void)0)

static uint8_t Task_TakeTimerFlag(volatile uint8_t *flag)
{
    uint8_t flag_value = *flag;
    *flag = 0U;
    return flag_value;
}

#include "task_double_grab_function.inc"

/**
 * @brief 检查状态机结果，失败时终止测试。
 * @param condition 预期条件。
 * @param message 失败说明。
 * @return 无。
 */
static void check(int condition, const char *message)
{
    /* 输出明确失败原因，便于定位分支。 */
    if (!condition) { puts(message); exit(1); }
}

/**
 * @brief 发布一帧指定纵坐标的有效雷达数据并推进离墙状态。
 * @param radar_y 雷达地图纵坐标，单位毫米。
 * @return 无。
 */
static void publish_wall_frame(uint16_t radar_y)
{
    radar_coordinates[0] = 1500U;
    radar_coordinates[1] = radar_y;
    radar_ready = 1U;
    Task_FineTarget();
    radar_ready = 0U;
}

/**
 * @brief 推进真实状态机至指定状态。
 * @param expected 期望到达状态。
 * @return 无。
 */
static void reach(uint16_t expected)
{
    uint16_t step_count;
    /* 模拟第二次接近后视觉坐标已经达到可调目标值。 */
    if (expected == 30U) { target_x = TASK_SECOND_TARGET_X; target_y = TASK_SECOND_TARGET_Y; }
    /* 模拟首次接近或分离重试后达到首次目标位置。 */
    if (expected == 40U) { target_x = CAM_TARGET_X; target_y = CAM_TARGET_Y; }
    /* 有限循环避免状态机退化后测试挂起。 */
    for (step_count = 0U; step_count < 150U; step_count++)
    {
        /* 需要离墙的抓取通过十帧墙距判断后才能回家。 */
        if (expected == 255U && test_flag2 == 110U)
        {
            publish_wall_frame(800U);
            if (test_flag2 == expected) return;
        }
        Task_FineTarget();
        if (test_flag2 == expected) return;
    }
    printf("FAIL: expected state %u, actual %u\n", expected, test_flag2);
    exit(1);
}

/**
 * @brief 验证首次绿色、组合抓取、失败和超时清零。
 * @param 无。
 * @return 零表示通过，非零表示失败。
 */
#ifdef TASK_EMPTY_CLAW_ONLY
int main(void)
{
    uint8_t sample_idx;

    /* 稳定空爪判断后直接回到搜索，且不触发抬爪分离。 */
    mode_safe_angle = 1U;
    judge_value = 0U;
    for (sample_idx = 0U; sample_idx < TASK_JUDGE_STABLE_FRAME_COUNT; sample_idx++)
        Task_FineTarget();
    check(test_flag2 == 10U, "FAIL: empty claw must return directly to search");
    check(task_servo_arm_flag == 0U, "FAIL: empty claw must not start separation");
    Task_FineTarget();
    check(test_flag2 == 11U, "FAIL: empty claw search must resume on next cycle");
    puts("PASS: empty claw returns directly to search");
    return 0;
}
#elif defined(TASK_ORANGE_WALL_ONLY)
int main(void)
{
    /* 模拟单橙色验爪完成，雷达确认离墙前维持寻物任务。 */
    mode_state = 1U;
    mode_safe_angle = 1U;
    target_kind = 1U;
    judge_value = 1U;
    reach(110U);
    publish_wall_frame(500U);
    check(test_flag2 == 110U && mode_state == 1U && motor_x == TASK_SECOND_WALL_CLEARANCE_SPEED_MM_S,
          "FAIL: single orange must move away from a nearby wall before returning home");
    publish_wall_frame(1000U);
    check(test_flag2 == 255U && motor_x == 0.0f && motor_y == 0.0f && motor_w == 0.0f,
          "FAIL: cleared orange must stop before returning home");
    Task_FineTarget();
    check(mode_state == 2U && target_kind == 1U, "FAIL: orange delivery must start after clearance");
    puts("PASS: orange checks wall distance before delivery");
    return 0;
}
#elif defined(TASK_SINGLE_BLOCK_RETRY_ONLY)
int main(void)
{
    uint8_t sample_idx;

    /* 已有一个物块时，稳定验爪仍为一个应继续补抓。 */
    mode_safe_angle = 1U;
    angle = 0.0f;
    judge_value = 16U;
    for (sample_idx = 0U; sample_idx < TASK_JUDGE_STABLE_FRAME_COUNT; sample_idx++)
        Task_FineTarget();
    check(test_flag2 == 110U, "FAIL: one block must continue through wall clearance");

    /* 离墙后进入补抓搜索，未满圈继续搜索，满圈无目标才回家。 */
    publish_wall_frame(800U);
    check(test_flag2 == 10U, "FAIL: one block must resume supplement search after clearance");
    Task_FineTarget();
    Task_FineTarget();
    check(test_flag2 == 12U, "FAIL: one block must remain in supplement search");
    circle_ready = 1U;
    Task_FineTarget();
    circle_ready = 0U;
    check(test_flag2 == 255U, "FAIL: empty full circle must finish supplement search");
    Task_FineTarget();
    check(mode_state == 2U, "FAIL: completed supplement search must return home");
    puts("PASS: one block retries until a full target-free circle");
    return 0;
}
#else
int main(void)
{
    uint16_t step_count;
    uint16_t position_idx;
    const uint16_t inside_positions[][2] = {
        {375U, 388U},
        {TASK_FIRST_TARGET_X_MIN, TASK_FIRST_TARGET_Y_MIN},
        {TASK_FIRST_TARGET_X_MAX, TASK_FIRST_TARGET_Y_MIN},
        {TASK_FIRST_TARGET_X_MIN, TASK_FIRST_TARGET_Y_MAX},
        {TASK_FIRST_TARGET_X_MAX, TASK_FIRST_TARGET_Y_MAX}
    };
    const uint16_t outside_positions[][2] = {
        {TASK_FIRST_TARGET_X_MIN - 1U, 388U}, {TASK_FIRST_TARGET_X_MAX + 1U, 388U},
        {375U, TASK_FIRST_TARGET_Y_MIN - 1U}, {375U, TASK_FIRST_TARGET_Y_MAX + 1U}
    };

    /* 第一次抓取在矩形外持续十周期也不能到位。 */
    green_ready = 1U;
    reach(20U);
    for (position_idx = 0U; position_idx < 4U; position_idx++)
    {
        target_x = outside_positions[position_idx][0];
        target_y = outside_positions[position_idx][1];
        for (step_count = 0U; step_count < TASK_TARGET_ALIGN_COUNT; step_count++)
        {
            task_target_fresh_flag = 1U;
            Task_FineTarget();
            check(test_flag2 == 20U, "FAIL: first target outside rectangle must not arrive");
        }
    }
    /* 矩形四角及内部均累计到位，框外一周期必须打断连续计数。 */
    for (position_idx = 0U; position_idx < 5U; position_idx++)
    {
        target_x = 259U; target_y = 388U;
        Task_FineTarget();
        target_x = inside_positions[position_idx][0];
        target_y = inside_positions[position_idx][1];
        for (step_count = 0U; step_count < TASK_TARGET_ALIGN_COUNT - 1U; step_count++)
        {
            task_target_fresh_flag = 1U;
            Task_FineTarget();
            check(test_flag2 == 20U, "FAIL: first target must wait ten consecutive cycles");
        }
    }
    /* 最后一次在框内达到第十周期时停车并进入首次抓取。 */
    Task_FineTarget();
    check(test_flag2 == 40U, "FAIL: first target rectangle boundary must arrive on tenth cycle");
    check(motor_x == 0.0f && motor_y == 0.0f && motor_w == 0.0f,
          "FAIL: first target arrival must stop motors");
    /* 首次绿色仍走单独抓取和原判断流程。 */
    target_x = 380U; target_y = 380U; green_ready = 1U;
    reach(100U); reach(255U);
    Task_FineTarget();
    black_ready = 0U;
    reach(11U);
    judge_value = 16U;
    green_ready = 0U; black_ready = 1U; circle_ready = 1U;
    reach(20U); circle_ready = 0U;
    reach(40U); reach(100U);
    Task_FineTarget();
    check(test_flag2 == 100U, "FAIL: first black must wait for stable judge");
    for (step_count = 1U; step_count < TASK_JUDGE_STABLE_FRAME_COUNT; step_count++)
        Task_FineTarget();
    check(test_flag2 == 110U, "FAIL: one black after first grab must enter wall clearance");

    /* 一帧墙距低于阈值即可开始横移。 */
    mode_safe_angle = 1U; angle = 0.0f;
    publish_wall_frame(500U);
    check(test_flag2 == 110U && motor_x == TASK_SECOND_WALL_CLEARANCE_SPEED_MM_S && motor_y == 0.0f && motor_w == 0.0f,
          "FAIL: first near-wall frame must start clearance");
    Task_FineTarget();
    check(test_flag2 == 110U && motor_x == TASK_SECOND_WALL_CLEARANCE_SPEED_MM_S,
          "FAIL: missing radar data must preserve wall state and motion");
    publish_wall_frame(800U);
    check(test_flag2 == 10U && motor_x == 0.0f && motor_y == 0.0f && motor_w == 0.0f,
          "FAIL: first far-wall frame must stop and search");

    reach(12U);
    /* 黑一已在爪内，剩余五个编号均参与颜色优先级选择。 */
    target_matrix_enabled = 1U;
    target_ready[2][1] = 1U; target_coordinates[2][1][0] = 380U; target_coordinates[2][1][1] = 490U;
    target_ready[2][2] = 1U; target_coordinates[2][2][0] = 410U; target_coordinates[2][2][1] = 400U;
    target_ready[2][3] = 1U; target_coordinates[2][3][0] = 420U; target_coordinates[2][3][1] = 450U;
    target_ready[3][1] = 1U; target_coordinates[3][1][0] = 430U; target_coordinates[3][1][1] = 430U;
    target_ready[3][2] = 1U; target_coordinates[3][2][0] = 440U; target_coordinates[3][2][1] = 440U;
    target_ready[3][3] = 1U; target_coordinates[3][3][0] = 450U; target_coordinates[3][3][1] = 480U;
    Task_FineTarget();
    check(target_colour == 2U && task_target_idx == 2U && target_x == 410U && target_y == 400U,
          "FAIL: priority search must select black2 before green targets");
    check(target_take_count[2][1] == 0U && target_take_count[2][2] != 0U &&
          target_take_count[2][3] != 0U && target_take_count[3][1] != 0U &&
          target_take_count[3][2] != 0U && target_take_count[3][3] != 0U,
          "FAIL: second search must skip black1 and scan all remaining targets");
    target_matrix_enabled = 0U;
    test_third_coordinates[0] = 450U; test_third_coordinates[1] = 480U;

    /* 黑色优先于绿色且忽略橙色，锁定黑二后持续跟踪该编号。 */
    check(test_flag2 == 20U && target_colour == 2U && task_target_idx == 2U,
          "FAIL: second search must keep the selected black2 target");
    check(target_x == 410U && target_y == 400U,
          "FAIL: second target must use the selected black2 coordinates");
    /* 第二次纵坐标不足二百二十五时先走远段旋转接近，且保持落爪。 */
    task_servo_arm_flag = 2U;
    target_x = 650U; target_y = 100U;
    Task_FineTarget();
    check(motor_x == 0.0f && motor_y == TASK_SPEED_Y201 && motor_w == -TASK_SPEED_W202,
          "FAIL: second Y below 225 must use case 21");
    check(task_servo_arm_flag == 2U, "FAIL: second far approach opened claw early");
    target_x = 380U; target_y = 224U;
    Task_FineTarget();
    check(motor_x == 0.0f && motor_y == TASK_SPEED_Y201 && motor_w == 0.0f,
          "FAIL: second Y 224 must stay in far approach");
    /* 近段横向误差等于二百五十时走平移，两侧均包含边界。 */
    target_x = TASK_SECOND_TARGET_X + 250U; target_y = TASK_SECOND_TARGET_Y;
    Task_FineTarget();
    check(motor_x == TASK_SPEED_X201 && motor_y == 0.0f && motor_w == 0.0f,
          "FAIL: second right error 250 must use case 22");
    target_x = TASK_SECOND_TARGET_X - 250U;
    Task_FineTarget();
    check(motor_x == -TASK_SPEED_X201 && motor_y == 0.0f && motor_w == 0.0f,
          "FAIL: second left error 250 must use case 22");
    target_x = TASK_SECOND_TARGET_X + 251U;
    Task_FineTarget();
    check(motor_x == 0.0f && motor_y == -TASK_SPEED_Y201_CLOSE_BACK && motor_w == -TASK_SPEED_W202,
          "FAIL: second right error 251 must use case 23");
    target_x = 100U; target_y = TASK_SECOND_TARGET_Y;
    Task_FineTarget();
    check(motor_x == 0.0f && motor_y == -TASK_SPEED_Y201_CLOSE_BACK && motor_w == TASK_SPEED_W202,
          "FAIL: second X below boundary must use case 23");
    target_x = TASK_SECOND_TARGET_X; target_y = TASK_SECOND_TARGET_Y;
    Task_FineTarget();
    check(motor_x == 0.0f && motor_y == 0.0f && motor_w == 0.0f,
          "FAIL: second aligned target must stop in case 22");
    /* 第二次目标丢失不清除已抓取次数，接近时不得提前抬爪。 */
    target_x = 0U; target_y = 0U;
    task_target_fresh_flag = 1U;
    Task_FineTarget();
    for (step_count = 0U; step_count < TASK_TARGET_LOST_COUNT; step_count++) Task_FineTarget();
    check(test_flag2 == 10U, "FAIL: lost second target must return to search dispatch");
    reach(20U);
    task_servo_arm_flag = 2U;
    target_x = TASK_FIRST_TARGET_X_MIN - 1U; target_y = TASK_FIRST_TARGET_Y_MIN;
    Task_FineTarget();
    check(test_flag2 == 20U && task_servo_arm_flag == 2U,
          "FAIL: second target just outside claw range must keep approaching");
    /* 进入首次抓取矩形的边界时，补抓直接停车验爪。 */
    target_x = TASK_FIRST_TARGET_X_MIN;
    Task_FineTarget();
    check(test_flag2 == 100U, "FAIL: second target inside claw range must enter judgment immediately");
    check(motor_x == 0.0f && motor_y == 0.0f && motor_w == 0.0f && task_servo_arm_flag == 2U,
          "FAIL: direct judgment must stop motors and keep the claw down");
    judge_value = 32U;
    reach(255U);
    Task_FineTarget();
    black_ready = 0U;
    reach(12U);

    /* 送回后清零，下组第一次仍走直接入框。 */
    judge_value = 16U;
    orange_ready = 0U; green_ready = 0U; black_ready = 1U;
    test_third_coordinates[0] = 0U; test_third_coordinates[1] = 0U;
    reach(20U); reach(40U); reach(100U); reach(110U);
    mode_safe_angle = 1U; angle = 0.0f;
    publish_wall_frame(800U);
    check(test_flag2 == 10U, "FAIL: valid wall distance must return to search dispatch");
    reach(20U);
    check(target_x == 600U && target_y == 200U && task_target_idx == 2U,
          "FAIL: black2 coordinates not selected");
    /* 第二次接近期间传感器必须持续读取二号，不能退回一号。 */
    test_second_coordinates[0] = 610U; test_second_coordinates[1] = 210U;
    sensor_timer_flag = 1U; Task_Sensor();
    check(target_x == 610U && target_y == 210U, "FAIL: sensor stopped tracking black2");
    Task_FineTarget();
    test_second_coordinates[0] = 0U; test_second_coordinates[1] = 0U;
    sensor_timer_flag = 1U; Task_Sensor();
    check(target_x == 610U && target_y == 210U && task_target_fresh_flag == 0U,
          "FAIL: missing black2 must retain last coordinates");
    test_second_coordinates[0] = 610U; test_second_coordinates[1] = 210U;
    sensor_timer_flag = 1U; Task_Sensor();
    reach(30U); reach(100U);
    /* 空爪不执行分离动作，清除抓取记录后直接回到搜索分发。 */
    judge_value = 0U;
    reach(10U);

    /* 错误后分离重试从第一次抓取开始。 */
    judge_value = 16U;
    reach(20U); reach(40U); reach(100U); reach(110U);
    publish_wall_frame(800U);
    reach(20U); reach(30U); reach(100U);
    judge_ready = 0U;
    for (step_count = 0U; step_count < TASK_JUDGE_TIMEOUT_COUNT; step_count++) Task_FineTarget();
    check(test_flag2 == 150U, "FAIL: judge timeout must enter separation");
    reach(20U); reach(40U);
    /* 完成重试后验证双绿及橙色单独搬运。 */
    judge_ready = 1U; judge_value = 16U;
    reach(100U); reach(110U); publish_wall_frame(800U); reach(12U);
    black_ready = 0U; green_ready = 1U; judge_ready = 1U; judge_value = 256U;
    reach(20U); reach(30U); reach(100U); reach(255U);
    Task_FineTarget(); reach(12U);
    /* 首圈结束后，随后的搬运继续允许搜索绿色。 */
    Task_FineTarget();
    check(test_flag2 == 20U && target_colour == 3U, "FAIL: all-colour search must allow green after the first circle");
    reach(20U); reach(40U); reach(100U); reach(110U); publish_wall_frame(800U);
    reach(12U); reach(20U);
    check(target_colour == 3U, "FAIL: green pair must keep green target selection");
    sensor_timer_flag = 1U; Task_Sensor();
    check(target_x == 610U && target_y == 210U, "FAIL: sensor stopped tracking green2");
    reach(30U); reach(100U); reach(255U);
    Task_FineTarget(); reach(12U);
    /* 首圈结束后保持原速，后续降至半速、四分之一速度。 */
    green_ready = 0U;
    Task_FineTarget();
    check(motor_w == TASK_SPEED_W201, "FAIL: the second search circle must keep base speed");
    {
        const float expected_speeds[] = {
            TASK_SPEED_W201_ROUND3, TASK_SPEED_W201_ROUND4, TASK_SPEED_W201_ROUND4,
            TASK_SPEED_W201_ROUND4, TASK_SPEED_W201_ROUND4
        };
        size_t round_idx;
        for (round_idx = 0U; round_idx < sizeof(expected_speeds) / sizeof(expected_speeds[0]); round_idx++)
        {
            circle_ready = 1U; Task_FineTarget(); circle_ready = 0U;
            check(test_flag2 == 12U && motor_w == expected_speeds[round_idx],
                  "FAIL: orange-first search must follow its speed stages");
        }
    }
    green_ready = 1U;
    /* 反向混色同样取新颜色的一号，不因第二次抓取误选黑二。 */
    reach(20U); reach(40U); reach(100U); reach(110U); publish_wall_frame(800U);
    green_ready = 0U; black_ready = 1U;
    reach(12U); reach(20U);
    check(target_colour == 2U && target_x == test_coordinates[0] && target_y == test_coordinates[1],
          "FAIL: green then black must use black1");
    sensor_timer_flag = 1U; Task_Sensor();
    check(target_x == 380U && target_y == 380U, "FAIL: mixed sensor must track black1");
    reach(30U); reach(100U); reach(255U);
    Task_FineTarget(); reach(12U);
    green_ready = 0U; orange_ready = 1U; judge_value = 1U;
    reach(20U); reach(40U); reach(100U); reach(110U); reach(255U);
    Task_FineTarget(); reach(12U);
    /* 三个黑色或黑绿混合合计三个时，直接进入回家流程。 */
    orange_ready = 0U; black_ready = 1U; judge_value = 48U;
    reach(20U); reach(40U); reach(100U); reach(255U);
    Task_FineTarget(); reach(12U);
    judge_value = 528U;
    reach(20U); reach(40U); reach(100U); reach(255U);
    Task_FineTarget(); reach(12U);
    /* 黑绿合计超限、蓝色与不允许的橙色组合进入分离重试。 */
    {
        const uint16_t rejected_values[] = {64U, 544U, 4096U, 2U, 257U, 4368U};
        size_t value_idx;
        reach(20U);
        for (value_idx = 0U; value_idx < sizeof(rejected_values) / sizeof(rejected_values[0]); value_idx++)
        {
            judge_value = rejected_values[value_idx];
            reach(40U); reach(100U); reach(150U); reach(20U);
        }
    }
    /* 二十表示有效黑色物块：首次记录后，补抓仍只有一个则继续搜索。 */
    judge_value = 16U;
    reach(40U); reach(100U); reach(110U); publish_wall_frame(800U);
    reach(12U);
    /* 满圈的同一周期发现可抓目标时优先抓取，不触发无目标退出。 */
    circle_ready = 1U; reach(20U); circle_ready = 0U;
    reach(30U); reach(100U); reach(110U); publish_wall_frame(800U); reach(12U);
    /* 第二次搜索无目标，未满一圈保持搜索，转满一圈直接回家。 */
    judge_value = 256U;
    reach(20U); reach(40U); reach(100U); reach(110U); publish_wall_frame(800U); reach(12U);
    black_ready = 0U; green_ready = 0U; orange_ready = 1U;
    Task_FineTarget();
    check(test_flag2 == 12U, "FAIL: second search stopped before full circle");
    circle_ready = 1U; Task_FineTarget(); circle_ready = 0U;
    check(test_flag2 == 255U && motor_x == 0.0f && motor_y == 0.0f && motor_w == 0.0f,
          "FAIL: empty second search must finish after one circle");
    Task_FineTarget();
    check(mode_state == 2U, "FAIL: one-circle fallback must search safe zone");
    puts("PASS: indexed pairs, three-block limit, empty-claw recovery, supplement and delivery");
    return 0;
}
#endif
