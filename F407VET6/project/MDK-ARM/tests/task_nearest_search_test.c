/* 最近目标搜索回归测试：提取真实任务函数，用消费式视觉快照与满圈事件驱动。 */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "task_data.h"
#include "../Code/Cam.h"
#define PI (3.1415926f)

static uint16_t target_x, target_y, test_flag2, test_flag3;
static uint8_t target_colour, target_kind, mode_state, mode_safe_angle;
static uint8_t task_servo_arm_flag, task_target_idx = 1U, sensor_timer_flag;
static uint8_t task_target_fresh_flag;
static uint8_t task_home_realign_flag, task_home_search_flag, task_home_first_green_flag;
static uint16_t judge_flag, test_judge_value = 256U;
static uint8_t test_judge_flag, test_circle_flag;
static uint16_t test_positions[4U][4U][CAM_POSITION_SIZE];
static uint8_t test_position_flag[4U][4U];
static uint8_t test_last_idx[4U];
static float angle, test_motor_x, test_motor_y, test_motor_w;
static unsigned int test_base_count;
static uint16_t test_radar_position[CAM_POSITION_SIZE] = {1500U, 501U};
static uint8_t test_radar_ready;

/* 最近目标搜索使用独立状态，旧优先级搜索保留十号状态。 */
#define TEST_NEAREST_STATE 12U
/* 以消费式快照替代各目标硬件输入。 */
#define Cam_Orange_Take(position) test_take(1U, 1U, position)
/* 黑色一号快照。 */
#define Cam_Black1_Take(position) test_take(2U, 1U, position)
/* 黑色二号快照。 */
#define Cam_Black2_Take(position) test_take(2U, 2U, position)
/* 绿色一号快照。 */
#define Cam_Green1_Take(position) test_take(3U, 1U, position)
/* 绿色二号快照。 */
#define Cam_Green2_Take(position) test_take(3U, 2U, position)
#define Cam_Black3_Take(position) test_take(2U, 3U, position)
#define Cam_Green3_Take(position) test_take(3U, 3U, position)
#define Cam_Radar_Take(position) test_radar_take(position)
/* 本测试不提供安全区坐标。 */
#define Cam_SafeZone_Take(position) ((void)(position), 0U)
/* 判断帧标志同样只能消费一次。 */
#define Cam_Judge_GetFlag() test_judge_clear()
/* 消费一份爪内判断新帧。 */
#define Cam_Judge_Take(value) test_judge_take(value)
/* 满圈事件只能消费一次。 */
#define IMU_M0_IsTurnOneCircle() test_circle_take()
/* 记录满圈基点更新次数。 */
#define IMU_M0_SetTurnOneCircleBase() ((void)(++test_base_count))
/* 保存真实状态机请求的运动输出。 */
#define Task_Motor_Flag(x, y, w) (test_motor_x = (x), test_motor_y = (y), test_motor_w = (w))
/* 跳过机械等待，保留所有状态转换。 */
#define Task_Delay(time) ((void)(time), 1U)
/* 视觉数据由测试场景显式发布。 */
#define Cam_ReadPositoion() ((void)0)
/* 返回场景设置的当前航向。 */
#define IMU_M0_GetYaw() (angle)
/* 忽略测试以外的串口输出。 */
#define Uart_Printf(...) ((void)0)

static uint8_t Task_TakeTimerFlag(volatile uint8_t *flag)
{
    uint8_t flag_value = *flag;
    *flag = 0U;
    return flag_value;
}

/**
 * @brief 原子消费指定颜色和编号的测试坐标快照。
 * @param colour 颜色编号。
 * @param target_idx 同色目标编号。
 * @param position 接收完整坐标的数组。
 * @return 一表示取得新快照，零表示没有新数据。
 */
static uint8_t test_take(uint8_t colour, uint8_t target_idx, uint16_t *position)
{
    /* 每个编号独立记录消费，禁止一次快照被多次选择。 */
    test_last_idx[colour] = target_idx;
    if (test_position_flag[colour][target_idx] == 0U) return 0U;
    test_position_flag[colour][target_idx] = 0U;
    if (test_positions[colour][target_idx][0] == 0U && test_positions[colour][target_idx][1] == 0U) return 0U;
    position[0] = test_positions[colour][target_idx][0];
    position[1] = test_positions[colour][target_idx][1];
    return 1U;
}

/**
 * @brief 消费雷达测试快照。
 * @param position 接收雷达横纵坐标的数组。
 * @return 一表示取得新坐标，零表示没有新坐标。
 */
static uint8_t test_radar_take(uint16_t *position)
{
    /* 取得游走点控制需要的雷达快照。 */
    if (test_radar_ready == 0U) return 0U;
    test_radar_ready = 0U;
    position[0] = test_radar_position[0];
    position[1] = test_radar_position[1];
    return 1U;
}

/**
 * @brief 查看测试雷达快照，保留游走点控制的取帧机会。
 * @param position 接收雷达横纵坐标的数组。
 * @return 一表示取得新坐标，零表示没有新坐标。
 */
uint8_t Cam_Radar_Peek(uint16_t position[CAM_POSITION_SIZE])
{
    if (test_radar_ready == 0U) return 0U;
    position[0] = test_radar_position[0];
    position[1] = test_radar_position[1];
    return 1U;
}

/**
 * @brief 消费并清除待丢弃的判断帧标志。
 * @param 无。
 * @return 原判断帧标志。
 */
static uint8_t test_judge_clear(void)
{
    uint8_t result = test_judge_flag;
    /* 开始稳定判断前允许实际任务丢弃旧帧。 */
    test_judge_flag = 0U;
    return result;
}

/**
 * @brief 消费一份新的爪内判断结果。
 * @param value 接收判断编码的位置。
 * @return 一表示取得新判断，零表示无新帧。
 */
static uint8_t test_judge_take(uint16_t *value)
{
    /* 取得编码与清除标志必须在同一次操作完成。 */
    if (test_judge_flag == 0U) return 0U;
    *value = test_judge_value;
    test_judge_flag = 0U;
    return 1U;
}

/**
 * @brief 消费一次满圈事件。
 * @param 无。
 * @return 一表示本周期满圈，零表示未满圈。
 */
static uint8_t test_circle_take(void)
{
    uint8_t result = test_circle_flag;
    /* 一次事件不会在后续状态周期再次返回。 */
    test_circle_flag = 0U;
    return result;
}

#include "task_nearest_search_function.inc"

/**
 * @brief 检查预期条件，失败时立即结束当前独立场景。
 * @param condition 需要满足的条件。
 * @param message 失败说明。
 * @return 无。
 */
static void test_check(int condition, const char *message)
{
    /* 输出当前状态与运动值，便于定位真实失败分支。 */
    if (!condition)
    {
        printf("FAIL: %s (state=%u, colour=%u, idx=%u, w=%.8f)\n",
               message, test_flag2, target_colour, task_target_idx, test_motor_w);
        exit(1);
    }
}

/**
 * @brief 发布指定目标的一份新坐标。
 * @param colour 颜色编号。
 * @param target_idx 同色目标编号。
 * @param x 横坐标。
 * @param y 纵坐标。
 * @return 无。
 */
static void test_publish(uint8_t colour, uint8_t target_idx, uint16_t x, uint16_t y)
{
    /* 坐标与新帧标志同时更新，零坐标同样构成有效新快照。 */
    test_positions[colour][target_idx][0] = x;
    test_positions[colour][target_idx][1] = y;
    test_position_flag[colour][target_idx] = 1U;
}

/**
 * @brief 提供一份判断新帧并运行一个任务周期。
 * @param 无。
 * @return 无。
 */
static void test_step(void)
{
    /* 稳定识别需要不同控制周期的新判断帧。 */
    test_judge_flag = 1U;
    Task_FineTarget();
}

/**
 * @brief 有限推进真实任务至指定状态。
 * @param expected 期望状态。
 * @return 无。
 */
static void test_reach(uint16_t expected)
{
    uint16_t step_count;
    /* 抓取场景明确提供到位坐标，机械动作本身仍使用真实状态流转。 */
    if (expected == 40U) { target_x = CAM_TARGET_X; target_y = CAM_TARGET_Y; }
    if (expected == 30U) { target_x = TASK_SECOND_TARGET_X; target_y = TASK_SECOND_TARGET_Y; }
    for (step_count = 0U; step_count < 180U; step_count++)
    {
        /* 回家前提供一帧已离墙的雷达定位。 */
        if (expected == 255U && test_flag2 == 110U)
        {
            test_radar_position[0] = 1500U;
            test_radar_position[1] = (mode_safe_angle == 1U) ? 1000U : 2000U;
            test_radar_ready = 1U;
        }
        test_step();
        if (test_flag2 == expected) return;
    }
    test_check(0, "requested state was not reached");
}

/**
 * @brief 验证首次只找绿色，再通过真实抓取检查进入普通最近搜索。
 * @param search_state 普通搜索应进入的状态编号。
 * @return 无。
 */
static void test_enter_normal(uint16_t search_state)
{
    uint8_t sample_idx;

    /* 首次即使有橙黑目标，也必须停留在绿色搜索。 */
    test_step();
    test_publish(1U, 1U, 380U, 600U);
    test_publish(2U, 1U, 380U, 500U);
    test_step();
    test_check(test_flag2 == 1U && target_colour == 0U, "initial search must only accept green");
    test_publish(3U, 1U, CAM_TARGET_X, CAM_TARGET_Y);
    test_step();
    test_check(test_flag2 == 20U && target_colour == 3U, "initial green was not selected");
    test_reach(40U);
    test_reach(100U);
    /* 首绿验爪通过后直接回家，无需雷达帧。 */
    for (sample_idx = 0U; sample_idx < TASK_JUDGE_STABLE_FRAME_COUNT; sample_idx++)
        test_step();
    test_check(test_flag2 == 255U, "initial green must finish without wall clearance");
    test_step();
    test_check(mode_state == 2U, "initial green must go directly home");
    /* 模拟首绿送达后调度返回寻物；清除以前未消费的测试快照。 */
    task_home_first_green_flag = 0U;
    mode_state = 1U;
    memset(test_position_flag, 0, sizeof(test_position_flag));
    test_step();
    test_check(test_flag2 == 10U, "normal search must enter the mode dispatch state");
    test_step();
    test_check(test_flag2 == search_state, "normal search must enter configured search state");
}

/**
 * @brief 完成普通阶段第一个黑绿物块的抓取，并进入补抓搜索。
 * @param colour 第一次实际抓入爪内的黑绿颜色。
 * @return 无。
 */
static void test_enter_supplement(uint8_t colour)
{
	unsigned int base_count_before_judge;
    /* 只发布一个允许物块，爪内判断明确对应实际抓入颜色。 */
    if (colour == 3U) test_circle_flag = 1U;
    test_publish(colour, 1U, CAM_TARGET_X, CAM_TARGET_Y);
    test_step();
    test_check(test_flag2 == 20U && target_colour == colour, "first material was not selected");
    test_reach(40U);
    test_judge_value = (colour == 2U) ? 16U : 256U;
	base_count_before_judge = test_base_count;
    test_reach(100U);
	test_reach(110U);
	test_check(test_base_count == base_count_before_judge + 1U,
			   "confirmed first material must establish the supplement circle base");
    mode_safe_angle = 1U;
    angle = 0.0f;
    test_step();
    test_check(test_flag2 == 10U, "no radar during search must default to passing wall clearance");
    test_step();
    test_check(test_flag2 == TEST_NEAREST_STATE,
               "valid radar wall distance must complete clearance before supplement search");
}

/**
 * @brief 检查三种颜色纵坐标六种排列均按最大值选择。
 * @param order_idx 排列编号，范围零至五。
 * @return 无。
 */
static void test_order(unsigned int order_idx)
{
    static const uint16_t positions[6U][3U] = {
        {100U, 200U, 300U}, {100U, 300U, 200U},
        {200U, 100U, 300U}, {200U, 300U, 100U},
        {300U, 100U, 200U}, {300U, 200U, 100U}
    };
    uint8_t colour_idx;
    /* 同时改变纵坐标，确认颜色优先级不受图像距离影响。 */
    for (colour_idx = 1U; colour_idx <= 3U; colour_idx++)
    {
        test_publish(colour_idx, 1U, (uint16_t)(colour_idx * 200U), positions[order_idx][colour_idx - 1U]);
    }
    test_step();
    test_check(test_flag2 == 20U && target_colour == 1U && target_y == positions[order_idx][0],
               "colour priority must precede image y");
    test_check(target_x == 200U && task_target_idx == 1U,
               "selected target snapshot must remain complete");
    test_check(test_motor_x == 0.0f && test_motor_y == 0.0f && test_motor_w == 0.0f,
               "selecting a target must stop search immediately");
}

/**
 * @brief 检查零坐标、无新帧与单轴零坐标的候选有效性。
 * @param scenario 场景名称。
 * @return 无。
 */
static void test_validity(const char *scenario)
{
    /* 完整零坐标只是目标不存在，不得开始接近。 */
    test_publish(1U, 1U, 0U, 0U);
    test_publish(2U, 1U, 0U, 0U);
    test_publish(3U, 1U, 0U, 0U);
    test_step();
    test_check(test_flag2 == TEST_NEAREST_STATE && target_colour == 0U,
               "all zero coordinates must keep searching");
    /* 已保存但未发布新标志的数据不能作为新候选。 */
    test_positions[1U][1U][0] = 500U;
    test_positions[1U][1U][1] = 900U;
    test_step();
    test_check(test_flag2 == TEST_NEAREST_STATE, "stored coordinates without new frame must be ignored");
    if (strcmp(scenario, "axis_x") == 0)
    {
        test_publish(2U, 1U, 0U, 500U);
        test_step();
        test_check(target_colour == 2U && target_x == 0U && target_y == 500U,
                   "zero x with nonzero y must remain a valid candidate");
    }
    else if (strcmp(scenario, "axis_y") == 0)
    {
        /* 绿色单轴坐标有效性在第三圈开放后验证。 */
        test_circle_flag = 1U;
        test_step();
        test_publish(3U, 1U, 500U, 0U);
        test_step();
        test_check(test_flag2 == 20U && target_colour == 3U && target_x == 500U && target_y == 0U,
                   "zero y with nonzero x must remain a valid candidate");
    }
}

/**
 * @brief 检查安全区禁止选择航向的闭区间与外侧边界。
 * @param side 安全区方向编号。
 * @param boundary_idx 下界或上界编号。
 * @return 无。
 */
static void test_safe_heading(uint8_t side, uint8_t boundary_idx)
{
    static const float boundaries[2U][2U] = {{-120.0f, -60.0f}, {60.0f, 120.0f}};
    /* 区间端点同样跳过候选，但保持当前搜索速度。 */
    mode_safe_angle = side;
    angle = boundaries[side - 1U][boundary_idx];
    test_publish(1U, 1U, 380U, 500U);
    test_step();
    test_check(test_flag2 == TEST_NEAREST_STATE && test_motor_w == TASK_SPEED_W201,
               "safe heading boundary must suppress selection and continue turning");
    /* 离开区间后也不能重复使用刚才被消费的旧候选。 */
    angle += (boundary_idx == 0U) ? -0.1f : 0.1f;
    test_step();
    test_check(test_flag2 == TEST_NEAREST_STATE, "blocked heading must consume candidate snapshots");
    test_publish(1U, 1U, 380U, 500U);
    test_step();
    test_check(test_flag2 == 20U && target_colour == 1U, "heading outside safe interval must accept target");
}

/**
 * @brief 检查从第二档起步时逐圈减速，并保持四分之一最低档。
 * @param 无。
 * @return 无。
 */
static void test_speed(void)
{
	uint8_t round_idx;
    unsigned int previous_base_count;
	/* 前两次满圈依次降至半速和最低四分之一速度。 */
    test_step();
	test_check(test_motor_w == TASK_SPEED_W201, "first search circle must use base speed");
	for (round_idx = 0U; round_idx < 2U; round_idx++)
    {
        previous_base_count = test_base_count;
        test_circle_flag = 1U;
        test_step();
		test_check(test_flag2 == TEST_NEAREST_STATE &&
				   test_motor_w == ((round_idx == 0U) ? TASK_SPEED_W201_ROUND3 : TASK_SPEED_W201_ROUND4),
				   "full circles must progress to half speed then quarter speed");
        test_check(test_base_count == previous_base_count + 1U, "full circle must update the yaw base once");
    }
	/* 最低速再空转一圈后停车进入游走，并沿雷达坐标向右侧点移动。 */
	previous_base_count = test_base_count;
	test_circle_flag = 1U;
	test_step();
	test_check(test_flag2 == 26U && test_motor_w == 0.0f,
			   "empty minimum-speed circle must stop and enter radar wandering");
	test_radar_ready = 1U;
	test_step();
	test_check(test_flag2 == 26U && test_motor_x == TASK_START_RADAR_LATERAL_SPEED &&
			   test_motor_y == TASK_START_RADAR_FORWARD_SPEED && test_motor_w == 0.0f,
			   "wandering must use radar-projected dual-axis movement");
	test_radar_position[0] = 2055U;
	test_radar_position[1] = 1500U;
	test_radar_ready = 1U;
	test_step();
	test_check(test_flag2 == TEST_NEAREST_STATE && test_motor_x == 0.0f &&
			   test_motor_y == 0.0f && test_motor_w == 0.0f,
			   "reaching the right wander point must resume scanning");
	/* 下一次最低速空圈改向左侧点。 */
	test_circle_flag = 1U;
	test_step();
	test_check(test_flag2 == 26U, "next empty circle must select the other wander point");
	test_radar_ready = 1U;
	test_step();
	test_check(test_flag2 == 26U && test_motor_y == -TASK_START_RADAR_FORWARD_SPEED,
			   "alternating wander point must be on the left side");
	test_check(test_base_count >= previous_base_count + 3U,
			   "each minimum-speed scan circle must reset its yaw base");
}

/**
 * @brief 检查接近时完成满圈及丢失重搜都保留累计减速结果。
 * @param 无。
 * @return 无。
 */
static void test_loss(void)
{
    uint16_t lost_count;
    /* 先以一次满圈建立非默认搜索速度，再选择一个未到位目标。 */
    test_circle_flag = 1U;
    test_step();
    test_publish(1U, 1U, 380U, 100U);
    test_step();
    test_check(test_flag2 == 20U && target_colour == 1U, "loss scenario target selection failed");
    test_circle_flag = 1U;
    test_step();
    test_publish(1U, 1U, 380U, 100U);
    sensor_timer_flag = 1U;
    Task_Sensor();
    sensor_timer_flag = 1U;
    Task_Sensor();
    test_check(task_target_fresh_flag != 0U, "a missed sensor poll must not overwrite unconsumed freshness");
    test_step();
    for (lost_count = 0U; lost_count < TASK_TARGET_LOST_COUNT - 1U; lost_count++)
    {
        test_step();
        test_check(test_flag2 == 20U, "target loss must wait for complete loss threshold");
        test_check(target_x == 380U && target_y == 100U && test_motor_y != 0.0f,
                   "short target loss must retain coordinates and continue approach");
    }
    test_step();
    test_check(test_flag2 == 10U && target_colour == 0U && target_kind == 0U,
               "target loss must return to the mode dispatch state and clear tracking");
    test_check(test_motor_y == 0.0f && test_motor_w == 0.0f, "threshold must issue a stop before searching");
    test_step();
    test_check(test_flag2 == TEST_NEAREST_STATE, "all-colour mode must resume in state 12");
    test_step();
    test_check(test_motor_w == TASK_SPEED_W201_ROUND4, "resumed search must not reset speed");
}

/**
 * @brief 检查补抓时禁橙、同色二号、异色一号以及锁定编号的持续跟踪。
 * @param first_colour 第一次实际抓入颜色。
 * @param next_colour 预期补抓颜色。
 * @return 无。
 */
static void test_supplement(uint8_t first_colour, uint8_t next_colour)
{
    uint8_t expected_idx = (first_colour == next_colour) ? 2U : 1U;
    /* 无论橙色或错误编号多近，都只能从允许的编号中比较纵坐标。 */
    test_enter_supplement(first_colour);
    test_publish(1U, 1U, 380U, 1000U);
    test_publish(2U, 1U, 0U, 0U);
    test_publish(2U, 2U, 0U, 0U);
    test_publish(2U, 3U, 0U, 0U);
    test_publish(3U, 1U, 0U, 0U);
    test_publish(3U, 2U, 0U, 0U);
    test_publish(3U, 3U, 0U, 0U);
    if (next_colour == 2U)
        test_publish(2U, expected_idx, 320U, 500U);
    else
        test_publish(3U, expected_idx, 420U, 500U);
    if (next_colour == 3U) test_circle_flag = 1U;
    test_step();
    test_check(test_flag2 == 20U && target_colour == next_colour && task_target_idx == expected_idx,
               "supplement must ignore orange and use correct same or mixed colour index");
    test_check(test_last_idx[2U] == 3U && test_last_idx[3U] == 3U,
               "search must consume the eligible numbered candidates");
    /* 传感器刷新必须继续读锁定编号，丢失时保留上次有效值。 */
    test_publish(next_colour, expected_idx, 610U, 210U);
    sensor_timer_flag = 1U;
    Task_Sensor();
    test_check(target_x == 610U && target_y == 210U && test_last_idx[next_colour] == expected_idx,
               "sensor must keep following selected target index");
    test_step();
    test_publish(next_colour, expected_idx, 0U, 0U);
    sensor_timer_flag = 1U;
    Task_Sensor();
    test_check(target_x == 610U && target_y == 210U && task_target_fresh_flag == 0U,
               "missing selected index must keep its previous coordinates");
}

/**
 * @brief 检查补抓一圈退出与满圈同周期候选优先级。
 * @param with_target 一表示满圈同时出现有效目标。
 * @return 无。
 */
static void test_supplement_circle(uint8_t with_target)
{
    /* 携带一个黑色物块时，只有橙色不构成允许的补抓目标。 */
    test_enter_supplement(2U);
    test_publish(1U, 1U, 380U, 1000U);
    test_step();
    test_check(test_flag2 == TEST_NEAREST_STATE, "supplement must wait for a complete circle");
    if (with_target != 0U) test_publish(3U, 1U, 380U, 500U);
    test_circle_flag = 1U;
    test_step();
    if (with_target != 0U)
    {
        test_check(test_flag2 == 20U && target_colour == 3U,
                   "valid target on full-circle cycle must take precedence over going home");
    }
    else
    {
        test_check(test_flag2 == 255U && test_motor_w == 0.0f && test_motor_y == 0.0f,
                   "supplement without target must stop and finish after one circle");
        test_step();
        test_check(mode_state == 2U && target_kind == 2U, "one-circle fallback must deliver existing material");
    }
}

/**
 * @brief 检查完成一次搬运后新搜索仍保留已经减半的速度。
 * @param 无。
 * @return 无。
 */
static void test_delivery_speed(void)
{
    /* 两次满圈后以单独橙色结束本次搬运。 */
    test_circle_flag = 1U;
    test_step();
    test_circle_flag = 1U;
    test_step();
    test_publish(1U, 1U, CAM_TARGET_X, CAM_TARGET_Y);
    test_step();
    test_reach(40U);
    test_judge_value = 1U;
    mode_safe_angle = 1U;
    test_reach(100U);
    test_reach(255U);
    test_step();
    test_check(mode_state == 2U, "single orange must finish without supplement");
    /* 模拟送达完成后再次调度寻物，检查状态零没有重置速度。 */
    mode_state = 1U;
    test_step();
    test_step();
    test_check(test_flag2 == TEST_NEAREST_STATE, "delivery must restart nearest search");
    test_step();
    test_check(test_motor_w == TASK_SPEED_W201_ROUND4, "completed delivery must preserve nearest search speed");
}

/**
 * @brief 验证第二圈起开放所有颜色。
 * @param 无。
 * @return 无。
 */
static void test_round_priority(void)
{
    /* 第二圈只出现绿色时应立即选中。 */
    test_publish(3U, 1U, 380U, 500U);
    test_step();
    test_check(test_flag2 == 20U && target_colour == 3U,
               "second circle must enable green targets");
}

/**
 * @brief 验证先搜一圈橙黑再转入全色搜索，并保持分档速度。
 * @param 无。
 * @return 无。
 */
static void test_legacy(void)
{
    static const float expected_speeds[5U] = {
        TASK_SPEED_W201 / 2.0f, TASK_SPEED_W201 / 4.0f, TASK_SPEED_W201 / 4.0f,
        TASK_SPEED_W201 / 4.0f, TASK_SPEED_W201 / 4.0f
    };
    uint8_t round_idx;
    /* 第一圈允许橙黑，绿色坐标仍不会被选中。 */
    test_publish(2U, 1U, 380U, 500U);
    test_publish(3U, 1U, 380U, 600U);
    test_step();
    test_check(test_flag2 == 20U && target_colour == 2U,
               "legacy first circle must select black when orange is absent");
    /* 单独橙色完成后依旧处于第一档，再触发满圈开放黑绿。 */
    test_reach(40U);
    test_judge_value = 1U;
    mode_safe_angle = 1U;
    test_reach(100U);
    test_reach(255U);
    test_step();
    mode_state = 1U;
    test_step();
    test_step();
    test_check(test_flag2 == 11U, "delivery before the first full circle must resume orange-black search");
    test_circle_flag = 1U;
    test_publish(2U, 1U, 380U, 100U);
    test_publish(3U, 1U, 380U, 600U);
    test_step();
    test_check(test_flag2 == 20U && target_colour == 2U,
               "legacy second circle must prefer black over nearer green");
    /* 两个黑色在离墙后结束搬运，使第二档搜索再次可观察。 */
    test_reach(40U);
    test_judge_value = 32U;
    test_reach(100U);
    test_reach(110U);
    mode_safe_angle = 1U;
    angle = 0.0f;
    test_radar_position[1] = 800U;
    test_radar_ready = 1U;
    test_step();
    test_radar_ready = 0U;
    test_check(test_flag2 == 255U, "two captured blocks must finish after wall clearance");
    test_step();
    mode_state = 1U;
    test_step();
    test_step();
    test_step();
    test_check(test_flag2 == 12U && test_motor_w == TASK_SPEED_W201,
               "legacy second circle must keep base speed");
    /* 第三圈降至半速，第四圈进入最低速。 */
    for (round_idx = 0U; round_idx < 2U; round_idx++)
    {
        test_circle_flag = 1U;
        test_step();
        test_check(test_flag2 == 12U && test_motor_w == expected_speeds[round_idx],
                   "legacy search must keep the configured speed before wandering");
    }
    /* 最低速完整一圈无目标后进入雷达游走。 */
    test_circle_flag = 1U;
    test_step();
    test_check(test_flag2 == 26U && test_motor_w == 0.0f,
               "legacy search must wander after a target-free minimum-speed circle");
}

/**
 * @brief 按命令行选择独立场景，进程隔离实际函数的静态状态。
 * @param argc 参数数量。
 * @param argv 场景参数。
 * @return 零表示全部检查通过，非零表示失败。
 */
/**
 * @brief 验证寻物时的贴墙标志在验爪后立即生效，离墙一帧即可放行。
 * @param near_flag 一为模拟收到贴墙帧，零为整轮无雷达帧。
 * @return 无。
 */
static void test_wall_flag(uint8_t near_flag)
{
    /* 在搜寻状态发布一帧恰好等于阈值的墙距。 */
    mode_safe_angle = 1U;
    angle = 0.0f;
    test_radar_position[1] = (uint16_t)TASK_SECOND_WALL_CLEARANCE_MM;
    test_radar_ready = near_flag;
    test_step();
    test_check(test_radar_ready == near_flag, "wall observation must leave the radar frame available");
    test_radar_ready = 0U;

    /* 验爪期间不再提供定位，验证使用搜寻时保存的标志。 */
    test_publish(2U, 1U, CAM_TARGET_X, CAM_TARGET_Y);
    test_step();
    test_reach(40U);
    test_judge_value = 16U;
    test_reach(100U);
    test_reach(110U);
    test_step();
    if (near_flag == 0U)
    {
        test_check(test_flag2 == 10U && test_motor_x == 0.0f && test_motor_y == 0.0f,
                   "search without any radar frame must pass wall clearance");
        return;
    }
    test_check(test_flag2 == 110U && test_motor_x == TASK_SECOND_WALL_CLEARANCE_SPEED_MM_S,
               "cached near-wall flag must start clearance without a fresh frame");

    /* 单帧超过阈值即停车进入补抓。 */
    test_radar_position[1] = (uint16_t)TASK_SECOND_WALL_CLEARANCE_MM + 1U;
    test_radar_ready = 1U;
    test_step();
    test_check(test_flag2 == 10U && test_motor_x == 0.0f && test_motor_y == 0.0f,
               "first far-wall frame must stop clearance");
}

int main(int argc, char **argv)
{
    /* 两种模式共用首绿流程，之后检查各自的搜索状态。 */
    test_check(argc == 2, "one scenario argument is required");
    test_enter_normal((strcmp(argv[1], "legacy") == 0) ? 11U : TEST_NEAREST_STATE);
    if (strcmp(argv[1], "legacy") == 0) test_legacy();
    else if (strcmp(argv[1], "entry") == 0)
    {
        test_publish(1U, 1U, 380U, 100U);
        test_publish(2U, 1U, 380U, 300U);
        test_publish(3U, 1U, 380U, 200U);
        test_step();
        test_check(test_flag2 == 20U && target_colour == 1U && target_y == 100U,
                   "colour priority must beat larger y from another colour");
    }
    else if (strncmp(argv[1], "order", 5U) == 0)
    {
        unsigned int order_idx = (unsigned int)strtoul(argv[1] + 5U, NULL, 10);
        test_check(order_idx < 6U, "order scenario index is out of range");
        test_order(order_idx);
    }
    else if (strcmp(argv[1], "zeros") == 0 || strncmp(argv[1], "axis_", 5U) == 0)
        test_validity(argv[1]);
    else if (strncmp(argv[1], "safe", 4U) == 0)
    {
        test_check(strlen(argv[1]) == 6U && argv[1][4] >= '1' && argv[1][4] <= '2' &&
                   argv[1][5] >= '0' && argv[1][5] <= '1', "safe scenario is malformed");
        test_safe_heading((uint8_t)(argv[1][4] - '0'), (uint8_t)(argv[1][5] - '0'));
    }
    else if (strcmp(argv[1], "speed") == 0) test_speed();
    else if (strcmp(argv[1], "loss") == 0) test_loss();
    else if (strcmp(argv[1], "wall_flag") == 0) test_wall_flag(1U);
    else if (strcmp(argv[1], "wall_no_radar") == 0) test_wall_flag(0U);
    else if (strcmp(argv[1], "black_black") == 0) test_supplement(2U, 2U);
    else if (strcmp(argv[1], "black_green") == 0) test_supplement(2U, 3U);
    else if (strcmp(argv[1], "green_green") == 0) test_supplement(3U, 3U);
    else if (strcmp(argv[1], "green_black") == 0) test_supplement(3U, 2U);
    else if (strcmp(argv[1], "circle_target") == 0) test_supplement_circle(1U);
    else if (strcmp(argv[1], "circle_home") == 0) test_supplement_circle(0U);
    else if (strcmp(argv[1], "delivery_speed") == 0) test_delivery_speed();
    else if (strcmp(argv[1], "round_priority") == 0) test_round_priority();
    else test_check(0, "unknown scenario");
    printf("PASS: nearest search %s\n", argv[1]);
    return 0;
}
