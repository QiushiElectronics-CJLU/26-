/* 安全区旋转前判断回归，复用真实抓取状态机和主机视觉替身。 */
#include <string.h>
#include "pid_data.h"
/* 对应 Task.c 中 Home 默认偏移的私有后退速度。 */
#define TASK_HOME_DEFAULT_BACKWARD_SPEED_MM_S 500.0f
/* 兼容早期测试场景使用的安全区参数名称。 */
#define CAM_SAFETY_X1 CAM_SAFETY_X21
#define CAM_SAFETY_Y1 CAM_SAFETY_Y2
#define CAM_ERROR_Y2 CAM_ERROR_Y1
#define SAFE_ZONE_APPROACH_ALIGN_COUNT TASK_HOME_FORWARD_COUNT
#define TASK_SAFE_ZONE_LOST_STOP_COUNT TASK_HOME_LOST_COUNT
#define main task_grab_regression_main
#include "task_double_grab_test.c"
#undef main

static uint8_t task_motor_flag;
static uint8_t final_judge_ready;
static Cam_JudgeRegions final_judge_value;
static uint8_t early_return_flag;
static unsigned turn_count;
static uint16_t safe_coordinates[2] = {CAM_SAFETY_X1, CAM_SAFETY_Y1};
static uint8_t home_delay_test_enabled_flag;
static uint32_t home_delay_test_count;

/**
 * @brief 模拟原子消费新的判断帧。
 * @param value 接收判断快照。
 * @return 一表示取得新帧，零表示无新帧。
 */
static uint8_t home_judge_take(uint16_t *value)
{
    /* 消费标志，防止同一帧被重复累计。 */
    if (judge_ready == 0U) return 0U;
    judge_ready = 0U;
    *value = judge_value;
    return 1U;
}

/**
 * @brief 模拟消费回家第二次转正后的判断字段。
 * @param value 接收新判断值的地址。
 * @return 一表示已取得新数据，零表示缺帧。
 */
uint8_t Cam_JudgeRegions_Take(Cam_JudgeRegions *value)
{
    /* 消费同一帧的三区快照。 */
    if (final_judge_ready == 0U) return 0U;
    final_judge_ready = 0U;
    *value = final_judge_value;
    return 1U;
}

/* 回家使用可消费的视觉帧和可记录的转角接口。 */
static uint32_t HAL_GetTick(void) { return 0U; }
#undef Cam_Judge_Take
#define Cam_Judge_Take(value) home_judge_take(value)
#define Cam_SafeZone_GetFlag() (1U)
#define Cam_SafeZone_GetData() (safe_coordinates)
#define Task_GetAngleError(target, current) ((target) - (current))
#define Task_TurnToAngle(target) ((void)(target), turn_count++, 1U)
#undef Task_Delay
/**
 * @brief 为黑色推进序列测试提供可控的周期延时。
 * @param target_counter 完成延时所需的调用次数。
 * @return 延时完成返回一，否则返回零。
 */
static uint8_t home_test_delay(uint32_t target_counter)
{
    /* 其余历史场景保持立即完成，黑色序列场景按配置周期计数。 */
    if (home_delay_test_enabled_flag == 0U)
        return 1U;
    if (++home_delay_test_count >= target_counter)
    {
        home_delay_test_count = 0U;
        return 1U;
    }
    return 0U;
}
#define Task_Delay(target_counter) home_test_delay(target_counter)
#include "task_home_judge_function.inc"

/**
 * @brief 验证安全区连续缺数的停车阈值和恢复清零。
 * @param precision_flag 为一时进入转正后的精定位。
 * @param finish_alignment_flag 为一时继续验证精定位缺帧及对齐完成。
 * @return 无。
 */
static void check_safe_zone_loss(uint8_t precision_flag, uint8_t finish_alignment_flag)
{
    unsigned step_idx;

    /* 从真实雷达定向入口进入视觉粗定位。 */
    mode_state = 2U;
    mode_safe_angle = 2U;
    target_kind = 2U;
    angle = 90.0f;
    judge_ready = 0U;
    radar_coordinates[0] = 1000U;
    radar_coordinates[1] = 2000U;
    for (step_idx = 0U; step_idx < TASK_RADAR_SAMPLE_COUNT; step_idx++)
    {
        radar_ready = 1U;
        Task_FindHome();
    }
    Task_FindHome();
    check(test_flag2 == 20U, "FAIL: must enter visual approach after radar heading");
    Task_FindHome();
    check(test_flag2 == 20U && motor_y == 0.0f, "FAIL: must wait stopped for first visual coordinate");

    if (precision_flag != 0U)
    {
        float previous_x;
        float previous_y;
        float previous_w;

        /* 粗定位末尾开始断帧，跨越转正和默认横移进入精定位。 */
        target_x = CAM_SAFETY_X1;
        target_y = CAM_SAFETY_Y1;
        task_target_fresh_flag = 1U;
        Task_FindHome();
        for (step_idx = 0U; step_idx < SAFE_ZONE_APPROACH_ALIGN_COUNT; step_idx++)
        {
            if (step_idx < SAFE_ZONE_APPROACH_ALIGN_COUNT - TASK_SAFE_ZONE_LOST_STOP_COUNT + 1U)
                task_target_fresh_flag = 1U;
            Task_FindHome();
        }
        check(test_flag2 == 30U, "FAIL: must reach heading correction");
        Task_FindHome();
        Task_FindHome();
        if (finish_alignment_flag == 0U)
            return;
        previous_x = motor_x;
        previous_y = motor_y;
        previous_w = motor_w;
        angle += 10.0f;
        Task_FindHome();
        check(test_flag2 == 32U && motor_x == previous_x && motor_y == previous_y && motor_w != previous_w,
              "FAIL: precision must hold XY motion and correct heading without a new frame");
        angle -= 10.0f;
        target_x = CAM_SAFETY_X21;
        target_y = CAM_SAFETY_Y2 - (uint16_t)PID_home_y.out_deadzone - 1U;
        task_target_fresh_flag = 1U;
        Task_FindHome();
        check(test_flag2 == 32U && motor_y > 0.0f, "FAIL: precision must resume on a new visual coordinate");
        previous_x = motor_x;
        previous_y = motor_y;
        previous_w = motor_w;
        for (step_idx = 0U; step_idx <= TASK_SAFE_ZONE_LOST_STOP_COUNT; step_idx++)
        {
            Task_FindHome();
            check(test_flag2 == 32U && motor_x == previous_x && motor_y == previous_y && motor_w == previous_w,
                  "FAIL: missing precision frames must retain the previous command");
        }
        target_y = CAM_SAFETY_Y2;
        final_judge_ready = 1U;
        final_judge_value = (Cam_JudgeRegions){0U, 0U, 4096U};
        angle += 10.0f;
        task_target_fresh_flag = 1U;
        Task_FindHome();
        check(test_flag2 == 32U && motor_w != 0.0f,
              "FAIL: XY alignment must wait while heading is outside its deadzone");
        angle -= 10.0f;
        task_target_fresh_flag = 1U;
        Task_FindHome();
        for (step_idx = 0U; step_idx < TASK_SAFE_ZONE_FINAL_ALIGN_COUNT; step_idx++)
            Task_FindHome();
        check(test_flag2 == 32U, "FAIL: missing precision frames must not count as alignment");
        for (step_idx = 1U; step_idx < TASK_SAFE_ZONE_FINAL_ALIGN_COUNT; step_idx++)
        {
            task_target_fresh_flag = 1U;
            Task_FindHome();
        }
        check(test_flag2 == 30U, "FAIL: fresh XYZ-aligned frames must enter final judge");
        check(final_judge_ready == 0U, "FAIL: final judge must discard frames from before XYZ alignment");
        return;
    }

    /* 两轮连续四次缺数之间补一帧，新帧必须清零计数。 */
    target_x = CAM_SAFETY_X1;
    target_y = CAM_SAFETY_Y1 - CAM_ERROR_Y2 - 1U;
    task_target_fresh_flag = 1U;
    Task_FindHome();
    for (step_idx = 1U; step_idx < TASK_SAFE_ZONE_LOST_STOP_COUNT; step_idx++)
        Task_FindHome();
    check(test_flag2 == 21U && motor_y > 0.0f, "FAIL: short visual loss must continue approach");
    task_target_fresh_flag = 1U;
    Task_FindHome();
    for (step_idx = 1U; step_idx < TASK_SAFE_ZONE_LOST_STOP_COUNT; step_idx++)
    {
        Task_FindHome();
        check(test_flag2 == 21U && motor_y > 0.0f, "FAIL: new visual frame must reset loss counter");
    }
    Task_FindHome();
    check(test_flag2 == 0U && target_colour == 0U && motor_x == 0.0f && motor_y == 0.0f && motor_w == 0.0f,
          "FAIL: loss threshold must stop and return to radar heading");
}

/**
 * @brief 推进回家流程至接近安全区完成。
 * @param 无。
 * @return 无。
 */
static void reach_home_check(void)
{
    unsigned step_count;
    /* 正九十度模式下使用中心坐标完成安全区接近。 */
    angle = 90.0f;
    mode_safe_angle = 2U;
    Task_FindHome();
    Task_FindHome();
    for (step_count = 1U; step_count < SAFE_ZONE_APPROACH_ALIGN_COUNT; step_count++)
        Task_FindHome();
    /* 开始检查并丢弃到位前残留的判断帧。 */
    judge_value = 16U;
    judge_ready = 1U;
    Task_FindHome();
    check(judge_ready == 0U, "FAIL: must discard judge frame from approach");
    judge_ready = 0U;
    check(turn_count == 0U, "FAIL: must check judge before first absolute turn");
    check(motor_x == 0 && motor_y == 0 && motor_w == 0, "FAIL: judge check must stop");
}

/**
 * @brief 验证接近时持续复核物块，转向后的中心对准不再触发复核重整。
 * @param scenario 运动场景名称。
 * @return 无。
 */
static void check_moving_judge(const char *scenario)
{
    unsigned step_count;
    int lost = strcmp(scenario, "lost-different") == 0;
    int same = strcmp(scenario, "forward-same") == 0;
    int timeout = strcmp(scenario, "forward-timeout") == 0;
    int unstable = strcmp(scenario, "forward-unstable") == 0;

    /* 中心对准场景先通过原有停车复核，其余场景从发现安全区开始。 */
    judge_ready = 0U;
    if (strcmp(scenario, "center-different") == 0)
    {
        reach_home_check();
        for (step_count = 0U; step_count < TASK_JUDGE_STABLE_FRAME_COUNT; step_count++)
        {
            judge_value = 256U; judge_ready = 1U;
            Task_FindHome();
        }
        Task_FindHome();
        Task_FindHome();
        check(test_flag2 == 32U, "FAIL: center setup");
        target_x = CAM_SAFETY_X21;
        target_y = CAM_SAFETY_Y2 - (uint16_t)PID_home_y.out_deadzone - 1U;

        /* 转向后的航向越界、组合不合法和缺帧均不应打断中心对准。 */
        angle = 0.0f;
        for (step_count = 0U; step_count < TASK_JUDGE_TIMEOUT_COUNT * 3U; step_count++)
        {
            judge_ready = (step_count < TASK_JUDGE_STABLE_FRAME_COUNT) ? 1U : 0U;
            judge_value = 4096U;
            Task_FindHome();
            check(mode_state == 2U && test_flag2 == 32U,
                  "FAIL: post-turn heading/judge must not interrupt alignment");
            check(motor_y > 0, "FAIL: post-turn alignment must retain motion");
            if (step_count < TASK_JUDGE_STABLE_FRAME_COUNT)
                check(judge_ready == 1U, "FAIL: post-turn alignment must not consume judge");
        }
        return;
    }
    else
    {
        angle = 90.0f; mode_safe_angle = 2U;
        safe_coordinates[1] = CAM_SAFETY_Y1 - CAM_ERROR_Y2 - 1U;
        Task_FindHome(); Task_FindHome();
        check(test_flag2 == 20U && motor_y > 0, "FAIL: forward setup");
    }

    /* 跨越多个原超时窗口，缺帧或判断变化均不得触发回家重整。 */
    for (step_count = 0U; step_count < TASK_JUDGE_TIMEOUT_COUNT * 3U; step_count++)
    {
        if (lost && step_count == TASK_JUDGE_STABLE_FRAME_COUNT - 1U)
        {
            target_x = 0U; target_y = 0U;
        }
        judge_ready = timeout ? 0U : 1U;
        judge_value = same || (unstable && step_count % 2U == 0U) ? 256U : 16U;
        Task_FindHome();
        if (mode_state == 1U) break;
        if (step_count + 1U < TASK_JUDGE_STABLE_FRAME_COUNT)
            check(motor_y > 0, "FAIL: must retain motion while judge is pending");
        if (!same && !timeout && !unstable && step_count + 1U == TASK_JUDGE_STABLE_FRAME_COUNT)
            check(0, "FAIL: stable mismatch during motion must realign immediately");
    }
    if (same || timeout || unstable)
        check(mode_state == 2U && test_flag2 == 20U && motor_y > 0,
              "FAIL: pending live judge must keep moving without timeout");
    else
    {
        /* 失败当周期覆盖之前的前进输出，下一周期必须进入原有分离动作。 */
        check(mode_state == 1U, "FAIL: moving judge timeout/mismatch must realign");
        check(motor_x == 0 && motor_y == 0 && motor_w == 0, "FAIL: moving mismatch must stop immediately");
        Task_FineTarget();
        check(test_flag2 == 151U, "FAIL: moving mismatch must execute separation");
    }
    check(judge_flag == 256U, "FAIL: moving check must preserve baseline");
}

/**
 * @brief 验证停车和前进期间按当前组合规则放行，不要求与抓取结果相同。
 * @param moving 一表示检查前进阶段，零表示检查旋转前停车阶段。
 * @param value 本次新判断值。
 * @param valid 一表示组合应当合法，零表示应当重整。
 * @param first_green 一表示首次绿色搬运阶段。
 * @return 无。
 */
static void check_combination(uint8_t moving, uint16_t value, uint8_t valid, uint8_t first_green)
{
    unsigned frame_idx;
    uint16_t grab_judge = judge_flag;
    /* 模拟对应搬运阶段，并保留抓取末尾的判断值供检查。 */
    task_home_first_green_flag = first_green;
    judge_ready = 0U;
    if (moving != 0U)
    {
        angle = 90.0f; mode_safe_angle = 2U;
        safe_coordinates[1] = CAM_SAFETY_Y1 - CAM_ERROR_Y2 - 1U;
        Task_FindHome(); Task_FindHome();
    }
    else
        reach_home_check();

    /* 连续相同的新帧达到阈值前不应作出组合判断。 */
    for (frame_idx = 0U; frame_idx < TASK_JUDGE_STABLE_FRAME_COUNT; frame_idx++)
    {
        judge_ready = 1U; judge_value = value;
        Task_FindHome();
        if (frame_idx + 1U < TASK_JUDGE_STABLE_FRAME_COUNT)
            check(mode_state == 2U && turn_count == 0U, "FAIL: premature combination decision");
    }
    if (valid != 0U)
    {
        check(mode_state == 2U, "FAIL: legal combination must pass even when changed");
        Task_FindHome();
        if (moving != 0U)
            check(motor_y > 0, "FAIL: legal combination must keep approaching");
        else
            check(turn_count == 1U, "FAIL: legal combination must allow turn");
    }
    else
    {
        check(mode_state == 1U, "FAIL: illegal combination must realign");
        check(motor_x == 0 && motor_y == 0 && motor_w == 0, "FAIL: illegal combination must stop");
        if (value == 0U)
        {
            uint8_t previous_arm_flag = task_servo_arm_flag;
            /* 空爪直接重新搜索，不执行抬爪分离；首绿阶段恢复仅找绿色。 */
            Task_FineTarget();
            check(test_flag2 == (first_green != 0U ? 1U : 10U),
                  "FAIL: empty claw must restart target search directly");
            check(task_servo_arm_flag == previous_arm_flag, "FAIL: empty claw must skip separation");
            check(task_home_search_flag == 0U, "FAIL: search request must be consumed");
        }
        else
        {
            Task_FineTarget();
            check(test_flag2 == 151U, "FAIL: illegal combination must execute separation");
        }
        /* 首绿阶段复核失败后，重新抓取仍必须只放行单个绿色。 */
        if (first_green != 0U)
        {
            target_x = CAM_TARGET_X; target_y = CAM_TARGET_Y;
            judge_value = 16U; judge_ready = 1U;
            reach(100U);
            for (frame_idx = 0U; frame_idx < TASK_JUDGE_STABLE_FRAME_COUNT; frame_idx++)
                Task_FineTarget();
            check(test_flag2 == 150U, "FAIL: failed first delivery must retain first-green rules");
        }
    }
    check(judge_flag == (valid != 0U || first_green == 0U ? grab_judge : 16U),
          "FAIL: safety-zone check must not overwrite grab judge");
}

/**
 * @brief 验证首绿仅在安全区放置流程完成后退出特殊阶段。
 * @param 无。
 * @return 无。
 */
static void check_first_delivery(void)
{
    unsigned step_count;
    /* 首次绿色抓取通过后仍处于首绿搬运阶段。 */
    check(task_home_first_green_flag == 1U, "FAIL: first-green phase must survive grab completion");
    check_safe_zone_loss(1U, 0U);
    target_x = CAM_SAFETY_X21;
    target_y = CAM_SAFETY_Y2;
    for (step_count = 0U; step_count < TASK_SAFE_ZONE_FINAL_ALIGN_COUNT; step_count++)
    {
        judge_ready = 1U;
        task_target_fresh_flag = 1U;
        Task_FindHome();
    }
    check(test_flag2 == 30U, "FAIL: first delivery XYZ alignment");
    /* 首绿通过三区复核，推进完成时才清除首绿身份。 */
    final_judge_value = (Cam_JudgeRegions){0U, 0U, 256U};
    for (step_count = 0U; step_count < TASK_JUDGE_STABLE_FRAME_COUNT; step_count++)
    {
        final_judge_ready = 1U;
        Task_FindHome();
        check(task_home_first_green_flag == 1U, "FAIL: first-green phase cleared before delivery");
    }
    Task_FindHome();
    check(task_home_first_green_flag == 1U, "FAIL: first-green phase cleared before push completion");
    Task_FindHome();
    Task_FindHome();
    Task_FindHome();
    check(mode_state == 1U && task_home_first_green_flag == 0U,
          "FAIL: completed first delivery must enable ordinary combinations");
}

/**
 * @brief 验证三区复核、横推回位修正航向及拒绝后退。
 * @param regions 同一帧三区物块数量。
 * @param kind 投放种类。
 * @param expected_x 预期横推速度，零表示无需横推。
 * @param rejected_flag 一表示区域三非法，需要后退。
 * @return 无。
 */
static void check_final_judge(Cam_JudgeRegions regions, uint8_t kind, float expected_x, uint8_t rejected_flag)
{
    unsigned step_idx;
    const unsigned push_count = ((expected_x < 0.0f) == (kind == 2U))
                                ? TASK_FINAL_CLEAN_OUT_COUNT : TASK_FINAL_CLEAN_IN_COUNT;

    /* 精定位从实际回家流程进入，丢弃对齐前的三区帧。 */
    check_safe_zone_loss(1U, 0U);
    target_kind = kind;
    target_x = kind == 2U ? CAM_SAFETY_X21 : CAM_SAFETY_X22;
    target_y = CAM_SAFETY_Y2;
    final_judge_ready = 1U;
    final_judge_value = (Cam_JudgeRegions){0U, 0U, 4096U};
    for (step_idx = 0U; step_idx < TASK_SAFE_ZONE_FINAL_ALIGN_COUNT; step_idx++)
    {
        task_target_fresh_flag = 1U;
        Task_FindHome();
    }
    check(test_flag2 == 30U && final_judge_ready == 0U, "FAIL: alignment must discard stale regions");

    /* 区域三非法时，即使两侧变化也必须优先后退。 */
    for (step_idx = 0U; step_idx < TASK_JUDGE_STABLE_FRAME_COUNT; step_idx++)
    {
        final_judge_ready = 1U;
        final_judge_value = regions;
        if (rejected_flag != 0U)
            final_judge_value.left = (uint16_t)(step_idx % 2U);
        Task_FindHome();
        if (step_idx + 1U < TASK_JUDGE_STABLE_FRAME_COUNT)
            check(motor_x == 0.0f && motor_y == 0.0f && task_motor_flag != 101U, "FAIL: unstable frame moved chassis");
    }
    if (rejected_flag != 0U)
    {
        check(motor_x == 0.0f && motor_y == -TASK_SPEED_Y303 && motor_w == 0.0f, "FAIL: invalid center must reverse");
        Task_FindHome();
        Task_FindHome();
        check(mode_state == 1U && task_home_search_flag == 1U && task_servo_arm_flag == 0U &&
              task_motor_flag != 101U && task_home_first_green_flag == 0U, "FAIL: rejection must resume grabbing");
        return;
    }

    /* 横推按配置时长执行，无新坐标时按同样时长反向回位。 */
    if (expected_x != 0.0f)
    {
        angle -= 15.0f;
        if (early_return_flag != 0U)
        {
            /* 去程中观察到的坐标不接管，横推完成后开始回程。 */
            for (step_idx = 0U; step_idx + 1U < TASK_FINAL_CLEAN_IN_COUNT; step_idx++)
            {
                if (step_idx == 4U)
                    task_target_fresh_flag = 1U;
                Task_FindHome();
                check(test_flag2 == 61U && motor_x == expected_x,
                      "FAIL: outbound coordinate interrupted the push");
            }
            Task_FindHome();
            check(test_flag2 == 63U, "FAIL: push completion must start return");
            angle += 15.0f;
            target_y = CAM_SAFETY_Y2 - (uint16_t)PID_home_y.out_deadzone - 1U;
            task_target_fresh_flag = 1U;
            Task_FindHome();
            check(test_flag2 == 32U && motor_y > 0.0f && task_target_fresh_flag == 0U,
                  "FAIL: fresh return coordinates must take over in the same cycle");
            return;
        }

        for (step_idx = 0U; step_idx < push_count; step_idx++)
        {
            Task_FindHome();
            check(motor_x == expected_x && motor_y == 0.0f && motor_w != 0.0f,
                  "FAIL: wrong lateral push or missing heading correction");
        }

        {
            for (step_idx = 0U; step_idx < push_count; step_idx++)
            {
                Task_FindHome();
                check(motor_x == -expected_x && motor_y == 0.0f && motor_w != 0.0f,
                      "FAIL: wrong lateral return or missing heading correction");
            }
            Task_FindHome();
            check(test_flag2 == 32U && motor_x == 0.0f && motor_y == 0.0f && task_motor_flag != 101U,
                  "FAIL: lateral return must resume precision alignment");
            angle += 15.0f;
        }
        for (step_idx = 0U; step_idx < TASK_SAFE_ZONE_FINAL_ALIGN_COUNT; step_idx++)
        {
            task_target_fresh_flag = 1U;
            Task_FindHome();
        }
        check(test_flag2 == 30U, "FAIL: realignment must repeat three-region check");
        for (step_idx = 0U; step_idx < TASK_JUDGE_STABLE_FRAME_COUNT; step_idx++)
        {
            final_judge_ready = 1U;
            final_judge_value = (Cam_JudgeRegions){0U, 0U, regions.center};
            Task_FindHome();
        }
    }

    /* 完整组合合法才允许开闸前推。 */
    Task_FindHome();
    check(task_motor_flag == 101U && task_servo_arm_flag == 1U, "FAIL: legal regions must allow placement");
}

/**
 * @brief 验证三区含黑色或绿色时执行配置次数推进及前进、后退、前进序列。
 * @param 无。
 * @return 无。
 */
static void check_push_sequence(Cam_JudgeRegions regions, const char *material_name)
{
    unsigned step_idx;
    unsigned push_idx;

    /* 指定黑色或绿色通过三区稳定复核，触发配置次数的推进。 */
    check_final_judge(regions, 2U, 0.0f, 0U);
    home_delay_test_enabled_flag = 1U;
    for (push_idx = 0U; push_idx < TASK_PUSH_TOTAL_COUNT; push_idx++)
    {
        for (step_idx = 0U; step_idx < TASK_TIME_PUSH; step_idx++)
            Task_FindHome();
        if (push_idx + 1U < TASK_PUSH_TOTAL_COUNT)
            check(test_flag2 == 41U && task_motor_flag == 101U,
                  "FAIL: configured material push count ended early");
    }
    check(test_flag2 == 43U && motor_y == TASK_SPEED_Y303,
          "FAIL: placement must move forward after configured pushes");
    for (step_idx = 0U; step_idx < TASK_TIME_PUSH; step_idx++)
        Task_FindHome();
    check(test_flag2 == 44U && motor_y == -TASK_SPEED_Y304,
          "FAIL: placement must reverse after the forward move");
    for (step_idx = 0U; step_idx < TASK_TIME_BACK_PUSH; step_idx++)
        Task_FindHome();
    check(test_flag2 == 45U && motor_y == TASK_SPEED_Y303,
          "FAIL: placement must move forward again after reversing");
    for (step_idx = 0U; step_idx < TASK_TIME_PUSH; step_idx++)
        Task_FindHome();
    check(motor_w == TASK_SPEED_W303, "FAIL: placement must rotate after the final forward move");
    printf("PASS: %s push sequence (%u pushes)\n", material_name, (unsigned)TASK_PUSH_TOTAL_COUNT);
}

/**
 * @brief 验证三区无黑色时保留原推进、后退和旋转流程。
 * @param 无。
 * @return 无。
 */
static void check_no_black_placement(void)
{
    unsigned step_idx;

    /* 单橙通过复核，不应进入黑绿专用推进序列。 */
    check_final_judge((Cam_JudgeRegions){0U, 0U, 1U}, 1U, 0.0f, 0U);
    home_delay_test_enabled_flag = 1U;
    for (step_idx = 0U; step_idx < TASK_TIME_PUSH; step_idx++)
        Task_FindHome();
    check(test_flag2 == 42U && motor_y == -TASK_SPEED_Y303,
          "FAIL: non-black placement must keep the original single-push reverse");
    for (step_idx = 0U; step_idx < TASK_TIME_BACK; step_idx++)
        Task_FindHome();
    check(motor_w == TASK_SPEED_W303, "FAIL: non-black placement must rotate after reversing");
}

/**
 * @brief 运行指定的回家状态机回归场景。
 * @param argc 参数数量。
 * @param argv 参数列表。
 * @return 零表示场景通过。
 */
int main(int argc, char **argv)
{
    unsigned step_count;
    int same;
    /* 先通过真实首次绿色抓取检查，取得上一阶段判断值。 */
    check(argc >= 2, "FAIL: missing scenario");
    if (strncmp(argv[1], "final-", 6U) == 0)
    {
        if (strcmp(argv[1], "final-blue") == 0)
            check_final_judge((Cam_JudgeRegions){0U, 16U, 4096U}, 2U, 0.0f, 1U);
        else if (strcmp(argv[1], "final-empty-center") == 0)
            check_final_judge((Cam_JudgeRegions){0U, 16U, 0U}, 2U, 0.0f, 1U);
        else if (strcmp(argv[1], "final-either-side") == 0)
            check_final_judge((Cam_JudgeRegions){16U, 16U, 512U}, 2U, -TASK_FINAL_CLEAN_OUT_SPEED, 0U);
        else if (strcmp(argv[1], "final-green-black-limit-right") == 0)
            check_final_judge((Cam_JudgeRegions){16U, 32U, 512U}, 2U, TASK_FINAL_CLEAN_IN_SPEED, 0U);
        else if (strcmp(argv[1], "final-right-blue") == 0 || strcmp(argv[1], "final-first-green-right-blue") == 0)
        {
            task_home_first_green_flag = (strcmp(argv[1], "final-first-green-right-blue") == 0) ? 1U : 0U;
            check_final_judge((Cam_JudgeRegions){0U, 4096U, 256U}, 2U, TASK_FINAL_CLEAN_IN_SPEED, 0U);
        }
        else if (strcmp(argv[1], "final-return-handoff") == 0)
        {
            early_return_flag = 1U;
            check_final_judge((Cam_JudgeRegions){0U, 4096U, 256U}, 2U, TASK_FINAL_CLEAN_IN_SPEED, 0U);
        }
        else if (strcmp(argv[1], "final-black-inner") == 0)
            check_final_judge((Cam_JudgeRegions){16U, 1U, 256U}, 2U, TASK_FINAL_CLEAN_IN_SPEED, 0U);
        else if (strcmp(argv[1], "final-black-outer") == 0)
            check_final_judge((Cam_JudgeRegions){4096U, 16U, 256U}, 2U, -TASK_FINAL_CLEAN_OUT_SPEED, 0U);
        else if (strcmp(argv[1], "final-orange-inner") == 0)
            check_final_judge((Cam_JudgeRegions){16U, 0U, 1U}, 1U, -TASK_FINAL_CLEAN_IN_SPEED, 0U);
        else if (strcmp(argv[1], "final-orange-outer") == 0)
            check_final_judge((Cam_JudgeRegions){16U, 1U, 1U}, 1U, TASK_FINAL_CLEAN_OUT_SPEED, 0U);
        else if (strcmp(argv[1], "final-black-green-over-three") == 0)
            check_final_judge((Cam_JudgeRegions){0U, 0U, 544U}, 2U, 0.0f, 1U);
        else if (strcmp(argv[1], "final-black-push-sequence") == 0)
            check_push_sequence((Cam_JudgeRegions){16U, 0U, 32U}, "black");
        else if (strcmp(argv[1], "final-green-push-sequence") == 0)
            check_push_sequence((Cam_JudgeRegions){256U, 0U, 512U}, "green");
        else if (strcmp(argv[1], "final-no-black-placement") == 0)
            check_no_black_placement();
        else
            check_final_judge((Cam_JudgeRegions){16U, 0U, 512U}, 2U, 0.0f, 0U);
        printf("PASS: %s\n", argv[1]);
        return 0;
    }
    if (strcmp(argv[1], "safe-zone-loss") == 0 || strcmp(argv[1], "safe-zone-precision-loss") == 0)
    {
        check_safe_zone_loss(strcmp(argv[1], "safe-zone-precision-loss") == 0 ? 1U : 0U, 1U);
        printf("PASS: %s threshold and fresh-frame reset\n", argv[1]);
        return 0;
    }
    target_x = CAM_TARGET_X; target_y = CAM_TARGET_Y; green_ready = 1U;
    reach(100U); reach(255U); Task_FineTarget();
    check(mode_state == 2U && judge_flag == 256U, "FAIL: grab baseline");
    if (strcmp(argv[1], "first-delivered") == 0)
    {
        check_first_delivery();
        puts("PASS: first-green delivery lifecycle");
        return 0;
    }
    if (strcmp(argv[1], "rule") == 0)
    {
        check(argc == 6 || argc == 7, "FAIL: missing rule parameters");
        /* 可指定抓取末尾值，验证单黑之后允许空爪的例外。 */
        if (argc == 7) judge_flag = (uint16_t)strtoul(argv[6], NULL, 0);
        check_combination((uint8_t)atoi(argv[2]), (uint16_t)strtoul(argv[3], NULL, 0),
                          (uint8_t)atoi(argv[4]), (uint8_t)atoi(argv[5]));
        return 0;
    }
    if (strncmp(argv[1], "forward-", 8U) == 0 ||
        strcmp(argv[1], "center-different") == 0 || strcmp(argv[1], "lost-different") == 0)
    {
        check_moving_judge(argv[1]);
        puts("PASS: moving safety-zone judge scenario");
        return 0;
    }
    reach_home_check();
    same = strcmp(argv[1], "same") == 0;
    /* 没有新帧时不能重复累计，必须持续停车等待。 */
    for (step_count = 0U; step_count < TASK_JUDGE_STABLE_FRAME_COUNT; step_count++)
        Task_FindHome();
    check(turn_count == 0U && mode_state == 2U, "FAIL: missing frames must wait");
    if (strcmp(argv[1], "timeout") == 0 || strcmp(argv[1], "unstable") == 0)
    {
        /* 无帧或持续变化超过原超时窗口仍应停车等待，不进入分离重整。 */
        for (step_count = 0U; step_count < TASK_JUDGE_TIMEOUT_COUNT * 3U; step_count++)
        {
            judge_ready = (strcmp(argv[1], "unstable") == 0);
            judge_value = (step_count % 2U == 0U) ? 256U : 16U;
            Task_FindHome();
            check(mode_state == 2U && test_flag2 == 22U && turn_count == 0U,
                  "FAIL: pending stopped judge must wait without timeout");
            check(motor_x == 0 && motor_y == 0 && motor_w == 0,
                  "FAIL: pending stopped judge must remain stopped");
        }
        /* 长时间等待后，新的连续合法帧仍应正常放行。 */
        for (step_count = 0U; step_count < TASK_JUDGE_STABLE_FRAME_COUNT; step_count++)
        {
            judge_ready = 1U; judge_value = 256U;
            Task_FindHome();
        }
        Task_FindHome();
        check(mode_state == 2U && turn_count == 1U,
              "FAIL: valid frames after long wait must allow turn");
        puts("PASS: pending safety-zone judge has no timeout");
        return 0;
    }
    else
    {
        /* 仅连续相同的新帧达到阈值后才允许作出决定。 */
        judge_value = same ? 256U : 16U;
        for (step_count = 0U; step_count < TASK_JUDGE_STABLE_FRAME_COUNT; step_count++)
        {
            judge_ready = 1U;
            Task_FindHome();
            if (step_count + 1U < TASK_JUDGE_STABLE_FRAME_COUNT)
                check(turn_count == 0U && mode_state == 2U, "FAIL: premature judge decision");
        }
    }
    if (same)
    {
        /* 判断通过后的下一周期才进入原来的转角状态。 */
        Task_FindHome();
        check(turn_count == 1U && mode_state == 2U, "FAIL: matching judge must allow turn");
    }
    else
    {
        /* 失败时停车返回寻物，下一周期执行原有抬爪分离起点。 */
        check(mode_state == 1U && turn_count == 0U, "FAIL: mismatch/timeout must return to separation");
        check(motor_x == 0 && motor_y == 0 && motor_w == 0, "FAIL: failure must stop");
        Task_FineTarget();
        check(task_servo_arm_flag == 1U && test_flag2 == 151U, "FAIL: must execute existing separation");
        Task_FineTarget();
        check(test_flag2 == 152U, "FAIL: realignment request must be consumed once");
    }
    check(judge_flag == 256U, "FAIL: recheck must preserve previous grab judge");
    puts("PASS: safety-zone judge scenario");
    return 0;
}
