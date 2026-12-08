param([switch]$RecenterOnly)
$ErrorActionPreference = 'Stop'
$sourcePath = Join-Path $PSScriptRoot '../Task/Task.c'
$source = Get-Content -LiteralPath $sourcePath -Raw -Encoding UTF8
$sensor = [regex]::Match($source, '(?ms)^void Task_Sensor\(void\).*?^}').Value
$main = [regex]::Match($source, '(?ms)^void Task_Main\(void\).*?^}').Value
$display = [regex]::Matches($source, '(?ms)^static (?:int32_t|void) Task_(?:GetStartYaw|ShowStartConfig)\([^)]*\).*?^}').Value -join "`n"
$restart = [regex]::Matches($source, '(?ms)^static (?:void|uint8_t) Task_\w*Restart\([^\n]*\).*?^}')
$recenter = [regex]::Matches($source, '(?ms)^static (?:void|uint8_t) Task_(?:RadarToCenter|MoveToRadarPoint|Recenter)\([^)]*\).*?^}').Value -join "`n"
$restartDefines = [regex]::Matches($source, '(?m)^#define\s+(?:PI|TASK_HOME_RADAR_TIMEOUT_MS|TASK_(?:RESTART|ESCAPE|RECENTER)_\w+)[^\r\n]*').Value -join "`n"
$harness = @"
#include <stdint.h>
#include <stdio.h>
#include <math.h>
#include <string.h>
#include "Cam.h"
#include "OLED.h"
#include "task_data.h"
$restartDefines
#define CHECK(test) do { if (!(test)) { puts("FAIL: " #test); return 1; } } while (0)
static uint8_t task_start_flag = 1U, mode_state = 2U, task_start_zone = 3U;
static uint8_t sensor_timer_flag, main_timer_flag, motor_emergency_stop_flag;
static uint8_t task_restart_wait_flag, task_restart_value, task_restart_fresh_flag;
static uint8_t task_cam_ready_flag, mode_safe_angle;
static uint8_t oled_ok_buffer, oled_ok_visible;
static unsigned oled_ok_write_count;
static uint8_t task_target_idx, task_target_fresh_flag, target_colour, target_kind;
static uint8_t task_home_realign_flag, task_home_search_flag, task_home_first_green_flag;
static uint8_t task_motor_flag, task_servo_arm_flag;
static uint16_t target_x, target_y, judge_flag, test_flag1, test_flag2, test_flag3;
static uint8_t frame_ready, frame_value, huart6;
static uint8_t radar_ready;
static uint16_t radar_position[CAM_POSITION_SIZE];
static uint32_t now_ms;
static unsigned stop_count, start_count, home_count, search_count, yaw_reset_count;
static unsigned start_reset_count, home_reset_count, search_reset_count;
static float angle, speed_x, speed_y, speed_w;
static uint8_t Task_TakeTimerFlag(volatile uint8_t *flag)
{
    uint8_t value = *flag;
    *flag = 0U;
    return value;
}
void Cam_ReadPositoion(void) {}
uint8_t Cam_Reset_Take(uint8_t *value)
{
    if (!frame_ready) return 0U;
    *value = frame_value;
    frame_ready = 0U;
    return 1U;
}
void Cam_ClearData(void) {}
uint8_t Cam_Radar_Peek(uint16_t position[CAM_POSITION_SIZE])
{
    if (!radar_ready) return 0U;
    position[0] = radar_position[0];
    position[1] = radar_position[1];
    return 1U;
}
uint8_t Cam_Radar_Take(uint16_t position[CAM_POSITION_SIZE])
{
    if (Cam_Radar_Peek(position) == 0U) return 0U;
    radar_ready = 0U;
    return 1U;
}
static uint8_t Task_TargetTake(uint8_t colour, uint8_t idx, uint16_t *position)
{ (void)colour; (void)idx; (void)position; return 0U; }
static float IMU_M0_GetYaw(void) { return 0.0f; }
static uint32_t HAL_GetTick(void) { return now_ms; }
static void IMU_M0_ResetTurnOneCircle(void) {}
static void Uart_Printf(void *uart, const char *format, ...) { (void)uart; (void)format; }
static void Task_SetStartZone(uint8_t zone) { if (zone == 3U) ++yaw_reset_count; }
static void Task_PreStart(void) {}
static void Task_Start(void) { if (task_restart_wait_flag) ++start_reset_count; else ++start_count; }
static void Task_FineTarget(void) { if (task_restart_wait_flag) ++search_reset_count; else ++search_count; }
static void Task_FindHome(void) { if (task_restart_wait_flag) ++home_reset_count; else ++home_count; }
static void MotorM370_SetSpeeds(float a, float b, float c) { if (!a && !b && !c) ++stop_count; }
static void Task_Motor_Flag(float x, float y, float w)
{ speed_x = x; speed_y = y; speed_w = w; task_motor_flag = 100U; }
static uint8_t Task_Delay(uint32_t count) { (void)count; return 1U; }
static void Task_ResetTurn(void) {}
void OLED_Clear(void) { oled_ok_buffer = 0U; }
void OLED_Update(void) { oled_ok_visible = oled_ok_buffer; }
void OLED_ClearArea(int16_t x, int16_t y, uint8_t width, uint8_t height)
{ if (x == 0 && y <= 48 && y + height > 48 && width != 0U) oled_ok_buffer = 0U; }
void OLED_UpdateArea(int16_t x, int16_t y, uint8_t width, uint8_t height)
{ if (x == 0 && y <= 48 && y + height > 48 && width != 0U) oled_ok_visible = oled_ok_buffer; }
void OLED_ShowString(int16_t x, int16_t y, char *value, uint8_t font_size)
{
    if (x == 0 && y == 48 && font_size == OLED_8X16 && strcmp(value, "OK") == 0)
    {
        oled_ok_buffer = 1U;
        ++oled_ok_write_count;
    }
}
void OLED_ShowChar(int16_t x, int16_t y, char value, uint8_t font_size)
{ (void)x; (void)y; (void)value; (void)font_size; }
void OLED_ShowSignedNum(int16_t x, int16_t y, int32_t value, uint8_t length, uint8_t font_size)
{ (void)x; (void)y; (void)value; (void)length; (void)font_size; }
$display
$($restart.Value -join "`n")
$recenter
$main
$sensor
static void tick(uint8_t ready, uint8_t value)
{
    frame_ready = ready;
    frame_value = value;
    sensor_timer_flag = 1U;
    Task_Sensor();
    main_timer_flag = 1U;
    Task_Main();
}
static int check_recenter(void)
{
    unsigned step_idx, before;
    const unsigned initial_start_count = start_count;
    mode_state = 1U;
    radar_ready = 1U;
    radar_position[0] = 1000U;
    radar_position[1] = 1200U;
    before = search_count;
    for (step_idx = 0U; step_idx < TASK_RECENTER_STILL_COUNT; ++step_idx) tick(1U, 0U);
    CHECK(search_count == before + TASK_RECENTER_STILL_COUNT && speed_y == 0.0f && !task_home_search_flag);
    speed_w = 60.0f;
    for (step_idx = 0U; step_idx < 60U; ++step_idx) tick(1U, 0U);
    radar_ready = 0U;
    tick(0U, 0U);
    radar_ready = 1U;
    for (step_idx = 0U; step_idx < TASK_RECENTER_STILL_COUNT - 2U; ++step_idx) tick(1U, 0U);
    radar_position[0] += 4U;
    tick(1U, 0U);
    CHECK(speed_w == 60.0f && speed_x == 0.0f && speed_y == 0.0f);
    before = search_count;
    tick(1U, 0U);
    CHECK(search_count == before && speed_w == 0.0f && speed_x == 500.0f && speed_y == 1000.0f);
    radar_ready = 0U;
    task_motor_flag = 0U;
    tick(0U, 0U);
    CHECK(search_count == before && speed_x == 500.0f && speed_y == 1000.0f && speed_w == 0.0f);
    CHECK(task_motor_flag == 0U);
    radar_ready = 1U;
    radar_position[0] = 1555U;
    radar_position[1] = 1500U;
    tick(1U, 0U);
    CHECK(search_count == before && speed_x == 0.0f && speed_y == 0.0f && speed_w == 0.0f);
    CHECK(task_home_search_flag != 0U && mode_state == 1U && start_count == initial_start_count);
    tick(1U, 0U);
    CHECK(search_count == before + 1U);
    puts("PASS: radar stall detection, retained velocity during frame loss, and search re-entry");
    return 0;
}
int main(int argc, char **argv)
{
    if (argc == 2 && strcmp(argv[1], "recenter") == 0) return check_recenter();
    Task_ShowStartConfig();
    sensor_timer_flag = 1U;
    Task_Sensor();
    Task_Main();
    CHECK(!oled_ok_visible && oled_ok_write_count == 0U);
    tick(1U, 1U);
    CHECK(oled_ok_visible && oled_ok_write_count == 1U);
    tick(1U, 2U);
    Task_ShowStartConfig();
    CHECK(oled_ok_visible && oled_ok_write_count == 1U);
    CHECK(home_count == 2U && stop_count == 0U && !task_motor_flag);
    mode_state = 1U;
    tick(1U, 0U);
    CHECK(search_count == 1U);
    task_motor_flag = 100U;
    task_servo_arm_flag = 2U;
    tick(1U, 2U);
    CHECK(stop_count == 1U && search_count == 1U);
    CHECK(!task_motor_flag && !task_servo_arm_flag);
    CHECK(start_reset_count == 1U && search_reset_count == 1U && home_reset_count == 1U);
    tick(1U, 2U);
    tick(0U, 0U);
    CHECK(stop_count == 1U && search_count == 1U && start_count == 0U);
    tick(1U, 0U);
    CHECK(yaw_reset_count == 0U && mode_state == 1U && task_restart_wait_flag == 1U);
    now_ms = 1999U;
    tick(1U, 0U);
    CHECK(yaw_reset_count == 0U && start_count == 0U);
    now_ms = 2000U;
    tick(1U, 2U);
    CHECK(yaw_reset_count == 0U && stop_count == 1U && task_restart_wait_flag == 1U);
    now_ms = 3000U;
    tick(1U, 0U);
    now_ms = 4999U;
    tick(1U, 0U);
    CHECK(yaw_reset_count == 0U && start_count == 0U);
    now_ms = 5000U;
    tick(0U, 0U);
    CHECK(yaw_reset_count == 1U && mode_state == 0U && start_count == 0U);
    tick(0U, 0U);
    CHECK(start_count == 1U);
    motor_emergency_stop_flag = 1U;
    mode_state = 1U;
    now_ms = UINT32_MAX - 999U;
    tick(1U, 2U);
    tick(1U, 0U);
    now_ms = 1000U;
    tick(0U, 0U);
    CHECK(yaw_reset_count == 2U);
    tick(0U, 0U);
    CHECK(start_count == 1U && motor_emergency_stop_flag == 1U);
    motor_emergency_stop_flag = 0U;
    mode_state = 1U;
    now_ms = UINT32_MAX - 499U;
    tick(1U, 1U);
    CHECK(speed_x == 0.0f && speed_y == -TASK_ESCAPE_REVERSE_SPEED_MM_S && speed_w == 0.0f && task_motor_flag == 100U);
    CHECK(search_count == 1U && search_reset_count == 2U);
    now_ms = 499U;
    tick(1U, 1U);
    CHECK(speed_y == -TASK_ESCAPE_REVERSE_SPEED_MM_S && search_count == 1U);
    now_ms = 500U;
    tick(0U, 0U);
    CHECK(speed_y == 0.0f && search_count == 1U);
    tick(1U, 1U);
    CHECK(speed_y == 0.0f && search_count == 1U);
    tick(1U, 0U);
    tick(0U, 0U);
    CHECK(mode_state == 1U && search_count > 1U);
    tick(1U, 1U);
    CHECK(speed_y == -TASK_ESCAPE_REVERSE_SPEED_MM_S);
    motor_emergency_stop_flag = 1U;
    tick(0U, 0U);
    CHECK(speed_y == 0.0f);
    motor_emergency_stop_flag = 0U;
    tick(1U, 1U);
    CHECK(speed_y == 0.0f);
    tick(1U, 0U);
    tick(1U, 1U);
    CHECK(speed_y == -TASK_ESCAPE_REVERSE_SPEED_MM_S);
    tick(1U, 2U);
    CHECK(speed_y == 0.0f && !task_motor_flag && home_reset_count == 3U);
    tick(1U, 0U);
    now_ms += 2000U;
    tick(1U, 0U);
    if (check_recenter() != 0) return 1;
    CHECK(oled_ok_visible && oled_ok_write_count == 1U);
    puts("PASS: first valid CAM frame draws OK on OLED row four once");
    puts("PASS: CAM escape, restart, repeated flags, missing frame, tick wrap, emergency stop");
    return 0;
}
"@

$searchFunctions = [regex]::Matches($source, '(?ms)^(?:static void Task_RadarToCenter|static uint8_t Task_MoveToRadarPoint|static uint8_t Task_TargetTake|void Task_FineTarget|void Task_Sensor)\(.*?^}')
$homeFunctions = [regex]::Matches($source, '(?ms)^(?:static uint8_t Task_HomeJudgeValid|void Task_FindHome)\(.*?^}')
$searchFixture = Join-Path $PSScriptRoot 'task_nearest_search_test.c'
$searchInclude = @"
static uint8_t task_restart_wait_flag, task_restart_value, task_restart_fresh_flag;
uint8_t Cam_Reset_Take(uint8_t *value) { (void)value; return 0U; }
$($searchFunctions.Value -join "`n")
"@
$homeAtPush = ($homeFunctions.Value -join "`n") -replace 'static uint8_t home_state(?:\s*=\s*\d+U)?;', 'static uint8_t home_state = 41U;'
$greenHarness = @"
#define main nearest_search_fixture_main
#include "$($searchFixture.Replace('\','/'))"
#undef main
static uint8_t task_motor_flag;
static uint32_t HAL_GetTick(void) { return 0U; }
$restartDefines
#define Task_TurnToAngle(heading) ((void)(heading), 1U)
#include "pid_data.h"
#define Task_GetAngleError(target, current) ((target) - (current))
#define speed_x test_motor_x
#define speed_y test_motor_y
#define TASK_HOME_DEFAULT_BACKWARD_SPEED_MM_S 500.0f
#define Cam_JudgeRegions_Take(value) ((void)(value), 0U)
#undef Task_Delay
#define Task_Delay(time) ((void)(time), push_finished)
static uint8_t push_finished;
$homeAtPush

/** @brief 验证首绿推进完成前后重发进入不同寻物入口。 @param argc 参数数量。 @param argv 测试场景。 @return 零表示通过。 */
int main(int argc, char **argv)
{
    uint8_t before_grab = (uint8_t)(argc > 1 && strcmp(argv[1], "before-grab") == 0);
    push_finished = (uint8_t)(argc > 1 && strcmp(argv[1], "after-push") == 0);
    /* 用真实寻物状态机抓取并验爪，再调用回家推进状态。 */
    if (!before_grab)
    {
        test_step();
        test_publish(3U, 1U, CAM_TARGET_X, CAM_TARGET_Y);
        test_step();
        test_reach(40U);
        test_reach(100U);
        test_reach(255U);
        test_step();
        test_check(mode_state == 2U && task_home_first_green_flag == 1U, "first green in transit");
        Task_FindHome();
        test_check(task_home_first_green_flag == (uint8_t)!push_finished, "first green must complete at end of push");
    }

    /* 复位寻物子状态后，首绿未完成进入状态一，已完成进入状态十。 */
    task_restart_wait_flag = 1U;
    Task_FineTarget();
    task_home_first_green_flag = 0U;
    task_restart_wait_flag = 0U;
    Task_FineTarget();
    test_check(test_flag2 == (push_finished ? 10U : 1U), "search entry after CAM restart");
    printf("PASS: first green restart %s\n", argv[1]);
    return 0;
}
"@
$build = Join-Path ([System.IO.Path]::GetTempPath()) ('task-cam-restart-' + [guid]::NewGuid().ToString('N'))
New-Item -ItemType Directory -Path $build | Out-Null
$testPath = Join-Path $build 'test.c'
$exePath = Join-Path $build 'test.exe'
$searchPath = Join-Path $build 'task_nearest_search_function.inc'
try {
    [System.IO.File]::WriteAllText($testPath, $harness)
    $codeDir = Join-Path $PSScriptRoot '../Code'
    & gcc -std=c99 -Wall -Wextra -Werror -Wno-unused-function -Wno-unused-variable "-I$codeDir" "-I$(Split-Path $sourcePath)" $testPath -lm -o $exePath
    if ($LASTEXITCODE -ne 0) { throw '重发车测试编译失败。' }
    if ($RecenterOnly) {
        & $exePath recenter
        if ($LASTEXITCODE -ne 0) { throw '寻物停滞回中测试失败。' }
        return
    }
    & $exePath
    if ($LASTEXITCODE -ne 0) { throw '重发车测试失败。' }
    [System.IO.File]::WriteAllText($searchPath, $searchInclude)
    [System.IO.File]::WriteAllText($testPath, $greenHarness)
    & gcc -std=c99 -Wall -Wextra -Werror -Wno-type-limits "-I$build" "-I$(Split-Path $sourcePath)" "-I$codeDir" $testPath (Join-Path $codeDir 'PID.c') (Join-Path $codeDir 'pid_data.c') -lm -o $exePath
    if ($LASTEXITCODE -ne 0) { throw '首绿重发测试编译失败。' }
    foreach ($scenario in @('before-grab', 'before-push', 'after-push')) {
        & $exePath $scenario
        if ($LASTEXITCODE -ne 0) { throw "首绿重发测试失败：$scenario" }
    }
} finally {
    Remove-Item -LiteralPath $testPath, $exePath, $searchPath -ErrorAction SilentlyContinue
    Remove-Item -LiteralPath $build -ErrorAction SilentlyContinue
}
