# 提取真实回家状态机，验证雷达超时后转向并交接给 CAM。
$ErrorActionPreference = 'Stop'
$taskDir = Join-Path $PSScriptRoot '../Task'
$codeDir = Join-Path $PSScriptRoot '../Code'
$source = Get-Content -LiteralPath (Join-Path $taskDir 'Task.c') -Raw -Encoding UTF8
$functions = [regex]::Matches($source, '(?ms)^(?:static void Task_RadarToCenter|static uint8_t Task_HomeJudgeValid|void Task_FindHome)\(.*?^\}').Value -join "`n"
$defines = ''
$harness = @"
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include "Cam.h"
#include "task_data.h"
#include "pid_data.h"
$defines
#define CHECK(condition) do { if (!(condition)) { puts("FAIL: " #condition); return 1; } } while (0)
static uint8_t task_restart_wait_flag, mode_safe_angle, mode_state, target_kind = 2U;
static uint8_t task_target_fresh_flag, target_colour, task_home_first_green_flag;
static uint8_t task_home_search_flag, task_home_realign_flag, task_servo_arm_flag, task_motor_flag;
static uint8_t test_flag2, radar_ready_flag, turn_done_flag;
static uint16_t target_x, target_y, judge_flag;
static uint32_t now_ms;
static unsigned turn_count, cam_count;
static float angle, speed_x, speed_y, speed_w, turn_target;
static uint32_t HAL_GetTick(void) { return now_ms; }
static float Task_GetAngleError(float target, float current) { return target - current; }
static uint8_t Task_Delay(uint32_t duration) { (void)duration; return 0U; }
static uint8_t Task_TurnToAngle(float target)
{
    turn_count++;
    turn_target = target;
    return turn_done_flag;
}
static void Task_Motor_Flag(float x, float y, float w) { speed_x = x; speed_y = y; speed_w = w; }
uint8_t Cam_Radar_Take(uint16_t *position)
{
    if (radar_ready_flag == 0U) return 0U;
    radar_ready_flag = 0U;
    position[0] = 1000U;
    position[1] = 600U;
    return 1U;
}
uint8_t Cam_SafeZone_Take(uint16_t *position) { (void)position; cam_count++; return 0U; }
uint8_t Cam_Judge_Take(uint16_t *value) { (void)value; return 0U; }
uint8_t Cam_JudgeRegions_Take(Cam_JudgeRegions *value) { (void)value; return 0U; }
$functions
int main(int argc, char **argv)
{
    unsigned sample_idx;
    CHECK(argc == 2);
    mode_safe_angle = (argv[1][0] == 'b') ? 2U : 1U;
    mode_state = 2U;
    now_ms = UINT32_MAX - 1000U;
    Task_FindHome();
    for (sample_idx = 1U; mode_safe_angle == 1U && sample_idx < TASK_RADAR_SAMPLE_COUNT; sample_idx++) {
        now_ms += 10U;
        radar_ready_flag = 1U;
        Task_FindHome();
    }
    now_ms = (uint32_t)(UINT32_MAX - 1000U + 9999U);
    Task_FindHome();
    CHECK(test_flag2 == 0U && turn_count == 0U && speed_x == 0.0f && speed_y == 0.0f && speed_w == 0.0f);
    now_ms++;
    if (argv[1][0] == 'r' && argv[1][1] == 'a') radar_ready_flag = 1U;
    Task_FindHome();
    CHECK(test_flag2 == 10U && turn_count == 0U);
    Task_FindHome();
    CHECK(test_flag2 == 10U && turn_count == 1U && cam_count == 0U);
    if (argv[1][0] == 'r' && argv[1][1] == 'a')
        CHECK(fabsf(turn_target - atan2f(TASK_SAFE_ZONE_CENTER_OFFSET_MM - 600.0f, 555.0f) * 180.0f / TASK_PI) < 0.01f);
    else
        CHECK(turn_target == ((mode_safe_angle == 1U) ? -90.0f : 90.0f));
    turn_done_flag = 1U;
    Task_FindHome();
    CHECK(test_flag2 == 20U && target_colour == 4U && cam_count == 1U && speed_y == 0.0f);
    for (sample_idx = 0U; sample_idx < TASK_HOME_LOST_COUNT; sample_idx++) Task_FindHome();
    CHECK(test_flag2 == 0U);
    Task_FindHome();
    CHECK(test_flag2 == 0U && turn_count == 2U);
    printf("PASS: home radar timeout %s\n", argv[1]);
    return 0;
}
"@
$build = Join-Path ([IO.Path]::GetTempPath()) ('home-radar-timeout-' + [guid]::NewGuid().ToString('N'))
New-Item -ItemType Directory -Path $build | Out-Null
$testPath = Join-Path $build 'test.c'
$exePath = Join-Path $build 'test.exe'
try {
    [IO.File]::WriteAllText($testPath, $harness, [Text.UTF8Encoding]::new($false))
    & gcc -std=c99 -Wall -Wextra -Werror -Wno-unused-function "-I$taskDir" "-I$codeDir" $testPath (Join-Path $codeDir 'PID.c') (Join-Path $codeDir 'pid_data.c') -lm -o $exePath
    if ($LASTEXITCODE -ne 0) { throw '回家雷达超时测试编译失败。' }
    foreach ($scenario in 'red', 'blue', 'radar') {
        & $exePath $scenario
        if ($LASTEXITCODE -ne 0) { throw "回家雷达超时测试失败：$scenario" }
    }
} finally {
    Remove-Item -LiteralPath $testPath, $exePath -Force -ErrorAction SilentlyContinue
    Remove-Item -LiteralPath $build -ErrorAction SilentlyContinue
}
