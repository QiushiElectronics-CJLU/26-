# 出门流程回归测试，提取真实启动函数并记录输出。
$ErrorActionPreference = 'Stop'
$taskRoot = Split-Path -Parent $PSScriptRoot
$taskSource = Get-Content -LiteralPath (Join-Path $taskRoot 'Task/Task.c') -Raw -Encoding UTF8
$startFunction = [regex]::Match($taskSource, '(?s)void Task_Start\(void\)\s*\{.*?(?=/\*\*\s*\r?\n)').Value
if (-not $startFunction) { throw '未找到启动函数' }
$startExitYaw = [regex]::Match($taskSource, '(?ms)^static float Task_GetStartExitYaw\(uint8_t zone\).*?^\}').Value
if (-not $startExitYaw) { throw '未找到出发区目标航向映射函数' }
$radarCorrection = [regex]::Match($taskSource, '(?ms)^static void Task_RadarToCenter\(.*?^\}').Value
if (-not $radarCorrection) { throw '未找到前置雷达坐标补偿函数' }
$pointMotion = [regex]::Match($taskSource, '(?ms)^static uint8_t Task_MoveToRadarPoint\(float \w+, float \w+\).*?^\}').Value
if (-not $pointMotion) { throw '未找到接收两个目标坐标的雷达到点函数' }
# 启动流程由主状态机逐步推进，禁止把雷达移动塞进嵌套子状态。
if ($startFunction -match '\bradar_move_state\b') { throw '雷达流程仍使用嵌套子状态。' }
$states = [regex]::Matches($startFunction, '(?m)^\s*case\s+(\d+)[uU]?\s*:') |
    ForEach-Object { $_.Groups[1].Value }
if (($states -join ',') -ne '0,1,2,4,5,6') {
    throw '启动状态必须依次转向、倒车，再进入雷达移动。'
}
# 出门需使用闭环目标航向和原出门定时，不再先直行。
if ($startFunction -notmatch 'Task_TurnToAngle\(Task_GetStartExitYaw\(task_start_zone\)\)' -or
    $startFunction -notmatch 'Task_Delay\(TASK_START_REVERSE_200MS_COUNT\)' -or
    $startFunction -notmatch '-TASK_SPEED_Y101') {
    throw '启动函数缺少按区转向、定时倒车或二百毫秒倒车时长。'
}
$harness = @"
/* 启动流程主机测试，真实状态机来自 Task.c，外设替身记录输出和周期。 */
#include <stdint.h>
#include <stdio.h>
#include <math.h>
#include "Cam.h"
#include "task_data.h"
$([regex]::Matches($taskSource, '(?m)^#define\s+(?:PI|TASK_FIELD_(?:CENTER_[XY]_MM|SIZE_MM)|TASK_START_[A-Z0-9_]+)[ \t]+[^\r\n]+').Value -join "`n")
static uint8_t task_start_zone = 1U;
static uint8_t task_servo_arm_flag, mode_state, circle_done;
static uint8_t radar_flag, task_restart_wait_flag, turn_ready;
static uint16_t radar_position[CAM_POSITION_SIZE];
static uint32_t base_count, delay_count, delay_call_count, last_delay_ticks, turn_call_count;
static float output_x, output_y, output_w, angle, last_turn_target;
/* 断言失败时输出原因并退出。 */
#define TASK_START_TEST_CHECK(condition, message) do { if (!(condition)) { puts(message); return 1; } } while (0)
/** @brief 记录电机输出。 @param x 横移。 @param y 前进。 @param w 旋转。 @return 无。 */
static void Task_Motor_Flag(float x, float y, float w)
{
 /* 保存本次完整电机指令。 */
 output_x=x; output_y=y; output_w=w;
}
/** @brief 按实际调用次数模拟控制周期延时。 @param ticks 目标周期数。 @return 到期为一，否则为零。 */
static uint8_t Task_Delay(uint32_t ticks)
{
 /* 记录目标周期数，每次调用累计一个控制周期，到期后复位。 */
 last_delay_ticks=ticks; delay_call_count++;
 if (++delay_count >= ticks) { delay_count=0U; return 1U; }
 return 0U;
}
/** @brief 记录目标航向并模拟闭环到位。 @param target 目标航向。 @return 一为到位，二为未到位。 */
static uint8_t Task_TurnToAngle(float target)
{
 /* 保存目标航向和调用次数，到位前保持未完成。 */
 last_turn_target=target; turn_call_count++;
 return turn_ready;
}
/** @brief 设置转圈基准。 @param 无。 @return 无。 */
static void IMU_M0_SetTurnOneCircleBase(void)
{
 /* 记录基准设置次数并清除上一圈完成状态。 */
 base_count++; circle_done=0U;
}
/** @brief 返回模拟转圈结果。 @param 无。 @return 是否完成。 */
static uint8_t IMU_M0_IsTurnOneCircle(void)
{
 /* 返回测试指定的实际整圈完成状态。 */
 return circle_done;
}
/** @brief 模拟消费一帧雷达坐标。 @param position 坐标快照。 @return 是否有新帧。 */
uint8_t Cam_Radar_Take(uint16_t position[CAM_POSITION_SIZE])
{
 /* 按真实接口每帧只返回一次。 */
 if (radar_flag == 0U) return 0U;
 radar_flag=0U;
 if ((radar_position[0] == 0U && radar_position[1] == 0U) ||
     radar_position[0] > TASK_FIELD_SIZE_MM || radar_position[1] > TASK_FIELD_SIZE_MM) return 0U;
 position[0]=radar_position[0]; position[1]=radar_position[1];
 return 1U;
}
$radarCorrection
$pointMotion
$startExitYaw
$startFunction
/** @brief 验证四区转向、倒车出门、雷达定位和整圈流程。 @param 无。 @return 零通过，一失败。 */
int main(void)
{
 unsigned round_idx, wait_idx;
 uint32_t turn_delay_start_count;
 const float expected_exit_yaw[4] = {-135.0f, -45.0f, 135.0f, 45.0f};
 /* 验证四区出门斜向目标的坐标补偿仍正确。 */
 {
  const uint16_t raw_position[CAM_POSITION_SIZE] = {1000U,2000U};
  const float yaw_values[] = {0.0f,90.0f,-90.0f,180.0f,45.0f};
  const float expected_x[] = {945.0f,1000.0f,1000.0f,1055.0f,961.1091f};
  const float expected_y[] = {2000.0f,1945.0f,2055.0f,2000.0f,1961.1091f};
  unsigned yaw_idx;
  float center_position[CAM_POSITION_SIZE];
  for (yaw_idx=0U; yaw_idx<5U; yaw_idx++) {
   angle=yaw_values[yaw_idx];
   Task_RadarToCenter(raw_position,center_position);
   TASK_START_TEST_CHECK(fabsf(center_position[0]-expected_x[yaw_idx])<0.01f &&
                        fabsf(center_position[1]-expected_y[yaw_idx])<0.01f,
                        "FAIL: forward radar offset must rotate with yaw");
  }
  {
   const uint16_t border_position[CAM_POSITION_SIZE] = {0U,10U};
   angle=0.0f;
   Task_RadarToCenter(border_position,center_position);
   TASK_START_TEST_CHECK(center_position[0]==-55.0f && center_position[1]==10.0f,
                        "FAIL: corrected coordinates must preserve negative centre positions");
  }
 }
 /* 任意目标点应独立使用传入的 X 和 Y，并只消费一帧雷达坐标。 */
 angle=0.0f;
 radar_position[0]=1055U; radar_position[1]=1200U; radar_flag=1U;
 TASK_START_TEST_CHECK(Task_MoveToRadarPoint(700.0f,1900.0f)==0U && radar_flag==0U &&
                       output_x==TASK_START_RADAR_LATERAL_SPEED && output_y==-TASK_START_RADAR_FORWARD_SPEED &&
                       output_w==0.0f, "FAIL: move to the supplied X and Y");
 TASK_START_TEST_CHECK(Task_MoveToRadarPoint(700.0f,1900.0f)==0U &&
                       output_x==TASK_START_RADAR_LATERAL_SPEED && output_y==-TASK_START_RADAR_FORWARD_SPEED,
                       "FAIL: missing radar must preserve the previous command");
 radar_position[0]=855U; radar_position[1]=1800U; radar_flag=1U;
 TASK_START_TEST_CHECK(Task_MoveToRadarPoint(700.0f,1900.0f)==1U && radar_flag==0U &&
                       output_x==0.0f && output_y==0.0f && output_w==0.0f,
                       "FAIL: reaching both tolerance limits must stop and return success");
 /* 四个出发区均应先转向，再倒车恰好一个出门时长。 */
 for (round_idx=0U; round_idx<4U; round_idx++) {
  task_restart_wait_flag=1U; Task_Start(); task_restart_wait_flag=0U;
  task_start_zone=(uint8_t)(round_idx+1U); mode_state=0U; task_servo_arm_flag=0U;
  radar_position[0]=1500U; radar_position[1]=1500U; radar_flag=1U;
  turn_delay_start_count=delay_call_count;
  turn_ready=0U;
  Task_Start();
  TASK_START_TEST_CHECK(task_servo_arm_flag==1U && output_y==0.0f, "FAIL: open claw before turning without moving");
  Task_Start();
  if (!(last_turn_target==expected_exit_yaw[round_idx] && output_y==0.0f &&
        delay_call_count==turn_delay_start_count)) {
   printf("FAIL: zone=%u target=%.1f expected=%.1f y=%.1f delay_calls=%lu\n",
          (unsigned)(round_idx+1U), last_turn_target, expected_exit_yaw[round_idx], output_y,
          (unsigned long)delay_call_count);
   return 1;
  }
  turn_ready=1U; Task_Start();
  TASK_START_TEST_CHECK(output_x==0.0f && output_y==-TASK_SPEED_Y101 && output_w==0.0f,
                       "FAIL: begin reverse only after heading alignment");
  for (wait_idx=0U; wait_idx<TASK_START_REVERSE_200MS_COUNT-1U; wait_idx++) {
   Task_Start();
   TASK_START_TEST_CHECK(output_y==-TASK_SPEED_Y101 && task_servo_arm_flag==1U,
                        "FAIL: reverse must continue until the configured exit duration");
  }
  Task_Start();
  TASK_START_TEST_CHECK(task_servo_arm_flag==2U && output_x==0.0f && output_y==0.0f && output_w==0.0f &&
                       delay_count==0U && radar_flag==0U &&
                       delay_call_count-turn_delay_start_count==TASK_START_REVERSE_200MS_COUNT &&
                       last_delay_ticks==TASK_START_REVERSE_200MS_COUNT,
                       "FAIL: stop, close claw, reset timer and discard pre-exit radar frame");
  /* 出门后继续原有雷达居中与整圈流程。 */
  Task_Start();
  TASK_START_TEST_CHECK(output_x==0.0f && output_y==0.0f && output_w==0.0f,
                       "FAIL: wait stopped for first post-exit radar frame");
  angle=0.0f; radar_position[0]=1500U; radar_position[1]=1500U; radar_flag=1U;
  Task_Start();
  TASK_START_TEST_CHECK(output_x==0.0f && output_y==0.0f && output_w==0.0f,
                       "FAIL: centered radar position must stop and advance");
  Task_Start();
  TASK_START_TEST_CHECK(output_x==0.0f && output_y==0.0f && output_w==TASK_SPEED_W102 && base_count==round_idx+1U,
                       "FAIL: start full circle after reaching field center");
  circle_done=1U; Task_Start();
  TASK_START_TEST_CHECK(mode_state==1U && output_x==0.0f && output_y==0.0f && output_w==0.0f,
                       "FAIL: stop and enter normal search after the circle");
  turn_ready=0U;
 }
 puts("PASS: four zone headings, aligned timed reverse exit, radar transition and full circle");
 return 0;
}
"@
$buildRoot = Join-Path ([System.IO.Path]::GetTempPath()) ('task-start-fixed-' + [guid]::NewGuid().ToString('N'))
New-Item -ItemType Directory -Path $buildRoot | Out-Null
$sourcePath = Join-Path $buildRoot 'task_start_fixed_test.c'
$binaryPath = Join-Path $buildRoot 'task_start_fixed_test.exe'
try {
    [System.IO.File]::WriteAllText($sourcePath, $harness, [System.Text.UTF8Encoding]::new($false))
    & gcc -std=c99 -Wall -Wextra -I (Join-Path $taskRoot 'Task') -I (Join-Path $taskRoot 'Code') $sourcePath -o $binaryPath -lm
    if ($LASTEXITCODE -ne 0) { throw '测试编译失败' }
    & $binaryPath
    if ($LASTEXITCODE -ne 0) { throw '出门流程测试失败' }
} finally {
    Remove-Item -LiteralPath $sourcePath, $binaryPath -Force -ErrorAction SilentlyContinue
    Remove-Item -LiteralPath $buildRoot -ErrorAction SilentlyContinue
}
