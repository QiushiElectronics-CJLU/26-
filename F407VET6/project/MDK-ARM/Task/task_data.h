/* 任务雷达定位、视觉定位、速度与时间参数，供任务状态机统一使用。 */
#ifndef TASK_DATA_H
#define TASK_DATA_H /* 防止头文件重复包含。 */

/* ==================== 雷达定位参数 ==================== */

/* 场地坐标以地图左上角为原点，X 向右、Y 向下，距离单位为毫米。 */
#define TASK_FIELD_SIZE_MM 3000U
/* 场地中心和两个安全区共有的 X 坐标，单位毫米。 */
#define TASK_FIELD_CENTER_X_MM 1500.0f
/* 场地中心的 Y 坐标，单位毫米。 */
#define TASK_FIELD_CENTER_Y_MM 1500.0f
/* 红区中心距上边界、蓝区中心距下边界的距离，单位毫米。 */
#define TASK_SAFE_ZONE_CENTER_OFFSET_MM 180.0f
/* 雷达安装位置沿车头方向领先车体中心的距离，单位毫米。 */
#define TASK_RADAR_FORWARD_OFFSET_MM 55.0f
/* 雷达定位时各车身方向允许的到位误差，单位毫米。 */
#define TASK_START_POSITION_ERROR_MM 100.0f
/* 起步雷达定向后的车身左右平移速度，单位毫米每秒。 */
#define TASK_START_RADAR_LATERAL_SPEED 500.0f
/* 起步雷达定向后的车身前后速度，单位毫米每秒。 */
#define TASK_START_RADAR_FORWARD_SPEED 1000.0f
/* 二抓前退出离墙阶段所需的安全区墙距阈值，单位毫米。 */
#define TASK_SECOND_WALL_CLEARANCE_MM 700.0f
/* 二抓前沿安全区墙面法线离墙的速度，单位毫米每秒。 */
#define TASK_SECOND_WALL_CLEARANCE_SPEED_MM_S 500.0f
/* 最低速空场扫描后的游走点纵坐标，位于场地中线。 */
#define TASK_WANDER_POINT_Y_MM 1500.0f
/* 距左侧无安全区墙面一米的游走点横坐标。 */
#define TASK_WANDER_POINT_X_LEFT_MM 1000.0f
/* 距右侧无安全区墙面一米的游走点横坐标。 */
#define TASK_WANDER_POINT_X_RIGHT_MM 2000.0f
/* 起步和安全区雷达定向等待的有效定位帧数。 */
#define TASK_RADAR_SAMPLE_COUNT 10U
/* 起步和安全区雷达定向取平均的末尾有效定位帧数。 */
#define TASK_RADAR_AVERAGE_COUNT 5U
/* 雷达定向后从另一半场向安全区直行的控制周期数。 */
#define TASK_HOME_FORWARD_COUNT 25U

/* ==================== 底盘几何参数 ==================== */

/* 圆周率，用于角度与弧度换算。 */
#define TASK_PI (3.1415926f)
/* 两个前轮安装角三十度的正弦值。 */
#define TASK_WHEEL_SIN_30 (0.5f)
/* 两个前轮安装角三十度的余弦值。 */
#define TASK_WHEEL_COS_30 (0.866f)
/* 驱动轮半径，单位毫米。 */
#define TASK_WHEEL_RADIUS_MM (35U)
/* 驱动轮距底盘旋转中心的半径，单位毫米。 */
#define TASK_CHASSIS_RADIUS_MM (100U)

/* ==================== 恢复与安全阈值 ==================== */

/* 收到 CAM 有效零值后，重发车前保持停车两秒。 */
#define TASK_RESTART_DELAY_MS 2000U
/* 找物块时小范围卡死的倒车速度，单位毫米每秒。 */
#define TASK_ESCAPE_REVERSE_SPEED_MM_S 500.0f
/* 每次小范围卡死只执行一次定时倒车，单位毫秒。 */
#define TASK_ESCAPE_REVERSE_MS 1000U
/* 连续五百个十毫秒周期内有效雷达坐标停滞时触发居中。 */
#define TASK_RECENTER_STILL_COUNT 500U
/* 停滞窗口内雷达各轴相对首帧的最大变化量，单位毫米。 */
#define TASK_RECENTER_POSITION_DELTA_MM 30
/* 到达中心后从寻物入口继续，保留已确认的抓取进度。 */
#define TASK_RECENTER_SEARCH_REQUEST 2U
/* 回家等待雷达定向的超时时间，单位毫秒。 */
#define TASK_HOME_RADAR_TIMEOUT_MS 10000U

/* ==================== 相机定位参数 ==================== */

/* -------------------- 物资定位 -------------------- */
/* 第一次抓取到达矩形的横坐标下界，包含边界，单位像素。 */
#define TASK_FIRST_TARGET_X_MIN 275U
/* 第一次抓取到达矩形的横坐标上界，包含边界，单位像素。 */
#define TASK_FIRST_TARGET_X_MAX 500U
/* 第一次抓取到达矩形的纵坐标下界，包含边界，单位像素。 */
#define TASK_FIRST_TARGET_Y_MIN 300U
/* 第一次抓取到达矩形的纵坐标上界，包含边界，单位像素。 */
#define TASK_FIRST_TARGET_Y_MAX 440U
/* 物资到位时的目标横坐标，单位为像素。 */
#define CAM_TARGET_X 390
/* 物资到位时的目标纵坐标，单位为像素。 */
#define CAM_TARGET_Y 374
/* 物资到位时的横向允许误差，单位为像素。 */
#define CAM_ERROR_X1 30
/* 物资到位时的纵向允许误差，单位为像素。 */
#define CAM_ERROR_Y1 20
/* 远距离与近距离接近的纵坐标分界，单位为像素。 */
#define TASK_TARGET_NEAR_Y 225U
/* 近距离横向偏差超过该像素值时，选择旋转后退分支。 */
#define TASK_TARGET_BRANCH_ERROR_X 250U

/* -------------------- 第二次抓取定位 -------------------- */
/* 第二次抓取到位时的目标横坐标，单位为像素。 */
#define TASK_SECOND_TARGET_X 390
/* 第二次抓取到位时的目标纵坐标，单位为像素。 */
#define TASK_SECOND_TARGET_Y 277
/* 第二次抓取近段横向误差不超过此值时平移，否则旋转后退，单位像素。 */
#define TASK_SECOND_BRANCH_ERROR_X 250U
/* 第二次抓取的远近接近纵坐标分界，小于该值时使用远段控制，单位像素。 */
#define TASK_SECOND_NEAR_Y 225U

/* -------------------- 安全区最终定位 -------------------- */
/* 安全区最终定位的第一组目标横坐标，单位为像素。 */
#define CAM_SAFETY_X21 500
/* 安全区最终定位的第二组目标横坐标，单位为像素。 */
#define CAM_SAFETY_X22 288
/* 安全区最终定位的目标纵坐标，单位为像素。 */
#define CAM_SAFETY_Y2 255
/* ==================== 底盘速度参数 ==================== */

/* -------------------- 第一步：出门 -------------------- */
/* 出门直行的前进速度，单位毫米每秒。 */
#define TASK_SPEED_Y101 2000.0f
/* 出门第二次直行后原地逆时针转一圈的角速度，单位度每秒。 */
#define TASK_SPEED_W102 480.0f

/* -------------------- 第二步：搜索并接近物块 -------------------- */
/* 搜索物块以及目标丢失后重新搜索的旋转速度，单位度每秒。 */
#define TASK_SPEED_W201 300.0f
/* 第三圈搜索旋转速度，为基础搜索速度的一半，单位度每秒。 */
#define TASK_SPEED_W201_ROUND3 200.0f
/* 第四圈及以后搜索旋转速度，为基础搜索速度的四分之一，单位度每秒。 */
#define TASK_SPEED_W201_ROUND4 100.0f

/* 接近物块时优先左右转向对准的旋转速度，单位度每秒。 */
#define TASK_SPEED_W202 90.0f
/* 物块横向对准后调整前后距离的速度，单位毫米每秒。 */
#define TASK_SPEED_Y201 700.0f

/* 近距离接近物块的独立前进速度，单位毫米每秒。 */
#define TASK_SPEED_Y201_NEAR 250.0f
/* 近距离接近物块时左右平移的速度，单位毫米每秒。 */
#define TASK_SPEED_X201 250.0f

/* 物块距离过近时持续后退的速度，单位毫米每秒。 */
#define TASK_SPEED_Y201_CLOSE_BACK 100.0f

/* -------------------- 第三步：抓取并检查物块 -------------------- */
/* 抓取前进及分离重试时前后移动的速度，单位毫米每秒。 */
#define TASK_SPEED_Y202 500.0f
/* 抓取后左右摆头及摆回的旋转速度，单位度每秒。 */
#define TASK_SPEED_W203 240.0f

/* 分离重试时连续三段左右摆动的旋转速度，单位度每秒。 */
#define TASK_SPEED_W204 480.0f

/* -------------------- 第四步：搜索并接近安全区 -------------------- */
/* 雷达定向后向安全区直行的速度，单位毫米每秒。 */
#define TASK_SPEED_Y301 1500.0f

/* -------------------- 第五步：安全区中心对准 -------------------- */
/* 向安全区内侧横推的速度，单位毫米每秒。 */
#define TASK_FINAL_CLEAN_IN_SPEED 600.0f
/* 向安全区外侧横推的速度，单位毫米每秒。 */
#define TASK_FINAL_CLEAN_OUT_SPEED 600.0f

/* -------------------- 第六步：推进物块并后退 -------------------- */
/* 将物块向前推入安全区的速度，单位毫米每秒。 */
#define TASK_SPEED_Y303 750.0f
/* 推进完成后旋转的角速度，单位度每秒。 */
#define TASK_SPEED_W303 240.0f

/* ==================== 动作持续时间参数 ==================== */

/* -------------------- 第一步：出门 -------------------- */
/* 出门第一次直行的持续时间。 */
#define TASK_DELAY_TIME_100 200

/* -------------------- 第三步：抓取并检查物块 -------------------- */
/* 等待爪子抬起或落下的时间。 */
#define TASK_TIME_GRAB 20
/* 抓取时前进至框内的时间，分离重试时作为前后移动的基准时间。 */
#define TASK_TIME_FANDB 50
/* 抓取后摆头及摆回的单段持续时间。 */
#define TASK_TIME_ECSTASY 10
/* 分离重试时旋转清障的基准时间。 */
#define TASK_TIME_SPIN 18

/* -------------------- 第六步：推进物块并后退 -------------------- */
/* 黑色或绿色物块推进的总次数，包含首次推进。 */
#define TASK_PUSH_TOTAL_COUNT 4U
/* 将物块向前推进的持续时间。 */
#define TASK_TIME_PUSH 100
/* 推进完成后后退的持续时间。 */
#define TASK_TIME_BACK 120
/* 黑色或绿色物块推进流程中后退的速度。 */
#define TASK_SPEED_Y304 500
/* 黑色或绿色物块推进流程中后退的持续时间。 */
#define TASK_TIME_BACK_PUSH TASK_TIME_BACK 
/* 向安全区内侧横推的时间，单位为十毫秒控制周期。 */
#define TASK_FINAL_CLEAN_IN_COUNT 130U
/* 向安全区外侧横推的时间，单位为十毫秒控制周期。 */
#define TASK_FINAL_CLEAN_OUT_COUNT 75U


/* ==================== 状态判断与连续帧阈值 ==================== */

/* 物块种类判断连续相同新帧的确认数量。 */
#define TASK_JUDGE_STABLE_FRAME_COUNT 10U
/* 抓取和回家复核允许的黑色与绿色物块合计上限。 */
#define TASK_BLACK_GREEN_MAX_COUNT 3U
/* 判断等待累计达到该控制周期数后进入分离重试流程，新帧不重置计数。 */
#define TASK_JUDGE_TIMEOUT_COUNT 50U
/* 精定位到位后的复核超时，单位为十毫秒控制周期。 */
#define TASK_JUDGE2_TIMEOUT_COUNT 50U
/* 目标连续丢失后重新搜索的控制周期数量。 */
#define TASK_TARGET_LOST_COUNT 50U
/* 转向误差连续处于允许范围内十次后，才报告到位。 */
#define TASK_TURN_STABLE_COUNT 10U
/* 抓取前目标连续对准的控制周期数量。 */
#define TASK_TARGET_ALIGN_COUNT 10U
/* Home 精定位 X、Y、W 三轴连续到位的新坐标帧数。 */
#define TASK_SAFE_ZONE_FINAL_ALIGN_COUNT 5U
/* 精定位连续缺少安全区坐标时返回雷达定向的控制周期数。 */
#define TASK_HOME_LOST_COUNT 10U



#endif /* TASK_DATA_H */
