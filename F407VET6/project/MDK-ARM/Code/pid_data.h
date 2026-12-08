#ifndef PID_DATA_H
#define PID_DATA_H /* 防止 PID 数据头文件重复包含。 */

#include "PID.h"

/* 抓取 Y 方向的 PID 控制器。 */
extern PID_t PID_grab_y;
/* 抓取 W 方向的 PID 控制器。 */
extern PID_t PID_grab_w;
/* 归位 X 方向的 PID 控制器。 */
extern PID_t PID_home_x;
/* 归位 Y 方向的 PID 控制器。 */
extern PID_t PID_home_y;
/* 角度 PID 控制器。 */
extern PID_t PID_angle;
/* 雷达地图 X 方向 PID 控制器。 */
extern PID_t PID_radar_x;
/* 雷达地图 Y 方向 PID 控制器。 */
extern PID_t PID_radar_y;

#endif
