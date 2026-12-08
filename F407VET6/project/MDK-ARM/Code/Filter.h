#ifndef __FILTER_H
#define __FILTER_H

typedef struct
{
	float estimate;             // 当前估计值
	float covariance;           // 当前估计误差协方差
	float process_noise;        // 过程噪声协方差 Q
	float measurement_noise;    // 测量噪声协方差 R
} KalmanFilter_t;

// 初始化一维标量卡尔曼滤波器
void KalmanFilter_Init(KalmanFilter_t *filter, float initial_estimate,
					   float initial_covariance, float process_noise,
					   float measurement_noise);

// 输入测量值并返回滤波后的估计值
float KalmanFilter_Update(KalmanFilter_t *filter, float measurement);

#endif
