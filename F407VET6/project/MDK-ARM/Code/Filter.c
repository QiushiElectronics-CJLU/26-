#include "Filter.h"

/**
 * @brief 初始化一维标量卡尔曼滤波器
 * @param filter 滤波器实例指针
 * @param initial_estimate 初始估计值
 * @param initial_covariance 初始估计误差协方差
 * @param process_noise 过程噪声协方差 Q
 * @param measurement_noise 测量噪声协方差 R
 * @return 无
 */
void KalmanFilter_Init(KalmanFilter_t *filter, float initial_estimate,
					   float initial_covariance, float process_noise,
					   float measurement_noise)
{
	/* 检查滤波器实例指针 */
	if (filter == 0)
	{
		return;
	}

	/* 保存滤波器初始状态与噪声参数 */
	filter->estimate = initial_estimate;
	filter->covariance = initial_covariance;
	filter->process_noise = process_noise;
	filter->measurement_noise = measurement_noise;
}

/**
 * @brief 使用单次测量值更新一维标量卡尔曼滤波器
 * @param filter 滤波器实例指针
 * @param measurement 当前测量值
 * @return 滤波后的估计值，实例指针为空时返回测量值
 */
float KalmanFilter_Update(KalmanFilter_t *filter, float measurement)
{
	float kalman_gain;
	float innovation_covariance;

	/* 检查滤波器实例指针 */
	if (filter == 0)
	{
		return measurement;
	}

	/* 预测当前估计误差协方差 */
	filter->covariance += filter->process_noise;

	/* 计算卡尔曼增益所需的测量创新协方差 */
	innovation_covariance = filter->covariance + filter->measurement_noise;
	if (innovation_covariance == 0.0f)
	{
		return filter->estimate;
	}

	/* 根据测量值校正当前估计值 */
	kalman_gain = filter->covariance / innovation_covariance;
	filter->estimate += kalman_gain * (measurement - filter->estimate);

	/* 更新校正后的估计误差协方差 */
	filter->covariance *= (1.0f - kalman_gain);

	return filter->estimate;
}
