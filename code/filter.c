#include "filter.h"

// �����˲�����
#define alpha  0.95238

// �������˲�����
KF_t KF_Yaw = {
	0.001,            // Q_angle
	0.003,            // Q_bias
	5.0,              // R（提高以抑制磁力计噪声抖动）
	{{1, 0}, {0, 1}}, // P[2][2]
	0.01              // dt（10ms，与 TIM4 周期一致）
};

KF_t KF_Roll = {
	0.001,            // Q_angle
	0.003,            // Q_bias
	5.0,              // R（提高以抑制磁力计噪声抖动）
	{{1, 0}, {0, 1}}, // P[2][2]
	0.01              // dt
};

KF_t KF_Pitch = {
	0.001,            // Q_angle
	0.003,            // Q_bias
	5.0,              // R（提高以抑制磁力计噪声抖动）
	{{1, 0}, {0, 1}}, // P[2][2]
	0.01              // dt
};


// �����˲�
float Mahony_Filter(float gyro, float acc)
{
	return (alpha * gyro + (1 - alpha) * acc);
}


// �������˲�
float Kalman_Filter(KF_t *kf, float obsValue, float ut)		
{
  // �����������ֵ
	kf->Angle = kf->Angle + (ut - kf->Gyro_bias) * kf->dt;

	// 预测协方差 P = F·P·F^T + Q
	kf->P[0][0] = kf->P[0][0] - (kf->P[0][1] + kf->P[1][0]) * kf->dt + kf->P[1][1] * kf->dt * kf->dt + kf->Q_angle;
	kf->P[0][1] = kf->P[0][1] - kf->P[1][1] * kf->dt;
	kf->P[1][0] = kf->P[1][0] - kf->P[1][1] * kf->dt;
	kf->P[1][1] = kf->P[1][1] + kf->Q_bias;

	// 更新卡尔曼增益
	kf->K1 = kf->P[0][0] / (kf->P[0][0] + kf->R);
	kf->K2 = kf->P[1][0] / (kf->P[0][0] + kf->R);

	// 更新状态估计
	kf->Angle = kf->Angle + kf->K1 * (obsValue - kf->Angle);
	kf->Gyro_bias = kf->Gyro_bias + kf->K2 * (obsValue - kf->Angle);

	// 更新协方差 P = (I - K·H)·P（注意：必须先保存旧值，避免原位修改踩数据）
	{
		float p00_old = kf->P[0][0];
		float p01_old = kf->P[0][1];
		kf->P[0][0] = (1 - kf->K1) * p00_old;
		kf->P[0][1] = (1 - kf->K1) * p01_old;
		kf->P[1][0] = kf->P[1][0] - p00_old * kf->K2;
		kf->P[1][1] = kf->P[1][1] - p01_old * kf->K2;
	}
	
	return kf->Angle;
}

