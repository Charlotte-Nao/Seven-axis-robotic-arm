#ifndef DM_GRAVITY_H
#define DM_GRAVITY_H

#include "../../application/global_data.h"

// q为模型关节角(rad)，tau为模型关节的重力补偿力矩(Nm)。
void gravity_calculate(const float q[ARM_MOTOR_NUM], float tau[ARM_MOTOR_NUM]);

// 共用URDF几何，输出末端位置(m)、旋转矩阵；jacobian传NULL可仅计算位姿。
void arm_forward_calculate(const float q[ARM_MOTOR_NUM], float position[3], float rotation[3][3], float jacobian[6][ARM_MOTOR_NUM]);
float arm_reach_bound(void);

// 从全局反馈计算；direction填写+1/-1后返回1，0表示方向参数待填写。
int gravity_compensation_calculate(void);

#endif //DM_GRAVITY_H
