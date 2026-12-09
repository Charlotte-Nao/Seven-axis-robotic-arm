#ifndef DM_GRAVITY_H
#define DM_GRAVITY_H

#include "../../application/global_data.h"

// q为模型关节角(rad)，tau为模型关节的重力补偿力矩(Nm)。
void gravity_calculate(const float q[ARM_MOTOR_NUM], float tau[ARM_MOTOR_NUM]);

// 从全局反馈计算；direction填写+1/-1后返回1，0表示方向参数待填写。
int gravity_compensation_calculate(void);

#endif //DM_GRAVITY_H
