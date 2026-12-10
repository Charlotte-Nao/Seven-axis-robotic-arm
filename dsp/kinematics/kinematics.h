#ifndef DM_KINEMATICS_H
#define DM_KINEMATICS_H

#include "../../application/global_data.h"

// 末端为link7原点，位置mm，姿态yaw/pitch/roll，单位deg。
int arm_forward(const float q[ARM_MOTOR_NUM], arm_pose_t *pose);
int arm_inverse(const arm_pose_t *pose, const float seed[ARM_MOTOR_NUM], float target[ARM_MOTOR_NUM]);

// 从全局数据计算，结果写回kinematics_data与motor_data。
int forward_kinematics_calculate(void);
int inverse_kinematics_calculate(void);

#endif //DM_KINEMATICS_H
