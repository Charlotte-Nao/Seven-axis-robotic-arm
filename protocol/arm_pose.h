#ifndef DM_ARM_POSE_H
#define DM_ARM_POSE_H

#include <stdint.h>

// UART1接收片段只组行；test_task调用parse后更新全局目标位姿。
void arm_pose_receive(const uint8_t *data, uint16_t length);
// 1为一条有效目标，0为无完整行，-1为输入格式错误。
int arm_pose_command_parse(void);

#endif //DM_ARM_POSE_H
