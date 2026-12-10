//
// Created by ASUS on 2026/11/7.
//

#include "uart_printf.h"
#include "../../bsp/uart/uart.h"
#include "../../application/global_data.h"
#include "fdcan.h"

// 每个功能独立调用；DMA忙时在下一周期重试，发送成功才更新计时。
void motor_pos_test(void)
{
    static uint32_t last_print = 0U;
    uint32_t now = HAL_GetTick();
    if ((uint32_t)(now - last_print) < 200U) { return; }
    struct uart_device *uart1 = uart_get_device("uart1_dma");
    if (uart1 == NULL) { return; }
    if (uart1->uart_printf(uart1, "POS,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f\r\n",
        (double)global_data.motor_data[0].position_rad, (double)global_data.motor_data[1].position_rad,
        (double)global_data.motor_data[2].position_rad, (double)global_data.motor_data[3].position_rad,
        (double)global_data.motor_data[4].position_rad, (double)global_data.motor_data[5].position_rad,
        (double)global_data.motor_data[6].position_rad) == 0) { last_print = now; }
}

void motor_target_pos_test(void)
{
    static uint32_t last_print = 0U;
    uint32_t now = HAL_GetTick();
    if ((uint32_t)(now - last_print) < 200U) { return; }
    struct uart_device *uart1 = uart_get_device("uart1_dma");
    if (uart1 == NULL) { return; }
    // target为全局上层目标角，单位rad；电机下发由任务中的独立调用完成。
    if (uart1->uart_printf(uart1, "TARGET,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f\r\n",
        (double)global_data.motor_data[0].target_position_rad, (double)global_data.motor_data[1].target_position_rad,
        (double)global_data.motor_data[2].target_position_rad, (double)global_data.motor_data[3].target_position_rad,
        (double)global_data.motor_data[4].target_position_rad, (double)global_data.motor_data[5].target_position_rad,
        (double)global_data.motor_data[6].target_position_rad) == 0) { last_print = now; }
}

void forward_kinematics_test(void)
{
    static uint32_t last_print = 0U;
    uint32_t now = HAL_GetTick();
    if ((uint32_t)(now - last_print) < 200U || global_data.kinematics_data.forward_valid == 0U) { return; }
    struct uart_device *uart1 = uart_get_device("uart1_dma");
    if (uart1 == NULL) { return; }
    arm_pose_t pose = global_data.kinematics_data.end_pose;
    if (uart1->uart_printf(uart1, "FK,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f\r\n",
        (double)pose.x_mm, (double)pose.y_mm, (double)pose.z_mm,
        (double)pose.yaw_deg, (double)pose.pitch_deg, (double)pose.roll_deg) == 0) { last_print = now; }
}
