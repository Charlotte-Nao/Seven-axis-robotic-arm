//
// Created by ASUS on 2026/11/7.
//

#include "uart_printf.h"
#include "cmsis_os2.h"
#include "../../bsp/uart/uart.h"
#include "../../device/motor/motor.h"

void motor_target_pos_test(void)
{
    struct uart_device *uart1 = uart_get_device("uart1_dma");
    static const char *const motor_name[7] = {
        "DM4310_J1", "DM4310_J2", "DM3507_J3", "DM3507_J4",
        "DM3507_J5", "DM3507_J6", "DM3507_J7"
    };

    if (uart1 == NULL) { return; }

    uart1->uart_printf(uart1, "tick,J,target_rad,pos_rad,target_Nm,out_Nm\r\n");
    osDelay(5U);
    for (uint8_t i = 0U; i < 7U; ++i) {
        struct motor_device *motor = motor_get_device(motor_name[i]);
        float target_pos = 0.0f, position = 0.0f;
        float target_torque = 0.0f, output_torque = 0.0f;
        if (motor == NULL) { continue; }

        motor->get_status(motor, "TARGET_POS", &target_pos);
        motor->get_status(motor, "POS", &position);
        motor->get_status(motor, "TARGET_TORQUE", &target_torque);
        motor->get_status(motor, "OUTPUT_TORQUE", &output_torque);
        uart1->uart_printf(uart1, "%lu,J%u,%.4f,%.4f,%.4f,%.4f\r\n",
            (unsigned long)HAL_GetTick(), (unsigned int)i + 1U,
            (double)target_pos, (double)position, (double)target_torque, (double)output_torque);
        // 单行在115200波特率下发送完毕后，再使用同一个DMA发送缓冲。
        osDelay(5U);
    }
}
