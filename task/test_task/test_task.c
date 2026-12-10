/**
* @file test_task.c
 * @brief just test
 */

#include "test_task.h"
#include "cmsis_os2.h"
#include "../../device/motor/motor.h"
#include "../../dsp/gravity/gravity.h"
#include "../../dsp/kinematics/kinematics.h"
#include "../../protocol/arm_pose.h"
#include "../../debug_test/uart_printf/uart_printf.h"

static struct motor_device *gravity_motor[ARM_MOTOR_NUM];
static const char *const gravity_motor_name[ARM_MOTOR_NUM] = {
    "DM4310_J1", "DM4310_J2", "DM3507_J3", "DM3507_J4",
    "DM3507_J5", "DM3507_J6", "DM3507_J7"
};

void gravity_compensation_init(void)
{
    for (uint8_t i = 0U; i < ARM_MOTOR_NUM; ++i) {
        gravity_motor[i] = motor_get_device(gravity_motor_name[i]);
    }
    for (uint8_t i = 0U; i < ARM_MOTOR_NUM; ++i) {
        int8_t direction = global_data.motor_data[i].direction;
        if (gravity_motor[i] == NULL || (direction != 1 && direction != -1)) { return; }
    }
    for (uint8_t i = 0U; i < ARM_MOTOR_NUM; ++i) {
        gravity_motor[i]->send_enable_cmd(gravity_motor[i]);
    }
}

// 下发DSP已经计算并写入全局变量的目标力矩。
void gravity_compensation(void)
{
    for (uint8_t i = 0U; i < ARM_MOTOR_NUM; ++i) {
        if (gravity_motor[i] != NULL) {
            gravity_motor[i]->set_target(gravity_motor[i], 4, 0.0, 0.0, 0.0,
                                         (double)global_data.motor_data[i].target_torque_nm);
        }
    }
}

// 读取当前七轴反馈计算末端位姿，并只打印这一组末端数据。
void forward_kinematics(void)
{
    if (forward_kinematics_calculate() == 1) { forward_kinematics_test(); }
}

// 一条完整串口目标触发一次逆解，七轴目标角写回全局变量。
void inverse_kinematics(void)
{
    if (arm_pose_command_parse() == 1) { (void)inverse_kinematics_calculate(); }
}

void test_task(void)
{
    osDelay(1000U);

    // direction确认后，打开初始化和下发两处调用。
    // gravity_compensation_init();

    for (;;) {
        gravity_compensation_calculate();
        // gravity_compensation();
        forward_kinematics();
        inverse_kinematics();
        motor_pos_test();
        motor_target_pos_test();
        osDelay(1U);
    }
}
