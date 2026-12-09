/**
* @file test_task.c
 * @brief just test
 */

#include "test_task.h"
#include "cmsis_os2.h"
#include "../../device/motor/motor.h"
#include "../../dsp/gravity/gravity.h"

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

void test_task(void)
{
    osDelay(1000U);

    // direction确认后，打开初始化和下发两处调用。
    // gravity_compensation_init();

    for (;;) {
        gravity_compensation_calculate();
        // gravity_compensation();
        osDelay(1U);
    }
}
