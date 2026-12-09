/**
 * @file can_receive.c
 * @brief FDCAN FIFO0 receive and identifier-based dispatch.
 */

#include "can_receive.h"

#include "fdcan.h"

#include "../../bsp/can/can.h"
#include "../../device/motor/motor.h"
#include "../../device/motor/motor_internal.h"
#include "../../application/global_data.h"

// 先沿用电机驱动解包，再把七轴原生反馈同步到全局变量。
static void arm_motor_feedback(uint8_t joint, const char *name, const uint8_t frame[8])
{
    struct motor_device *motor = motor_get_device(name);
    volatile motor_data_t *data;
    float value;
    uint8_t byte;

    if (joint >= ARM_MOTOR_NUM || motor == NULL || motor->motor_can_handle != &hfdcan1) { return; }
    if ((frame[0] & 0x0FU) != (uint8_t)(joint + 1U)) { return; }

    motor->feedback_calculate(motor, frame);
    motor->last_rx_tick = HAL_GetTick();
    data = &global_data.motor_data[joint];

    motor->get_status(motor, "POS", &value);
    data->position_rad = value;
    motor->get_status(motor, "VEL", &value);
    data->velocity_rad_s = value;
    motor->get_status(motor, "TORQUE", &value);
    data->torque_nm = value;
    motor->get_status(motor, "ID", &byte);
    data->can_id = byte;
    data->master_id = (uint8_t)motor->motor_id;
    motor->get_status(motor, "MOS_TEMP", &byte);
    data->mos_temperature = byte;
    motor->get_status(motor, "TEMP", &byte);
    data->rotor_temperature = byte;
    motor->get_status(motor, "ERR", &byte);
    data->error = byte;
    data->update_tick = motor->last_rx_tick;
}

static void can1_dispatch(uint32_t identifier, const uint8_t frame[8])
{
    struct motor_device *motor;

    switch (identifier) {
    case CAN_M3508_L_ID:
        motor = motor_get_device("M3508_L");
        if (motor == NULL) { return; }
        m3508_feedback_calculate(motor, frame);
        motor->last_rx_tick = HAL_GetTick();
        break;

    case CAN_M3508_R_ID:
        motor = motor_get_device("M3508_R");
        if (motor == NULL) { return; }
        m3508_feedback_calculate(motor, frame);
        motor->last_rx_tick = HAL_GetTick();
        break;

    case CAN_ARM_J1_FEEDBACK_ID:
        arm_motor_feedback(0U, "DM4310_J1", frame);
        break;
    case CAN_ARM_J2_FEEDBACK_ID:
        arm_motor_feedback(1U, "DM4310_J2", frame);
        break;
    case CAN_ARM_J3_FEEDBACK_ID:
        arm_motor_feedback(2U, "DM3507_J3", frame);
        break;
    case CAN_ARM_J4_FEEDBACK_ID:
        arm_motor_feedback(3U, "DM3507_J4", frame);
        break;
    case CAN_ARM_J5_FEEDBACK_ID:
        arm_motor_feedback(4U, "DM3507_J5", frame);
        break;
    case CAN_ARM_J6_FEEDBACK_ID:
        arm_motor_feedback(5U, "DM3507_J6", frame);
        break;
    case CAN_ARM_J7_FEEDBACK_ID:
        arm_motor_feedback(6U, "DM3507_J7", frame);
        break;

    default:
        break;
    }
}
static void can2_dispatch(uint32_t identifier, const uint8_t frame[8])
{
    struct motor_device *motor;

    switch (identifier) {
    case CAN_DM8009P_LF_FEEDBACK_ID:
        motor = motor_get_device("DM8009P_LF");
        if (motor == NULL) { return; }
        dm8009p_feedback_calculate(motor, frame);
        motor->last_rx_tick = HAL_GetTick();
        break;

    case CAN_DM_8009P_LB_FEEDBACK_ID:
        motor = motor_get_device("DM_8009P_LB");
        if (motor == NULL) { return; }
        dm8009p_feedback_calculate(motor, frame);
        motor->last_rx_tick = HAL_GetTick();
        break;

    case CAN_DM_8009P_RF_FEEDBACK_ID:
        motor = motor_get_device("DM_8009P_RF");
        if (motor == NULL) { return; }
        dm8009p_feedback_calculate(motor, frame);
        motor->last_rx_tick = HAL_GetTick();
        break;

    case CAN_DM_8009P_RB_FEEDBACK_ID:
        motor = motor_get_device("DM_8009P_RB");
        if (motor == NULL) { return; }
        dm8009p_feedback_calculate(motor, frame);
        motor->last_rx_tick = HAL_GetTick();
        break;

    default:
        break;
    }
}
static void can3_dispatch(uint32_t identifier, const uint8_t frame[8])
{
    struct motor_device *motor;

    switch (identifier) {
    case CAN_GM6020_YAW_ID:
        motor = motor_get_device("GM6020_YAW");
        if (motor == NULL) { return; }
        gm6020_feedback_calculate(motor, frame);
        motor->last_rx_tick = HAL_GetTick();
        break;

    case CAN_MG4005E_STIR_ID:
        motor = motor_get_device("MG4005E_STIR");
        if (motor == NULL) { return; }
        mg4005e_feedback_calculate(motor, frame);
        motor->last_rx_tick = HAL_GetTick();
        break;

    default:
        break;
    }
}

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *handle, uint32_t interrupts)
{
    FDCAN_RxHeaderTypeDef header;
    uint8_t frame[8];

    if ((interrupts & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) == 0U) {
        return;
    }

    while (HAL_FDCAN_GetRxFifoFillLevel(handle, FDCAN_RX_FIFO0) > 0U) {
        if (HAL_FDCAN_GetRxMessage(handle, FDCAN_RX_FIFO0, &header, frame) != HAL_OK) {
            break;
        }

        if (header.IdType != FDCAN_STANDARD_ID || header.DataLength != FDCAN_DLC_BYTES_8) {
            continue;
        }

        if (handle == &hfdcan1) {
            can1_dispatch(header.Identifier, frame);
        }
        else if (handle == &hfdcan2) {
            can2_dispatch(header.Identifier, frame);
        }
        if (handle == &hfdcan3) {
            can3_dispatch(header.Identifier, frame);
        }
    }
}
