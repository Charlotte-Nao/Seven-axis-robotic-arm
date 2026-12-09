//
// Created by charlotte on 7/13/26.
//

#ifndef DM_GLOBAL_DATA_H
#define DM_GLOBAL_DATA_H

#include <stdint.h>

// 遥控器数据
typedef struct
{
    struct
    {
        volatile int16_t ch0; //左水平，中位0，范围-660 ~ 660，
        volatile int16_t ch1; //左竖直，中位0，范围-660 ~ 660，
        volatile int16_t ch2; //右水平，中位0，范围-660 ~ 660，
        volatile int16_t ch3; //右竖直，中位0，范围-660 ~ 660，

        volatile uint8_t s1;  //左拨杆S1：上1、中2、下3
        volatile uint8_t s2;  //右拨杆S2：上1、中2、下3
        volatile int16_t reserved; //滚轮：下-660，上660

        volatile uint32_t remote_update_tick;
        volatile uint8_t remote_ready;
    }rc;

    struct
    {
        // CH1~CH4摇杆，CH5 VrA，CH6 VrB，范围-660~660
        volatile int16_t ch1;
        volatile int16_t ch2;
        volatile int16_t ch3;
        volatile int16_t ch4;
        volatile int16_t ch5;
        volatile int16_t ch6;
        // CH7~CH10：SwA~SwD，上1、中0、下-1
        volatile int8_t s1;
        volatile int8_t s2;
        volatile int8_t s3;
        volatile int8_t s4;
        volatile uint8_t failsafe; // 失控标志
        volatile uint8_t frame_lost; // 丢帧标志
    }i6x;
} remote_data_t;

// imu数据
typedef struct {
    volatile float imu_roll_rad;
    volatile float imu_pitch_rad;
    volatile float imu_pitch_dot_rad_s; // 与 imu_pitch 同方向，当前平面运动取去偏 gyro X
    volatile float imu_yaw_rad;
    volatile float imu_yaw_dot_rad_s; // 与 imu_yaw_rad 同方向的偏航角速度
    volatile float imu_z_acc_m_s2; // 世界系竖直运动加速度，向上为正，已去重力
    volatile uint32_t imu_update_tick;
    volatile uint8_t imu_ready;
} imu_data_t;

typedef struct
{
    imu_data_t imu_data;
    remote_data_t remote_data;
} global_data_t;

extern volatile global_data_t global_data;

#endif //DM_GLOBAL_DATA_H
