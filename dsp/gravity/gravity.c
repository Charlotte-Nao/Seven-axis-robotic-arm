/**
 * @file gravity.c
 * @brief 七轴正运动学与静态重力补偿，参数来自当前仿真URDF。
 */

#include "gravity.h"

#include <math.h>
#include <stddef.h>

static const float K_ORIGIN[ARM_MOTOR_NUM][3] = {
    {0.0f, 0.0f, 0.0f},
    {0.0f, -0.00042818f, 0.04f},
    {0.0f, 0.097f, 0.0f},
    {0.0f, 0.0f, -0.0739f},
    {0.124f, 0.0027065f, 0.0f},
    {0.0f, 0.041f, 0.0975f},
    {0.0f, -0.0295f, 0.041f},
};

static const float K_RPY[ARM_MOTOR_NUM][3] = {
    {0.0f, 0.0f, -1.5708f},
    {1.5708f, -1.5708f, 0.0f},
    {1.5708f, 0.0f, 0.0f},
    {1.5708f, -1.5708f, 0.0f},
    {0.0f, 1.5708f, 0.0f},
    {-1.5708f, 0.0f, -3.1416f},
    {1.5708f, 0.0f, -3.1416f},
};

static const float K_AXIS[ARM_MOTOR_NUM][3] = {
    {0.0f, 0.0f, -1.0f},
    {0.0f, 0.0f, -1.0f},
    {0.0f, 0.0f, -1.0f},
    {0.0f, 0.0f, 1.0f},
    {0.0f, 0.0f, -1.0f},
    {0.0f, 0.0f, -1.0f},
    {0.0f, 0.0f, -1.0f},
};

static const float K_MASS[ARM_MOTOR_NUM] = {0.379f, 0.072f, 0.362f, 0.233f, 0.212f, 0.186f, 0.040f};

// PLA实测质量与电机质量分别加权得到的质心，单位m。
static const float K_COM[ARM_MOTOR_NUM][3] = {
    {-0.00003552095176f, -0.006142805303f, 0.037189317647f},
    {-0.004050167306f, 0.053525383844f, 0.002231090973f},
    {-0.00004245123281f, -0.001263805304f, -0.045434265578f},
    {0.083227550836f, 0.006856449368f, 0.001438856482f},
    {-0.00001757098811f, 0.049388215958f, 0.079810283105f},
    {-0.00000752832252f, -0.041141400798f, 0.037275099519f},
    {-0.00000028991394f, 0.022125284937f, 0.017508220211f},
};

static const float K_GRAVITY[3] = {0.0f, 0.0f, -9.81f};

// 初始采用纯重力补偿，阻尼系数由后续实机整定。
static const float K_DAMPING[ARM_MOTOR_NUM] = {0.0f};
// 沿用仿真范围：4310P为3.5Nm，3507为3Nm峰值；持续工况按额定范围整定。
static const float K_TORQUE_LIMIT[ARM_MOTOR_NUM] = {3.5f, 3.5f, 3.0f, 3.0f, 3.0f, 3.0f, 3.0f};

static void matrix_multiply(float out[3][3], const float a[3][3], const float b[3][3])
{
    for (uint8_t row = 0U; row < 3U; ++row) {
        for (uint8_t col = 0U; col < 3U; ++col) {
            out[row][col] = a[row][0] * b[0][col] + a[row][1] * b[1][col] + a[row][2] * b[2][col];
        }
    }
}

static void matrix_vector(float out[3], const float r[3][3], const float v[3])
{
    for (uint8_t row = 0U; row < 3U; ++row) {
        out[row] = r[row][0] * v[0] + r[row][1] * v[1] + r[row][2] * v[2];
    }
}

static void rpy_rotation(float r[3][3], const float rpy[3])
{
    float cr = cosf(rpy[0]), sr = sinf(rpy[0]);
    float cp = cosf(rpy[1]), sp = sinf(rpy[1]);
    float cy = cosf(rpy[2]), sy = sinf(rpy[2]);

    r[0][0] = cy * cp;
    r[0][1] = cy * sp * sr - sy * cr;
    r[0][2] = cy * sp * cr + sy * sr;
    r[1][0] = sy * cp;
    r[1][1] = sy * sp * sr + cy * cr;
    r[1][2] = sy * sp * cr - cy * sr;
    r[2][0] = -sp;
    r[2][1] = cp * sr;
    r[2][2] = cp * cr;
}

static void axis_rotation(float r[3][3], const float axis[3], float q)
{
    float c = cosf(q), s = sinf(q), t = 1.0f - c;
    float x = axis[0], y = axis[1], z = axis[2];

    r[0][0] = t * x * x + c;
    r[0][1] = t * x * y - s * z;
    r[0][2] = t * x * z + s * y;
    r[1][0] = t * x * y + s * z;
    r[1][1] = t * y * y + c;
    r[1][2] = t * y * z - s * x;
    r[2][0] = t * x * z - s * y;
    r[2][1] = t * y * z + s * x;
    r[2][2] = t * z * z + c;
}

float arm_reach_bound(void)
{
    float length = 0.0f;
    for (uint8_t i = 0U; i < ARM_MOTOR_NUM; ++i) {
        length += sqrtf(K_ORIGIN[i][0] * K_ORIGIN[i][0] + K_ORIGIN[i][1] * K_ORIGIN[i][1] + K_ORIGIN[i][2] * K_ORIGIN[i][2]);
    }
    return length;
}

void arm_forward_calculate(const float q[ARM_MOTOR_NUM], float position[3], float rotation[3][3], float jacobian[6][ARM_MOTOR_NUM])
{
    static float joint_position[ARM_MOTOR_NUM][3], world_axis[ARM_MOTOR_NUM][3];
    float local_rotation[3][3], joint_rotation[3][3], translated[3];

    if (q == NULL || position == NULL || rotation == NULL) { return; }
    for (uint8_t row = 0U; row < 3U; ++row) {
        position[row] = 0.0f;
        for (uint8_t col = 0U; col < 3U; ++col) {
            rotation[row][col] = (row == col) ? 1.0f : 0.0f;
        }
    }
    for (uint8_t i = 0U; i < ARM_MOTOR_NUM; ++i) {
        matrix_vector(translated, rotation, K_ORIGIN[i]);
        for (uint8_t k = 0U; k < 3U; ++k) {
            joint_position[i][k] = position[k] + translated[k];
        }
        rpy_rotation(local_rotation, K_RPY[i]);
        matrix_multiply(joint_rotation, rotation, local_rotation);
        matrix_vector(world_axis[i], joint_rotation, K_AXIS[i]);
        axis_rotation(local_rotation, K_AXIS[i], q[i]);
        matrix_multiply(rotation, joint_rotation, local_rotation);
        for (uint8_t k = 0U; k < 3U; ++k) { position[k] = joint_position[i][k]; }
    }
    if (jacobian != NULL) {
        for (uint8_t i = 0U; i < ARM_MOTOR_NUM; ++i) {
            float x = position[0] - joint_position[i][0];
            float y = position[1] - joint_position[i][1];
            float z = position[2] - joint_position[i][2];
            jacobian[0][i] = world_axis[i][1] * z - world_axis[i][2] * y;
            jacobian[1][i] = world_axis[i][2] * x - world_axis[i][0] * z;
            jacobian[2][i] = world_axis[i][0] * y - world_axis[i][1] * x;
            for (uint8_t k = 0U; k < 3U; ++k) { jacobian[k + 3U][i] = world_axis[i][k]; }
        }
    }
}

void gravity_calculate(const float q[ARM_MOTOR_NUM], float tau[ARM_MOTOR_NUM])
{
    float rotation[3][3] = {{1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}};
    float local_rotation[3][3], joint_rotation[3][3];
    float position[3] = {0.0f, 0.0f, 0.0f};
    float joint_position[ARM_MOTOR_NUM][3], world_axis[ARM_MOTOR_NUM][3], world_com[ARM_MOTOR_NUM][3];
    float translated[3];

    if (q == NULL || tau == NULL) { return; }

    for (uint8_t i = 0U; i < ARM_MOTOR_NUM; ++i) {
        matrix_vector(translated, rotation, K_ORIGIN[i]);
        for (uint8_t k = 0U; k < 3U; ++k) {
            joint_position[i][k] = position[k] + translated[k];
        }
        rpy_rotation(local_rotation, K_RPY[i]);
        matrix_multiply(joint_rotation, rotation, local_rotation);
        matrix_vector(world_axis[i], joint_rotation, K_AXIS[i]);
        axis_rotation(local_rotation, K_AXIS[i], q[i]);
        matrix_multiply(rotation, joint_rotation, local_rotation);
        matrix_vector(translated, rotation, K_COM[i]);
        for (uint8_t k = 0U; k < 3U; ++k) {
            position[k] = joint_position[i][k];
            world_com[i][k] = position[k] + translated[k];
        }
    }

    for (uint8_t j = 0U; j < ARM_MOTOR_NUM; ++j) {
        float moment = 0.0f;
        for (uint8_t i = j; i < ARM_MOTOR_NUM; ++i) {
            float rx = world_com[i][0] - joint_position[j][0];
            float ry = world_com[i][1] - joint_position[j][1];
            float rz = world_com[i][2] - joint_position[j][2];
            float fx = K_MASS[i] * K_GRAVITY[0];
            float fy = K_MASS[i] * K_GRAVITY[1];
            float fz = K_MASS[i] * K_GRAVITY[2];
            moment += (ry * fz - rz * fy) * world_axis[j][0]
                    + (rz * fx - rx * fz) * world_axis[j][1]
                    + (rx * fy - ry * fx) * world_axis[j][2];
        }
        tau[j] = -moment;
    }
}

int gravity_compensation_calculate(void)
{
    float q[ARM_MOTOR_NUM], tau[ARM_MOTOR_NUM], velocity[ARM_MOTOR_NUM];
    int8_t direction[ARM_MOTOR_NUM];

    for (uint8_t i = 0U; i < ARM_MOTOR_NUM; ++i) {
        direction[i] = global_data.motor_data[i].direction;
        if (direction[i] != 1 && direction[i] != -1) {
            for (uint8_t j = 0U; j < ARM_MOTOR_NUM; ++j) {
                global_data.motor_data[j].model_position_rad = 0.0f;
                global_data.motor_data[j].gravity_torque_nm = 0.0f;
                global_data.motor_data[j].target_torque_nm = 0.0f;
            }
            return 0;
        }
    }

    // 图中机械零位对应模型q=0；原生反馈保持原值，方向转换只用于计算。
    for (uint8_t i = 0U; i < ARM_MOTOR_NUM; ++i) {
        q[i] = (float)direction[i] * global_data.motor_data[i].position_rad;
        velocity[i] = global_data.motor_data[i].velocity_rad_s;
    }
    gravity_calculate(q, tau);
    for (uint8_t i = 0U; i < ARM_MOTOR_NUM; ++i) {
        float target = (float)direction[i] * tau[i] - K_DAMPING[i] * velocity[i];
        if (target > K_TORQUE_LIMIT[i]) { target = K_TORQUE_LIMIT[i]; }
        else if (target < -K_TORQUE_LIMIT[i]) { target = -K_TORQUE_LIMIT[i]; }
        global_data.motor_data[i].model_position_rad = q[i];
        global_data.motor_data[i].gravity_torque_nm = tau[i];
        global_data.motor_data[i].target_torque_nm = target;
    }
    return 1;
}
