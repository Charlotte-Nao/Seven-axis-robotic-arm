/** @file kinematics.c
 *  @brief 六维位姿正逆解；工作区由test_task顺序调用，模型复用gravity中的URDF几何。
 */

#include "kinematics.h"
#include "../gravity/gravity.h"

#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

static const float K_PI = 3.14159265358979323846f;
static const float K_JOINT_MIN[ARM_MOTOR_NUM] = {-3.14f, -3.14f, -3.14f, -3.14f, -3.14f, -3.14f, -3.14f};
static const float K_JOINT_MAX[ARM_MOTOR_NUM] = {3.14f, 3.14f, 3.14f, 3.14f, 3.14f, 3.14f, 3.14f};

static float limit(float value, float minimum, float maximum)
{
    return value < minimum ? minimum : (value > maximum ? maximum : value);
}

static int pose_valid(const arm_pose_t *pose)
{
    return pose != NULL && isfinite(pose->x_mm) && isfinite(pose->y_mm) && isfinite(pose->z_mm)
        && isfinite(pose->yaw_deg) && isfinite(pose->pitch_deg) && isfinite(pose->roll_deg);
}

static void pose_rotation(const arm_pose_t *pose, float r[3][3])
{
    float roll = pose->roll_deg * (K_PI / 180.0f);
    float pitch = pose->pitch_deg * (K_PI / 180.0f);
    float yaw = pose->yaw_deg * (K_PI / 180.0f);
    float cr = cosf(roll), sr = sinf(roll), cp = cosf(pitch), sp = sinf(pitch), cy = cosf(yaw), sy = sinf(yaw);
    r[0][0] = cy * cp; r[0][1] = cy * sp * sr - sy * cr; r[0][2] = cy * sp * cr + sy * sr;
    r[1][0] = sy * cp; r[1][1] = sy * sp * sr + cy * cr; r[1][2] = sy * sp * cr - cy * sr;
    r[2][0] = -sp; r[2][1] = cp * sr; r[2][2] = cp * cr;
}

int arm_forward(const float q[ARM_MOTOR_NUM], arm_pose_t *pose)
{
    float position[3], rotation[3][3];
    float roll, pitch, yaw, horizontal;
    if (q == NULL || pose == NULL) { return 0; }
    for (uint8_t i = 0U; i < ARM_MOTOR_NUM; ++i) { if (!isfinite(q[i])) { return 0; } }
    arm_forward_calculate(q, position, rotation, NULL);
    horizontal = hypotf(rotation[0][0], rotation[1][0]);
    pitch = atan2f(-rotation[2][0], horizontal);
    if (horizontal > 1e-6f) {
        roll = atan2f(rotation[2][1], rotation[2][2]);
        yaw = atan2f(rotation[1][0], rotation[0][0]);
    } else {
        roll = 0.0f;
        yaw = atan2f(-rotation[0][1], rotation[1][1]);
    }
    pose->x_mm = position[0] * 1000.0f;
    pose->y_mm = position[1] * 1000.0f;
    pose->z_mm = position[2] * 1000.0f;
    pose->yaw_deg = yaw * 180.0f / K_PI;
    pose->pitch_deg = pitch * 180.0f / K_PI;
    pose->roll_deg = roll * 180.0f / K_PI;
    return 1;
}

static void rotation_error(const float desired[3][3], const float actual[3][3], float error[3])
{
    float r[3][3], v[3], sine, cosine, angle;
    for (uint8_t i = 0U; i < 3U; ++i) {
        for (uint8_t j = 0U; j < 3U; ++j) {
            r[i][j] = desired[i][0] * actual[j][0] + desired[i][1] * actual[j][1] + desired[i][2] * actual[j][2];
        }
    }
    v[0] = (r[2][1] - r[1][2]) * 0.5f;
    v[1] = (r[0][2] - r[2][0]) * 0.5f;
    v[2] = (r[1][0] - r[0][1]) * 0.5f;
    sine = sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
    cosine = limit((r[0][0] + r[1][1] + r[2][2] - 1.0f) * 0.5f, -1.0f, 1.0f);
    angle = atan2f(sine, cosine);
    if (angle < 1e-5f) {
        for (uint8_t i = 0U; i < 3U; ++i) { error[i] = v[i]; }
    } else if (K_PI - angle < 1e-3f) {
        uint8_t k = 0U;
        if (r[1][1] > r[k][k]) { k = 1U; }
        if (r[2][2] > r[k][k]) { k = 2U; }
        error[k] = sqrtf(fmaxf(0.0f, (r[k][k] + 1.0f) * 0.5f));
        for (uint8_t i = 0U; i < 3U; ++i) {
            if (i != k) { error[i] = (r[i][k] + r[k][i]) / (4.0f * error[k]); }
        }
        float length = sqrtf(error[0] * error[0] + error[1] * error[1] + error[2] * error[2]);
        float sign = (error[0] * v[0] + error[1] * v[1] + error[2] * v[2] < 0.0f) ? -1.0f : 1.0f;
        for (uint8_t i = 0U; i < 3U; ++i) { error[i] *= sign * angle / length; }
    } else {
        for (uint8_t i = 0U; i < 3U; ++i) { error[i] = angle * v[i] / sine; }
    }
}

static double pose_error(const float target_position[3], const float target_rotation[3][3],
                         const float q[ARM_MOTOR_NUM], float error[6], float jacobian[6][ARM_MOTOR_NUM])
{
    float position[3], rotation[3][3];
    double cost = 0.0;
    arm_forward_calculate(q, position, rotation, jacobian);
    for (uint8_t i = 0U; i < 3U; ++i) { error[i] = target_position[i] - position[i]; }
    rotation_error(target_rotation, rotation, &error[3]);
    for (uint8_t i = 0U; i < 6U; ++i) {
        double value = error[i] * (i < 3U ? 1.0 : 0.12);
        cost += value * value;
    }
    return cost;
}

// 带部分主元的6x6线性方程求解，最后一列为右端项。
static int solve_linear(double a[6][7], double solution[6])
{
    for (uint8_t col = 0U; col < 6U; ++col) {
        uint8_t pivot = col;
        for (uint8_t row = col + 1U; row < 6U; ++row) {
            if (fabs(a[row][col]) > fabs(a[pivot][col])) { pivot = row; }
        }
        if (fabs(a[pivot][col]) < 1e-20) { return 0; }
        if (pivot != col) {
            for (uint8_t k = col; k < 7U; ++k) {
                double value = a[col][k]; a[col][k] = a[pivot][k]; a[pivot][k] = value;
            }
        }
        for (uint8_t row = col + 1U; row < 6U; ++row) {
            double factor = a[row][col] / a[col][col];
            for (uint8_t k = col; k < 7U; ++k) { a[row][k] -= factor * a[col][k]; }
        }
    }
    for (int row = 5; row >= 0; --row) {
        double value = a[row][6];
        for (int col = row + 1; col < 6; ++col) { value -= a[row][col] * solution[col]; }
        solution[row] = value / a[row][row];
    }
    return 1;
}

static float random_unit(uint32_t *state)
{
    *state = *state * 1664525U + 1013904223U;
    return (float)(*state >> 8) / 16777216.0f;
}

int arm_inverse(const arm_pose_t *pose, const float seed[ARM_MOTOR_NUM], float target[ARM_MOTOR_NUM])
{
    static float original[ARM_MOTOR_NUM], q[ARM_MOTOR_NUM], trial[ARM_MOTOR_NUM], step[ARM_MOTOR_NUM];
    static float best[ARM_MOTOR_NUM], difference[ARM_MOTOR_NUM];
    static float target_position[3], target_rotation[3][3], error[6], trial_error[6], j[6][ARM_MOTOR_NUM];
    static double normal[6][7], solution[6];
    static const float alpha[5] = {1.0f, 0.5f, 0.25f, 0.125f, 0.0625f};
    uint32_t random_state = 41U;
    float best_distance = 1e30f;
    int found = 0;

    if (!pose_valid(pose) || seed == NULL || target == NULL) { return 0; }
    for (uint8_t i = 0U; i < ARM_MOTOR_NUM; ++i) {
        if (!isfinite(seed[i])) { return 0; }
        original[i] = limit(seed[i], K_JOINT_MIN[i], K_JOINT_MAX[i]);
    }
    target_position[0] = pose->x_mm * 0.001f;
    target_position[1] = pose->y_mm * 0.001f;
    target_position[2] = pose->z_mm * 0.001f;
    float reach = arm_reach_bound() + 1e-5f;
    if ((double)target_position[0] * target_position[0] + (double)target_position[1] * target_position[1]
        + (double)target_position[2] * target_position[2] > (double)reach * reach) { return 0; }
    pose_rotation(pose, target_rotation);
    for (uint8_t attempt = 0U; attempt < 13U; ++attempt) {
        float damping = 0.008f;
        uint8_t stalled = 0U;
        for (uint8_t i = 0U; i < ARM_MOTOR_NUM; ++i) {
            if (attempt == 0U) { q[i] = original[i]; }
            else if (attempt % 3U == 0U) {
                q[i] = K_JOINT_MIN[i] + random_unit(&random_state) * (K_JOINT_MAX[i] - K_JOINT_MIN[i]);
            } else {
                q[i] = limit(original[i] + (2.0f * random_unit(&random_state) - 1.0f) * fminf(0.3f * attempt, 1.5f), K_JOINT_MIN[i], K_JOINT_MAX[i]);
            }
        }
        for (uint16_t iteration = 0U; iteration < 250U; ++iteration) {
            double cost = pose_error(target_position, target_rotation, q, error, j);
            float position_error = error[0] * error[0] + error[1] * error[1] + error[2] * error[2];
            float angle_error = error[3] * error[3] + error[4] * error[4] + error[5] * error[5];
            if (position_error <= 1e-10f && angle_error <= 1e-8f) {
                float distance = 0.0f;
                for (uint8_t i = 0U; i < ARM_MOTOR_NUM; ++i) { distance += (q[i] - original[i]) * (q[i] - original[i]); }
                if (distance < best_distance) { memcpy(best, q, sizeof(best)); best_distance = distance; found = 1; }
                break;
            }
            for (uint8_t i = 0U; i < ARM_MOTOR_NUM; ++i) { difference[i] = original[i] - q[i]; }
            for (uint8_t row = 3U; row < 6U; ++row) {
                for (uint8_t col = 0U; col < ARM_MOTOR_NUM; ++col) { j[row][col] *= 0.12f; }
            }
            for (uint8_t row = 0U; row < 6U; ++row) {
                normal[row][6] = error[row] * (row < 3U ? 1.0 : 0.12);
                for (uint8_t i = 0U; i < ARM_MOTOR_NUM; ++i) { normal[row][6] -= 0.07 * j[row][i] * difference[i]; }
                for (uint8_t col = 0U; col < 6U; ++col) {
                    normal[row][col] = (row == col) ? (double)damping * damping : 0.0;
                    for (uint8_t i = 0U; i < ARM_MOTOR_NUM; ++i) { normal[row][col] += (double)j[row][i] * j[col][i]; }
                }
            }
            if (!solve_linear(normal, solution)) { break; }
            float maximum_step = 0.0f;
            for (uint8_t i = 0U; i < ARM_MOTOR_NUM; ++i) {
                double value = 0.07 * difference[i];
                for (uint8_t row = 0U; row < 6U; ++row) { value += j[row][i] * solution[row]; }
                step[i] = (float)value;
                maximum_step = fmaxf(maximum_step, fabsf(step[i]));
            }
            if (maximum_step > 0.22f) {
                for (uint8_t i = 0U; i < ARM_MOTOR_NUM; ++i) { step[i] *= 0.22f / maximum_step; }
            }
            int accepted = 0;
            for (uint8_t a = 0U; a < 5U; ++a) {
                for (uint8_t i = 0U; i < ARM_MOTOR_NUM; ++i) { trial[i] = limit(q[i] + alpha[a] * step[i], K_JOINT_MIN[i], K_JOINT_MAX[i]); }
                if (pose_error(target_position, target_rotation, trial, trial_error, NULL) < cost - 1e-16) {
                    memcpy(q, trial, sizeof(q));
                    damping = fmaxf(damping * 0.65f, 1e-6f);
                    stalled = 0U; accepted = 1; break;
                }
            }
            if (!accepted) {
                damping = fminf(damping * 4.0f, 2.0f);
                if (++stalled >= 8U) { break; }
            }
        }
        if (found && (best_distance < 1.44f || attempt >= 2U)) { break; }
    }
    if (found) { memcpy(target, best, sizeof(best)); }
    return found;
}

int forward_kinematics_calculate(void)
{
    float q[ARM_MOTOR_NUM];
    arm_pose_t pose;
    for (uint8_t i = 0U; i < ARM_MOTOR_NUM; ++i) {
        int8_t direction = global_data.motor_data[i].direction;
        float position = global_data.motor_data[i].position_rad;
        if ((direction != 1 && direction != -1) || !isfinite(position)) {
            global_data.kinematics_data.forward_valid = 0U;
            return 0;
        }
        q[i] = (float)direction * position;
    }
    if (!arm_forward(q, &pose)) { global_data.kinematics_data.forward_valid = 0U; return 0; }
    for (uint8_t i = 0U; i < ARM_MOTOR_NUM; ++i) { global_data.motor_data[i].model_position_rad = q[i]; }
    global_data.kinematics_data.end_pose = pose;
    global_data.kinematics_data.forward_valid = 1U;
    return 1;
}

int inverse_kinematics_calculate(void)
{
    float seed[ARM_MOTOR_NUM], target[ARM_MOTOR_NUM];
    int8_t directions[ARM_MOTOR_NUM];
    arm_pose_t pose = global_data.kinematics_data.target_pose;
    for (uint8_t i = 0U; i < ARM_MOTOR_NUM; ++i) {
        directions[i] = global_data.motor_data[i].direction;
        if (directions[i] != 1 && directions[i] != -1) {
            global_data.kinematics_data.inverse_result = -1;
            return -1;
        }
        seed[i] = (float)directions[i] * global_data.motor_data[i].position_rad;
    }
    int result = arm_inverse(&pose, seed, target);
    if (result) {
        for (uint8_t i = 0U; i < ARM_MOTOR_NUM; ++i) {
            global_data.motor_data[i].target_position_rad = (float)directions[i] * target[i];
        }
    }
    global_data.kinematics_data.inverse_result = (int8_t)result;
    return result;
}
