#include "global_data.h"

// direction按实机正方向填写+1/-1；0表示待填写，原生反馈不做方向修改。
volatile global_data_t global_data = {
    .motor_data = {
        {.direction = 0}, // J1
        {.direction = 0}, // J2
        {.direction = 0}, // J3
        {.direction = 0}, // J4
        {.direction = 0}, // J5
        {.direction = 0}, // J6
        {.direction = 0}, // J7
    }
};
