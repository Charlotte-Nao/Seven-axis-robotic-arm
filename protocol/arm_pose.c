/** @file arm_pose.c
 *  @brief UART1逐行接收X Y Z yaw pitch roll；最近一条完整行交给test_task解析。
 */

#include "arm_pose.h"
#include "../application/global_data.h"
#include "main.h"

#include <ctype.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

static char line_buffer[96], command_line[96];
static uint16_t line_length = 0U;
static volatile uint8_t line_ready = 0U;

void arm_pose_receive(const uint8_t *data, uint16_t length)
{
    if (data == NULL) { return; }
    for (uint16_t i = 0U; i < length; ++i) {
        uint8_t byte = data[i];
        if (byte == '\r' || byte == '\n') {
            if (line_length > 0U && line_length < sizeof(line_buffer)) {
                memcpy(command_line, line_buffer, line_length);
                command_line[line_length] = '\0';
                line_ready = 1U;
            }
            line_length = 0U;
        } else if (line_length < sizeof(line_buffer) - 1U) {
            if (byte == 0U || (byte < 32U && byte != '\t')) { line_length = sizeof(line_buffer); }
            else { line_buffer[line_length++] = (char)byte; }
        } else {
            // 超长行持续丢弃到换行，下一行重新接收。
            line_length = sizeof(line_buffer);
        }
    }
}

int arm_pose_command_parse(void)
{
    char text[96], *cursor, *end;
    float values[6];
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (line_ready == 0U) { __set_PRIMASK(primask); return 0; }
    memcpy(text, command_line, sizeof(text));
    line_ready = 0U;
    __set_PRIMASK(primask);

    for (cursor = text; *cursor != '\0'; ++cursor) {
        if (strchr("0123456789+-.eE \t", *cursor) == NULL) { return -1; }
    }
    cursor = text;
    for (uint8_t i = 0U; i < 6U; ++i) {
        while (isspace((unsigned char)*cursor)) { ++cursor; }
        if (*cursor == '\0') { return -1; }
        values[i] = strtof(cursor, &end);
        if (end == cursor || !isfinite(values[i])) { return -1; }
        if (*end != '\0' && !isspace((unsigned char)*end)) { return -1; }
        cursor = end;
    }
    while (isspace((unsigned char)*cursor)) { ++cursor; }
    if (*cursor != '\0') { return -1; }

    arm_pose_t pose = {values[0], values[1], values[2], values[3], values[4], values[5]};
    global_data.kinematics_data.target_pose = pose;
    return 1;
}
