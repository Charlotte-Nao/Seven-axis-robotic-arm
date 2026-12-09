/**
* @file test_task.c
 * @brief just test
 */

#include "test_task.h"
#include "cmsis_os2.h"

void test_task(void)
{
    osDelay(1000U);

    for (;;) {
        osDelay(1U);
    }
}
