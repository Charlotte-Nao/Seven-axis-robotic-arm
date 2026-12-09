//
// Created by charlotte on 7/21/26.
//

#include "./usb_task.h"
#include "cmsis_os2.h"
#include <stdint.h>
#include "../../bsp/usb/usb.h"

void usb_task(void)
{
    struct usb_device *usb;
    uint8_t rx_buffer[128];
    usb = usb_get_device("usb_cdc");

    if (usb == NULL) {
        for (;;) {
            osDelay(1000U);
        }
    }

    for (;;)
    {
        (void)usb->usb_read(usb, rx_buffer, sizeof(rx_buffer));
        osDelay(1U);
    }
}