/**
 * @file board_usb.h
 * @brief USB disconnect pulse so a debugger reset enumerates a new CDC device.
 */
#ifndef BOARD_USB_H
#define BOARD_USB_H

#include "foc_compat.h"

FOC_BEGIN_EXTERN_C

/**
 * @brief Drop USB DP long enough for the host to forget the old CDC device.
 *
 * The first call stores a backup-register cookie and resets. The following
 * boot sees the cookie and returns so Serial.begin() can enumerate cleanly.
 */
void board_usb_disconnect_for_host(void);

FOC_END_EXTERN_C

#endif
