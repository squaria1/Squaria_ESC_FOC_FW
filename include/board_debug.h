/**
 * @file board_debug.h
 * @brief USART1 pin setup and async SWO used by printf.
 */
#ifndef BOARD_DEBUG_H
#define BOARD_DEBUG_H

#include <stdint.h>

#include "foc_compat.h"

FOC_BEGIN_EXTERN_C

/**
 * @brief Initialize USART1 on PC4/PC5 at 115200 8N1.
 *
 * USART1 is not the debug console. printf goes to USB CDC and SWO.
 */
void board_usart1_init(void);

/**
 * @brief Enable async SWO on PB3 at 2 MHz.
 *
 * The viewer must use traceclk = HCLK and the same pin frequency. Bytes are
 * dropped instead of stalling the FOC loop when the ITM FIFO stays busy.
 */
void board_swo_init(void);

/**
 * @brief Write one byte to ITM stimulus port 0.
 * @param byte Byte to send on SWO.
 *
 * Returns immediately when ITM is off or the FIFO stays busy. It must not stall
 * the FOC loop.
 */
void board_swo_putc(uint8_t byte);

/**
 * @brief libc stdout/stderr hook. Copies bytes to USB CDC and SWO.
 * @param file POSIX file number, or a Print pointer for other files.
 * @param ptr Bytes to write. Not NULL when len is positive.
 * @param len Number of bytes.
 * @return len. USART1 is not a debug port.
 */
int _write(int file, char *ptr, int len);

FOC_END_EXTERN_C

#endif
