/**
 * @file board_debug.h
 * @brief USART1 pin setup, async SWO, and the USB CDC byte writer.
 */
#ifndef BOARD_DEBUG_H
#define BOARD_DEBUG_H

#include <stdbool.h>
#include <stdint.h>

#include "foc_compat.h"

FOC_BEGIN_EXTERN_C

/**
 * @brief Initialize USART1 on PC4/PC5 at 115200 8N1.
 *
 * USART1 is not the debug console. Status text goes to USB CDC and SWO.
 */
void board_usart1_init(void);

/**
 * @brief Queue bytes on USB CDC and mirror a prefix to the SWO trace port.
 * @param data Bytes to send. May be null only when length is 0.
 * @param length Number of bytes.
 * @return Number of bytes queued on USB. 0 when the host is not connected or
 *         the transmit queue has no room. Does not call printf and does not
 *         promote values to double. SWO is best-effort and is not counted.
 */
uint32_t board_debug_write(const uint8_t *data, uint32_t length);

/**
 * @brief Queue a NUL-terminated string on USB CDC and SWO.
 * @param text String to send. Null is ignored.
 * @return Number of bytes queued on USB.
 */
uint32_t board_debug_puts(const char *text);

/**
 * @brief Report whether the USB host has opened the CDC port.
 * @return true when DTR is asserted. Does not call Arduino SerialUSB.
 */
bool board_usb_dtr(void);

/**
 * @brief Read one byte from the USB CDC receive queue.
 * @return The byte, or -1 when the queue is empty.
 * @note Re-arms the OUT endpoint the same way USBSerial::read() does.
 */
int board_usb_getc(void);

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
 * @brief libc stdout/stderr hook kept for framework code that still calls printf.
 * @param file POSIX file number, or a Print pointer for other files.
 * @param ptr Bytes to write. Not NULL when len is positive.
 * @param len Number of bytes.
 * @return len. USART1 is not a debug port.
 * @note Firmware status and telemetry must use board_debug_write() instead.
 */
int _write(int file, char *ptr, int len);

FOC_END_EXTERN_C

#endif
