/**
 * @file board_gpio.h
 * @brief GPIO helpers and the CubeMX-equivalent digital pin setup.
 */
#ifndef BOARD_GPIO_H
#define BOARD_GPIO_H

#include <stdint.h>

#include "foc_compat.h"
#include "stm32g4xx_hal.h"

FOC_BEGIN_EXTERN_C

/**
 * @brief Put pins in analog mode with no pull.
 * @param port GPIO port. Not NULL.
 * @param pins Pin mask.
 */
void board_gpio_analog(GPIO_TypeDef *port, uint32_t pins);

/**
 * @brief Drive pins to a level, then configure them as push-pull outputs.
 * @param port GPIO port. Not NULL.
 * @param pins Pin mask.
 * @param level Level written before and after the mode switch.
 */
void board_gpio_output(GPIO_TypeDef *port, uint32_t pins, GPIO_PinState level);

/**
 * @brief Configure one alternate-function pin.
 * @param port GPIO port. Not NULL.
 * @param pin Pin mask.
 * @param alternate AF number.
 * @param pull GPIO pull configuration.
 * @param speed GPIO speed configuration.
 */
void board_gpio_af(GPIO_TypeDef *port, uint32_t pin, uint32_t alternate, uint32_t pull,
                   uint32_t speed);

/**
 * @brief Initialize the non-peripheral digital pins from MX_GPIO_Init.
 *
 * PWM, RX, USART, and analog pins are configured by their own setup functions.
 */
void board_gpio_init(void);

FOC_END_EXTERN_C

#endif
