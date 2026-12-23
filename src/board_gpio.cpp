/**
 * @file board_gpio.cpp
 * @brief Digital and alternate-function pin setup.
 */
#include "board_gpio.h"

void board_gpio_analog(GPIO_TypeDef *port, uint32_t pins) {
  GPIO_InitTypeDef gpio = {};
  gpio.Pin = pins;
  gpio.Mode = GPIO_MODE_ANALOG;
  gpio.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(port, &gpio);
}

void board_gpio_output(GPIO_TypeDef *port, uint32_t pins, GPIO_PinState level) {
  HAL_GPIO_WritePin(port, pins, level);
  GPIO_InitTypeDef gpio = {};
  gpio.Pin = pins;
  gpio.Mode = GPIO_MODE_OUTPUT_PP;
  gpio.Pull = GPIO_NOPULL;
  gpio.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(port, &gpio);
  HAL_GPIO_WritePin(port, pins, level);
}

void board_gpio_af(GPIO_TypeDef *port, uint32_t pin, uint32_t alternate, uint32_t pull,
                    uint32_t speed) {
  GPIO_InitTypeDef gpio = {};
  gpio.Pin = pin;
  gpio.Mode = GPIO_MODE_AF_PP;
  gpio.Pull = pull;
  gpio.Speed = speed;
  gpio.Alternate = alternate;
  HAL_GPIO_Init(port, &gpio);
}

void board_gpio_init() {
  // MX_GPIO_Init. PWM, RX, USART and analog pins are configured by the
  // matching MSP functions, as CubeMX does.
  board_gpio_output(GPIOF, GPIO_PIN_9 | GPIO_PIN_10 | GPIO_PIN_0 | GPIO_PIN_1, GPIO_PIN_RESET);
  board_gpio_output(GPIOD, GPIO_PIN_12 | GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15, GPIO_PIN_RESET);

  GPIO_InitTypeDef gpio = {};
  gpio.Pin = GPIO_PIN_10;
  gpio.Mode = GPIO_MODE_INPUT;
  gpio.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOG, &gpio);

  gpio.Pin = GPIO_PIN_5;
  gpio.Mode = GPIO_MODE_INPUT;
  gpio.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOD, &gpio);
}
