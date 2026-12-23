/**
 * @file board_usb.cpp
 * @brief Host-visible USB disconnect before CDC enumeration.
 */
#include "board_usb.h"

#include <stm32g4xx_hal.h>

/** @brief Longer than a hub connect debounce. A 10 ms pulse is not. */
#define kUsbHostDisconnectMs (300U)
/** @brief Backup-register cookie so the follow-up boot enumerates normally. */
#define kUsbReenumMagic (0x43554344u)

void board_usb_disconnect_for_host() {
  HAL_PWR_EnableBkUpAccess();
  __HAL_RCC_RTCAPB_CLK_ENABLE();
  if (TAMP->BKP0R == kUsbReenumMagic) {
    TAMP->BKP0R = 0;
    return;
  }

  // Drop the internal pull-up and clamp DP low. A GPIO write alone does not
  // disconnect the host while the USB PHY owns the pin.
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_USB_CLK_ENABLE();
  USB->CNTR = USB_CNTR_PDWN | USB_CNTR_FRES;
  USB->BCDR &= static_cast<uint16_t>(~USB_BCDR_DPPU);

  GPIO_InitTypeDef gpio = {};
  gpio.Pin = GPIO_PIN_12;  // USB_DP, PA12
  gpio.Mode = GPIO_MODE_OUTPUT_PP;
  gpio.Pull = GPIO_NOPULL;
  gpio.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_12, GPIO_PIN_RESET);
  HAL_GPIO_Init(GPIOA, &gpio);
  HAL_Delay(kUsbHostDisconnectMs);

  // Come back through a normal reset so Serial.begin() starts a clean
  // controller. The host has already dropped the old CDC device.
  TAMP->BKP0R = kUsbReenumMagic;
  NVIC_SystemReset();
}
