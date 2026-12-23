/**
 * @file board_debug.cpp
 * @brief USART1, SWO, and the libc write hook.
 */
#include "board_debug.h"
#include "board_gpio.h"

#include <Arduino.h>
#include <unistd.h>

extern "C" {
#include "usbd_cdc_if.h"
extern __IO bool dtrState;
}

/** @brief SWO pin frequency, Hz. Viewer pin-freq must match. */
#define kSwoHz (2000000UL)

void board_usart1_init() {
  board_gpio_af(GPIOC, GPIO_PIN_4 | GPIO_PIN_5, GPIO_AF7_USART1, GPIO_NOPULL, GPIO_SPEED_FREQ_LOW);
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  huart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart1.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  board_hal_check(HAL_UART_Init(&huart1));
  board_hal_check(HAL_UARTEx_SetTxFifoThreshold(&huart1, UART_TXFIFO_THRESHOLD_1_8));
  board_hal_check(HAL_UARTEx_SetRxFifoThreshold(&huart1, UART_RXFIFO_THRESHOLD_1_8));
  board_hal_check(HAL_UARTEx_DisableFifoMode(&huart1));
}

void board_swo_putc(uint8_t byte) {
  if ((ITM->TCR & ITM_TCR_ITMENA_Msk) == 0U || (ITM->TER & 1U) == 0U) {
    return;
  }
  // Drop the byte if the ITM FIFO stays busy. Do not stall the FOC loop.
  for (uint32_t spins = 32; spins != 0U; --spins) {
    if (ITM->PORT[0].u32 != 0U) {
      ITM->PORT[0].u8 = byte;
      return;
    }
  }
}

void board_swo_init() {
  const uint32_t hclk = HAL_RCC_GetHCLKFreq();
  if (hclk < kSwoHz || (hclk % kSwoHz) != 0U) {
    return;
  }

  board_gpio_af(GPIOB, GPIO_PIN_3, GPIO_AF0_TRACE, GPIO_NOPULL, GPIO_SPEED_FREQ_VERY_HIGH);

  // TRACE_MODE = 00: asynchronous TRACESWO. Do not touch the SWD pins.
  DBGMCU->CR = (DBGMCU->CR & ~DBGMCU_CR_TRACE_MODE) | DBGMCU_CR_TRACE_IOEN;
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;

  TPIU->SPPR = 2U;  // NRZ / UART, the encoding ST-Link SWO expects
  TPIU->ACPR = (hclk / kSwoHz) - 1U;
  TPIU->FFCR = TPIU_FFCR_TrigIn_Msk;  // formatter off

  ITM->LAR = 0xC5ACCE55UL;
  ITM->TCR = 0U;
  ITM->TER = 0U;
  ITM->TPR = 0U;
  ITM->TCR = (1UL << ITM_TCR_TRACEBUSID_Pos) | ITM_TCR_SWOENA_Msk | ITM_TCR_SYNCENA_Msk |
             ITM_TCR_ITMENA_Msk;
  ITM->TER = 1U;
}

extern "C" uint32_t board_debug_write(const uint8_t *data, uint32_t length) {
  if (data == nullptr || length == 0U) {
    return 0U;
  }
  uint32_t queued = 0U;
  if (CDC_connected()) {
    const uint32_t room = (uint32_t)CDC_TransmitQueue_WriteSize(&TransmitQueue);
    queued = length < room ? length : room;
    if (queued > 0U) {
      CDC_TransmitQueue_Enqueue(&TransmitQueue, data, queued);
      CDC_continue_transmit();
    }
  }
  const uint32_t mirror = length < 64U ? length : 64U;
  for (uint32_t i = 0U; i < mirror; ++i) {
    board_swo_putc(data[i]);
  }
  return queued;
}

extern "C" bool board_usb_dtr(void) {
  return dtrState;
}

extern "C" int board_usb_getc(void) {
  const int ch = CDC_ReceiveQueue_Dequeue(&ReceiveQueue);
  (void)CDC_resume_receive();
  return ch;
}

extern "C" uint32_t board_debug_puts(const char *text) {
  if (text == nullptr) {
    return 0U;
  }
  uint32_t length = 0U;
  while (text[length] != '\0') {
    ++length;
  }
  return board_debug_write(reinterpret_cast<const uint8_t *>(text), length);
}

extern "C" int _write(int file, char *ptr, int len) {
  if (file == STDOUT_FILENO || file == STDERR_FILENO) {
    if (len > 0) {
      (void)board_debug_write(reinterpret_cast<const uint8_t *>(ptr), static_cast<uint32_t>(len));
    }
    return len;
  }
  if (file != STDIN_FILENO && len > 0) {
    reinterpret_cast<Print *>(file)->write(reinterpret_cast<uint8_t *>(ptr),
                                           static_cast<size_t>(len));
  }
  return len;
}
