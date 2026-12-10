#include "board.h"
#include "motion_control.h"

#include <stdio.h>
#include <unistd.h>

#include <HardwareTimer.h>
#include <stm32g4xx_ll_tim.h>
#include <usbd_if.h>

// Squaria FOC board, STM32G474VBT6. Init parameters follow
// CubeMX_Pinout/Core/Src/main.c and stm32g4xx_hal_msp.c.
// PF0/PF1 are AUX GPIO, so there is no HSE. SYSCLK is HSI * 21 / 2 = 168 MHz.

TIM_HandleTypeDef htim_mot0 = {};  // TIM1, motor 0 INH/INL
TIM_HandleTypeDef htim_mot1 = {};  // TIM8, motor 1
TIM_HandleTypeDef htim_mot2 = {};  // TIM20, motor 2
TIM_HandleTypeDef htim_rx = {};    // TIM2, FS-iA6 CH1..CH4
TIM_HandleTypeDef htim_rx56 = {};  // TIM3, FS-iA6 CH5..CH6
TIM_HandleTypeDef htim5 = {};
static HardwareTimer tim4Timer;
static HardwareTimer tim1Control;
ADC_HandleTypeDef hadc1 = {};
ADC_HandleTypeDef hadc2 = {};
ADC_HandleTypeDef hadc3 = {};
ADC_HandleTypeDef hadc4 = {};
ADC_HandleTypeDef hadc5 = {};
DMA_HandleTypeDef hdma_adc1 = {};
DMA_HandleTypeDef hdma_adc2 = {};
DMA_HandleTypeDef hdma_adc3 = {};
DMA_HandleTypeDef hdma_adc4 = {};
DMA_HandleTypeDef hdma_adc5 = {};
UART_HandleTypeDef huart1 = {};

volatile uint16_t adc1_raw[2];
volatile uint16_t adc2_raw[2];
volatile uint16_t adc3_raw[2];
volatile uint16_t adc4_raw[2];
volatile uint16_t adc5_raw[2];
static volatile uint32_t motor0_adc_sample_count;

extern "C" void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc) {
  if (hadc == &hadc1) {
    ++motor0_adc_sample_count;
  }
}

static void board_halt() {
  while (true) {
  }
}

// Longer than a hub's connect debounce. A 10 ms USBD_reenumerate() pulse is not.
static constexpr uint32_t kUsbHostDisconnectMs = 300;
// Survives NVIC_SystemReset so the follow-up boot can enumerate normally.
static constexpr uint32_t kUsbReenumMagic = 0x43554344u;

static void usb_disconnect_for_host() {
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

static void check(HAL_StatusTypeDef status) {
  if (status != HAL_OK) {
    Error_Handler();
  }
}

extern "C" void SystemClock_Config(void) {
  RCC_OscInitTypeDef osc = {};
  RCC_ClkInitTypeDef clk = {};
  RCC_PeriphCLKInitTypeDef periph = {};
  RCC_CRSInitTypeDef crs = {};

  __HAL_RCC_PWR_CLK_ENABLE();
  if (HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST) != HAL_OK) {
    board_halt();
  }

  osc.OscillatorType = RCC_OSCILLATORTYPE_HSI | RCC_OSCILLATORTYPE_HSI48;
  osc.HSIState = RCC_HSI_ON;
  osc.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  osc.HSI48State = RCC_HSI48_ON;
  osc.PLL.PLLState = RCC_PLL_ON;
  osc.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  osc.PLL.PLLM = RCC_PLLM_DIV1;    // 16 MHz
  osc.PLL.PLLN = 21;               // VCO = 336 MHz
  osc.PLL.PLLP = RCC_PLLP_DIV2;
  osc.PLL.PLLQ = RCC_PLLQ_DIV4;
  osc.PLL.PLLR = RCC_PLLR_DIV2;    // SYSCLK = 168 MHz
  if (HAL_RCC_OscConfig(&osc) != HAL_OK) {
    board_halt();
  }

  clk.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1 |
                  RCC_CLOCKTYPE_PCLK2;
  clk.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  clk.AHBCLKDivider = RCC_SYSCLK_DIV1;
  clk.APB1CLKDivider = RCC_HCLK_DIV1;
  clk.APB2CLKDivider = RCC_HCLK_DIV1;
  if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_4) != HAL_OK) {
    board_halt();
  }

  periph.PeriphClockSelection =
      RCC_PERIPHCLK_ADC12 | RCC_PERIPHCLK_ADC345 | RCC_PERIPHCLK_USART1 | RCC_PERIPHCLK_USB;
  periph.Adc12ClockSelection = RCC_ADC12CLKSOURCE_SYSCLK;
  periph.Adc345ClockSelection = RCC_ADC345CLKSOURCE_SYSCLK;
  periph.Usart1ClockSelection = RCC_USART1CLKSOURCE_PCLK2;
  periph.UsbClockSelection = RCC_USBCLKSOURCE_HSI48;
  if (HAL_RCCEx_PeriphCLKConfig(&periph) != HAL_OK) {
    board_halt();
  }

  // Trim HSI48 from USB SOF once a device stack is started.
  __HAL_RCC_CRS_CLK_ENABLE();
  crs.Prescaler = RCC_CRS_SYNC_DIV1;
  crs.Source = RCC_CRS_SYNC_SOURCE_USB;
  crs.Polarity = RCC_CRS_SYNC_POLARITY_RISING;
  crs.ReloadValue = __HAL_RCC_CRS_RELOADVALUE_CALCULATE(48000000, 1000);
  crs.ErrorLimitValue = 34;
  crs.HSI48CalibrationValue = 32;
  HAL_RCCEx_CRSConfig(&crs);
}

static void board_periph_clocks() {
  __HAL_RCC_SYSCFG_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOG_CLK_ENABLE();

  __HAL_RCC_TIM1_CLK_ENABLE();
  __HAL_RCC_TIM8_CLK_ENABLE();
  __HAL_RCC_TIM20_CLK_ENABLE();
  __HAL_RCC_TIM2_CLK_ENABLE();
  __HAL_RCC_TIM3_CLK_ENABLE();
  __HAL_RCC_TIM5_CLK_ENABLE();

  __HAL_RCC_ADC12_CLK_ENABLE();
  __HAL_RCC_ADC345_CLK_ENABLE();
  __HAL_RCC_USART1_CLK_ENABLE();
  __HAL_RCC_USB_CLK_ENABLE();
  __HAL_RCC_DMA1_CLK_ENABLE();
  __HAL_RCC_DMA2_CLK_ENABLE();
  __HAL_RCC_DMAMUX1_CLK_ENABLE();
  // G474 has no PWR_CR2_USV bit; the USB PHY is supplied from VDD.
}

static void gpio_analog(GPIO_TypeDef *port, uint32_t pins) {
  GPIO_InitTypeDef gpio = {};
  gpio.Pin = pins;
  gpio.Mode = GPIO_MODE_ANALOG;
  gpio.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(port, &gpio);
}

static void gpio_output(GPIO_TypeDef *port, uint32_t pins, GPIO_PinState level) {
  HAL_GPIO_WritePin(port, pins, level);
  GPIO_InitTypeDef gpio = {};
  gpio.Pin = pins;
  gpio.Mode = GPIO_MODE_OUTPUT_PP;
  gpio.Pull = GPIO_NOPULL;
  gpio.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(port, &gpio);
  HAL_GPIO_WritePin(port, pins, level);
}

static void gpio_af(GPIO_TypeDef *port, uint32_t pin, uint32_t alternate, uint32_t pull,
                    uint32_t speed) {
  GPIO_InitTypeDef gpio = {};
  gpio.Pin = pin;
  gpio.Mode = GPIO_MODE_AF_PP;
  gpio.Pull = pull;
  gpio.Speed = speed;
  gpio.Alternate = alternate;
  HAL_GPIO_Init(port, &gpio);
}

static void gpio_init() {
  // MX_GPIO_Init. PWM, RX, USART and analog pins are configured by the
  // matching MSP functions, as CubeMX does.
  gpio_output(GPIOF, GPIO_PIN_9 | GPIO_PIN_10 | GPIO_PIN_0 | GPIO_PIN_1, GPIO_PIN_RESET);
  gpio_output(GPIOD, GPIO_PIN_12 | GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15, GPIO_PIN_RESET);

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

static void pwm_attach_pins() {
  // Hold the gate inputs low, then hand them to the timer. OSSI keeps them
  // low after the AF switch until MOE is set by a spin command.
  gpio_output(GPIOA, GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10, GPIO_PIN_RESET);
  gpio_output(GPIOB, GPIO_PIN_6 | GPIO_PIN_9 | GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15,
              GPIO_PIN_RESET);
  gpio_output(GPIOC, GPIO_PIN_2 | GPIO_PIN_7 | GPIO_PIN_10 | GPIO_PIN_11 | GPIO_PIN_12,
              GPIO_PIN_RESET);
  gpio_output(GPIOE, GPIO_PIN_2 | GPIO_PIN_4 | GPIO_PIN_5 | GPIO_PIN_6, GPIO_PIN_RESET);
  gpio_output(GPIOF, GPIO_PIN_2, GPIO_PIN_RESET);

  const uint32_t speed = GPIO_SPEED_FREQ_HIGH;
  gpio_af(GPIOB, GPIO_PIN_13 | GPIO_PIN_14, GPIO_AF6_TIM1, GPIO_NOPULL, speed);
  gpio_af(GPIOB, GPIO_PIN_15, GPIO_AF4_TIM1, GPIO_NOPULL, speed);
  gpio_af(GPIOA, GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10, GPIO_AF6_TIM1, GPIO_NOPULL, speed);

  gpio_af(GPIOC, GPIO_PIN_7 | GPIO_PIN_10 | GPIO_PIN_11 | GPIO_PIN_12, GPIO_AF4_TIM8,
          GPIO_NOPULL, speed);
  gpio_af(GPIOB, GPIO_PIN_6, GPIO_AF5_TIM8, GPIO_NOPULL, speed);
  gpio_af(GPIOB, GPIO_PIN_9, GPIO_AF10_TIM8, GPIO_NOPULL, speed);

  gpio_af(GPIOE, GPIO_PIN_2 | GPIO_PIN_4 | GPIO_PIN_5 | GPIO_PIN_6, GPIO_AF6_TIM20, GPIO_NOPULL,
          speed);
  gpio_af(GPIOC, GPIO_PIN_2, GPIO_AF6_TIM20, GPIO_NOPULL, speed);
  gpio_af(GPIOF, GPIO_PIN_2, GPIO_AF2_TIM20, GPIO_NOPULL, speed);
}

static void pwm_timer_init(TIM_HandleTypeDef *htim, TIM_TypeDef *instance) {
  htim->Instance = instance;
  htim->Init.Prescaler = 0;
  htim->Init.CounterMode = TIM_COUNTERMODE_CENTERALIGNED1;
  htim->Init.Period = kPwmArr;
  htim->Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim->Init.RepetitionCounter = 1;
  htim->Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  // HAL_TIM_PWM_Init enables the timer clock. HAL_TIM_Base_Init is not used:
  // the Arduino core MSP assumes a HardwareTimer object.
  check(HAL_TIM_PWM_Init(htim));

  TIM_OC_InitTypeDef oc = {};
  oc.OCMode = TIM_OCMODE_PWM1;
  oc.Pulse = 0;
  oc.OCPolarity = TIM_OCPOLARITY_HIGH;
  oc.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  oc.OCFastMode = TIM_OCFAST_DISABLE;
  oc.OCIdleState = TIM_OCIDLESTATE_RESET;
  oc.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  check(HAL_TIM_PWM_ConfigChannel(htim, &oc, TIM_CHANNEL_1));
  check(HAL_TIM_PWM_ConfigChannel(htim, &oc, TIM_CHANNEL_2));
  check(HAL_TIM_PWM_ConfigChannel(htim, &oc, TIM_CHANNEL_3));
  LL_TIM_OC_EnablePreload(htim->Instance, LL_TIM_CHANNEL_CH1);
  LL_TIM_OC_EnablePreload(htim->Instance, LL_TIM_CHANNEL_CH2);
  LL_TIM_OC_EnablePreload(htim->Instance, LL_TIM_CHANNEL_CH3);

  TIM_MasterConfigTypeDef master = {};
  master.MasterOutputTrigger = (instance == TIM1) ? TIM_TRGO_UPDATE : TIM_TRGO_RESET;
  master.MasterOutputTrigger2 = TIM_TRGO2_RESET;
  master.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  check(HAL_TIMEx_MasterConfigSynchronization(htim, &master));

  // 1000 ns at 168 MHz encodes to DTG 0x94. The LL helper returns 0 if the
  // requested time cannot be represented, which would be shoot-through.
  const uint32_t dead_time = __LL_TIM_CALC_DEADTIME(kSysClkHz, LL_TIM_CLOCKDIVISION_DIV1, kDeadTimeNs);
  if (dead_time == 0U) {
    Error_Handler();
  }

  TIM_BreakDeadTimeConfigTypeDef break_dt = {};
  break_dt.OffStateRunMode = TIM_OSSR_ENABLE;
  break_dt.OffStateIDLEMode = TIM_OSSI_ENABLE;
  break_dt.LockLevel = TIM_LOCKLEVEL_OFF;
  break_dt.DeadTime = dead_time;
  break_dt.BreakState = TIM_BREAK_DISABLE;
  break_dt.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  break_dt.BreakFilter = 0;
  break_dt.BreakAFMode = TIM_BREAK_AFMODE_INPUT;
  break_dt.Break2State = TIM_BREAK2_DISABLE;
  break_dt.Break2Polarity = TIM_BREAK2POLARITY_HIGH;
  break_dt.Break2Filter = 0;
  break_dt.Break2AFMode = TIM_BREAK_AFMODE_INPUT;
  break_dt.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  check(HAL_TIMEx_ConfigBreakDeadTime(htim, &break_dt));
  htim->Instance->ARR = kPwmArr;
  __HAL_TIM_MOE_DISABLE(htim);
}

static void rx_attach_pins() {
  gpio_af(GPIOD, GPIO_PIN_3 | GPIO_PIN_4 | GPIO_PIN_6 | GPIO_PIN_7, GPIO_AF2_TIM2, GPIO_NOPULL,
          GPIO_SPEED_FREQ_LOW);
  gpio_af(GPIOB, GPIO_PIN_4 | GPIO_PIN_5, GPIO_AF2_TIM3, GPIO_NOPULL, GPIO_SPEED_FREQ_LOW);
}

static void rx_timer_init(TIM_HandleTypeDef *htim, TIM_TypeDef *instance, const uint32_t *channels,
                          uint32_t channel_count) {
  htim->Instance = instance;
  htim->Init.Prescaler = 0;
  htim->Init.CounterMode = TIM_COUNTERMODE_UP;
  htim->Init.Period = (instance == TIM2) ? 0xFFFFFFFFUL : 0xFFFFUL;
  htim->Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim->Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  check(HAL_TIM_IC_Init(htim));

  TIM_MasterConfigTypeDef master = {};
  master.MasterOutputTrigger = TIM_TRGO_RESET;
  master.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  check(HAL_TIMEx_MasterConfigSynchronization(htim, &master));

  TIM_IC_InitTypeDef ic = {};
  ic.ICPolarity = TIM_INPUTCHANNELPOLARITY_RISING;
  ic.ICSelection = TIM_ICSELECTION_DIRECTTI;
  ic.ICPrescaler = TIM_ICPSC_DIV1;
  ic.ICFilter = 0;
  for (uint32_t i = 0; i < channel_count; ++i) {
    check(HAL_TIM_IC_ConfigChannel(htim, &ic, channels[i]));
  }
}

static void tim5_init() {
  htim5.Instance = TIM5;
  htim5.Init.Prescaler = 0;
  htim5.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim5.Init.Period = 0xFFFFFFFFUL;
  htim5.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim5.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  // Same register result as HAL_TIM_Base_Init without the Arduino MSP.
  TIM5->CR1 &= ~TIM_CR1_CEN;
  TIM_Base_SetConfig(TIM5, &htim5.Init);
  htim5.State = HAL_TIM_STATE_READY;

  TIM_MasterConfigTypeDef master = {};
  master.MasterOutputTrigger = TIM_TRGO_RESET;
  master.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  check(HAL_TIMEx_MasterConfigSynchronization(&htim5, &master));
}

static void tim4_led_callback() {
  HAL_GPIO_TogglePin(GPIOD, GPIO_PIN_12);
}

static void tim4_init() {
  tim4Timer.setup(TIM4);
  tim4Timer.setPrescaleFactor(2688);
  tim4Timer.setOverflow(62500);
  tim4Timer.setInterruptPriority(2, 0);
  tim4Timer.attachInterrupt(tim4_led_callback);
  tim4Timer.resume();
}

static void tim1_control_callback() {
  motion_control_on_pwm_control();
}

static void tim1_control_init() {
  tim1Control.setup(TIM1);
  tim1Control.setPrescaleFactor(1);
  tim1Control.setOverflow(kPwmArr + 1UL);
  tim1Control.attachInterrupt(tim1_control_callback);
  tim1Control.resume();

  // Restore the custom center-aligned 6-PWM setup after HardwareTimer owns
  // TIM1's update interrupt registration.
  pwm_timer_init(&htim_mot0, TIM1);
  pwm_attach_pins();
}

static void adc_init(ADC_HandleTypeDef *hadc, ADC_TypeDef *instance, uint32_t conversions,
                     bool tim1_triggered = false) {
  hadc->Instance = instance;
  hadc->Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;  // 168 / 4 = 42 MHz
  hadc->Init.Resolution = ADC_RESOLUTION_12B;
  hadc->Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc->Init.GainCompensation = 0;
  hadc->Init.ScanConvMode = (conversions > 1U) ? ADC_SCAN_ENABLE : ADC_SCAN_DISABLE;
  hadc->Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc->Init.LowPowerAutoWait = DISABLE;
  hadc->Init.ContinuousConvMode = DISABLE;
  hadc->Init.NbrOfConversion = conversions;
  hadc->Init.DiscontinuousConvMode = DISABLE;
  hadc->Init.ExternalTrigConv = tim1_triggered ? ADC_EXTERNALTRIG_T1_TRGO : ADC_SOFTWARE_START;
  hadc->Init.ExternalTrigConvEdge =
      tim1_triggered ? ADC_EXTERNALTRIGCONVEDGE_RISING : ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc->Init.DMAContinuousRequests = tim1_triggered ? ENABLE : DISABLE;
  hadc->Init.Overrun = ADC_OVR_DATA_PRESERVED;
  hadc->Init.OversamplingMode = DISABLE;
  check(HAL_ADC_Init(hadc));
}

static void adc_rank(ADC_HandleTypeDef *hadc, uint32_t channel, uint32_t rank, uint32_t sample) {
  ADC_ChannelConfTypeDef cfg = {};
  cfg.Channel = channel;
  cfg.Rank = rank;
  cfg.SamplingTime = sample;
  cfg.SingleDiff = ADC_SINGLE_ENDED;
  cfg.OffsetNumber = ADC_OFFSET_NONE;
  cfg.Offset = 0;
  cfg.OffsetSign = ADC_OFFSET_SIGN_NEGATIVE;
  cfg.OffsetSaturation = DISABLE;
  check(HAL_ADC_ConfigChannel(hadc, &cfg));
}

static void adc_calibrate(ADC_HandleTypeDef *hadc) {
  check(HAL_ADCEx_Calibration_Start(hadc, ADC_SINGLE_ENDED));
}

static bool adc_scan_once(ADC_HandleTypeDef *hadc, volatile uint16_t *dst, uint32_t count,
                          IRQn_Type dma_irq) {
  auto *buffer = reinterpret_cast<uint32_t *>(const_cast<uint16_t *>(dst));
  if (HAL_ADC_Start_DMA(hadc, buffer, count) != HAL_OK) {
    return false;
  }

  const HAL_StatusTypeDef transfer =
      HAL_DMA_PollForTransfer(hadc->DMA_Handle, HAL_DMA_FULL_TRANSFER, 10U);
  if (transfer != HAL_OK) {
    __HAL_DMA_DISABLE(hadc->DMA_Handle);
    (void)HAL_ADC_Stop_DMA(hadc);
    HAL_NVIC_ClearPendingIRQ(dma_irq);
    return false;
  }

  const HAL_StatusTypeDef stop = HAL_ADC_Stop_DMA(hadc);
  HAL_NVIC_ClearPendingIRQ(dma_irq);
  return stop == HAL_OK;
}

static void usart1_init() {
  gpio_af(GPIOC, GPIO_PIN_4 | GPIO_PIN_5, GPIO_AF7_USART1, GPIO_NOPULL, GPIO_SPEED_FREQ_LOW);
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
  check(HAL_UART_Init(&huart1));
  check(HAL_UARTEx_SetTxFifoThreshold(&huart1, UART_TXFIFO_THRESHOLD_1_8));
  check(HAL_UARTEx_SetRxFifoThreshold(&huart1, UART_RXFIFO_THRESHOLD_1_8));
  check(HAL_UARTEx_DisableFifoMode(&huart1));
}

bool board_adc_scan() {
  // All five ADCs stream from TIM1. Do not restart DMA here.
  return true;
}

static void pwm_counters_align() {
  TIM1->CR1 &= ~TIM_CR1_CEN;
  TIM8->CR1 &= ~TIM_CR1_CEN;
  TIM20->CR1 &= ~TIM_CR1_CEN;
  TIM1->CNT = 0;
  TIM8->CNT = 0;
  TIM20->CNT = 0;
  TIM1->EGR = TIM_EGR_UG;
  TIM8->EGR = TIM_EGR_UG;
  TIM20->EGR = TIM_EGR_UG;
  TIM1->SR = ~TIM_SR_UIF;
  TIM8->SR = ~TIM_SR_UIF;
  TIM20->SR = ~TIM_SR_UIF;
  TIM1->CR1 |= TIM_CR1_CEN;
  TIM8->CR1 |= TIM_CR1_CEN;
  TIM20->CR1 |= TIM_CR1_CEN;
}

bool board_adc_start_motor0_sampling() {
  auto *adc1_buffer = reinterpret_cast<uint32_t *>(const_cast<uint16_t *>(adc1_raw));
  auto *adc2_buffer = reinterpret_cast<uint32_t *>(const_cast<uint16_t *>(adc2_raw));
  auto *adc3_buffer = reinterpret_cast<uint32_t *>(const_cast<uint16_t *>(adc3_raw));
  auto *adc4_buffer = reinterpret_cast<uint32_t *>(const_cast<uint16_t *>(adc4_raw));
  auto *adc5_buffer = reinterpret_cast<uint32_t *>(const_cast<uint16_t *>(adc5_raw));
  if (HAL_ADC_Start_DMA(&hadc1, adc1_buffer, 2) != HAL_OK ||
      HAL_ADC_Start_DMA(&hadc2, adc2_buffer, 2) != HAL_OK ||
      HAL_ADC_Start_DMA(&hadc3, adc3_buffer, 2) != HAL_OK ||
      HAL_ADC_Start_DMA(&hadc4, adc4_buffer, 2) != HAL_OK ||
      HAL_ADC_Start_DMA(&hadc5, adc5_buffer, 2) != HAL_OK) {
    return false;
  }

  // One timebase for every motor. Counters keep running with MOE clear so a
  // stopped motor does not drift away from the current sample.
  pwm_counters_align();
  HAL_NVIC_SetPriority(DMA1_Channel1_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel1_IRQn);
  return true;
}

uint32_t board_motor0_sample_count() {
  return motor0_adc_sample_count;
}

uint16_t board_adc_raw(int pin) {
  switch (pin) {
    case PA0:
      return adc1_raw[0];
    case PA1:
      return adc1_raw[1];
    case PA6:
      return adc2_raw[0];
    case PA7:
      return adc2_raw[1];
    case PB1:
      return adc3_raw[0];
    case PE9:
      return adc3_raw[1];
    case PE14:
      return adc4_raw[0];
    case PE15:
      return adc4_raw[1];
    case PE8:
      return adc5_raw[0];
    case PD8:
      return adc5_raw[1];
    default:
      return 0;
  }
}

float board_battery_voltage() {
  constexpr float kAdcReferenceV = 3.3f;
  constexpr float kDividerRatio = (220.0f + 30.0f) / 30.0f;
  return static_cast<float>(board_adc_raw(PD8)) * (kAdcReferenceV / 4096.0f) *
         kDividerRatio;
}

// Async SWO on PB3 (TRACESWO, AF0). ST-Link V3MINIE pin 8. UART/NRZ, formatter off.
// The viewer must use the same rate: traceclk = HCLK, pin-freq = kSwoHz.
static constexpr uint32_t kSwoHz = 2000000UL;

static void swo_putc(uint8_t byte) {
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

static void swo_init() {
  const uint32_t hclk = HAL_RCC_GetHCLKFreq();
  if (hclk < kSwoHz || (hclk % kSwoHz) != 0U) {
    return;
  }

  gpio_af(GPIOB, GPIO_PIN_3, GPIO_AF0_TRACE, GPIO_NOPULL, GPIO_SPEED_FREQ_VERY_HIGH);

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

// libc printf goes to the USB CDC port and to SWO. USART1 is not a debug port.
extern "C" int _write(int file, char *ptr, int len) {
  if (file == STDOUT_FILENO || file == STDERR_FILENO) {
    if (len > 0 && SerialUSB.dtr() &&
        SerialUSB.availableForWrite() >= len) {
      SerialUSB.write(reinterpret_cast<uint8_t *>(ptr), static_cast<size_t>(len));
    }
    if (len > 0) {
      for (int i = 0; i < len; ++i) {
        swo_putc(static_cast<uint8_t>(ptr[i]));
      }
    }
    return len;
  }
  if (file != STDIN_FILENO) {
    reinterpret_cast<Print *>(file)->write(reinterpret_cast<uint8_t *>(ptr),
                                           static_cast<size_t>(len));
  }
  return len;
}

static void adc_gpio_init() {
  // Same pins as CubeMX HAL_ADC_MspInit. The Arduino core already defines
  // that function, so it cannot be overridden here.
  gpio_analog(GPIOA, GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_6 | GPIO_PIN_7);
  gpio_analog(GPIOB, GPIO_PIN_1);
  gpio_analog(GPIOE, GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10 | GPIO_PIN_11 | GPIO_PIN_12 |
                         GPIO_PIN_14 | GPIO_PIN_15);
  gpio_analog(GPIOD, GPIO_PIN_8 | GPIO_PIN_9);
}

static void adc_dma_link(ADC_HandleTypeDef *hadc, DMA_HandleTypeDef *hdma, DMA_Channel_TypeDef *channel,
                         uint32_t request, bool circular = false) {
  hdma->Instance = channel;
  hdma->Init.Request = request;
  hdma->Init.Direction = DMA_PERIPH_TO_MEMORY;
  hdma->Init.PeriphInc = DMA_PINC_DISABLE;
  hdma->Init.MemInc = DMA_MINC_ENABLE;
  hdma->Init.PeriphDataAlignment = DMA_PDATAALIGN_HALFWORD;
  hdma->Init.MemDataAlignment = DMA_MDATAALIGN_HALFWORD;
  hdma->Init.Mode = circular ? DMA_CIRCULAR : DMA_NORMAL;
  hdma->Init.Priority = DMA_PRIORITY_MEDIUM;
  check(HAL_DMA_Init(hdma));
  __HAL_LINKDMA(hadc, DMA_Handle, *hdma);
}

static void dma_polling_init() {
  HAL_NVIC_DisableIRQ(DMA1_Channel1_IRQn);
  HAL_NVIC_DisableIRQ(DMA1_Channel2_IRQn);
  HAL_NVIC_DisableIRQ(DMA1_Channel3_IRQn);
  HAL_NVIC_DisableIRQ(DMA1_Channel4_IRQn);
  HAL_NVIC_DisableIRQ(DMA1_Channel5_IRQn);
  HAL_NVIC_ClearPendingIRQ(DMA1_Channel1_IRQn);
  HAL_NVIC_ClearPendingIRQ(DMA1_Channel2_IRQn);
  HAL_NVIC_ClearPendingIRQ(DMA1_Channel3_IRQn);
  HAL_NVIC_ClearPendingIRQ(DMA1_Channel4_IRQn);
  HAL_NVIC_ClearPendingIRQ(DMA1_Channel5_IRQn);
}

void setup() {
  HAL_PWREx_DisableUCPDDeadBattery();
  board_periph_clocks();
  gpio_init();
  adc_gpio_init();
  dma_polling_init();

  adc_init(&hadc1, ADC1, 2, true);
  adc_dma_link(&hadc1, &hdma_adc1, DMA1_Channel1, DMA_REQUEST_ADC1, true);
  ADC_MultiModeTypeDef multimode = {};
  multimode.Mode = ADC_MODE_INDEPENDENT;
  check(HAL_ADCEx_MultiModeConfigChannel(&hadc1, &multimode));
  adc_rank(&hadc1, ADC_CHANNEL_1, ADC_REGULAR_RANK_1, ADC_SAMPLETIME_47CYCLES_5);
  adc_rank(&hadc1, ADC_CHANNEL_2, ADC_REGULAR_RANK_2, ADC_SAMPLETIME_47CYCLES_5);

  pwm_timer_init(&htim_mot0, TIM1);
  pwm_timer_init(&htim_mot1, TIM8);
  pwm_timer_init(&htim_mot2, TIM20);
  pwm_attach_pins();
  tim1_control_init();

  adc_init(&hadc2, ADC2, 2, true);
  adc_dma_link(&hadc2, &hdma_adc2, DMA1_Channel2, DMA_REQUEST_ADC2, true);
  adc_rank(&hadc2, ADC_CHANNEL_3, ADC_REGULAR_RANK_1, ADC_SAMPLETIME_47CYCLES_5);
  adc_rank(&hadc2, ADC_CHANNEL_4, ADC_REGULAR_RANK_2, ADC_SAMPLETIME_47CYCLES_5);

  adc_init(&hadc3, ADC3, 2, true);
  adc_dma_link(&hadc3, &hdma_adc3, DMA1_Channel3, DMA_REQUEST_ADC3, true);
  check(HAL_ADCEx_MultiModeConfigChannel(&hadc3, &multimode));
  adc_rank(&hadc3, ADC_CHANNEL_1, ADC_REGULAR_RANK_1, ADC_SAMPLETIME_47CYCLES_5);
  adc_rank(&hadc3, ADC_CHANNEL_2, ADC_REGULAR_RANK_2, ADC_SAMPLETIME_47CYCLES_5);

  adc_init(&hadc4, ADC4, 2, true);
  adc_dma_link(&hadc4, &hdma_adc4, DMA1_Channel4, DMA_REQUEST_ADC4, true);
  adc_rank(&hadc4, ADC_CHANNEL_1, ADC_REGULAR_RANK_1, ADC_SAMPLETIME_47CYCLES_5);
  adc_rank(&hadc4, ADC_CHANNEL_2, ADC_REGULAR_RANK_2, ADC_SAMPLETIME_47CYCLES_5);

  adc_init(&hadc5, ADC5, 2, true);
  adc_dma_link(&hadc5, &hdma_adc5, DMA1_Channel5, DMA_REQUEST_ADC5, true);
  adc_rank(&hadc5, ADC_CHANNEL_6, ADC_REGULAR_RANK_1, ADC_SAMPLETIME_47CYCLES_5);
  adc_rank(&hadc5, ADC_CHANNEL_12, ADC_REGULAR_RANK_2, ADC_SAMPLETIME_640CYCLES_5);

  rx_attach_pins();
  const uint32_t rx_ch14[] = {TIM_CHANNEL_1, TIM_CHANNEL_2, TIM_CHANNEL_3, TIM_CHANNEL_4};
  const uint32_t rx_ch56[] = {TIM_CHANNEL_1, TIM_CHANNEL_2};
  rx_timer_init(&htim_rx, TIM2, rx_ch14, 4);
  rx_timer_init(&htim_rx56, TIM3, rx_ch56, 2);
  tim4_init();
  tim5_init();
  usart1_init();

  adc_calibrate(&hadc1);
  adc_calibrate(&hadc2);
  adc_calibrate(&hadc3);
  adc_calibrate(&hadc4);
  adc_calibrate(&hadc5);
  if (!board_adc_start_motor0_sampling()) {
    Error_Handler();
  }

  // An SWD reset does not look like a USB unplug, so Linux keeps the old CDC
  // device and the port stays dead. Force a disconnect the host can see,
  // then boot once more into a clean enumeration.
  usb_disconnect_for_host();
  // CDC full-speed ignores this baud for throughput. Plot rate is `rate`.
  Serial.begin(2000000);
  const uint32_t usb_wait_start = millis();
  while (!Serial && static_cast<uint32_t>(millis() - usb_wait_start) < 1500U) {
  }

  swo_init();
  motion_control_init();
  printf("\r\nSquaria FOC G474VB  SYSCLK %lu Hz\r\n"
         "PWM %lu Hz center-aligned  deadtime %lu ns  gates OFF\r\n",
         static_cast<unsigned long>(HAL_RCC_GetSysClockFreq()),
         static_cast<unsigned long>(kPwmHz), static_cast<unsigned long>(kDeadTimeNs));
}

void loop() {
  motion_control_loop();
}
