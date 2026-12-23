/**
 * @file board_adc.h
 * @brief ADC, DMA, and the raw-count readers used by current sense.
 */
#ifndef BOARD_ADC_H
#define BOARD_ADC_H

#include <stdbool.h>
#include <stdint.h>

#include "foc_compat.h"
#include "stm32g4xx_hal.h"

FOC_BEGIN_EXTERN_C

/**
 * @brief Configure one ADC regular sequencer.
 * @param hadc ADC handle. Not NULL.
 * @param instance ADC1..ADC5.
 * @param conversions Number of regular ranks.
 * @param tim1_triggered true for TIM1 TRGO and circular DMA, false for software start.
 */
void board_adc_configure(ADC_HandleTypeDef *hadc, ADC_TypeDef *instance, uint32_t conversions,
                         bool tim1_triggered);

/**
 * @brief Add one regular rank.
 * @param hadc ADC handle. Not NULL.
 * @param channel ADC channel number.
 * @param rank Regular rank.
 * @param sample Sampling-time code.
 */
void board_adc_rank(ADC_HandleTypeDef *hadc, uint32_t channel, uint32_t rank, uint32_t sample);

/**
 * @brief Run the single-ended offset calibration.
 * @param hadc ADC handle. Not NULL.
 */
void board_adc_calibrate_one(ADC_HandleTypeDef *hadc);

/**
 * @brief Take one polled DMA scan into dst.
 * @param hadc ADC handle. Not NULL.
 * @param dst Destination half-words. Not NULL.
 * @param count Number of conversions.
 * @param dma_irq DMA IRQ cleared after the poll.
 * @return true when the transfer and the DMA stop both succeed.
 */
bool board_adc_scan_once(ADC_HandleTypeDef *hadc, volatile uint16_t *dst, uint32_t count,
                         IRQn_Type dma_irq);

/**
 * @brief Put the current-sense and battery pins in analog mode.
 */
void board_adc_gpio_init(void);

/**
 * @brief Link one DMA channel to an ADC regular conversion.
 * @param hadc ADC handle. Not NULL.
 * @param hdma DMA handle. Not NULL.
 * @param channel DMA channel instance.
 * @param request DMAMUX request.
 * @param circular true for a continuous TIM1-triggered scan.
 */
void board_adc_dma_link(ADC_HandleTypeDef *hadc, DMA_HandleTypeDef *hdma,
                        DMA_Channel_TypeDef *channel, uint32_t request, bool circular);

/**
 * @brief Mask and clear the five ADC DMA IRQs used during polled setup.
 */
void board_dma_polling_init(void);

/**
 * @brief Report that the TIM1-triggered scan is already running.
 * @return true. The function does not restart DMA.
 */
bool board_adc_scan(void);

/**
 * @brief Start circular DMA on all five ADCs and align the PWM counters.
 * @return false if any HAL_ADC_Start_DMA call fails.
 */
bool board_adc_start_motor0_sampling(void);

/**
 * @brief Number of ADC1 DMA complete callbacks since boot.
 * @return Sample count. Used to estimate the ADC rate in telemetry.
 */
uint32_t board_motor0_sample_count(void);

/**
 * @brief Latest raw count for an Arduino analog pin in the board scan.
 * @param pin Arduino pin number such as PA0 or PD8.
 * @return 12-bit count, or 0 for a pin that is not in a sequencer rank.
 */
uint16_t board_adc_raw(int pin);

/**
 * @brief Battery voltage from the PD8 divider.
 * @return Pack voltage in volts. The divider is 220k over 30k.
 */
float board_battery_voltage(void);

FOC_END_EXTERN_C

#endif
