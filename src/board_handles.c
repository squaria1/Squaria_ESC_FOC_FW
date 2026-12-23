/**
 * @file board_handles.c
 * @brief Peripheral handle and ADC buffer definitions.
 *
 * Already C. Declarations are in board.h.
 */
#include "board.h"

TIM_HandleTypeDef htim_mot0 = {0};
TIM_HandleTypeDef htim_mot1 = {0};
TIM_HandleTypeDef htim_mot2 = {0};
TIM_HandleTypeDef htim_rx = {0};
TIM_HandleTypeDef htim_rx56 = {0};
TIM_HandleTypeDef htim5 = {0};
ADC_HandleTypeDef hadc1 = {0};
ADC_HandleTypeDef hadc2 = {0};
ADC_HandleTypeDef hadc3 = {0};
ADC_HandleTypeDef hadc4 = {0};
ADC_HandleTypeDef hadc5 = {0};
DMA_HandleTypeDef hdma_adc1 = {0};
DMA_HandleTypeDef hdma_adc2 = {0};
DMA_HandleTypeDef hdma_adc3 = {0};
DMA_HandleTypeDef hdma_adc4 = {0};
DMA_HandleTypeDef hdma_adc5 = {0};
UART_HandleTypeDef huart1 = {0};

volatile uint16_t adc1_raw[2];
volatile uint16_t adc2_raw[2];
volatile uint16_t adc3_raw[2];
volatile uint16_t adc4_raw[2];
volatile uint16_t adc5_raw[2];
