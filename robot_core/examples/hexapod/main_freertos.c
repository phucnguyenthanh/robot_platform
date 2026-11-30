/**
 * @file main_freertos.c
 * @brief Hexapod on a Nucleo-F446RE + FreeRTOS + 2 PCA9685 boards.
 *
 * In CubeMX:
 *   - I2C1 (PB8 SCL, PB9 SDA) 400 kHz -> 2 PCA9685 at addresses 0x40 and 0x41
 *   - USART2 (ST-Link VCP) 921600 baud, NVIC enabled; DMA TX recommended
 *   - ADC1 IN0 (PA0): battery measurement through a divider
 *   - PC0..PC5: input pull-up for the 6 foot switches
 *   - FreeRTOS middleware, Timebase Source: TIM6 (not SysTick)
 *
 * Call app_start() in main() after the MX_xxx_Init() calls, before starting the scheduler.
 */
#include "main.h"

#include "FreeRTOS.h"
#include "task.h"

#include "hexapod_config.h"
#include "rc_port_freertos.h"
#include "rc_port_stm32.h"

extern I2C_HandleTypeDef hi2c1;
extern UART_HandleTypeDef huart2;
extern ADC_HandleTypeDef hadc1;

void app_start(void);

/* Logical PWM channels 0..17 -> PCA9685 #0 channels 0..15, PCA9685 #1 channels 0..1 */
#define PCA(i, ch) { .kind = RC_STM32_PWM_PCA9685, .htim = NULL, .channel = 0, \
                     .pca_index = (i), .pca_channel = (ch) }
static const rc_stm32_pwm_t pwm_map[18] = {
    PCA(0, 0),  PCA(0, 1),  PCA(0, 2),  PCA(0, 3),  PCA(0, 4),  PCA(0, 5),
    PCA(0, 6),  PCA(0, 7),  PCA(0, 8),  PCA(0, 9),  PCA(0, 10), PCA(0, 11),
    PCA(0, 12), PCA(0, 13), PCA(0, 14), PCA(0, 15), PCA(1, 0),  PCA(1, 1),
};

/* Logical GPIO 0..5 = foot switches */
static const rc_stm32_gpio_t gpio_map[6] = {
    { GPIOC, GPIO_PIN_0 }, { GPIOC, GPIO_PIN_1 }, { GPIOC, GPIO_PIN_2 },
    { GPIOC, GPIO_PIN_3 }, { GPIOC, GPIO_PIN_4 }, { GPIOC, GPIO_PIN_5 },
};

static const rc_stm32_adc_t adc_map[1] = { { &hadc1, ADC_CHANNEL_0 } };
static const uint8_t pca_addr[2] = { 0x40, 0x41 };

static const rc_stm32_board_t board = {
    .pwm = pwm_map, .n_pwm = 18,
    .gpio = gpio_map, .n_gpio = 6,
    .enc = NULL, .n_enc = 0,
    .adc = adc_map, .n_adc = 1,
    .huart = &huart2,
    .hi2c = &hi2c1, .pca_addr = pca_addr, .n_pca = 2,
};

static rc_robot_t robot;

void app_start(void)
{
    /* Order matters: board HAL first (uses HAL_Delay), then the FreeRTOS functions */
    if (rc_stm32_hal_init(&board) != RC_OK) {
        Error_Handler();
    }
    if (rc_osal_freertos_init() != RC_OK) {
        Error_Handler();
    }
    if (rc_core_init(&robot, &hexapod_desc) != RC_OK) {
        Error_Handler();
    }
    if (rc_freertos_start(&robot, tskIDLE_PRIORITY + 3, tskIDLE_PRIORITY + 2) != RC_OK) {
        Error_Handler();
    }
}
