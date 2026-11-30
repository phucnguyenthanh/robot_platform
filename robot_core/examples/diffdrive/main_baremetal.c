/**
 * @file main_baremetal.c
 * @brief Differential drive on a Nucleo-F446RE, WITHOUT an RTOS.
 *
 * In CubeMX:
 *   - TIM1 CH1/CH2: 20 kHz PWM for the TB6612 (PWMA, PWMB)
 *   - TIM3, TIM4: Encoder Mode TI1 and TI2 for the 2 motors
 *   - PB12..PB15: output (AIN1, BIN1, AIN2, BIN2)
 *   - PC0, PC1: input pull-up (bumpers); PC13: blue B1 button used as E-stop
 *   - USART2 (ST-Link VCP) 921600 baud, NVIC enabled
 *   - ADC1 IN0 (PA0): battery measurement
 *
 * Call app_main() at the end of main() instead of CubeMX's while(1) loop.
 */
#include "main.h"

#include "diffdrive_config.h"
#include "rc/rc_core.h"
#include "rc_port_cortexm.h"
#include "rc_port_stm32.h"

extern TIM_HandleTypeDef htim1;
extern TIM_HandleTypeDef htim3;
extern TIM_HandleTypeDef htim4;
extern UART_HandleTypeDef huart2;
extern ADC_HandleTypeDef hadc1;

void app_main(void);

static const rc_stm32_pwm_t pwm_map[2] = {
    { .kind = RC_STM32_PWM_TIMER, .htim = &htim1, .channel = TIM_CHANNEL_1 },
    { .kind = RC_STM32_PWM_TIMER, .htim = &htim1, .channel = TIM_CHANNEL_2 },
};

/* Must match the pin numbers in diffdrive_config.c */
static const rc_stm32_gpio_t gpio_map[7] = {
    { GPIOB, GPIO_PIN_12 }, /* 0: IN1 left  */
    { GPIOB, GPIO_PIN_13 }, /* 1: IN1 right */
    { GPIOB, GPIO_PIN_14 }, /* 2: IN2 left  */
    { GPIOB, GPIO_PIN_15 }, /* 3: IN2 right */
    { GPIOC, GPIO_PIN_0 },  /* 4: left bumper */
    { GPIOC, GPIO_PIN_1 },  /* 5: right bumper */
    { GPIOC, GPIO_PIN_13 }, /* 6: E-stop (B1 button) */
};

static const rc_stm32_enc_t enc_map[2] = { { &htim3, false }, { &htim4, false } };
static const rc_stm32_adc_t adc_map[1] = { { &hadc1, ADC_CHANNEL_0 } };

static const rc_stm32_board_t board = {
    .pwm = pwm_map, .n_pwm = 2,
    .gpio = gpio_map, .n_gpio = 7,
    .enc = enc_map, .n_enc = 2,
    .adc = adc_map, .n_adc = 1,
    .huart = &huart2,
    .hi2c = NULL, .pca_addr = NULL, .n_pca = 0,
};

static rc_robot_t robot;

void app_main(void)
{
    rc_osal_cortexm_init();
    if (rc_stm32_hal_init(&board) != RC_OK || rc_core_init(&robot, &diffdrive_desc) != RC_OK) {
        Error_Handler();
    }
    for (;;) {
        rc_core_spin_once(&robot);
        /* Other work can be added here, as long as each iteration is short (< 1 ms) */
    }
}
