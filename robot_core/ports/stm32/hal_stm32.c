/**
 * @file hal_stm32.c
 * @brief rc_hal_t implementation on STM32Cube HAL: PWM (timer + PCA9685), GPIO,
 *        encoder, ADC, UART (per-byte interrupt RX, ring-buffer TX + DMA/IT).
 */
#include "rc_port_stm32.h"

#include <string.h>

#define RC_STM32_MAX_ENC 8
#define RC_STM32_MAX_PCA 4
#define RX_SIZE 512u /* a power of 2 is not required */
#define TX_SIZE 1024u

static const rc_stm32_board_t *B;

/* ------------------------------------------------------------------ */
/* PCA9685                                                             */
/* ------------------------------------------------------------------ */
#define PCA_MODE1 0x00u
#define PCA_PRESCALE 0xFEu
#define PCA_LED0 0x06u
#define PCA_PRESCALE_50HZ 121u /* 25 MHz / (4096 * 122) = 50.03 Hz */
#define PCA_PERIOD_US 19988u   /* 4096 * 122 / 25 */

static uint16_t s_pca_cache[RC_STM32_MAX_PCA][16];

static rc_err_t pca_write_reg(uint8_t idx, uint8_t reg, const uint8_t *data, uint16_t len)
{
    HAL_StatusTypeDef st = HAL_I2C_Mem_Write(B->hi2c, (uint16_t)(B->pca_addr[idx] << 1), reg,
                                             I2C_MEMADD_SIZE_8BIT, (uint8_t *)data, len, 5);
    return (st == HAL_OK) ? RC_OK : RC_ERR_HW;
}

static rc_err_t pca_init(uint8_t idx)
{
    uint8_t v = 0x10; /* SLEEP so the prescaler can be changed */
    if (pca_write_reg(idx, PCA_MODE1, &v, 1) != RC_OK) {
        return RC_ERR_HW;
    }
    v = PCA_PRESCALE_50HZ;
    (void)pca_write_reg(idx, PCA_PRESCALE, &v, 1);
    v = 0x20; /* wake up, enable auto-increment */
    (void)pca_write_reg(idx, PCA_MODE1, &v, 1);
    HAL_Delay(1);
    v = 0xA0; /* RESTART + AI */
    (void)pca_write_reg(idx, PCA_MODE1, &v, 1);
    for (int ch = 0; ch < 16; ch++) {
        s_pca_cache[idx][ch] = 0xFFFFu; /* force the first write */
    }
    return RC_OK;
}

/** ticks: 0 = fully off, >= 4096 = fully on. Only writes over I2C when the value changes. */
static rc_err_t pca_set(uint8_t idx, uint8_t ch, uint16_t ticks)
{
    if (idx >= B->n_pca || ch > 15) {
        return RC_ERR_PARAM;
    }
    if (s_pca_cache[idx][ch] == ticks) {
        return RC_OK;
    }
    uint8_t buf[4] = {0, 0, 0, 0};
    if (ticks == 0) {
        buf[3] = 0x10; /* FULL OFF */
    } else if (ticks >= 4096u) {
        buf[1] = 0x10; /* FULL ON */
    } else {
        buf[2] = (uint8_t)(ticks & 0xFFu);
        buf[3] = (uint8_t)(ticks >> 8);
    }
    rc_err_t err = pca_write_reg(idx, (uint8_t)(PCA_LED0 + 4u * ch), buf, 4);
    if (err == RC_OK) {
        s_pca_cache[idx][ch] = ticks;
    }
    return err;
}

/* ------------------------------------------------------------------ */
/* PWM / GPIO / encoder / ADC                                          */
/* ------------------------------------------------------------------ */
static rc_err_t hw_pwm_us(uint8_t ch, uint32_t us)
{
    if (ch >= B->n_pwm) {
        return RC_ERR_PARAM;
    }
    const rc_stm32_pwm_t *p = &B->pwm[ch];
    if (p->kind == RC_STM32_PWM_TIMER) {
        __HAL_TIM_SET_COMPARE(p->htim, p->channel, us); /* timer counts at 1 MHz */
        return RC_OK;
    }
    uint32_t ticks = (us * 4096u + PCA_PERIOD_US / 2u) / PCA_PERIOD_US;
    return pca_set(p->pca_index, p->pca_channel, (uint16_t)(ticks > 4095u ? 4095u : ticks));
}

static rc_err_t hw_pwm_duty(uint8_t ch, float duty)
{
    if (ch >= B->n_pwm) {
        return RC_ERR_PARAM;
    }
    duty = rc_clampf(duty, 0.0f, 1.0f);
    const rc_stm32_pwm_t *p = &B->pwm[ch];
    if (p->kind == RC_STM32_PWM_TIMER) {
        uint32_t top = __HAL_TIM_GET_AUTORELOAD(p->htim) + 1u;
        __HAL_TIM_SET_COMPARE(p->htim, p->channel, (uint32_t)(duty * (float)top));
        return RC_OK;
    }
    return pca_set(p->pca_index, p->pca_channel, (uint16_t)(duty * 4096.0f));
}

static rc_err_t hw_gpio_w(uint8_t pin, bool level)
{
    if (pin >= B->n_gpio) {
        return RC_ERR_PARAM;
    }
    HAL_GPIO_WritePin(B->gpio[pin].port, B->gpio[pin].pin, level ? GPIO_PIN_SET : GPIO_PIN_RESET);
    return RC_OK;
}

static bool hw_gpio_r(uint8_t pin)
{
    if (pin >= B->n_gpio) {
        return false;
    }
    return HAL_GPIO_ReadPin(B->gpio[pin].port, B->gpio[pin].pin) == GPIO_PIN_SET;
}

static int32_t s_enc_acc[RC_STM32_MAX_ENC];
static uint16_t s_enc_last[RC_STM32_MAX_ENC];

static int32_t hw_enc(uint8_t ch)
{
    if (ch >= B->n_enc || ch >= RC_STM32_MAX_ENC) {
        return 0;
    }
    const rc_stm32_enc_t *e = &B->enc[ch];
    uint32_t cnt = __HAL_TIM_GET_COUNTER(e->htim);
    if (e->is_32bit) {
        return (int32_t)cnt;
    }
    /* 16-bit timer: accumulate the signed difference to extend it to 32 bits.
       Must be read often enough not to wrap more than 32767 counts between reads (always true at >=50 Hz). */
    uint16_t now = (uint16_t)cnt;
    s_enc_acc[ch] += (int16_t)(uint16_t)(now - s_enc_last[ch]);
    s_enc_last[ch] = now;
    return s_enc_acc[ch];
}

static float hw_adc(uint8_t ch)
{
    if (ch >= B->n_adc) {
        return 0.0f;
    }
    const rc_stm32_adc_t *a = &B->adc[ch];
    ADC_ChannelConfTypeDef cfg;
    memset(&cfg, 0, sizeof cfg);
    cfg.Channel = a->channel;
    cfg.Rank = 1;
    cfg.SamplingTime = ADC_SAMPLETIME_84CYCLES;
    if (HAL_ADC_ConfigChannel(a->hadc, &cfg) != HAL_OK) {
        return 0.0f;
    }
    HAL_ADC_Start(a->hadc);
    float v = 0.0f;
    if (HAL_ADC_PollForConversion(a->hadc, 2) == HAL_OK) {
        v = (float)HAL_ADC_GetValue(a->hadc) / 4095.0f; /* ADC 12 bit */
    }
    HAL_ADC_Stop(a->hadc);
    return v;
}

/* ------------------------------------------------------------------ */
/* UART                                                                */
/* ------------------------------------------------------------------ */
static uint8_t s_rx[RX_SIZE];
static volatile uint16_t s_rx_head, s_rx_tail;
static uint8_t s_rx_byte;

static uint8_t s_tx[TX_SIZE];
static volatile uint16_t s_tx_head, s_tx_tail, s_tx_inflight;
static volatile bool s_tx_busy;

/** Start sending the next contiguous chunk. Call with interrupts disabled or from the callback. */
static void tx_kick(void)
{
    if (s_tx_busy || s_tx_head == s_tx_tail) {
        return;
    }
    uint16_t len = (s_tx_head > s_tx_tail) ? (uint16_t)(s_tx_head - s_tx_tail)
                                           : (uint16_t)(TX_SIZE - s_tx_tail);
    s_tx_busy = true;
    s_tx_inflight = len;
    HAL_StatusTypeDef st = (B->huart->hdmatx != NULL)
                               ? HAL_UART_Transmit_DMA(B->huart, &s_tx[s_tx_tail], len)
                               : HAL_UART_Transmit_IT(B->huart, &s_tx[s_tx_tail], len);
    if (st != HAL_OK) {
        s_tx_busy = false;
    }
}

static size_t hw_comm_write(const uint8_t *data, size_t len)
{
    uint32_t pm = __get_PRIMASK();
    __disable_irq();
    size_t free_bytes = (size_t)((s_tx_tail + TX_SIZE - s_tx_head - 1u) % TX_SIZE);
    if (len > free_bytes) {
        __set_PRIMASK(pm);
        return 0; /* drop the whole frame rather than send half a frame */
    }
    for (size_t i = 0; i < len; i++) {
        s_tx[s_tx_head] = data[i];
        s_tx_head = (uint16_t)((s_tx_head + 1u) % TX_SIZE);
    }
    tx_kick();
    __set_PRIMASK(pm);
    return len;
}

static size_t hw_comm_read(uint8_t *buf, size_t max)
{
    size_t n = 0;
    while (n < max && s_rx_tail != s_rx_head) {
        buf[n++] = s_rx[s_rx_tail];
        s_rx_tail = (uint16_t)((s_rx_tail + 1u) % RX_SIZE);
    }
    return n;
}

void rc_stm32_on_uart_rx(UART_HandleTypeDef *huart)
{
    if (!B || huart != B->huart) {
        return;
    }
    uint16_t next = (uint16_t)((s_rx_head + 1u) % RX_SIZE);
    if (next != s_rx_tail) { /* drop the byte when full; COBS will resynchronise */
        s_rx[s_rx_head] = s_rx_byte;
        s_rx_head = next;
    }
    HAL_UART_Receive_IT(huart, &s_rx_byte, 1);
}

void rc_stm32_on_uart_tx(UART_HandleTypeDef *huart)
{
    if (!B || huart != B->huart) {
        return;
    }
    s_tx_tail = (uint16_t)((s_tx_tail + s_tx_inflight) % TX_SIZE);
    s_tx_busy = false;
    tx_kick();
}

void rc_stm32_on_uart_error(UART_HandleTypeDef *huart)
{
    if (!B || huart != B->huart) {
        return;
    }
    HAL_UART_Receive_IT(huart, &s_rx_byte, 1); /* overrun/noise: restart reception */
}

#ifndef RC_STM32_NO_HAL_CALLBACKS
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    rc_stm32_on_uart_rx(huart);
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    rc_stm32_on_uart_tx(huart);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    rc_stm32_on_uart_error(huart);
}
#endif

/* ------------------------------------------------------------------ */
static const rc_hal_t s_hal = {
    .pwm_set_pulse_us = hw_pwm_us,
    .pwm_set_duty = hw_pwm_duty,
    .gpio_write = hw_gpio_w,
    .gpio_read = hw_gpio_r,
    .encoder_read = hw_enc,
    .adc_read = hw_adc,
    .comm_write = hw_comm_write,
    .comm_read = hw_comm_read,
};

rc_err_t rc_stm32_hal_init(const rc_stm32_board_t *board)
{
    if (!board || !board->huart || board->n_enc > RC_STM32_MAX_ENC ||
        board->n_pca > RC_STM32_MAX_PCA || (board->n_pca && (!board->hi2c || !board->pca_addr))) {
        return RC_ERR_PARAM;
    }
    B = board;

    for (uint8_t i = 0; i < B->n_pca; i++) {
        if (pca_init(i) != RC_OK) {
            return RC_ERR_HW;
        }
    }
    for (uint8_t i = 0; i < B->n_pwm; i++) {
        const rc_stm32_pwm_t *p = &B->pwm[i];
        if (p->kind == RC_STM32_PWM_TIMER) {
            __HAL_TIM_SET_COMPARE(p->htim, p->channel, 0);
            if (HAL_TIM_PWM_Start(p->htim, p->channel) != HAL_OK) {
                return RC_ERR_HW;
            }
        } else if (p->kind != RC_STM32_PWM_PCA9685 || p->pca_index >= B->n_pca) {
            return RC_ERR_PARAM;
        }
    }
    for (uint8_t i = 0; i < B->n_enc; i++) {
        if (HAL_TIM_Encoder_Start(B->enc[i].htim, TIM_CHANNEL_ALL) != HAL_OK) {
            return RC_ERR_HW;
        }
        s_enc_last[i] = (uint16_t)__HAL_TIM_GET_COUNTER(B->enc[i].htim);
        s_enc_acc[i] = 0;
    }
    s_rx_head = s_rx_tail = 0;
    s_tx_head = s_tx_tail = 0;
    s_tx_busy = false;
    if (HAL_UART_Receive_IT(B->huart, &s_rx_byte, 1) != HAL_OK) {
        return RC_ERR_HW;
    }
    rc_hal_register(&s_hal);
    return RC_OK;
}
