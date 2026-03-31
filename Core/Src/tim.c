/*
 * tim.c — TIM3 hardware initialisation (CubeMX skeleton)
 *
 * Configures TIM3 Channel 1 for 50 Hz PWM output on PA6.  The timer runs
 * entirely in hardware after servo_init() starts the counter — no TIM3
 * interrupt is used.
 *
 * Clock arithmetic:
 *   TIM3 input clock = 100 MHz  (PCLK1 = 50 MHz, APB1 timer doubler active)
 *   Prescaler (PSC)  = 99        → counter clock = 100 MHz / 100 = 1 MHz
 *   Auto-reload (ARR)= 19999     → period = 20 000 µs = 20 ms = 50 Hz
 *   Initial CCR1     = 1500      → 1.5 ms pulse = 90° centre position
 *
 * Pulse width to angle mapping (set by servo_angle_to_us):
 *   CCR1 = 1000 → 1.0 ms →   0°
 *   CCR1 = 1500 → 1.5 ms →  90°
 *   CCR1 = 2000 → 2.0 ms → 180°
 *
 * ARR preload and OC preload are both enabled so that changes to PSC, ARR,
 * or CCR1 take effect only at the next timer update event, preventing
 * spurious narrow or wide pulses mid-period.
 *
 * Pin: PA6 configured as TIM3_CH1 alternate function AF2 (push-pull,
 * low speed — PWM edges are slow enough that low drive strength is fine).
 */

#include "tim.h"

void MX_TIM3_Init(void)
{
    LL_TIM_InitTypeDef    TIM_InitStruct    = {0};
    LL_TIM_OC_InitTypeDef TIM_OC_InitStruct = {0};
    LL_GPIO_InitTypeDef   GPIO_InitStruct   = {0};

    /* Enable TIM3 peripheral clock (APB1). */
    LL_APB1_GRP1_EnableClock(LL_APB1_GRP1_PERIPH_TIM3);

    /* Timer base: 1 MHz counter clock, 20 ms period. */
    TIM_InitStruct.Prescaler     = 99;
    TIM_InitStruct.CounterMode   = LL_TIM_COUNTERMODE_UP;
    TIM_InitStruct.Autoreload    = 19999;
    TIM_InitStruct.ClockDivision = LL_TIM_CLOCKDIVISION_DIV1;
    LL_TIM_Init(TIM3, &TIM_InitStruct);

    /* Enable ARR shadow register so PSC/ARR writes are buffered until the
     * next update event. */
    LL_TIM_EnableARRPreload(TIM3);

    /* Channel 1 output compare — PWM mode 1 (output high while CNT < CCR1). */
    LL_TIM_OC_EnablePreload(TIM3, LL_TIM_CHANNEL_CH1);
    TIM_OC_InitStruct.OCMode       = LL_TIM_OCMODE_PWM1;
    TIM_OC_InitStruct.OCState      = LL_TIM_OCSTATE_DISABLE;
    TIM_OC_InitStruct.OCNState     = LL_TIM_OCSTATE_DISABLE;
    TIM_OC_InitStruct.CompareValue = 1500;    /* 1.5 ms = 90° at startup */
    TIM_OC_InitStruct.OCPolarity   = LL_TIM_OCPOLARITY_HIGH;
    LL_TIM_OC_Init(TIM3, LL_TIM_CHANNEL_CH1, &TIM_OC_InitStruct);
    LL_TIM_OC_DisableFast(TIM3, LL_TIM_CHANNEL_CH1);

    /* No master/slave synchronisation needed for a standalone servo driver. */
    LL_TIM_SetTriggerOutput(TIM3, LL_TIM_TRGO_RESET);
    LL_TIM_DisableMasterSlaveMode(TIM3);

    /* PA6 — TIM3_CH1, alternate function AF2.
     * GPIOA clock was already enabled by MX_GPIO_Init. */
    GPIO_InitStruct.Pin        = LL_GPIO_PIN_6;
    GPIO_InitStruct.Mode       = LL_GPIO_MODE_ALTERNATE;
    GPIO_InitStruct.Speed      = LL_GPIO_SPEED_FREQ_LOW;
    GPIO_InitStruct.OutputType = LL_GPIO_OUTPUT_PUSHPULL;
    GPIO_InitStruct.Pull       = LL_GPIO_PULL_NO;
    GPIO_InitStruct.Alternate  = LL_GPIO_AF_2;
    LL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /* Note: the channel output and the counter are NOT enabled here.
     * servo_init() does that after loading the correct CCR value and
     * generating an update event to flush the shadow registers. */
}
