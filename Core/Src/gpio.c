/*
 * gpio.c — General-purpose IO initialisation
 *
 * Configures all GPIO pins that are not owned by a specific peripheral
 * driver (USART2, TIM3, and I2C1 pins are configured in their own init
 * files).
 *
 * Pins configured here:
 *   PC13 (B1)  — user button, input with falling-edge EXTI (not used by
 *                the application but wired on the Nucleo board)
 *   PA5  (LD2) — green user LED, push-pull output, initially off
 *
 * All peripheral port clocks (GPIOA, GPIOB, GPIOC, GPIOH) are enabled
 * here so that subsequent peripheral init functions can assume the clocks
 * are already running.
 */

#include "gpio.h"

void MX_GPIO_Init(void)
{
    LL_EXTI_InitTypeDef EXTI_InitStruct = {0};
    LL_GPIO_InitTypeDef GPIO_InitStruct = {0};

    /* Enable AHB1 clocks for every GPIO port used by this project.
     * Doing this once here avoids repeated clock-enable calls scattered
     * across the peripheral init files. */
    LL_AHB1_GRP1_EnableClock(LL_AHB1_GRP1_PERIPH_GPIOC);  /* B1 button  */
    LL_AHB1_GRP1_EnableClock(LL_AHB1_GRP1_PERIPH_GPIOH);  /* HSE pins   */
    LL_AHB1_GRP1_EnableClock(LL_AHB1_GRP1_PERIPH_GPIOA);  /* UART, TIM3 */
    LL_AHB1_GRP1_EnableClock(LL_AHB1_GRP1_PERIPH_GPIOB);  /* I2C1       */

    /* Drive LD2 (PA5) low so the LED starts off. */
    LL_GPIO_ResetOutputPin(LD2_GPIO_Port, LD2_Pin);

    /* Route EXTI line 13 to Port C so the B1 button (PC13) can generate
     * interrupts.  The EXTI source mux lives in SYSCFG, not GPIO. */
    LL_SYSCFG_SetEXTISource(LL_SYSCFG_EXTI_PORTC, LL_SYSCFG_EXTI_LINE13);

    /* Configure EXTI13 as a falling-edge interrupt (button active-low). */
    EXTI_InitStruct.Line_0_31   = LL_EXTI_LINE_13;
    EXTI_InitStruct.LineCommand = ENABLE;
    EXTI_InitStruct.Mode        = LL_EXTI_MODE_IT;
    EXTI_InitStruct.Trigger     = LL_EXTI_TRIGGER_FALLING;
    LL_EXTI_Init(&EXTI_InitStruct);

    /* B1 (PC13) — floating input; the board has an external pull-up. */
    LL_GPIO_SetPinPull(B1_GPIO_Port, B1_Pin, LL_GPIO_PULL_NO);
    LL_GPIO_SetPinMode(B1_GPIO_Port, B1_Pin, LL_GPIO_MODE_INPUT);

    /* LD2 (PA5) — push-pull output, low speed (LED doesn't need fast edges). */
    GPIO_InitStruct.Pin        = LD2_Pin;
    GPIO_InitStruct.Mode       = LL_GPIO_MODE_OUTPUT;
    GPIO_InitStruct.Speed      = LL_GPIO_SPEED_FREQ_LOW;
    GPIO_InitStruct.OutputType = LL_GPIO_OUTPUT_PUSHPULL;
    GPIO_InitStruct.Pull       = LL_GPIO_PULL_NO;
    LL_GPIO_Init(LD2_GPIO_Port, &GPIO_InitStruct);
}
