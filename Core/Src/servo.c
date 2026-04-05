/*
 * servo.c — TIM3 Channel 1 hobby-servo PWM driver
 *
 * Generates a standard 50 Hz PWM signal on PA6 where the pulse width
 * encodes the servo angle.  The mapping is linear across the typical
 * hobby-servo range:
 *
 *   angle  0° → CCR1 = 1000  (1.0 ms pulse)
 *   angle 90° → CCR1 = 1500  (1.5 ms pulse, centre)
 *   angle180° → CCR1 = 2000  (2.0 ms pulse)
 *
 * After servo_init() the PWM runs entirely in TIM3 hardware with no CPU
 * involvement.  Changing the angle is a single 16-bit register write;
 * because OC preload is enabled the new value takes effect at the next
 * timer update event (end of the current 20 ms period) so the pulse never
 * glitches mid-cycle.
 *
 * Note: if your servo's mechanical end-stops feel wrong, adjust the 1000
 * and 2000 µs constants in servo_angle_to_us().  Some servos use 500–2500 µs.
 *
 * TIM3 clock path (verify in CubeMX clock tree):
 *   HSE → PLL → SYSCLK = 100 MHz → APB1 /2 → PCLK1 = 50 MHz
 *   F4 APB timer doubler active → TIM3 input = 100 MHz
 *   PSC = 99 → counter clock = 1 MHz → 1 µs resolution
 *   ARR = 19999 → period = 20 000 µs = 50 Hz
 */

#include "servo.h"
#include "main.h"

static uint8_t current_angle = 90u;

/* Initialise TIM3 and start PWM output on CH1 (PA6).
 *
 * MX_TIM3_Init() has already enabled the TIM3 clock, configured PSC/ARR,
 * and set up the GPIO pin as AF2.  This function re-applies the same LL
 * settings to make servo.c self-contained, then enables the channel output
 * and starts the counter.
 *
 * LL_TIM_GenerateEvent_UPDATE forces the hardware to copy the PSC, ARR, and
 * CCR1 shadow registers into the active registers before the counter starts.
 * It must be called before LL_TIM_EnableCounter — otherwise the counter would
 * briefly run with undefined active-register values and emit a glitch pulse. */
void servo_init(void)
{
    LL_TIM_SetPrescaler(TIM3, 99u);
    LL_TIM_SetAutoReload(TIM3, 19999u);
    LL_TIM_OC_SetMode(TIM3, LL_TIM_CHANNEL_CH1, LL_TIM_OCMODE_PWM1);
    LL_TIM_OC_SetCompareCH1(TIM3, 1500u);
    LL_TIM_OC_EnablePreload(TIM3, LL_TIM_CHANNEL_CH1);
    LL_TIM_EnableARRPreload(TIM3);
    LL_TIM_CC_EnableChannel(TIM3, LL_TIM_CHANNEL_CH1);
    LL_TIM_GenerateEvent_UPDATE(TIM3);  // load PSC/ARR/CCR1 shadows before counter starts
    LL_TIM_EnableCounter(TIM3);
}

/* Convert an angle in degrees (0–180) to a CCR1 timer value in microseconds.
 * The formula interpolates linearly between 1000 µs (0°) and 2000 µs (180°). */
uint16_t servo_angle_to_us(uint8_t angle_deg)
{
    return (uint16_t)(1000u + ((uint32_t)angle_deg * 1000u / 180u));
}

/* Move the servo to the requested angle.
 * Angles above 180° are clamped to 180° to protect the servo.
 * The new CCR value is written to the shadow register and takes effect at
 * the next TIM3 update event (end of the current 20 ms period). */
void servo_set_angle(uint8_t angle_deg)
{
    if (angle_deg > 180u) { angle_deg = 180u; }
    LL_TIM_OC_SetCompareCH1(TIM3, servo_angle_to_us(angle_deg));
    current_angle = angle_deg;
}

/* Return the last angle that was passed to servo_set_angle(). */
uint8_t servo_get_angle(void)
{
    return current_angle;
}
