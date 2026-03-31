#include "servo.h"
#include "main.h"

static uint8_t current_angle = 90u;

void servo_init(void)
{
    /* TIM3 clock and GPIO already enabled by MX_TIM3_Init / MX_GPIO_Init.
     * Re-applying LL config here makes servo.c self-contained and ensures
     * counter starts cleanly regardless of CubeMX generated state. */
    LL_TIM_SetPrescaler(TIM3, 99u);
    LL_TIM_SetAutoReload(TIM3, 19999u);
    LL_TIM_OC_SetMode(TIM3, LL_TIM_CHANNEL_CH1, LL_TIM_OCMODE_PWM1);
    LL_TIM_OC_SetCompareCH1(TIM3, 1500u);
    LL_TIM_OC_EnablePreload(TIM3, LL_TIM_CHANNEL_CH1);
    LL_TIM_EnableARRPreload(TIM3);
    LL_TIM_CC_EnableChannel(TIM3, LL_TIM_CHANNEL_CH1);
    LL_TIM_EnableCounter(TIM3);
    LL_TIM_GenerateEvent_UPDATE(TIM3);  /* load PSC/ARR shadow registers now */
}

uint16_t servo_angle_to_us(uint8_t angle_deg)
{
    return (uint16_t)(1000u + ((uint32_t)angle_deg * 1000u / 180u));
}

void servo_set_angle(uint8_t angle_deg)
{
    if (angle_deg > 180u) { angle_deg = 180u; }
    LL_TIM_OC_SetCompareCH1(TIM3, servo_angle_to_us(angle_deg));
    current_angle = angle_deg;
}

uint8_t servo_get_angle(void)
{
    return current_angle;
}
