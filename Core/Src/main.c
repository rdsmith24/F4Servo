/*
 * main.c — Application entry point for F4Servo
 *
 * Brings up all peripherals, centres the servo at 90°, then sits in the
 * main loop accepting angle commands from a serial terminal.
 *
 * Command format (case-insensitive):
 *   'A' or 'a', optional space, decimal digits 0–180, then Enter.
 *   Examples: "A90"  "a 45"  "A180"  "A0"
 *
 * On a valid command the servo moves to the requested angle, the 7-segment
 * display updates, and the new angle is echoed back to the terminal.
 * Characters are echoed as typed; backspace erases the previous character.
 *
 * Hardware mapping (STM32F411RETx @ 100 MHz):
 *   USART2  PA2/PA3  115200 8N1 — non-blocking DMA + IDLE-line RX
 *   TIM3 CH1  PA6    50 Hz PWM  — hobby servo (1–2 ms pulse)
 *   I2C1    PB6/PB7  100 kHz    — Adafruit HT16K33 7-segment backpack
 */

#include "main.h"
#include "dma.h"
#include "i2c.h"
#include "tim.h"
#include "gpio.h"
#include "usart.h"
#include "uart_driver.h"
#include "servo.h"
#include "ht16k33.h"

void SystemClock_Config(void);
static uint8_t parse_angle_cmd(const uint8_t *buf, uint32_t len);

int main(void)
{
    /* HAL_Init resets all peripherals, configures the Flash prefetch and
     * latency, and installs the TIM1-based HAL timebase (see
     * stm32f4xx_hal_timebase_tim.c).  This is the only HAL call permitted
     * at runtime — all driver-layer code uses LL or direct register writes. */
    HAL_Init();

    /* Set up the PLL from the HSE crystal:
     *   SYSCLK = 100 MHz, HCLK = 100 MHz
     *   PCLK1  =  50 MHz  (USART2, TIM3, I2C1 peripheral clock)
     *   PCLK2  = 100 MHz
     * The F4 APB timer-clock doubler means TIM3 input = 100 MHz even though
     * PCLK1 = 50 MHz — PSC = 99 therefore gives a 1 µs/tick base. */
    SystemClock_Config();

    /* CubeMX-generated peripheral hardware init.
     * DMA clocks must be enabled before the USART2 DMA streams are wired up,
     * so MX_DMA_Init must come before MX_USART2_UART_Init. */
    MX_GPIO_Init();
    MX_DMA_Init();
    MX_USART2_UART_Init();   /* must follow MX_DMA_Init */
    MX_I2C1_Init();
    MX_TIM3_Init();

    /* Driver-layer init.
     * uart_init  — links DMA addresses to the ring buffers, arms the DMA RX
     *              stream, and enables the USART2 IDLE-line interrupt.
     * servo_init — enables TIM3 CH1 output and starts the PWM counter.
     * ht16k33_init — sends oscillator-on, display-on, and max-brightness
     *                commands over I2C, then clears the display RAM. */
    uart_init();
    servo_init();
    ht16k33_init();

    /* Initial state: servo centred at 90°, display shows " 90". */
    uart_printf("Boot OK\r\n");
    servo_set_angle(90u);
    ht16k33_display_angle(90u);

    /* Line accumulator — persists across loop iterations.
     * Characters are collected here until Enter is received. */
    static uint8_t  line[32];
    static uint32_t line_len = 0u;
    uint8_t ch;

    while (1)
    {
        /* Drain whatever bytes the DMA + IDLE ISR has placed in the RX ring
         * buffer.  Processing one character at a time lets us handle echo
         * and backspace inline without a second pass over the buffer. */
        while (uart_rx(&ch, 1u) == 1u)
        {
            if (ch == '\r' || ch == '\n')
            {
                /* End of line — move terminal cursor to next line, then
                 * parse and act on whatever has been accumulated. */
                uart_tx((const uint8_t *)"\r\n", 2u);
                if (line_len > 0u)
                {
                    uint8_t angle = parse_angle_cmd(line, line_len);
                    servo_set_angle(angle);
                    ht16k33_display_angle(angle);
                    uart_printf("Angle: %u deg\r\n", (unsigned)angle);
                    line_len = 0u;
                }
            }
            else if (ch == '\b' || ch == 127u)
            {
                /* Backspace (0x08) or DEL (0x7F) — erase the last character
                 * from the terminal with the three-byte sequence:
                 *   \b  move cursor left one position
                 *   ' ' overwrite the old character with a space
                 *   \b  move cursor left again so next char lands correctly */
                if (line_len > 0u)
                {
                    line_len--;
                    uart_tx((const uint8_t *)"\b \b", 3u);
                }
            }
            else if (line_len < sizeof(line) - 1u)
            {
                /* Printable character — store and echo back so the user can
                 * see what they are typing. */
                line[line_len++] = ch;
                uart_tx(&ch, 1u);
            }
        }
    }
}

/* Configure the system clock.
 *
 * Source : HSE (external crystal, bypass mode on Nucleo)
 * PLL    : HSE / 4 × 100 / 2  →  SYSCLK = 100 MHz
 * Buses  : AHB /1, APB1 /2 (50 MHz), APB2 /1 (100 MHz)
 * Flash  : 3 wait states required at 100 MHz / 3.3 V
 *
 * LL_RCC_SetTIMPrescaler(TWICE) activates the F4 APB timer-clock doubler
 * for all timers on APB1 and APB2, giving TIM3 a 100 MHz input clock. */
void SystemClock_Config(void)
{
    LL_FLASH_SetLatency(LL_FLASH_LATENCY_3);
    while (LL_FLASH_GetLatency() != LL_FLASH_LATENCY_3) {}

    LL_PWR_SetRegulVoltageScaling(LL_PWR_REGU_VOLTAGE_SCALE1);

    LL_RCC_HSE_EnableBypass();
    LL_RCC_HSE_Enable();
    while (LL_RCC_HSE_IsReady() != 1) {}

    /* PLL: VCO input = HSE/4, VCO output = ×100, PLLP /2 → 100 MHz */
    LL_RCC_PLL_ConfigDomain_SYS(LL_RCC_PLLSOURCE_HSE,
                                LL_RCC_PLLM_DIV_4, 100,
                                LL_RCC_PLLP_DIV_2);
    LL_RCC_PLL_Enable();
    while (LL_RCC_PLL_IsReady() != 1) {}
    while (LL_PWR_IsActiveFlag_VOS() == 0) {}

    LL_RCC_SetAHBPrescaler(LL_RCC_SYSCLK_DIV_1);
    LL_RCC_SetAPB1Prescaler(LL_RCC_APB1_DIV_2);
    LL_RCC_SetAPB2Prescaler(LL_RCC_APB2_DIV_1);
    LL_RCC_SetSysClkSource(LL_RCC_SYS_CLKSOURCE_PLL);
    while (LL_RCC_GetSysClkSource() != LL_RCC_SYS_CLKSOURCE_STATUS_PLL) {}

    LL_SetSystemCoreClock(100000000UL);

    /* Reinitialise the HAL tick after the clock switch so that HAL_GetTick()
     * runs at the correct rate (used by the HT16K33 I2C timeouts). */
    if (HAL_InitTick(TICK_INT_PRIORITY) != HAL_OK)
    {
        Error_Handler();
    }

    /* Enable the APB timer-clock doubler: TIM3 input clock = 100 MHz. */
    LL_RCC_SetTIMPrescaler(LL_RCC_TIM_PRESCALER_TWICE);
}

/* Parse an angle command from a completed input line.
 *
 * Accepted format: 'A' or 'a', optional space, then one or more decimal
 * digits.  Leading zeros are fine; values above 180 are clamped to 180.
 *
 * Returns the parsed angle on success, or the current servo angle unchanged
 * if no recognisable command is found (so a garbage line is a no-op). */
static uint8_t parse_angle_cmd(const uint8_t *buf, uint32_t len)
{
    uint32_t i = 0u;

    /* Scan forward for 'A' or 'a' — tolerates leading garbage. */
    while (i < len && buf[i] != 'A' && buf[i] != 'a') { i++; }
    if (i >= len) { return servo_get_angle(); }
    i++;    /* step past 'A' */

    /* Allow one optional space between the letter and the number. */
    if (i < len && buf[i] == ' ') { i++; }

    /* There must be at least one digit or the command is not valid. */
    if (i >= len || buf[i] < '0' || buf[i] > '9') { return servo_get_angle(); }

    /* Accumulate all consecutive digit characters into an integer. */
    uint16_t angle = 0u;
    while (i < len && buf[i] >= '0' && buf[i] <= '9')
    {
        angle = (uint16_t)(angle * 10u + (buf[i] - '0'));
        i++;
    }

    if (angle > 180u) { angle = 180u; }
    return (uint8_t)angle;
}

/* HAL callback — called from TIM1_UP_TIM10_IRQHandler each millisecond.
 * TIM1 is used as the HAL timebase instead of SysTick so that SysTick
 * remains available for an RTOS if one is added later. */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM1)
    {
        HAL_IncTick();
    }
}

/* Called when an unrecoverable error is detected.  Disables interrupts and
 * spins so a debugger can catch the fault location. */
void Error_Handler(void)
{
    __disable_irq();
    while (1) {}
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
    /* Breakpoint here in the debugger to find the failing assertion. */
    (void)file;
    (void)line;
}
#endif
