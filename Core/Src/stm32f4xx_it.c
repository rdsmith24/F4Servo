/*
 * stm32f4xx_it.c — Interrupt Service Routines
 *
 * Contains all ISR bodies for this project.  The three UART/DMA handlers
 * delegate immediately to the uart_driver so all ring-buffer bookkeeping
 * lives in one place.  All three share NVIC preemption priority 5 so none
 * can preempt the others — this protects the shared rx_dma_last_pos index.
 *
 * ISR ownership summary:
 *   DMA1_Stream5  — USART2 RX (circular DMA), calls uart_dma_rx_isr()
 *   DMA1_Stream6  — USART2 TX (normal DMA),   calls uart_dma_tx_isr()
 *   USART2        — IDLE line detection,       calls uart_idle_isr()
 *   TIM1_UP       — HAL 1 ms timebase tick,   calls HAL_TIM_IRQHandler()
 */

#include "main.h"
#include "stm32f4xx_it.h"
#include "uart_driver.h"

/* TIM1 handle declared in stm32f4xx_hal_timebase_tim.c */
extern TIM_HandleTypeDef htim1;

/* --------------------------------------------------------------------------
 * Cortex-M4 core fault handlers
 * These spin forever so a debugger can inspect the call stack and fault
 * status registers (SCB->CFSR, SCB->HFSR) to diagnose the cause.
 * -------------------------------------------------------------------------- */

void NMI_Handler(void)
{
    while (1) {}
}

void HardFault_Handler(void)
{
    /* In the debugger: inspect LR for EXC_RETURN, then unwind the stack. */
    while (1) {}
}

void MemManage_Handler(void)
{
    while (1) {}
}

void BusFault_Handler(void)
{
    while (1) {}
}

void UsageFault_Handler(void)
{
    while (1) {}
}

void SVC_Handler(void)
{
}

void DebugMon_Handler(void)
{
}

void PendSV_Handler(void)
{
}

/* SysTick is not used as the HAL timebase (TIM1 is used instead), but the
 * handler must exist to satisfy the vector table. */
void SysTick_Handler(void)
{
}

/* --------------------------------------------------------------------------
 * Peripheral ISRs
 * -------------------------------------------------------------------------- */

/* DMA1 Stream5 — USART2 RX (circular, peripheral→memory).
 * Fires on half-transfer (HT) and transfer-complete (TC).  Both events
 * cause uart_dma_rx_isr() to drain new bytes from the DMA buffer into the
 * RX ring buffer so the main loop can read them at its own pace. */
void DMA1_Stream5_IRQHandler(void)
{
    uart_dma_rx_isr();
}

/* DMA1 Stream6 — USART2 TX (normal mode, memory→peripheral).
 * Fires on transfer-complete.  uart_dma_tx_isr() advances the TX ring-
 * buffer tail and immediately starts the next DMA segment if more data
 * is waiting, otherwise marks the TX path idle. */
void DMA1_Stream6_IRQHandler(void)
{
    uart_dma_tx_isr();
}

/* TIM1 update — HAL 1 ms timebase.
 * TIM1 is used instead of SysTick so SysTick stays free for an RTOS.
 * HAL_TIM_IRQHandler clears the update flag and calls
 * HAL_TIM_PeriodElapsedCallback, which in turn calls HAL_IncTick(). */
void TIM1_UP_TIM10_IRQHandler(void)
{
    HAL_TIM_IRQHandler(&htim1);
}

/* USART2 global interrupt — IDLE line detection only.
 * The IDLE flag is set when the RX line goes quiet after a burst of bytes.
 * We clear the flag (F4 requires SR read + DR read — LL handles this) then
 * call uart_idle_isr() to drain any bytes the DMA HT/TC may have missed.
 * HAL_UART_IRQHandler must NOT be called here — HAL does not own USART2. */
void USART2_IRQHandler(void)
{
    if (LL_USART_IsActiveFlag_IDLE(USART2) &&
        LL_USART_IsEnabledIT_IDLE(USART2))
    {
        LL_USART_ClearFlag_IDLE(USART2);
        uart_idle_isr();
    }
}
