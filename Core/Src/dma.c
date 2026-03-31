/*
 * dma.c — DMA controller clock and NVIC initialisation
 *
 * Enables the DMA1 peripheral clock and configures the NVIC priorities for
 * the two streams used by USART2.  The actual stream parameters (direction,
 * addresses, data lengths) are set later in uart_init() once the ring
 * buffers have been allocated.
 *
 * Stream assignment:
 *   DMA1 Stream5 Channel4 — USART2 RX, circular, periph→memory
 *   DMA1 Stream6 Channel4 — USART2 TX, normal,   memory→periph
 *
 * All three UART-related interrupts (Stream5, Stream6, USART2 itself) share
 * NVIC preemption priority 5 so they cannot preempt each other.  This is
 * required to keep the rx_dma_last_pos bookkeeping consistent — if a DMA
 * half-transfer could preempt an IDLE ISR that is mid-drain (or vice versa)
 * the index would be read and written by two contexts simultaneously.
 *
 * This file must be initialised before MX_USART2_UART_Init() so that the
 * DMA1 clock is running when the USART init function references the streams.
 */

#include "dma.h"

void MX_DMA_Init(void)
{
    /* DMA1 clock — without this, any read or write to DMA1 registers is a
     * bus fault.  Must come first. */
    LL_AHB1_GRP1_EnableClock(LL_AHB1_GRP1_PERIPH_DMA1);

    /* Stream5 (USART2 RX) — priority 5/0, same group as USART2 and Stream6
     * so none of the three can preempt the others. */
    NVIC_SetPriority(DMA1_Stream5_IRQn,
                     NVIC_EncodePriority(NVIC_GetPriorityGrouping(), 5, 0));
    NVIC_EnableIRQ(DMA1_Stream5_IRQn);

    /* Stream6 (USART2 TX) — same priority group. */
    NVIC_SetPriority(DMA1_Stream6_IRQn,
                     NVIC_EncodePriority(NVIC_GetPriorityGrouping(), 5, 0));
    NVIC_EnableIRQ(DMA1_Stream6_IRQn);
}
