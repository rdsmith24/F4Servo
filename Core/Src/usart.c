/*
 * usart.c — USART2 hardware initialisation (CubeMX skeleton)
 *
 * Configures the USART2 peripheral and its associated GPIO and DMA stream
 * parameters.  This function only sets up the static hardware configuration;
 * it does NOT enable the DMA streams, set buffer addresses, or enable the
 * IDLE interrupt — all of that is done in uart_init() (uart_driver.c) once
 * the software ring buffers are ready.
 *
 * Pin assignment:
 *   PA2 — USART2_TX (AF7, push-pull, very-high speed)
 *   PA3 — USART2_RX (AF7, push-pull, very-high speed)
 *
 * DMA stream parameters set here (addresses/lengths set in uart_init):
 *   Stream5 Ch4 — RX, periph→memory, circular, byte, FIFO off
 *   Stream6 Ch4 — TX, memory→periph, normal,   byte, FIFO off
 *
 * USART2 settings: 115200 baud, 8N1, no flow control, oversampling×16.
 * Clock source is PCLK1 = 50 MHz — the LL init derives BRR from this.
 *
 * NVIC: USART2 global interrupt enabled at priority 5/0 (same group as
 * both DMA streams — see dma.c for the rationale).
 */

#include "usart.h"

void MX_USART2_UART_Init(void)
{
    LL_USART_InitTypeDef USART_InitStruct = {0};
    LL_GPIO_InitTypeDef  GPIO_InitStruct  = {0};

    /* Enable USART2 peripheral clock (APB1). */
    LL_APB1_GRP1_EnableClock(LL_APB1_GRP1_PERIPH_USART2);

    /* GPIOA clock was already enabled by MX_GPIO_Init. */

    /* PA2 (TX) and PA3 (RX) — alternate function 7, push-pull, no pull. */
    GPIO_InitStruct.Pin       = USART_TX_Pin | USART_RX_Pin;
    GPIO_InitStruct.Mode      = LL_GPIO_MODE_ALTERNATE;
    GPIO_InitStruct.Speed     = LL_GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.OutputType = LL_GPIO_OUTPUT_PUSHPULL;
    GPIO_InitStruct.Pull      = LL_GPIO_PULL_NO;
    GPIO_InitStruct.Alternate = LL_GPIO_AF_7;
    LL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /* ---- DMA stream parameters ------------------------------------------ */

    /* Stream5 — USART2 RX.
     * Circular mode so the DMA wraps the write pointer automatically when it
     * reaches the end of dma_rx_buf; the driver tracks the read pointer. */
    LL_DMA_SetChannelSelection(DMA1, LL_DMA_STREAM_5, LL_DMA_CHANNEL_4);
    LL_DMA_SetDataTransferDirection(DMA1, LL_DMA_STREAM_5,
                                    LL_DMA_DIRECTION_PERIPH_TO_MEMORY);
    LL_DMA_SetStreamPriorityLevel(DMA1, LL_DMA_STREAM_5, LL_DMA_PRIORITY_MEDIUM);
    LL_DMA_SetMode(DMA1, LL_DMA_STREAM_5, LL_DMA_MODE_CIRCULAR);
    LL_DMA_SetPeriphIncMode(DMA1, LL_DMA_STREAM_5, LL_DMA_PERIPH_NOINCREMENT);
    LL_DMA_SetMemoryIncMode(DMA1, LL_DMA_STREAM_5, LL_DMA_MEMORY_INCREMENT);
    LL_DMA_SetPeriphSize(DMA1, LL_DMA_STREAM_5, LL_DMA_PDATAALIGN_BYTE);
    LL_DMA_SetMemorySize(DMA1, LL_DMA_STREAM_5, LL_DMA_MDATAALIGN_BYTE);
    LL_DMA_DisableFifoMode(DMA1, LL_DMA_STREAM_5);

    /* Stream6 — USART2 TX.
     * Normal (non-circular) mode: the stream stops after each transfer and
     * is restarted by the TC ISR if more data is pending. */
    LL_DMA_SetChannelSelection(DMA1, LL_DMA_STREAM_6, LL_DMA_CHANNEL_4);
    LL_DMA_SetDataTransferDirection(DMA1, LL_DMA_STREAM_6,
                                    LL_DMA_DIRECTION_MEMORY_TO_PERIPH);
    LL_DMA_SetStreamPriorityLevel(DMA1, LL_DMA_STREAM_6, LL_DMA_PRIORITY_MEDIUM);
    LL_DMA_SetMode(DMA1, LL_DMA_STREAM_6, LL_DMA_MODE_NORMAL);
    LL_DMA_SetPeriphIncMode(DMA1, LL_DMA_STREAM_6, LL_DMA_PERIPH_NOINCREMENT);
    LL_DMA_SetMemoryIncMode(DMA1, LL_DMA_STREAM_6, LL_DMA_MEMORY_INCREMENT);
    LL_DMA_SetPeriphSize(DMA1, LL_DMA_STREAM_6, LL_DMA_PDATAALIGN_BYTE);
    LL_DMA_SetMemorySize(DMA1, LL_DMA_STREAM_6, LL_DMA_MDATAALIGN_BYTE);
    LL_DMA_DisableFifoMode(DMA1, LL_DMA_STREAM_6);

    /* ---- USART2 NVIC ------------------------------------------------------- */

    /* Priority 5/0 — same group as DMA Stream5 and Stream6 (see dma.c). */
    NVIC_SetPriority(USART2_IRQn,
                     NVIC_EncodePriority(NVIC_GetPriorityGrouping(), 5, 0));
    NVIC_EnableIRQ(USART2_IRQn);

    /* ---- USART2 protocol parameters --------------------------------------- */

    USART_InitStruct.BaudRate            = 115200;
    USART_InitStruct.DataWidth           = LL_USART_DATAWIDTH_8B;
    USART_InitStruct.StopBits            = LL_USART_STOPBITS_1;
    USART_InitStruct.Parity              = LL_USART_PARITY_NONE;
    USART_InitStruct.TransferDirection   = LL_USART_DIRECTION_TX_RX;
    USART_InitStruct.HardwareFlowControl = LL_USART_HWCONTROL_NONE;
    USART_InitStruct.OverSampling        = LL_USART_OVERSAMPLING_16;
    LL_USART_Init(USART2, &USART_InitStruct);
    LL_USART_ConfigAsyncMode(USART2);

    /* Enable USART2.  uart_init() will then arm the DMA streams and enable
     * the DMA RX request — that order (stream first, request second) is
     * required to avoid dropping the very first received byte. */
    LL_USART_Enable(USART2);
}
