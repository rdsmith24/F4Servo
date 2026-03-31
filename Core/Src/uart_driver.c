#include "uart_driver.h"
#include "ring_buffer.h"
#include "main.h"
#include <stdarg.h>
#include <stdio.h>

/* ---- Static buffers ---------------------------------------------------- */

/* DMA circular RX buffer — not volatile; coherency managed by reading NDTR
 * at interrupt time, not by polling buffer contents. */
static uint8_t dma_rx_buf[UART_DMA_RX_BUF_SIZE];

static uint8_t rx_buf[UART_RX_RING_BUF_SIZE];
static uint8_t tx_buf[UART_TX_RING_BUF_SIZE];

/* ---- Ring buffers ------------------------------------------------------- */

static ring_buf_t rx_rb;
static ring_buf_t tx_rb;

/* ---- DMA bookkeeping ---------------------------------------------------- */

static uint32_t         rx_dma_last_pos  = 0u;
static uint32_t         tx_dma_len       = 0u;
static volatile uint8_t tx_dma_in_flight = 0u;

/* ---- Private helpers ---------------------------------------------------- */

static void rx_drain(void)
{
    uint32_t dma_head = UART_DMA_RX_BUF_SIZE
                        - LL_DMA_GetDataLength(DMA1, LL_DMA_STREAM_5);
    if (dma_head == rx_dma_last_pos) { return; }

    if (dma_head > rx_dma_last_pos) {
        rb_write(&rx_rb, &dma_rx_buf[rx_dma_last_pos],
                 dma_head - rx_dma_last_pos);
    } else {
        /* Wrap-around: two contiguous segments */
        rb_write(&rx_rb, &dma_rx_buf[rx_dma_last_pos],
                 UART_DMA_RX_BUF_SIZE - rx_dma_last_pos);
        rb_write(&rx_rb, dma_rx_buf, dma_head);
    }
    rx_dma_last_pos = dma_head;
}

/* Transfer the next contiguous segment of tx_rb via DMA.
 * Caller must ensure rb_used(&tx_rb) > 0 and tx_dma_in_flight == 0. */
static void tx_start_dma(void)
{
    uint32_t phys_tail = tx_rb.tail & (UART_TX_RING_BUF_SIZE - 1u);
    uint32_t avail     = rb_used(&tx_rb);
    uint32_t to_end    = UART_TX_RING_BUF_SIZE - phys_tail;
    uint32_t len       = (avail < to_end) ? avail : to_end;

    /* Stream is in normal (non-circular) mode; it auto-disables after TC.
     * Wait for the EN bit to clear before reconfiguring. */
    LL_DMA_DisableStream(DMA1, LL_DMA_STREAM_6);
    while (LL_DMA_IsEnabledStream(DMA1, LL_DMA_STREAM_6)) {}

    LL_DMA_SetMemoryAddress(DMA1, LL_DMA_STREAM_6,
                            (uint32_t)&tx_buf[phys_tail]);
    LL_DMA_SetDataLength(DMA1, LL_DMA_STREAM_6, len);

    tx_dma_len       = len;
    tx_dma_in_flight = 1u;

    LL_DMA_EnableIT_TC(DMA1, LL_DMA_STREAM_6);
    LL_DMA_EnableStream(DMA1, LL_DMA_STREAM_6);
}

/* ---- Public API --------------------------------------------------------- */

void uart_init(void)
{
    rb_init(&rx_rb, rx_buf, UART_RX_RING_BUF_SIZE);
    rb_init(&tx_rb, tx_buf, UART_TX_RING_BUF_SIZE);

    /* USART2 is already configured and enabled by MX_USART2_UART_Init.
     * DMA1 clock and stream parameters are already set by MX_DMA_Init and
     * MX_USART2_UART_Init.  We only need to supply addresses and fire up the
     * streams. */

    /* Enable IDLE line interrupt */
    LL_USART_EnableIT_IDLE(USART2);

    /* ----- DMA1 Stream5 — RX (circular, periph→memory) -----
     * Enable stream BEFORE the USART DMA request to avoid dropping the first
     * received byte. */
    LL_DMA_SetPeriphAddress(DMA1, LL_DMA_STREAM_5, (uint32_t)&USART2->DR);
    LL_DMA_SetMemoryAddress(DMA1, LL_DMA_STREAM_5, (uint32_t)dma_rx_buf);
    LL_DMA_SetDataLength(DMA1, LL_DMA_STREAM_5, UART_DMA_RX_BUF_SIZE);
    LL_DMA_EnableIT_HT(DMA1, LL_DMA_STREAM_5);
    LL_DMA_EnableIT_TC(DMA1, LL_DMA_STREAM_5);
    LL_DMA_EnableStream(DMA1, LL_DMA_STREAM_5);

    /* Enable DMA RX request after stream is running */
    LL_USART_EnableDMAReq_RX(USART2);

    /* ----- DMA1 Stream6 — TX (normal, memory→periph) -----
     * Peripheral address is fixed; memory address and length set per transfer. */
    LL_DMA_SetPeriphAddress(DMA1, LL_DMA_STREAM_6, (uint32_t)&USART2->DR);
    LL_USART_EnableDMAReq_TX(USART2);
}

uint32_t uart_tx(const uint8_t *data, uint32_t len)
{
    uint32_t written = rb_write(&tx_rb, data, len);

    /* Atomically check and arm the DMA TX if idle */
    __disable_irq();
    if (!tx_dma_in_flight && rb_used(&tx_rb) > 0u) {
        tx_start_dma();
    }
    __enable_irq();

    return written;
}

uint32_t uart_printf(const char *fmt, ...)
{
    char    tmp[128];
    va_list args;
    va_start(args, fmt);
    int n = vsnprintf(tmp, sizeof(tmp), fmt, args);
    va_end(args);
    if (n <= 0) { return 0u; }
    /* vsnprintf returns chars that would have been written; clamp to actual
     * buffer contents if the string was truncated. */
    if ((uint32_t)n >= sizeof(tmp)) { n = (int)(sizeof(tmp) - 1u); }
    return uart_tx((uint8_t *)tmp, (uint32_t)n);
}

uint32_t uart_rx(uint8_t *buf, uint32_t max_len)
{
    return rb_read(&rx_rb, buf, max_len);
}

uint32_t uart_rx_available(void)
{
    return rb_used(&rx_rb);
}

/* ---- ISR handlers (called from stm32f4xx_it.c) ------------------------- */

void uart_dma_rx_isr(void)
{
    if (LL_DMA_IsActiveFlag_HT5(DMA1)) {
        LL_DMA_ClearFlag_HT5(DMA1);
    }
    if (LL_DMA_IsActiveFlag_TC5(DMA1)) {
        LL_DMA_ClearFlag_TC5(DMA1);
    }
    LL_DMA_ClearFlag_TE5(DMA1);
    rx_drain();
}

void uart_dma_tx_isr(void)
{
    LL_DMA_ClearFlag_TC6(DMA1);
    LL_DMA_ClearFlag_TE6(DMA1);

    /* Advance consumer index by the bytes just sent */
    tx_rb.tail += tx_dma_len;

    if (rb_used(&tx_rb) > 0u) {
        tx_start_dma();          /* more data pending — start next segment */
    } else {
        tx_dma_in_flight = 0u;
    }
}

void uart_idle_isr(void)
{
    /* IDLE flag already cleared by the ISR handler in stm32f4xx_it.c */
    rx_drain();
}
