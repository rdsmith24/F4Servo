/*
 * uart_driver.c — Non-blocking USART2 driver (DMA + IDLE line)
 *
 * Architecture overview
 * ---------------------
 * Receive path (interrupt-driven, zero-copy into application):
 *   DMA1 Stream5 runs in circular mode, continuously writing bytes from
 *   USART2->DR into dma_rx_buf[256].  Three events all trigger the same
 *   rx_drain() helper to copy new bytes into the software RX ring buffer:
 *     - DMA half-transfer interrupt  (buffer half full)
 *     - DMA transfer-complete interrupt  (buffer wrapped around)
 *     - USART2 IDLE line interrupt  (burst ended, no DMA event pending)
 *   rx_dma_last_pos tracks where draining left off so no byte is copied
 *   twice or skipped across wrap-arounds.
 *
 * Transmit path (non-blocking, application writes to ring buffer):
 *   uart_tx() copies data into the TX ring buffer.  If no DMA transfer is
 *   currently in flight, tx_start_dma() is called immediately to start one.
 *   When DMA1 Stream6 completes (TC interrupt), uart_dma_tx_isr() advances
 *   the ring buffer tail and starts the next segment if more data is waiting.
 *   Because the ring buffer may wrap, each DMA transfer covers only the
 *   contiguous segment from the current tail to the physical end of the
 *   buffer (or to head, whichever comes first).
 *
 * ISR safety
 * ----------
 * rx_rb is written by ISRs and read by the main loop — safe because the
 * ring buffer is single-producer (ISR) / single-consumer (main).
 *
 * tx_rb is written by the main loop (uart_tx) and consumed by the TX ISR.
 * The tx_dma_in_flight flag guards the transition: main disables IRQs for
 * the check-and-arm sequence so it cannot race with the ISR clearing the flag.
 *
 * All three UART-related interrupts share NVIC preemption priority 5 so
 * they cannot preempt each other, protecting rx_dma_last_pos.
 */

#include "uart_driver.h"
#include "ring_buffer.h"
#include "main.h"
#include <stdarg.h>
#include <stdio.h>

/* ---- Static buffers ------------------------------------------------------ */

/* Raw DMA circular buffer.  NOT volatile: coherency is managed by reading
 * the DMA NDTR register at interrupt time rather than polling the buffer. */
static uint8_t dma_rx_buf[UART_DMA_RX_BUF_SIZE];

static uint8_t rx_buf[UART_RX_RING_BUF_SIZE];
static uint8_t tx_buf[UART_TX_RING_BUF_SIZE];

/* ---- Ring buffer instances ----------------------------------------------- */

static ring_buf_t rx_rb;
static ring_buf_t tx_rb;

/* ---- DMA bookkeeping ----------------------------------------------------- */

/* Index into dma_rx_buf of the last byte already copied into rx_rb.
 * Updated only inside ISRs that share priority 5 — no mutual exclusion
 * beyond the equal-priority NVIC grouping is required. */
static uint32_t rx_dma_last_pos = 0u;

/* Number of bytes the current TX DMA transfer was asked to send.
 * Stored so the TC ISR knows how far to advance tx_rb.tail. */
static uint32_t tx_dma_len = 0u;

/* Set to 1 while a TX DMA transfer is in flight; 0 when the TX path is idle.
 * Written by both the main thread and the ISR, so volatile is required. */
static volatile uint8_t tx_dma_in_flight = 0u;

/* ---- Private helpers ----------------------------------------------------- */

/* Copy any bytes that have arrived in dma_rx_buf since the last call into
 * the software rx_rb.  Handles the circular wrap-around by performing two
 * rb_write calls when the DMA write pointer has wrapped past the end of the
 * buffer. */
static void rx_drain(void)
{
    /* NDTR counts down from the buffer size to 0 as bytes arrive.
     * dma_head is therefore the index of the next slot DMA will write. */
    uint32_t dma_head = UART_DMA_RX_BUF_SIZE
                        - LL_DMA_GetDataLength(DMA1, LL_DMA_STREAM_5);

    if (dma_head == rx_dma_last_pos) { return; }   /* nothing new */

    if (dma_head > rx_dma_last_pos)
    {
        /* Common case: DMA has not wrapped since the last drain. */
        rb_write(&rx_rb, &dma_rx_buf[rx_dma_last_pos],
                 dma_head - rx_dma_last_pos);
    }
    else
    {
        /* Wrap-around: copy the tail segment first, then the head segment. */
        rb_write(&rx_rb, &dma_rx_buf[rx_dma_last_pos],
                 UART_DMA_RX_BUF_SIZE - rx_dma_last_pos);
        rb_write(&rx_rb, dma_rx_buf, dma_head);
    }

    rx_dma_last_pos = dma_head;
}

/* Kick off a DMA TX transfer for the next contiguous segment of tx_rb.
 *
 * Because the TX ring buffer may be physically wrapped, a single DMA
 * transfer can only cover the bytes from the current tail up to whichever
 * comes first: the physical end of tx_buf, or the head pointer.  If the
 * remaining data wraps, the TC ISR will call this function again for the
 * second segment.
 *
 * Caller must guarantee rb_used(&tx_rb) > 0. */
static void tx_start_dma(void)
{
    uint32_t phys_tail = tx_rb.tail & (UART_TX_RING_BUF_SIZE - 1u);
    uint32_t avail     = rb_used(&tx_rb);
    uint32_t to_end    = UART_TX_RING_BUF_SIZE - phys_tail;

    /* Limit to the contiguous run ending at the physical buffer boundary. */
    uint32_t len = (avail < to_end) ? avail : to_end;

    /* Stream6 is in normal (non-circular) mode and disables itself after TC.
     * We still call DisableStream + wait to be safe if called from the main
     * thread while a previous transfer is finishing. */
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

/* ---- Public API ---------------------------------------------------------- */

/* Initialise ring buffers, wire DMA addresses, arm the RX stream, and enable
 * the USART2 IDLE interrupt.  Must be called after MX_DMA_Init() and
 * MX_USART2_UART_Init() have run.
 *
 * Enable order for RX: set stream parameters → enable stream → enable DMA
 * request.  Reversing the last two steps silently drops the first received
 * byte because the USART can issue a DMA request before the stream is armed. */
void uart_init(void)
{
    rb_init(&rx_rb, rx_buf, UART_RX_RING_BUF_SIZE);
    rb_init(&tx_rb, tx_buf, UART_TX_RING_BUF_SIZE);

    /* IDLE fires when the RX line goes quiet after a burst, catching any
     * bytes that arrived too close together for DMA HT/TC to handle alone. */
    LL_USART_EnableIT_IDLE(USART2);

    /* DMA1 Stream5 — RX (circular, periph→memory).
     * MX_USART2_UART_Init already set direction, mode, and channel.
     * Supply the buffer address and length, enable HT + TC interrupts, then
     * enable the stream before the USART DMA request. */
    LL_DMA_SetPeriphAddress(DMA1, LL_DMA_STREAM_5, (uint32_t)&USART2->DR);
    LL_DMA_SetMemoryAddress(DMA1, LL_DMA_STREAM_5, (uint32_t)dma_rx_buf);
    LL_DMA_SetDataLength(DMA1, LL_DMA_STREAM_5, UART_DMA_RX_BUF_SIZE);
    LL_DMA_EnableIT_HT(DMA1, LL_DMA_STREAM_5);
    LL_DMA_EnableIT_TC(DMA1, LL_DMA_STREAM_5);
    LL_DMA_EnableStream(DMA1, LL_DMA_STREAM_5);

    /* Now safe to let USART2 signal the DMA controller. */
    LL_USART_EnableDMAReq_RX(USART2);

    /* DMA1 Stream6 — TX (normal, memory→periph).
     * Peripheral address is fixed; memory address and length vary per
     * transfer and are set in tx_start_dma(). */
    LL_DMA_SetPeriphAddress(DMA1, LL_DMA_STREAM_6, (uint32_t)&USART2->DR);
    LL_USART_EnableDMAReq_TX(USART2);
}

/* Copy 'len' bytes into the TX ring buffer and start a DMA transfer if one
 * is not already in flight.  Returns the number of bytes actually queued
 * (may be less than len if the ring buffer is nearly full). */
uint32_t uart_tx(const uint8_t *data, uint32_t len)
{
    uint32_t written = rb_write(&tx_rb, data, len);

    /* Disable interrupts for the check-and-arm so the ISR cannot clear
     * tx_dma_in_flight between the test and the tx_start_dma() call. */
    __disable_irq();
    if (!tx_dma_in_flight && rb_used(&tx_rb) > 0u)
    {
        tx_start_dma();
    }
    __enable_irq();

    return written;
}

/* Format a string and queue it for transmission.
 * Uses a 128-byte stack buffer; strings longer than 127 characters are
 * silently truncated.  Returns the number of bytes queued. */
uint32_t uart_printf(const char *fmt, ...)
{
    char    tmp[128];
    va_list args;
    va_start(args, fmt);
    int n = vsnprintf(tmp, sizeof(tmp), fmt, args);
    va_end(args);

    if (n <= 0) { return 0u; }

    /* vsnprintf returns the number of characters that would have been written
     * without truncation — clamp to what actually fits in tmp[]. */
    if ((uint32_t)n >= sizeof(tmp)) { n = (int)(sizeof(tmp) - 1u); }

    return uart_tx((uint8_t *)tmp, (uint32_t)n);
}

/* Copy up to 'max_len' bytes from the RX ring buffer into 'buf'.
 * Returns the number of bytes copied.  Non-blocking — returns 0 immediately
 * if no data is available. */
uint32_t uart_rx(uint8_t *buf, uint32_t max_len)
{
    return rb_read(&rx_rb, buf, max_len);
}

/* Return the number of bytes waiting in the RX ring buffer. */
uint32_t uart_rx_available(void)
{
    return rb_used(&rx_rb);
}

/* ---- ISR handlers -------------------------------------------------------- */

/* Called from DMA1_Stream5_IRQHandler.
 * Clears HT, TC, and TE flags then drains any new bytes from the DMA
 * circular buffer into rx_rb so the main loop can read them. */
void uart_dma_rx_isr(void)
{
    if (LL_DMA_IsActiveFlag_HT5(DMA1)) { LL_DMA_ClearFlag_HT5(DMA1); }
    if (LL_DMA_IsActiveFlag_TC5(DMA1)) { LL_DMA_ClearFlag_TC5(DMA1); }
    LL_DMA_ClearFlag_TE5(DMA1);
    rx_drain();
}

/* Called from DMA1_Stream6_IRQHandler.
 * Clears the TC and TE flags, advances the TX ring buffer tail by the
 * number of bytes just sent, then either starts the next DMA segment (if
 * more data is pending) or marks the TX path idle. */
void uart_dma_tx_isr(void)
{
    LL_DMA_ClearFlag_TC6(DMA1);
    LL_DMA_ClearFlag_TE6(DMA1);

    /* Release the bytes that were just transmitted. */
    tx_rb.tail += tx_dma_len;

    if (rb_used(&tx_rb) > 0u)
    {
        tx_start_dma();   /* send next contiguous segment */
    }
    else
    {
        tx_dma_in_flight = 0u;   /* TX ring buffer empty — go idle */
    }
}

/* Called from USART2_IRQHandler after the IDLE flag has been cleared.
 * Drains any bytes that arrived after the last DMA HT/TC event. */
void uart_idle_isr(void)
{
    rx_drain();
}
