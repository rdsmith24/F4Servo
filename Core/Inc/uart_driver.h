#ifndef UART_DRIVER_H
#define UART_DRIVER_H

#include <stdint.h>

#define UART_DMA_RX_BUF_SIZE   256u   /* DMA circular buffer — power of 2 */
#define UART_RX_RING_BUF_SIZE  512u   /* RX ring buffer     — power of 2 */
#define UART_TX_RING_BUF_SIZE  512u   /* TX ring buffer     — power of 2 */

void     uart_init         (void);
uint32_t uart_tx           (const uint8_t *data, uint32_t len);
uint32_t uart_printf       (const char *fmt, ...);
uint32_t uart_rx           (uint8_t *buf, uint32_t max_len);
uint32_t uart_rx_available (void);

/* Called from stm32f4xx_it.c only — not for application use */
void uart_dma_rx_isr (void);   /* DMA1_Stream5_IRQHandler body */
void uart_dma_tx_isr (void);   /* DMA1_Stream6_IRQHandler body */
void uart_idle_isr   (void);   /* USART2_IRQHandler IDLE path  */

#endif /* UART_DRIVER_H */
