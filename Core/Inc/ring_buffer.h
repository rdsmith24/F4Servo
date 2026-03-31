#ifndef RING_BUFFER_H
#define RING_BUFFER_H

#include <stdint.h>

typedef struct {
    uint8_t          *buf;
    uint32_t          size;           /* must be a power of 2 */
    volatile uint32_t head;           /* written by producer only */
    volatile uint32_t tail;           /* written by consumer only */
} ring_buf_t;

void     rb_init  (ring_buf_t *rb, uint8_t *buf, uint32_t size);
uint32_t rb_write (ring_buf_t *rb, const uint8_t *data, uint32_t len);
uint32_t rb_read  (ring_buf_t *rb, uint8_t *data, uint32_t max_len);
uint32_t rb_used  (const ring_buf_t *rb);
uint32_t rb_free  (const ring_buf_t *rb);
void     rb_flush (ring_buf_t *rb);

#endif /* RING_BUFFER_H */
