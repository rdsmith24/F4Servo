#include "ring_buffer.h"

/* Lock-free SPSC ring buffer.
 * head and tail are monotonically increasing uint32_t indices.
 * Physical slot = index & (size - 1).  size must be a power of 2.
 * Rule: head written by producer only; tail written by consumer only. */

void rb_init(ring_buf_t *rb, uint8_t *buf, uint32_t size)
{
    rb->buf  = buf;
    rb->size = size;
    rb->head = 0u;
    rb->tail = 0u;
}

uint32_t rb_used(const ring_buf_t *rb)
{
    return (rb->head - rb->tail);
}

uint32_t rb_free(const ring_buf_t *rb)
{
    return (rb->size - (rb->head - rb->tail));
}

uint32_t rb_write(ring_buf_t *rb, const uint8_t *data, uint32_t len)
{
    uint32_t space = rb_free(rb);
    if (len > space) { len = space; }

    for (uint32_t i = 0u; i < len; i++) {
        rb->buf[(rb->head + i) & (rb->size - 1u)] = data[i];
    }
    rb->head += len;
    return len;
}

uint32_t rb_read(ring_buf_t *rb, uint8_t *data, uint32_t max_len)
{
    uint32_t avail = rb_used(rb);
    if (max_len > avail) { max_len = avail; }

    for (uint32_t i = 0u; i < max_len; i++) {
        data[i] = rb->buf[(rb->tail + i) & (rb->size - 1u)];
    }
    rb->tail += max_len;
    return max_len;
}

void rb_flush(ring_buf_t *rb)
{
    rb->tail = rb->head;
}
