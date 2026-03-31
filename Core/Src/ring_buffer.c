/*
 * ring_buffer.c — Lock-free single-producer / single-consumer ring buffer
 *
 * Design
 * ------
 * head and tail are monotonically increasing uint32_t indices that are never
 * masked or wrapped by the producer/consumer themselves.  To get the physical
 * slot in buf[] the index is masked: slot = index & (size - 1).  This works
 * cleanly provided size is a power of two, which is enforced by convention
 * (see uart_driver.h buffer size defines).
 *
 * With this scheme the buffer can hold up to 'size' bytes (not size-1), and
 * the full/empty distinction is unambiguous:
 *   empty : head == tail            (used == 0)
 *   full  : head - tail == size     (free == 0)
 *
 * Thread / ISR safety
 * -------------------
 * Exactly ONE context writes head (the producer) and exactly ONE context
 * writes tail (the consumer).  Neither ever modifies the other's index.
 * On Cortex-M4, 32-bit aligned reads and writes are atomic, and volatile
 * on both indices prevents the compiler from caching stale values.  No
 * memory barriers are needed because the M4's memory model (strongly-ordered
 * normal memory) guarantees that a write visible to the ISR is also visible
 * to the thread and vice versa.
 */

#include "ring_buffer.h"

void rb_init(ring_buf_t *rb, uint8_t *buf, uint32_t size)
{
    rb->buf  = buf;
    rb->size = size;
    rb->head = 0u;
    rb->tail = 0u;
}

/* Number of bytes currently available to read. */
uint32_t rb_used(const ring_buf_t *rb)
{
    return (rb->head - rb->tail);
}

/* Number of bytes that can be written before the buffer is full. */
uint32_t rb_free(const ring_buf_t *rb)
{
    return (rb->size - (rb->head - rb->tail));
}

/* Write up to 'len' bytes from 'data' into the buffer.
 * If fewer than 'len' bytes are free, as many as possible are written and
 * the actual count is returned.  The caller can detect truncation by
 * comparing the return value against len. */
uint32_t rb_write(ring_buf_t *rb, const uint8_t *data, uint32_t len)
{
    uint32_t space = rb_free(rb);
    if (len > space) { len = space; }

    for (uint32_t i = 0u; i < len; i++)
    {
        /* Masking the index gives the physical slot; no modulo needed. */
        rb->buf[(rb->head + i) & (rb->size - 1u)] = data[i];
    }

    /* Advance head after all bytes are written so the consumer never sees
     * a partially written sequence. */
    rb->head += len;
    return len;
}

/* Read up to 'max_len' bytes from the buffer into 'data'.
 * Returns the number of bytes actually copied. */
uint32_t rb_read(ring_buf_t *rb, uint8_t *data, uint32_t max_len)
{
    uint32_t avail = rb_used(rb);
    if (max_len > avail) { max_len = avail; }

    for (uint32_t i = 0u; i < max_len; i++)
    {
        data[i] = rb->buf[(rb->tail + i) & (rb->size - 1u)];
    }

    /* Advance tail after all bytes are copied. */
    rb->tail += max_len;
    return max_len;
}

/* Discard all pending data by aligning tail with head. */
void rb_flush(ring_buf_t *rb)
{
    rb->tail = rb->head;
}
