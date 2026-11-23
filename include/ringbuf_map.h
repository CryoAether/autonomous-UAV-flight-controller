#ifndef RINGBUF_MAP_H
#define RINGBUF_MAP_H

#include "fc_config.h"
#include "fc_types.h"
#include <stdatomic.h>
#include <stdbool.h>
#include <stdint.h>

typedef struct
{
    map_packet_t buf[MAP_RING_CAPACITY];
    _Atomic uint32_t head; 
    _Atomic uint32_t tail;
    _Atomic uint32_t drops;
} map_ringbuf_t;

static inline void map_ring_init(map_ringbuf_t *rb)
{
    atomic_store_explicit(&rb->head, 0U, memory_order_relaxed);
    atomic_store_explicit(&rb->tail, 0U, memory_order_relaxed);
    atomic_store_explicit(&rb->drops, 0U, memory_order_relaxed);
}

static inline bool map_ring_push(map_ringbuf_t *rb, const map_packet_t *pkt)
{
    uint32_t h = atomic_load_explicit(&rb->head, memory_order_relaxed);
    uint32_t t = atomic_load_explicit(&rb->tail, memory_order_acquire);

    if ((uint32_t)(h - t) >= MAP_RING_CAPACITY)
    {
        atomic_fetch_add_explicit(&rb->drops, 1U, memory_order_relaxed);
        return false;
    }

    rb->buf[h & (MAP_RING_CAPACITY - 1U)] = *pkt;
    __asm__ volatile("dmb" ::: "memory");
    atomic_store_explicit(&rb->head, h + 1U, memory_order_release);
    return true;
}

static inline bool map_ring_pop(map_ringbuf_t *rb, map_packet_t *out)
{
    uint32_t t = atomic_load_explicit(&rb->tail, memory_order_relaxed);
    uint32_t h = atomic_load_explicit(&rb->head, memory_order_acquire);

    if (t == h)
    {
        return false;
    }

    *out = rb->buf[t & (MAP_RING_CAPACITY - 1U)];
    __asm__ volatile("dmb" ::: "memory");
    atomic_store_explicit(&rb->tail, t + 1U, memory_order_release);
    return true;
}

#endif