/*
 * Memory of the decoders (state, sample buffers, capture stream buffers).
 *
 * On the targets with little RAM (RD-55: 96 KB) it comes from one static
 * arena instead of the heap: a single decoder runs at a time, so its blocks
 * are simply stacked and the arena is empty again once all of them have been
 * given back. No fragmentation, and what fits once always fits (on the Miosix
 * builds without exceptions a heap overflow reboots the radio).
 * The other targets keep malloc/free.
 */
#ifndef DEC_MEM_H
#define DEC_MEM_H

#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

void *dec_alloc(size_t size);       /* NULL when it does not fit */
void  dec_free(void *block);        /* NULL accepted, like free() */

/* arena in use, most ever used, blocks held (all 0 without the arena) */
void  dec_mem_stats(size_t *used, size_t *peak, unsigned *blocks);

#ifdef __cplusplus
}
#endif

#endif /* DEC_MEM_H */
