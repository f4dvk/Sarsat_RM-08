#include "protocols/DECODERS/dec_mem.h"
#include <stdint.h>
#include <stdlib.h>
#include <stdbool.h>

#ifdef PLATFORM_RD55

/*
 * Sized for the largest user, SSTV: 20480 bytes of picture (160 x 128,
 * RGB332), 4064 of decoder, 6000 of capture stream at 30 kHz, 1504 of
 * decimated block. The SARSAT decoder at 12 kHz takes 25400.
 */
#ifdef PLATFORM_RM08
/* 53248 for the SSTV picture in RGB565 (20480 more); 4096 more for SARSAT
 * kept on a VFO with the APRS decoder beside it: 48064 + 7584 (measured on
 * the radio 19/12/2026: the APRS decoder was refused) */
#define DEC_ARENA_BYTES 57344
#else
#define DEC_ARENA_BYTES 32256
#endif

static uint32_t arena[DEC_ARENA_BYTES / 4];

/*
 * A stack of blocks: a block given back is reclaimed as soon as every block
 * taken after it is given back too. A decoder stopped and started again while
 * the capture buffer below it stays (APRS in the background, at each change
 * of VFO) gets the same memory again instead of eating the arena.
 */
#define DEC_MAX_BLOCKS 12
static struct { uint16_t off; uint16_t size; bool freed; } blk[DEC_MAX_BLOCKS];
static unsigned nblk = 0;
static size_t   used = 0;           /* bytes, multiple of 8 */
static size_t   peak = 0;

void dec_mem_stats(size_t *u, size_t *p, unsigned *b)
{
    *u = used; *p = peak; *b = nblk;
}

void *dec_alloc(size_t size)
{
    size = (size + 7u) & ~(size_t) 7u;
    if((size == 0) || (size > (sizeof(arena) - used)) || (nblk >= DEC_MAX_BLOCKS))
        return NULL;
    blk[nblk].off   = (uint16_t) used;
    blk[nblk].size  = (uint16_t) size;
    blk[nblk].freed = false;
    nblk++;
    void *p = (uint8_t *) arena + used;
    used += size;
    if(used > peak) peak = used;
    return p;
}

void dec_free(void *block)
{
    if(block == NULL) return;
    size_t off = (size_t) ((uint8_t *) block - (uint8_t *) arena);
    for(unsigned i = 0; i < nblk; i++)
        if((blk[i].off == off) && !blk[i].freed) { blk[i].freed = true; break; }
    while((nblk > 0) && blk[nblk - 1].freed)
    {
        nblk--;
        used = blk[nblk].off;
    }
}

#else

void *dec_alloc(size_t size) { return malloc(size); }
void  dec_free(void *block)  { free(block); }
void  dec_mem_stats(size_t *u, size_t *p, unsigned *b) { *u = 0; *p = 0; *b = 0; }

#endif
