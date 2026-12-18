/** @file
    A two-dimensional bit buffer consisting of bytes.

    Copyright (C) 2015 Tommy Vestermark

    This program is free software; you can redistribute it and/or modify
    it under the terms of the GNU General Public License as published by
    the Free Software Foundation; either version 2 of the License, or
    (at your option) any later version.

    Sarsat_DM-1701: the subset of rtl_433 include/bitbuffer.h (commit
    59133f4) the device decoders built here use, sized for the ISM plug-in
    (frames of 96 bits at most, repeated up to 12 times).
*/

#ifndef INCLUDE_BITBUFFER_H_
#define INCLUDE_BITBUFFER_H_

#include <stdint.h>

#define BITBUF_COLS 40 // Number of bytes in a column (FSK frames with their preamble need > 128 bits)
#define BITBUF_ROWS 14 // one spare row: bitbuffer_extract_bytes() reads a byte past the row
#define BITBUF_MAX_ROW_BITS (BITBUF_ROWS * BITBUF_COLS * 8)

typedef uint8_t bitrow_t[BITBUF_COLS];
typedef bitrow_t bitarray_t[BITBUF_ROWS];

typedef struct bitbuffer {
    uint16_t num_rows;                      ///< Number of active rows
    uint16_t free_row;                      ///< Index of next free row
    uint16_t bits_per_row[BITBUF_ROWS];     ///< Number of active bits per row
    uint16_t syncs_before_row[BITBUF_ROWS]; ///< Number of sync pulses before row
    bitarray_t bb;                          ///< The actual bits buffer
} bitbuffer_t;

void bitbuffer_clear(bitbuffer_t *bits);
void bitbuffer_add_bit(bitbuffer_t *bits, int bit);
void bitbuffer_add_row(bitbuffer_t *bits);
void bitbuffer_invert(bitbuffer_t *bits);
void bitbuffer_extract_bytes(bitbuffer_t *bitbuffer, unsigned row,
        unsigned pos, uint8_t *out, unsigned len);
unsigned bitbuffer_search(bitbuffer_t *bitbuffer, unsigned row, unsigned start,
        const uint8_t *pattern, unsigned pattern_bits_len);
int bitbuffer_compare_rows(bitbuffer_t *bits, unsigned row_a, unsigned row_b, unsigned max_bits);
unsigned bitbuffer_count_repeats(bitbuffer_t *bits, unsigned row, unsigned max_bits);
int bitbuffer_find_repeated_row(bitbuffer_t *bits, unsigned min_repeats, unsigned min_bits);
int bitbuffer_find_repeated_prefix(bitbuffer_t *bits, unsigned min_repeats, unsigned min_bits);

#endif /* INCLUDE_BITBUFFER_H_ */
