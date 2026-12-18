/** @file
    Meta include for all decoders.

    Sarsat_DM-1701: a stand-in for the rtl_433 decoder API (include/decoder.h,
    r_device.h, data.h, decoder_util.h of rtl_433 commit 59133f4), enough to
    build a selection of unmodified rtl_433 device decoders (src/devices)
    inside the ISM plug-in. The ISM plug-in feeds them a bit buffer made of
    its voted frame (rtl433_glue.c); data_make() keeps the fields of the
    message for the result card; the log calls are compiled out.

    rtl_433 is GPL-2.0-or-later, Copyright (C) the rtl_433 contributors
    (https://github.com/merbanan/rtl_433); the device files keep their own
    copyright notices.

    This program is free software; you can redistribute it and/or modify
    it under the terms of the GNU General Public License as published by
    the Free Software Foundation; either version 2 of the License, or
    (at your option) any later version.
*/

#ifndef INCLUDE_DECODER_H_
#define INCLUDE_DECODER_H_

/* the device files are kept as they are upstream: no warning noise */
#pragma GCC diagnostic ignored "-Wunused-parameter"
#pragma GCC diagnostic ignored "-Wunused-variable"
#pragma GCC diagnostic ignored "-Wunused-but-set-variable"
#pragma GCC diagnostic ignored "-Wunused-function"
#pragma GCC diagnostic ignored "-Wsign-compare"
#pragma GCC diagnostic ignored "-Wpedantic"
#pragma GCC diagnostic ignored "-Wmissing-field-initializers"
#pragma GCC diagnostic ignored "-Wdouble-promotion"
#pragma GCC diagnostic ignored "-Wimplicit-fallthrough"

#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include "bitbuffer.h"
#include "util.h"

/* r_device.h */
enum modulation_types {
    OOK_PULSE_MANCHESTER_ZEROBIT = 3,
    OOK_PULSE_PCM                = 4,
    OOK_PULSE_RZ                 = 4,
    OOK_PULSE_PPM                = 5,  ///< Short gap = 0, Long = 1.
    OOK_PULSE_PWM                = 6,  ///< Short interval = 1, Long = 0.
    OOK_PULSE_PIWM_RAW           = 8,
    OOK_PULSE_PIWM_DC            = 11,
    OOK_PULSE_DMC                = 9,
    OOK_PULSE_PWM_OSV1           = 10,
    OOK_PULSE_NRZS               = 12,
    FSK_DEMOD_MIN_VAL            = 16,
    FSK_PULSE_PCM                = 16,
    FSK_PULSE_PWM                = 17,
    FSK_PULSE_MANCHESTER_ZEROBIT = 18,
};

enum decode_return_codes {
    DECODE_FAIL_OTHER   = 0,
    DECODE_ABORT_LENGTH = -1,
    DECODE_ABORT_EARLY  = -2,
    DECODE_FAIL_MIC     = -3,
    DECODE_FAIL_SANITY  = -4,
};

struct data;
typedef struct data data_t;

typedef struct r_device {
    unsigned protocol_num;
    char const *name;
    unsigned modulation;
    float short_width;
    float long_width;
    float reset_limit;
    float gap_limit;
    float sync_width;
    float tolerance;
    int (*decode_fn)(struct r_device *decoder, struct bitbuffer *bitbuffer);
    struct r_device *(*create_fn)(char *args);
    unsigned priority;
    unsigned disabled;
    char const *const *fields;
    int verbose;
    int verbose_bits;
    void (*log_fn)(struct r_device *decoder, int level, struct data *data);
    void (*output_fn)(struct r_device *decoder, struct data *data);
    unsigned decode_events;
    unsigned decode_ok;
    unsigned decode_messages;
    unsigned decode_fails[5];
    void *decode_ctx;
    void *output_ctx;
} r_device;

/* data.h */
typedef enum {
    DATA_DATA,
    DATA_INT,
    DATA_DOUBLE,
    DATA_STRING,
    DATA_ARRAY,
    DATA_COUNT,
    DATA_FORMAT,
    DATA_COND,
} data_type_t;

data_t *data_make(const char *key, const char *pretty_key, ...);
data_t *data_append(data_t *first, const char *key, const char *pretty_key, ...);
void data_free(data_t *data);

/* decoder_util.h */
void decoder_output_data(r_device *decoder, data_t *data);

#define decoder_log(...)            ((void) 0)
#define decoder_logf(...)           ((void) 0)
#define decoder_log_bitbuffer(...)  ((void) 0)
#define decoder_logf_bitbuffer(...) ((void) 0)
#define decoder_log_bitrow(...)     ((void) 0)
#define decoder_logf_bitrow(...)    ((void) 0)

#endif /* INCLUDE_DECODER_H_ */
