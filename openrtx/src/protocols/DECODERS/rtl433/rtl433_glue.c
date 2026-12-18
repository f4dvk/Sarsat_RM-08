/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * rtl433_glue.c -- runs a selection of rtl_433 device decoders (the device
 * files next to this one, unmodified, GPL-2.0-or-later) on the frames voted
 * by the ISM plug-in, and turns their data_make() fields into result card
 * lines.
 *
 * The ISM plug-in slices and votes the repeats itself: a decoder gets a bit
 * buffer made of the voted frame repeated (the count it needs, measured with
 * the real rtl_433 on random frames, tests/decoders/rtl433), after the empty
 * rows of its sync pulses when it checks them. Only the decoders whose
 * modulation and timing (short / long gap or pulse) match the frame are
 * tried, the ones with the strongest integrity check first; decoders that
 * accept most random frames (no check) are not built in.
 */
#include <stdarg.h>
#include <math.h>
#include "decoder.h"
#include "protocols/DECODERS/rtl433.h"
#include "protocols/DECODERS/decoder.h"       /* dec_hash() for the FSK key */
#include "protocols/DECODERS/dec_mem.h"       /* work memory from the arena */

extern r_device const infactory, auriol_ahfl, auriol_4ld5661, solight_te44, bresser_3ch,
       rubicson, gt_wt_03, eurochron_efth800, tfa_30_3221, tfa_drop_303233, oregon_scientific_sl109h,
       vauno_en8822c, springfield, gt_wt_02, auriol_afw2a1, alectov1, s3318p, wec2103,
       tfa_twin_plus_303049, kw9015b, eurochron, tfa_pool_thermometer, rubicson_48659,
       lacrosse_tx141x, nexus, prologue, thermopro_tx2, companion_wtr001, auriol_hg02832,
       auriol_aft77b2, lacrossetx, kedsum, missil_ml0757, esperanza_ews;

/* FSK PCM devices (NRZ bitstream, the decoder finds its own preamble) */
extern r_device const bresser_5in1, bresser_6in1, bresser_7in1,
       lacrosse_tx34, lacrosse_tx35;

typedef struct
{
    r_device const *dev;
    uint8_t reps;        /* copies of the frame in the bit buffer        */
    uint8_t lead;        /* empty rows before (sync pulses it checks)    */
    uint8_t pre;         /* a 1-bit row before (a sync pulse)            */
    uint8_t minBits;     /* frame lengths given to it                    */
    uint8_t maxBits;
#ifdef RTL433_TEST
    const char *sym;
#endif
}
rtlDev_t;

#ifdef RTL433_TEST
#define DEV(d, r, l, p, a, b) { &d, r, l, p, a, b, #d }
#else
#define DEV(d, r, l, p, a, b) { &d, r, l, p, a, b }
#endif

/* strongest integrity check first: rate of random frames accepted by the
 * real rtl_433 (same length, same row layout), in the comment */
static const rtlDev_t devs[] =
{
    DEV(auriol_aft77b2,           12, 0, 0, 68, 68),   /* prefix + sum + LFSR */
    DEV(lacrossetx,               12, 0, 0, 44, 44),   /* prefix + parity + checksum */
    DEV(auriol_4ld5661,           12, 0, 0, 52, 52),   /* 0.05 % */
    DEV(solight_te44,             12, 0, 0, 37, 37),   /* 0.02 % */
    DEV(auriol_ahfl,              12, 0, 0, 42, 42),   /* 0.05 % */
    DEV(bresser_3ch,              12, 0, 0, 40, 42),   /* 0.06 % */
    DEV(rubicson,                 12, 0, 0, 36, 38),   /* 0.02 % */
    DEV(lacrosse_tx141x,          12, 0, 0, 40, 41),   /* 0.07 % (32-39 bits: no check) */
    DEV(tfa_drop_303233,          12, 0, 0, 66, 66),   /* low    */
    DEV(gt_wt_03,                 12, 0, 0, 41, 41),   /* 0.4 %  */
    DEV(eurochron_efth800,        12, 0, 0, 48, 49),   /* 0.4 %  */
    DEV(tfa_30_3221,              12, 0, 0, 40, 41),   /* 0.4 %  */
    DEV(rubicson_48659,           12, 0, 0, 32, 33),   /* 0.4 %  */
    DEV(auriol_hg02832,            1, 0, 1, 40, 40),   /* 0.6 %, sync row + 40 bits */
    DEV(auriol_afw2a1,            12, 0, 0, 36, 37),   /* 0.8 %  */
    DEV(oregon_scientific_sl109h, 12, 0, 0, 38, 38),   /* 1.3 %  */
    DEV(vauno_en8822c,            12, 0, 0, 42, 43),   /* 1.5 %  */
    DEV(springfield,              12, 0, 0, 36, 37),   /* 1.5 %  */
    DEV(gt_wt_02,                 12, 0, 0, 37, 39),   /* 1.7 %  */
    DEV(alectov1,                 12, 0, 0, 36, 36),   /* 3 %    */
    DEV(esperanza_ews,            12, 1, 0, 42, 42),   /* 6 %, 14 rows */
    DEV(missil_ml0757,             6, 1, 0, 40, 40),   /* 6 %    */
    DEV(kedsum,                    6, 5, 0, 42, 42),   /* 7 %, after 5 sync rows */
    DEV(infactory,                12, 0, 0, 40, 40),   /* 6 %, CRC-4 */
    DEV(s3318p,                   12, 0, 0, 42, 42),   /* 6 %    */
    DEV(wec2103,                   6, 0, 0, 42, 42),   /* 6 %, exactly 6 rows */
    DEV(tfa_twin_plus_303049,     12, 0, 0, 36, 36),   /* 6 %    */
    DEV(kw9015b,                  12, 0, 0, 36, 36),   /* 6 %    */
    DEV(eurochron,                12, 0, 0, 36, 36),   /* 6 %    */
    DEV(tfa_pool_thermometer,     12, 0, 0, 28, 28),   /* 6 %    */
    DEV(companion_wtr001,         12, 0, 0, 14, 14),   /* 6 %    */
    DEV(nexus,                    12, 0, 0, 36, 37),   /* 6 %    */
    DEV(prologue,                 12, 0, 0, 36, 37),   /* 12 %   */
    DEV(thermopro_tx2,            12, 0, 0, 36, 37),   /* 12 %   */
};
#define N_DEVS ((int) (sizeof(devs) / sizeof(devs[0])))

/* ---- data_make(): the fields of the message being output ---- */

#define RF_FIELDS 20

typedef struct
{
    const char *key;
    const char *fmt;
    uint8_t     type;
    int         vi;
    double      vd;
    char        vs[24];
}
rfField_t;

/* work memory, allocated for one frame or one FSK burst only; conf holds
 * the per-bit margin to the midline of the FSK slicer (the Chase repair
 * flips the weakest). A slice makes at most one bit per trace step, so
 * FSK_TRACE_MAX entries are enough. */
typedef struct
{
    bitbuffer_t bb;
    rfField_t   fld[RF_FIELDS];
    uint16_t    conf[FSK_TRACE_MAX];
}
rfWork_t;

static rfWork_t  *wk  = NULL;
static rfField_t *fld = NULL;
static int       nFld;
static int       nOut;
static bool      outOpen;          /* a frame is being decoded */

static data_t *vmake(const char *key, const char *pretty, va_list ap)
{
    (void) pretty;
    while(key != NULL)
    {
        int skip = 0;
        const char *fmt = NULL;
        data_type_t type = (data_type_t) va_arg(ap, int);
        for(;;)
        {
            if(type == DATA_COND)
            {
                skip |= !va_arg(ap, int);
                type = (data_type_t) va_arg(ap, int);
                continue;
            }
            if(type == DATA_FORMAT)
            {
                fmt  = va_arg(ap, const char *);
                type = (data_type_t) va_arg(ap, int);
                continue;
            }
            break;
        }

        rfField_t f;
        memset(&f, 0, sizeof(f));
        f.key  = key;
        f.fmt  = fmt;
        f.type = (uint8_t) type;
        switch(type)
        {
            case DATA_INT:    f.vi = va_arg(ap, int);    break;
            case DATA_DOUBLE: f.vd = va_arg(ap, double); break;
            case DATA_STRING:
            {
                const char *s = va_arg(ap, const char *);
                strncpy(f.vs, (s != NULL) ? s : "", sizeof(f.vs) - 1);
                break;
            }
            default:          (void) va_arg(ap, void *); skip = 1; break;
        }
        if(!skip && (fld != NULL) && (nFld < RF_FIELDS)) fld[nFld++] = f;

        key = va_arg(ap, const char *);
        if(key != NULL) pretty = va_arg(ap, const char *);
    }
    return (data_t *) fld;
}

data_t *data_make(const char *key, const char *pretty_key, ...)
{
    nFld = 0;
    va_list ap;
    va_start(ap, pretty_key);
    data_t *d = vmake(key, pretty_key, ap);
    va_end(ap);
    return d;
}

data_t *data_append(data_t *first, const char *key, const char *pretty_key, ...)
{
    (void) first;
    va_list ap;
    va_start(ap, pretty_key);
    data_t *d = vmake(key, pretty_key, ap);
    va_end(ap);
    return d;
}

void data_free(data_t *data)
{
    (void) data;
}

/* first message of the frame only: the frame is repeated in the buffer */
void decoder_output_data(r_device *decoder, data_t *data)
{
    (void) decoder;
    if(outOpen && (data != NULL)) nOut++;
}

/* ---- card lines ---- */

static const rfField_t *field(const char *key)
{
    for(int i = 0; i < nFld; i++)
        if(strcmp(fld[i].key, key) == 0) return &fld[i];
    return NULL;
}

static bool startsWith(const char *s, const char *p)
{
    return strncmp(s, p, strlen(p)) == 0;
}

static bool endsWith(const char *s, const char *p)
{
    size_t a = strlen(s), b = strlen(p);
    return (a >= b) && (strcmp(s + a - b, p) == 0);
}

static double num(const rfField_t *f)
{
    return (f->type == DATA_DOUBLE) ? f->vd : (double) f->vi;
}

/* fixed point without printf float support */
static void fmtNum(char *o, size_t n, double v, int dec)
{
    long p = 1;
    for(int i = 0; i < dec; i++) p *= 10;
    bool neg = (v < 0);
    if(neg) v = -v;
    long x = (long) (v * (double) p + 0.5);
    const char *sg = (neg && (x != 0)) ? "-" : "";
    if(dec == 0) snprintf(o, n, "%s%ld", sg, x);
    else         snprintf(o, n, "%s%ld.%0*ld", sg, x / p, dec, x % p);
}

/* decimals asked by the decoder's format ("%.02f C" -> 2), at most 2 */
static int fmtDecimals(const rfField_t *f, int def)
{
    if(f->fmt == NULL) return def;
    const char *d = strchr(f->fmt, '.');
    if(d == NULL) return def;
    int v = atoi(d + 1);
    return (v > 2) ? 2 : v;
}

static void value(const rfField_t *f, char *o, size_t n, int def)
{
    if(f->type == DATA_STRING)       snprintf(o, n, "%s", f->vs);
    else if(f->type == DATA_DOUBLE)  fmtNum(o, n, f->vd, fmtDecimals(f, def));
    else if((f->fmt != NULL) && (strchr(f->fmt, 'x') || strchr(f->fmt, 'X')))
        snprintf(o, n, f->fmt, f->vi);              /* hex formats only, no units */
    else                             snprintf(o, n, "%d", f->vi);
}

typedef struct
{
    char    tok[12][DECLOG_CHARS];
    int     n;
}
tokens_t;

static void tokAdd(tokens_t *t, const char *fmt, ...) __attribute__((format(printf, 2, 3)));
static void tokAdd(tokens_t *t, const char *fmt, ...)
{
    if(t->n >= 12) return;
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(t->tok[t->n], DECLOG_CHARS, fmt, ap);
    va_end(ap);
    t->n++;
}

/* Plausible values only: a frame of another sensor, or a burst of noise,
 * that passes a weak check gives wild values (seen with the real rtl_433 on
 * random frames: -178 C, 217 %, 735 m of rain): the next decoder is tried. */
static bool plausible(void)
{
    for(int i = 0; i < nFld; i++)
    {
        const rfField_t *f = &fld[i];
        if(f->type == DATA_STRING) continue;
        const char *k = f->key;
        double v = num(f);
        if(startsWith(k, "temperature"))
        {
            if(endsWith(k, "_F")) v = (v - 32.0) * 5.0 / 9.0;
            if((v < -40.0) || (v > 70.0)) return false;
        }
        else if(!strcmp(k, "humidity") || !strcmp(k, "moisture"))
        {
            if((v < 0.0) || (v > 100.0)) return false;
        }
        else if(startsWith(k, "rain_mm") || startsWith(k, "rain_in"))
        {
            if(startsWith(k, "rain_in")) v *= 25.4;
            if((v < 0.0) || (v > 20000.0)) return false;
        }
        else if(startsWith(k, "wind_") && !startsWith(k, "wind_dir"))
        {
            if(endsWith(k, "_m_s")) v *= 3.6;
            if((v < 0.0) || (v > 250.0)) return false;
        }
    }
    return true;
}

/* fields not shown: identity (title), raw duplicates, internal flags */
static bool hidden(const char *k)
{
    static const char *const skip[] =
    {
        "model", "id", "channel", "mic", "humidity", "battery_ok",
        "subtype", "status", "rain", "test", "flags",
    };
    if(startsWith(k, "temperature")) return true;
    for(unsigned i = 0; i < sizeof(skip) / sizeof(skip[0]); i++)
        if(!strcmp(k, skip[i])) return true;
    return false;
}

/* measurement tokens, in a fixed order: temperatures, humidity, battery,
 * the others as the decoder gives them */
static void buildTokens(tokens_t *t)
{
    char v[DECLOG_CHARS];
    for(int i = 0; i < nFld; i++)
    {
        const rfField_t *f = &fld[i];
        if(!startsWith(f->key, "temperature") || (f->type == DATA_STRING)) continue;
        double c = num(f);
        if(endsWith(f->key, "_F")) c = (c - 32.0) * 5.0 / 9.0;
        fmtNum(v, sizeof(v), c, 1);
        /* temperature_1_C -> "T1 21.5C" */
        const char *k = f->key + strlen("temperature");
        if((k[0] == '_') && (k[1] != 'C') && (k[1] != 'F') && (k[1] != '\0'))
        {
            char lab[8];
            int j = 0;
            for(k++; (*k != '\0') && (*k != '_') && (j < 6); k++) lab[j++] = *k;
            lab[j] = '\0';
            tokAdd(t, "T%s %sC", lab, v);
        }
        else
            tokAdd(t, "%sC", v);
    }
    const rfField_t *f;
    if((f = field("humidity")) != NULL)
    {
        fmtNum(v, sizeof(v), num(f), 0);
        tokAdd(t, "%s%%", v);
    }
    if((f = field("battery_ok")) != NULL)
    {
        if(f->type == DATA_DOUBLE)
        {
            fmtNum(v, sizeof(v), f->vd * 100.0, 0);
            tokAdd(t, "batt %s%%", v);
        }
        else
            tokAdd(t, "batt %s", f->vi ? "OK" : "LOW");
    }

    for(int i = 0; i < nFld; i++)
    {
        f = &fld[i];
        const char *k = f->key;
        if(hidden(k)) continue;
        if(!strcmp(k, "rain_mm"))             { fmtNum(v, sizeof(v), num(f), 1); tokAdd(t, "rain %smm", v); }
        else if(!strcmp(k, "rain_in"))        { fmtNum(v, sizeof(v), num(f) * 25.4, 1); tokAdd(t, "rain %smm", v); }
        else if(!strcmp(k, "rain_rate_mm_h")) { fmtNum(v, sizeof(v), num(f), 1); tokAdd(t, "%smm/h", v); }
        else if(!strcmp(k, "wind_avg_km_h"))  { fmtNum(v, sizeof(v), num(f), 1); tokAdd(t, "wind %skm/h", v); }
        else if(!strcmp(k, "wind_max_km_h"))  { fmtNum(v, sizeof(v), num(f), 1); tokAdd(t, "gust %skm/h", v); }
        else if(!strcmp(k, "wind_avg_m_s"))   { fmtNum(v, sizeof(v), num(f), 1); tokAdd(t, "wind %sm/s", v); }
        else if(!strcmp(k, "wind_max_m_s"))   { fmtNum(v, sizeof(v), num(f), 1); tokAdd(t, "gust %sm/s", v); }
        else if(!strcmp(k, "wind_dir_deg"))   { fmtNum(v, sizeof(v), num(f), 0); tokAdd(t, "dir %s", v); }
        else if(!strcmp(k, "pressure_hPa"))   { fmtNum(v, sizeof(v), num(f), 1); tokAdd(t, "%shPa", v); }
        else if(!strcmp(k, "moisture"))       { fmtNum(v, sizeof(v), num(f), 0); tokAdd(t, "soil %s%%", v); }
        else if(!strcmp(k, "battery_mV"))     { fmtNum(v, sizeof(v), num(f), 0); tokAdd(t, "%smV", v); }
        else
        {
            value(f, v, sizeof(v), 1);
            tokAdd(t, "%s %s", k, v);
        }
    }
}

static void addLines(declog_entry_t *e, tokens_t *t, int maxLines)
{
    char line[DECLOG_CHARS];
    int used = 0, k = 0;
    line[0] = '\0';
    for(int i = 0; i < t->n; i++)
    {
        int len = (int) strlen(t->tok[i]);
        if((k > 0) && (k + 2 + len > DECLOG_CHARS - 1))
        {
            if(used >= maxLines) return;
            declog_add(e, DL_INFO, "%s", line);
            used++;
            k = 0;
            line[0] = '\0';
        }
        k += snprintf(line + k, sizeof(line) - (size_t) k, "%s%s", (k > 0) ? "  " : "", t->tok[i]);
        if(k > DECLOG_CHARS - 1) k = DECLOG_CHARS - 1;
    }
    if((k > 0) && (used < maxLines)) declog_add(e, DL_INFO, "%s", line);
}

static void output(declog_entry_t *e, char *mic, size_t micLen)
{
    const rfField_t *f;
    char model[DECLOG_CHARS], id[DECLOG_CHARS] = "", ch[DECLOG_CHARS] = "";
    snprintf(model, sizeof(model), "%s", ((f = field("model")) != NULL) ? f->vs : "rtl_433");
    if((f = field("id")) != NULL) value(f, id, sizeof(id), 0);
    if((f = field("channel")) != NULL) value(f, ch, sizeof(ch), 0);

    /* title: the model and the channel (the card title font shows about
     * 17 glyphs), the id first on the value lines */
    tokens_t t;
    t.n = 0;
    char title[64];
    snprintf(title, sizeof(title), "%s%s%s", model, ch[0] ? " ch" : "", ch);
    if(strlen(title) <= 17)
        declog_add(e, DL_TITLE, "%s", title);
    else
    {
        declog_add(e, DL_TITLE, "%s", model);
        if(ch[0]) tokAdd(&t, "ch%s", ch);
    }
    if(id[0]) tokAdd(&t, "id %s", id);
    buildTokens(&t);
    addLines(e, &t, 3);

    if(mic != NULL)
        snprintf(mic, micLen, "%s", ((f = field("mic")) != NULL) ? f->vs : "");
}

/* ---- dispatch ---- */

static bool near(uint32_t meas, float nom, float lowF, float highF, float tol)
{
    float m = (float) meas;
    if((tol > 0.0f) && (m >= nom - tol) && (m <= nom + tol)) return true;
    return (m >= nom * lowF - 100.0f) && (m <= nom * highF + 100.0f);
}

static bool timingOk(r_device const *d, bool pwm, uint32_t lo, uint32_t hi)
{
    if((d->short_width <= 0.0f) || (d->long_width <= 0.0f)) return false;
    if(pwm)     /* the envelope detector shortens the pulses */
        return near(lo, d->short_width, 0.35f, 1.5f, 0.0f) &&
               near(hi, d->long_width, 0.6f, 1.4f, 0.0f);
    return near(lo, d->short_width, 0.65f, 1.4f, d->tolerance) &&
           near(hi, d->long_width, 0.7f, 1.35f, d->tolerance);
}

static bool runOne(int i, const uint8_t *bytes, int n, int reps)
{
    const rtlDev_t *t = &devs[i];
    bitbuffer_t *bbuf = &wk->bb;
    bitbuffer_clear(bbuf);
    for(int r = 0; r < t->lead; r++) bitbuffer_add_row(bbuf);
    if(t->pre)
    {
        if(t->lead > 0) bitbuffer_add_row(bbuf);
        bitbuffer_add_bit(bbuf, 0);
    }
    for(int r = 0; r < reps; r++)
    {
        if((r > 0) || (t->lead > 0) || t->pre) bitbuffer_add_row(bbuf);
        for(int b = 0; b < n; b++) bitbuffer_add_bit(bbuf, (bytes[b / 8] >> (7 - (b % 8))) & 1);
    }

    /* a RAM copy: the decoders get a writable r_device */
    r_device dev = *t->dev;
    dev.verbose = 0;
    nFld = 0;
    nOut = 0;
    outOpen = true;
    int ret = dev.decode_fn(&dev, bbuf);
    outOpen = false;
    return (ret > 0) && (nOut > 0) && (nFld > 0);
}

/*
 * Work memory from the decoder arena, not malloc: on the RD-55 a failing
 * malloc reboots (heap overflow report), while dec_alloc just returns NULL
 * and the burst is dropped. Freed before the callback returns, so the
 * arena stack stays in order.
 */
static bool allocBuf(void)
{
    if(wk == NULL) wk = (rfWork_t *) dec_alloc(sizeof(rfWork_t));
    fld = (wk != NULL) ? wk->fld : NULL;
    return wk != NULL;
}

static void freeBuf(void)
{
    dec_free(wk);
    wk   = NULL;
    fld  = NULL;
    nFld = 0;
}

bool rtl433_decode(const uint8_t *bits, int n, bool pwm, uint32_t lo, uint32_t hi,
                   declog_entry_t *e, char *mic, size_t micLen)
{
    if((n <= 0) || (n > 96) || !allocBuf()) return false;

    /* rtl_433 bit order: PWM short pulse = 1 (the ISM slicer gives long = 1) */
    uint8_t bytes[BITBUF_COLS];
    memset(bytes, 0, sizeof(bytes));
    for(int b = 0; b < n; b++)
    {
        uint8_t v = bits[b] & 1;
        if(pwm) v ^= 1;
        bytes[b / 8] |= (uint8_t) (v << (7 - (b % 8)));
    }

    bool ok = false;
    for(int i = 0; (i < N_DEVS) && !ok; i++)
    {
        const rtlDev_t *t = &devs[i];
        unsigned mod = t->dev->modulation;
        if(pwm != (mod == OOK_PULSE_PWM)) continue;
        if((n < t->minBits) || (n > t->maxBits)) continue;
        if(!timingOk(t->dev, pwm, lo, hi)) continue;
        if(runOne(i, bytes, n, t->reps) && plausible())
        {
            output(e, mic, micLen);
            ok = true;
        }
    }
    freeBuf();
    return ok;
}

/* ---- FSK: NRZ bitstream devices ---- */

/*
 * The frame arrives as one burst of discriminator runs; each device's bit
 * width quantises them into a single bitbuffer row holding the preamble and
 * the payload (the decoders search their sync word in the row). Strongest
 * integrity check first. minBits keeps obviously short bursts away.
 */
typedef struct
{
    r_device const *dev;
    uint16_t        minBits;
#ifdef RTL433_TEST
    const char     *sym;
#endif
}
rtlFsk_t;

#ifdef RTL433_TEST
#define FSKDEV(d, b) { &d, b, #d }
#else
#define FSKDEV(d, b) { &d, b }
#endif

static const rtlFsk_t fskDevs[] =
{
    FSKDEV(bresser_7in1,  160),      /* 124 us/bit, digest + checksum  */
    FSKDEV(bresser_6in1,  140),      /* 124 us/bit, digest + checksum  */
    FSKDEV(bresser_5in1,  200),      /* 124 us/bit, inverted copy + sum */
    FSKDEV(lacrosse_tx35,  50),      /* 55 us/bit, CRC-8               */
    FSKDEV(lacrosse_tx34,  50),      /* 58 us/bit, CRC-8               */
};
#define N_FSK ((int) (sizeof(fskDevs) / sizeof(fskDevs[0])))

/* per-bit decision statistics shared by the slices of one burst */
typedef struct
{
    float midR, sdR;        /* raw trace: between-level midline, spread   */
    float midH, sdH;        /* hiss trace: same                           */
    float sgn;              /* +1 when the tone side is raw-high          */
}
fskStat_t;

/*
 * Integrate-and-dump slicing of the two traces: the mean over each bit
 * window against the midline, quiet = the tone = 1 (pol inverts). The bit
 * windows tile the trace, so the sums are made walking it once; no prefix
 * sums, their 16 KB did not fit the RD-55 arena.
 */
static int fskSlice(const fsk_packet_t *pk, const fskStat_t *st, float w,
                    float phase, int pol, bitbuffer_t *bb, uint16_t *conf)
{
    bitbuffer_clear(bb);
    int bits = 0;
    float pos = phase;
    while(((int)(pos + w) <= pk->n) && (bits < FSK_TRACE_MAX) &&
          (bits < BITBUF_MAX_ROW_BITS - 8))
    {
        int a = (int) pos, b = (int)(pos + w);
        uint32_t sR = 0, sH = 0;
        for(int j = a; j < b; j++)
        {
            sR += pk->trace[j];
            sH += pk->hiss[j];
        }
        float den = (float)(b - a);
        float mR = (float) sR / den;
        float mH = (float) sH / den;
        /* combined score: the tone's DC offset and the hiss collapse are
         * independent witnesses; both count, scaled by their spreads */
        float z = st->sgn * (mR - st->midR) / st->sdR +
                  (st->midH - mH) / st->sdH;
        int bit = (z > 0.0f) ? 1 : 0;
        float c = z < 0.0f ? -z : z;
        conf[bits] = (c >= 255.0f) ? 65535 : (uint16_t)(c * 256.0f);
        bitbuffer_add_bit(bb, (uint8_t)(bit ^ pol));
        bits++;
        pos += w;
    }
    return bits;
}

static void flipBit(bitbuffer_t *bb, int i)
{
    bb->bb[0][i / 8] ^= (uint8_t)(0x80 >> (i % 8));
}

/* one decode attempt on the current bit buffer */
static bool tryDev(r_device const *rdev)
{
    r_device dev = *rdev;
    dev.verbose = 0;
    nFld = 0;
    nOut = 0;
    outOpen = true;
    int ret = dev.decode_fn(&dev, &wk->bb);
    outOpen = false;
    return (ret > 0) && (nOut > 0) && (nFld > 0) && plausible();
}

#define FSK_CHASE 8     /* weakest bits retried on a failed checksum */

bool rtl433_decodeFsk(const fsk_packet_t *pk,
                      declog_entry_t *e, char *mic, size_t micLen)
{
    int n = pk->n;
    if((n < 64) || (n > FSK_TRACE_MAX) || !allocBuf()) return false;

    /* one 2-means pass on each trace: level means and spreads. The hiss
     * trace splits tone (quiet) from the other tone (hiss); the raw trace
     * splits the tone's DC level from the centred noise. */
    fskStat_t st;
    uint32_t  totR = 0, totH = 0;
    for(int i = 0; i < n; i++)
    {
        totR += pk->trace[i];
        totH += pk->hiss[i];
    }
    float meanR = (float) totR / (float) n;
    float meanH = (float) totH / (float) n;
    double sR[2] = {0, 0}, qR[2] = {0, 0}, sH[2] = {0, 0}, qH[2] = {0, 0};
    int cR[2] = {0, 0}, cH[2] = {0, 0};
    /* the hiss trace also says which raw side is the tone */
    double rawHissLo = 0, rawHissHi = 0;
    for(int i = 0; i < n; i++)
    {
        int ir = (pk->trace[i] >= meanR) ? 1 : 0;
        int ih = (pk->hiss[i] >= meanH) ? 1 : 0;
        sR[ir] += pk->trace[i]; qR[ir] += (double) pk->trace[i] * pk->trace[i]; cR[ir]++;
        sH[ih] += pk->hiss[i];  qH[ih] += (double) pk->hiss[i] * pk->hiss[i];  cH[ih]++;
        if(ih) rawHissHi += pk->trace[i]; else rawHissLo += pk->trace[i];
    }
    if((cR[0] < 8) || (cR[1] < 8) || (cH[0] < 8) || (cH[1] < 8))
    { freeBuf(); return false; }
    float mR0 = (float)(sR[0] / cR[0]), mR1 = (float)(sR[1] / cR[1]);
    float mH0 = (float)(sH[0] / cH[0]), mH1 = (float)(sH[1] / cH[1]);
    float vR = (float)((qR[0] / cR[0] - (double) mR0 * mR0 +
                        qR[1] / cR[1] - (double) mR1 * mR1) * 0.5);
    float vH = (float)((qH[0] / cH[0] - (double) mH0 * mH0 +
                        qH[1] / cH[1] - (double) mH1 * mH1) * 0.5);
    st.midR = (mR0 + mR1) * 0.5f;
    st.midH = (mH0 + mH1) * 0.5f;
    st.sdR  = sqrtf((vR > 1.0f) ? vR : 1.0f);
    st.sdH  = sqrtf((vH > 1.0f) ? vH : 1.0f);
    /* contrast: each discriminant must separate by at least ~1.5 spreads */
    if(((mR1 - mR0) < st.sdR) && ((mH1 - mH0) < 2.0f * st.sdH))
    { freeBuf(); return false; }
    /* which raw side is the tone: the one seen while the hiss is low */
    float rawQuiet = (float)(rawHissLo / (double) cH[0]);
    st.sgn = (rawQuiet >= st.midR) ? 1.0f : -1.0f;

    bool ok = false;
    for(int i = 0; (i < N_FSK) && !ok; i++)
    {
        const rtlFsk_t *t = &fskDevs[i];
        float w = t->dev->short_width / pk->us_per_step;
        if(w < 1.0f) continue;
        for(int ph = 0; (ph < 6) && !ok; ph++)
        {
        for(int pol = 0; (pol < 2) && !ok; pol++)
        {
            int bits = fskSlice(pk, &st, w, (float) ph * w / 6.0f, pol,
                                &wk->bb, wk->conf);
            if(bits < (int) t->minBits) continue;

            bool hit = tryDev(t->dev);
            if(!hit)
            {
                /* Chase pass: the FSK_CHASE least confident bits, flipped
                 * one by one, often repair the one or two noise-stricken
                 * bits of an otherwise clean frame */
                int wkst[FSK_CHASE];
                int nw = 0;
                for(int b = 0; b < bits; b++)
                {
                    int j = nw;
                    if(nw < FSK_CHASE) nw++;
                    else if(wk->conf[b] >= wk->conf[wkst[FSK_CHASE - 1]])
                        continue;
                    else j = FSK_CHASE - 1;
                    while((j > 0) && (wk->conf[b] < wk->conf[wkst[j - 1]]))
                    {
                        wkst[j] = wkst[j - 1];
                        j--;
                    }
                    wkst[j] = b;
                }
                for(int a = 0; (a < nw) && !hit; a++)
                {
                    flipBit(&wk->bb, wkst[a]);
                    hit = tryDev(t->dev);
                    if(!hit) flipBit(&wk->bb, wkst[a]);
                }
            }
            if(hit)
            {
                /* key on the decoded fields: stable across the timing
                 * jitter of the slicer, so a repeated reading counts x2 */
                uint32_t h = (uint32_t) i;
                for(int k = 0; k < nFld; k++)
                {
                    h = dec_hash(fld[k].key, strlen(fld[k].key), h);
                    h = dec_hash(&fld[k].vi, sizeof(fld[k].vi), h);
                    h = dec_hash(&fld[k].vd, sizeof(fld[k].vd), h);
                    h = dec_hash(fld[k].vs, strlen(fld[k].vs), h);
                }
                declog_init(e, h);
                output(e, mic, micLen);
                ok = true;
            }
        }
        }
    }
    freeBuf();
    return ok;
}

#ifdef RTL433_TEST
#include <stdio.h>

bool rtl433_testFsk(const fsk_packet_t *pk)
{
    declog_entry_t e;
    memset(&e, 0, sizeof(e));
    char mic[16] = "";
    bool ok = rtl433_decodeFsk(pk, &e, mic, sizeof(mic));
    if(ok)
    {
        for(int k = 0; k < e.nlines; k++) printf("  | %s\n", e.line[k]);
        printf("  | mic %s\n", mic);
    }
    return ok;
}


int rtl433_count(void)
{
    return N_DEVS;
}

const char *rtl433_name(int i)
{
    return devs[i].dev->name;
}

const char *rtl433_sym(int i)
{
    return devs[i].sym;
}

bool rtl433_testOne(int i, const uint8_t *bytes, int n, int reps)
{
    if(!allocBuf()) return false;
    bool ok = runOne(i, bytes, n, (reps > 0) ? reps : devs[i].reps);
    if(ok)
    {
        for(int k = 0; k < nFld; k++)
        {
            const rfField_t *f = &fld[k];
            if(f->type == DATA_INT)         printf("%s=%d;", f->key, f->vi);
            else if(f->type == DATA_DOUBLE) printf("%s=%.3f;", f->key, f->vd);
            else                            printf("%s=%s;", f->key, f->vs);
        }
        printf("\n");
        declog_entry_t e;
        memset(&e, 0, sizeof(e));
        char mic[16];
        output(&e, mic, sizeof(mic));
        for(int k = 0; k < e.nlines; k++) printf("  | %s\n", e.line[k]);
        printf("  | mic %s%s\n", mic, plausible() ? "" : "  IMPLAUSIBLE (not shown)");
    }
    freeBuf();
    return ok;
}
#endif
