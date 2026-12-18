/*
 * SPDX-FileCopyrightText: Copyright 2026 Sarsat_DM-1701 contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

/*
 * AMBE+2 codec access and the "parrot" test, see ambe.h.
 *
 * The call sequence is the one of the official DM-1701 firmware V02.06,
 * checked offline under emulation (2026-11-11): 598 frames bit exact, the
 * same output after relocating the codec to AMBE_AREA, air bits decoded by
 * the DSD/mbelib layout, callee-saved registers preserved (plain AAPCS).
 *   init   encInit(enc, 1, 1)  auxInit(aux1, 1)  decInit(dec, 1)
 *          auxInit(aux2, 1)    encSet1(enc)      encSet2(enc, 0x80, -20)
 *          decSet(dec, 0x80, -20)
 *   encode enc(bits, 0, pcm, 80, 0x1840, 0, 0x2000, enc)        first 10 ms
 *          enc(bits, 0, pcm + 80, 80, 0x0800, 1, 0x2000, enc) second 10 ms
 *          ecc(bits, bits, 0, aux1)                     49 -> 72 bits
 *   decode st = fecDec(bits, 0, bits, 1, 0, aux2)       72 -> 49 bits
 *          dec(pcm, 80, bits, 0, st, 0, dec)  dec(pcm + 80, 80, bits, 0, st, 1, dec)
 * Bits are int16_t, one per element.
 */

#include "protocols/DMR/ambe.h"
#include <stdlib.h>
#include <string.h>
#include <pthread.h>
#include "core/audio_path.h"
#include "core/audio_stream.h"
#include "core/dsp.h"
#include "core/threads.h"
#include "core/memory_profiling.h"
#if defined(PLATFORM_DM1701) || defined(PLATFORM_MDUV3x0)
#include <malloc.h>
#include "drivers/audio/c6000_i2s.h"
void    audio_c6000Write(uint8_t reg, uint8_t val);
uint8_t audio_c6000Read(uint8_t reg);
void    c6000_write06(uint8_t val, uint8_t mask);
uint8_t c6000_read06(void);
void    audio_c6000InputGain(int8_t dB);
uint8_t audio_getDacReg(void);
int8_t  audio_rxInputGain(void);
extern volatile uint8_t c6000_e2Mic;
#endif
#include "core/state.h"
#include "interfaces/delays.h"
#include "hwconfig.h"

#if defined(PLATFORM_DM1701) || defined(PLATFORM_MDUV3x0)
#define AMBE_HW 1
#else
#define AMBE_HW 0
#endif

#ifndef CONFIG_MIC_OVERSAMPLE
#define CONFIG_MIC_OVERSAMPLE 1
#endif

/* ------------------------------------------------------------------------
 * Codec area
 * --------------------------------------------------------------------- */

typedef void    (*fnEnc)(int16_t *, int32_t, int16_t *, int32_t, int32_t,
                         int32_t, int32_t, void *);
typedef int32_t (*fnDec)(int16_t *, int32_t, int16_t *, int32_t, int32_t,
                         int32_t, void *);
typedef int32_t (*fnInit3)(void *, int32_t, int32_t);
typedef int32_t (*fnInit2)(void *, int32_t);
typedef int32_t (*fnSet10)(void *, int32_t, int32_t, int32_t, int32_t, int32_t,
                          int32_t, int32_t, int32_t, int32_t, int32_t);
typedef int32_t (*fnEcc)(int16_t *, int16_t *, int32_t, void *);
typedef int32_t (*fnFec)(int16_t *, int32_t, int16_t *, int32_t, int32_t, void *);

#define FN(type, addr) ((type) (uintptr_t) (addr))

#if AMBE_HW
/* CRC-32 as zlib, nibble table */
static uint32_t crc32(const uint8_t *p, uint32_t n)
{
    static const uint32_t t[16] =
    {
        0x00000000, 0x1DB71064, 0x3B6E20C8, 0x26D930AC,
        0x76DC4190, 0x6B6B51F4, 0x4DB26158, 0x5005713C,
        0xEDB88320, 0xF00F9344, 0xD6D6A3E8, 0xCB61B38C,
        0x9B64C2B0, 0x86D3D2D4, 0xA00AE278, 0xBDBDF21C
    };
    uint32_t c = 0xFFFFFFFFu;
    while(n--)
    {
        c ^= *p++;
        c = (c >> 4) ^ t[c & 15];
        c = (c >> 4) ^ t[c & 15];
    }
    return ~c;
}

static int8_t areaStatus = 2;           /* 2 = not checked yet */
#endif

int ambe_status(void)
{
#if AMBE_HW
    if(areaStatus != 2) return areaStatus;

    const ambeHeader_t *h = (const ambeHeader_t *) AMBE_AREA;
    if(h->magic != AMBE_MAGIC)
    {
        areaStatus = AMBE_ABSENT;
        return areaStatus;
    }

    bool ok = (h->version == AMBE_HDR_VERSION) &&
              (h->start >= AMBE_AREA + sizeof(ambeHeader_t)) &&
              (h->size > 0) && (h->start + h->size <= AMBE_AREA_END) &&
              (h->encStateSize >= 64) && (h->encStateSize <= 0x4000) &&
              (h->decStateSize >= 64) && (h->decStateSize <= 0x4000) &&
              (h->auxStateSize >= 16) && (h->auxStateSize <= 0x400);

    /* every entry point must be thumb code inside the checked area */
    const uint32_t *e = &h->enc;
    for(int i = 0; ok && (i < 10); i++)
    {
        uint32_t a = e[i] & ~1u;
        ok = ((e[i] & 1u) != 0) && (a >= h->start) && (a < h->start + h->size);
    }

    if(ok) ok = (crc32((const uint8_t *) h->start, h->size) == h->crc);
    areaStatus = ok ? AMBE_OK : AMBE_BAD;
    return areaStatus;
#else
    return AMBE_ABSENT;
#endif
}

uint32_t ambe_areaWord(uint32_t offset)
{
#if AMBE_HW
    return *((const volatile uint32_t *) (AMBE_AREA + (offset & ~3u)));
#else
    (void) offset;
    return 0;
#endif
}

const char *ambe_source(void)
{
#if AMBE_HW
    if(ambe_status() != AMBE_OK) return "";
    static char name[sizeof(((ambeHeader_t *) 0)->source) + 1];
    memcpy(name, ((const ambeHeader_t *) AMBE_AREA)->source, sizeof(name) - 1);
    name[sizeof(name) - 1] = '\0';
    return name;
#else
    return "";
#endif
}

/* ------------------------------------------------------------------------
 * Encoder / decoder
 * --------------------------------------------------------------------- */

typedef struct
{
    void    *enc;
    void    *dec;
    void    *aux1;          /* FEC encoder state */
    void    *aux2;          /* FEC decoder state */
    int16_t  bits[72];
    int16_t  rbits[72];
    int16_t  pcm[AMBE_FRAME_PCM];
}
ambeCtx_t;

static ambeCtx_t *ctx = NULL;

static void *zalloc(uint32_t size)
{
    return calloc(1, (size + 7u) & ~7u);
}

void ambe_close(void)
{
    if(ctx == NULL) return;
    free(ctx->enc);
    free(ctx->dec);
    free(ctx->aux1);
    free(ctx->aux2);
    free(ctx);
    ctx = NULL;
}

bool ambe_open(void)
{
    if(ctx != NULL) return true;
    if(ambe_status() != AMBE_OK) return false;

    const ambeHeader_t *h = (const ambeHeader_t *) AMBE_AREA;
    ctx = (ambeCtx_t *) zalloc(sizeof(ambeCtx_t));
    if(ctx == NULL) return false;
    ctx->enc  = zalloc(h->encStateSize);
    ctx->dec  = zalloc(h->decStateSize);
    ctx->aux1 = zalloc(h->auxStateSize);
    ctx->aux2 = zalloc(h->auxStateSize);
    if((ctx->enc == NULL) || (ctx->dec == NULL) ||
       (ctx->aux1 == NULL) || (ctx->aux2 == NULL))
    {
        ambe_close();
        return false;
    }

    FN(fnInit3, h->encInit)(ctx->enc, 1, 1);
    FN(fnInit2, h->auxInit)(ctx->aux1, 1);
    FN(fnInit2, h->decInit)(ctx->dec, 1);
    FN(fnInit2, h->auxInit)(ctx->aux2, 1);
    /* the ten values of the official firmware (0x0806B734, read from its RAM
     * copies at 0x2000DC7C..DC8E): thresholds and coefficients of the
     * encoder. Without them the call took whatever was in the registers and
     * on the stack (no audible effect under emulation, but undefined). */
    FN(fnSet10, h->encSet1)(ctx->enc, -22, 20, -10, -40, 0x4000, 0xCCC, 0xCCC,
                            0x51E, 10, 20);
    FN(fnInit3, h->encSet2)(ctx->enc, 0x80, -20);
    FN(fnInit3, h->decSet)(ctx->dec, 0x80, -20);
    return true;
}

void ambe_encode(const int16_t pcm[AMBE_FRAME_PCM], uint8_t air[AMBE_FRAME_BYTES])
{
    memset(air, 0, AMBE_FRAME_BYTES);
    if(ctx == NULL) return;

    const ambeHeader_t *h = (const ambeHeader_t *) AMBE_AREA;
    memcpy(ctx->pcm, pcm, sizeof(ctx->pcm));        /* the codec gets a copy */
    memset(ctx->bits, 0, sizeof(ctx->bits));
    FN(fnEnc, h->enc)(ctx->bits, 0, ctx->pcm,      80, 0x1840, 0, 0x2000, ctx->enc);
    FN(fnEnc, h->enc)(ctx->bits, 0, ctx->pcm + 80, 80, 0x0800, 1, 0x2000, ctx->enc);
    FN(fnEcc, h->ecc)(ctx->bits, ctx->bits, 0, ctx->aux1);

    for(int i = 0; i < 72; i++)
    {
        if(ctx->bits[i] & 1) air[i >> 3] |= (uint8_t) (0x80u >> (i & 7));
    }
}

int ambe_decode(const uint8_t air[AMBE_FRAME_BYTES], int16_t pcm[AMBE_FRAME_PCM])
{
    if(ctx == NULL)
    {
        memset(pcm, 0, AMBE_FRAME_PCM * sizeof(int16_t));
        return 0xC;
    }

    const ambeHeader_t *h = (const ambeHeader_t *) AMBE_AREA;
    for(int i = 0; i < 72; i++)
        ctx->rbits[i] = (int16_t) ((air[i >> 3] >> (7 - (i & 7))) & 1);

    int32_t st = (int16_t) FN(fnFec, h->fecDec)(ctx->rbits, 0, ctx->rbits, 1, 0, ctx->aux2);
    FN(fnDec, h->dec)(pcm,      80, ctx->rbits, 0, st, 0, ctx->dec);
    FN(fnDec, h->dec)(pcm + 80, 80, ctx->rbits, 0, st, 1, ctx->dec);
    return (int) st;
}

void ambe_decodeLost(int16_t pcm[AMBE_FRAME_PCM])
{
    if(ctx == NULL)
    {
        memset(pcm, 0, AMBE_FRAME_PCM * sizeof(int16_t));
        return;
    }

    /* the previous frame bits again, flagged uncorrectable: the decoder
     * repeats then fades the speech instead of a hole */
    const ambeHeader_t *h = (const ambeHeader_t *) AMBE_AREA;
    FN(fnDec, h->dec)(pcm,      80, ctx->rbits, 0, 0xC, 0, ctx->dec);
    FN(fnDec, h->dec)(pcm + 80, 80, ctx->rbits, 0, 0xC, 1, ctx->dec);
}

/* ------------------------------------------------------------------------
 * Parrot test: microphone -> encoder -> frames in RAM -> decoder -> speaker,
 * or RAW: microphone -> samples in RAM -> speaker (no codec), to tell the
 * microphone chain from the codec.
 * --------------------------------------------------------------------- */

#define PAR_MAXFR   500                 /* 10 s of AMBE frames (4.5 KB)  */
#define RAW_MAXFR   150                 /* 3 s of mu-law samples (24 KB) */

/*
 * Heap left to the rest of the firmware during the test. The heap is ~88 KB
 * (128 KB RAM minus the 40 KB framebuffer) shared by the thread stacks and
 * every buffer; the first RAW test took 40 KB in one go and the radio
 * rebooted (2026-11-12, an allocation elsewhere failed). RAW now sizes its
 * buffer to what is free above this margin.
 */
#define HEAP_MARGIN 20000u
#define PAR_STACK   7168                /* codec ~3.8 KB + our frames    */
#define MIC_HALF    (AMBE_FRAME_PCM * CONFIG_MIC_OVERSAMPLE)

/* Read by the backlight PWM interrupt: while the microphone is sampled the
 * backlight stays steady, its 1 kHz switching was heard in the FM TX audio
 * (2026-11-11) and is picked up by the microphone input as well. */
volatile bool ambe_micActive = false;

static const uint16_t gains[] = {1, 2, 4, 8, 16, 32, 64, 128};
#define NGAINS (sizeof(gains) / sizeof(gains[0]))

static volatile uint8_t  pState  = PARROT_IDLE;
static volatile uint8_t  pMode   = PARROT_AMBE;
static volatile bool     pNext   = false;  /* REC -> PLAY */
static volatile bool     pAbort  = false;
static volatile uint16_t pN, pPos, pPeak, pRms, pFloor, pMax, pEncUs, pDecUs, pBad;
static volatile uint16_t pAdcDc;
static volatile uint16_t pHeapKb;
static volatile uint16_t pRawMax  = RAW_MAXFR;
static volatile uint8_t  pSrc     = PARROT_SRC_I2S;
static volatile uint8_t  pE0      = PARROT_ROUTE_ATX;
static volatile uint8_t  pChan    = 0;       /* I2S channel used, 0 L 1 R    */
static volatile uint16_t pRmsL, pRmsR, pRate, pLost;
static volatile int8_t   pMicDb   = 0;
static volatile uint8_t  pGain   = 0;      /* x1 for the I2S codec samples */
static const char       *pErr    = "";
static pthread_t         pThr;
static bool              pJoin   = false;

uint16_t ambe_parrotGainValue(uint8_t i)
{
    return gains[(i < NGAINS) ? i : NGAINS - 1];
}

#if AMBE_HW
static inline uint32_t cycles(void)
{
    return DWT->CYCCNT;
}

static void cyclesInit(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL        |= DWT_CTRL_CYCCNTENA_Msk;
}

static uint16_t meanUs(uint64_t cyc, uint32_t n)
{
    uint32_t mhz = SystemCoreClock / 1000000u;
    if((n == 0) || (mhz == 0)) return 0;
    uint64_t us = cyc / n / mhz;
    return (uint16_t) ((us > 65535u) ? 65535u : us);
}

static uint16_t isqrt(uint32_t v)
{
    uint32_t r = 0, b = 1u << 30;
    while(b > v) b >>= 2;
    while(b != 0)
    {
        if(v >= r + b) { v -= r + b; r = (r >> 1) + b; }
        else           { r >>= 1; }
        b >>= 2;
    }
    return (uint16_t) r;
}

/* G.711 mu-law: RAW keeps 8 bits per sample (telephone quality is enough
 * to hear the noise and the level of the microphone chain) */
static uint8_t ulawEnc(int16_t x)
{
    int32_t  v    = x;
    uint8_t  sign = 0;
    if(v < 0) { v = -v; sign = 0x80; }
    if(v > 32635) v = 32635;
    v += 0x84;
    uint8_t exp = 7;
    for(int32_t m = 0x4000; ((v & m) == 0) && (exp > 0); m >>= 1) exp--;
    uint8_t man = (uint8_t) ((v >> (exp + 3)) & 0x0F);
    return (uint8_t) ~(sign | (exp << 4) | man);
}

static int16_t ulawDec(uint8_t u)
{
    u = (uint8_t) ~u;
    int32_t t = ((u & 0x0F) << 3) + 0x84;
    t <<= (u & 0x70) >> 4;
    return (int16_t) ((u & 0x80) ? (0x84 - t) : (t - 0x84));
}

/* HR_C6000 back to its receive setting after the recording */
static uint8_t old10 = 0x80, old06 = 0x20, old22 = 0x06;

static void codecRestore(uint8_t oldE0)
{
    if(pE0 == PARROT_ROUTE_ATX) audio_c6000Write(0x60, 0x00);   /* stop analog TX */
    if(pE0 == PARROT_ROUTE_DMR)
    {
        audio_c6000Write(0x22, old22);
        c6000_write06(old06, 0xFF);
        audio_c6000Write(0x10, old10);
    }
    if(pE0 == PARROT_ROUTE_V86) audio_c6000Write(0x22, old22);
    audio_c6000Write(0xE0, oldE0);
    c6000_e2Mic = 0;
    audio_c6000Write(0xE2, (audio_getDacReg() != 0) ? 0x02 : 0x00);
    audio_c6000InputGain(audio_rxInputGain());
}

/* free heap: never given to malloc yet + free chunks kept by malloc */
static uint32_t heapFree(void)
{
    struct mallinfo mi = mallinfo();
    return getCurrentFreeHeap() + (uint32_t) mi.fordblks;
}

static void *parrotThread(void *arg)
{
    (void) arg;
    const bool       raw  = (pMode == PARROT_RAW);
    uint16_t         maxF = raw ? RAW_MAXFR : PAR_MAXFR;
    const char      *err  = NULL;
    stream_sample_t *adc  = NULL;
    uint8_t         *rec  = NULL;
    uint8_t         *pcmR = NULL;
    pathId           ip   = -1;
    pathId           op   = -1;
    uint64_t         cyc  = 0;
    streamId         is   = -1;
    streamId         os   = -1;
    stream_sample_t *obuf = NULL;
    struct dcBlock         dcb;
    struct decimatorState  dm;
    bool             i2sOn = false;
    bool             e0Set = false;
    uint8_t          oldE0 = 0xC9;

    cyclesInit();
    pHeapKb = (uint16_t) (heapFree() / 1024u);

    /* AMBE needs ~18 KB here (states 8 KB, frames 4.5 KB, ADC 5 KB) */
    const bool     i2s      = (pSrc == PARROT_SRC_I2S);
    const uint32_t adcBytes = i2s ? 2 * AMBE_FRAME_PCM * sizeof(stream_sample_t)
                                  : 2 * MIC_HALF * sizeof(stream_sample_t);
    if(heapFree() < HEAP_MARGIN + adcBytes + (raw ? 25u * AMBE_FRAME_PCM : 13000u))
    {
        err = "not enough RAM";
        goto out;
    }

    if(!raw && !ambe_open())
    {
        err = "no memory (codec)";
        goto out;
    }

    /* also the playback buffer (2 x 160 samples) */
    adc = (stream_sample_t *) malloc(adcBytes);
    if(raw)
    {
        uint32_t room = heapFree();
        room = (room > HEAP_MARGIN) ? room - HEAP_MARGIN : 0;
        uint32_t fr = room / AMBE_FRAME_PCM;
        if(fr < maxF) maxF = (uint16_t) fr;
        pRawMax = maxF;
        if(maxF >= 25) pcmR = (uint8_t *) malloc((size_t) maxF * AMBE_FRAME_PCM);
    }
    else
    {
        rec = (uint8_t *) malloc(PAR_MAXFR * AMBE_FRAME_BYTES);
    }
    if(((pcmR == NULL) && (rec == NULL)) || (adc == NULL))
    {
        err = "no memory";
        goto out;
    }

    ambe_micActive = true;
    if(i2s)
    {
        /* microphone digitised by the HR_C6000, as the official firmware.
         * Optionally its codec routing as in FM TX with the microphone
         * (0xE0 = 0xC1, OpenRTX startAnalogTx) during the recording. */
        /* microphone power (MIC_PWR), as for the ADC path, without stream */
        ip = audioPath_request(SOURCE_MIC, SINK_MCU, PRIO_TX);

        if(pE0 != PARROT_ROUTE_KEEP)
        {
            /*
             * In RX the codec ADC digitises the received audio whatever 0xE0
             * says (2026-11-12): it takes the microphone when the HR_C6000
             * itself transmits.
             * ATX: analog TX inside the HR_C6000 only, as OpenRTX
             *      startAnalogTx with the microphone (0xE0 = 0xC1, 0x60 =
             *      0x80). The AT1846S stays in RX and the PA off (MCU GPIOs):
             *      nothing is radiated.
             * DMR: DMR mode of the official firmware (0x10 = 0x6C, 0xE0 =
             *      0x8B Mic_p, 0x06 = 0x21) and vocoder encode in I2S mode
             *      (0x22 = 0x86, OpenGD77).
             * V86: only 0xE0 = 0x8B and 0x22 = 0x86, FM mode kept.
             * All: microphone preamplifier on (0xE2 = 0x0E), gain 0xE4 as
             *      in FM TX (Audio -> Mic, -3 dB + setting).
             */
            oldE0 = audio_c6000Read(0xE0);
            old10 = audio_c6000Read(0x10);
            old06 = c6000_read06();
            old22 = audio_c6000Read(0x22);
            if(pE0 == PARROT_ROUTE_ATX)
            {
                audio_c6000Write(0xE0, 0xC1);
                audio_c6000Write(0xC2, 0x00);
                audio_c6000Write(0x60, 0x80);
            }
            if(pE0 == PARROT_ROUTE_DMR)
            {
                audio_c6000Write(0x10, 0x6C);
                c6000_write06(0x21, 0xFF);
                audio_c6000Write(0xE0, 0x8B);
                audio_c6000Write(0x22, 0x86);
            }
            if(pE0 == PARROT_ROUTE_V86)
            {
                audio_c6000Write(0xE0, 0x8B);
                audio_c6000Write(0x22, 0x86);
            }
            c6000_e2Mic = 0x0C;
            audio_c6000Write(0xE2, 0x0E);
            int g = -3 + state.settings.mic_gain;
            if(g < -12) g = -12;
            if(g >  36) g =  36;
            pMicDb = (int8_t) g;
            audio_c6000InputGain((int8_t) g);
            e0Set = true;
        }
        if(!c6000i2s_start())
        {
            err = "no memory (I2S)";
            goto out;
        }
        i2sOn = true;
    }
    else
    {
        /* same microphone chain as the codec2 encoder of OpenRTX */
        ip = audioPath_request(SOURCE_MIC, SINK_MCU, PRIO_TX);
        if(ip < 0)
        {
            err = "mic busy";
            goto out;
        }

        is = audioStream_start(ip, adc, 2 * MIC_HALF, 8000 * CONFIG_MIC_OVERSAMPLE,
                               STREAM_INPUT | BUF_CIRC_DOUBLE);
        if(is < 0)
        {
            err = "mic stream";
            goto out;
        }
    }

    dsp_resetState(dcb);
    dsp_resetState(dm);
    pFloor = 0xFFFF;
    uint64_t eL = 0, eR = 0;                /* slow energy of each I2S channel */

    while(!pNext && !pAbort && (pN < maxF))
    {
        int16_t  pcm[AMBE_FRAME_PCM];
        size_t   k    = 0;
        int32_t  peak = 0;
        int32_t  g    = gains[pGain];
        int64_t  dc   = 0;
        uint64_t e    = 0;

        if(i2s)
        {
            int16_t l[C6000I2S_FRAME], r[C6000I2S_FRAME];
            int rd = c6000i2s_read(l, r);
            if(rd < 0)
            {
                err = "I2S: no clock";
                break;
            }
            if(rd > 0) pLost = pLost + 1;

            uint64_t fl = 0, fr = 0;
            for(int i = 0; i < C6000I2S_FRAME; i++)
            {
                fl += (uint64_t) ((int32_t) l[i] * l[i]);
                fr += (uint64_t) ((int32_t) r[i] * r[i]);
            }
            eL = eL - (eL >> 4) + fl / C6000I2S_FRAME;
            eR = eR - (eR >> 4) + fr / C6000I2S_FRAME;
            pRmsL = isqrt((uint32_t) (fl / C6000I2S_FRAME));
            pRmsR = isqrt((uint32_t) (fr / C6000I2S_FRAME));
            pChan = (eR > eL) ? 1 : 0;
            const int16_t *src = pChan ? r : l;

            for(int i = 0; i < AMBE_FRAME_PCM; i++)
            {
                dc += src[i];
                int16_t s = dsp_dcBlockFilter(&dcb, src[i]);
                int32_t v = (int32_t) s * g;
                if(v >  32767) v =  32767;
                if(v < -32768) v = -32768;
                if(v > peak)  peak = v;
                if(-v > peak) peak = -v;
                e += (uint64_t) ((int64_t) v * v);
                pcm[k++] = (int16_t) v;
            }
            pAdcDc = (uint16_t) (int16_t) (dc / AMBE_FRAME_PCM);
            pRate  = (uint16_t) c6000i2s_rate();
        }
        else
        {
            dataBlock_t a = inputStream_getData(is);
            if((a.data == NULL) || (a.len == 0))
            {
                err = "mic data";
                break;
            }

            for(size_t i = 0; (i < a.len) && (k < AMBE_FRAME_PCM); i++)
            {
                int16_t s = a.data[i];
                dc += s;
#if CONFIG_MIC_OVERSAMPLE > 1
                if(!dsp_decimator(&dm, &s, CONFIG_MIC_OVERSAMPLE)) continue;
#endif
                s = dsp_dcBlockFilter(&dcb, s);
                int32_t v = (int32_t) s * g;
                if(v >  32767) v =  32767;
                if(v < -32768) v = -32768;
                if(v > peak)  peak = v;
                if(-v > peak) peak = -v;
                e += (uint64_t) ((int64_t) v * v);
                pcm[k++] = (int16_t) v;
            }
            while(k < AMBE_FRAME_PCM) pcm[k++] = 0;
            pAdcDc = (uint16_t) (dc / (int64_t) a.len);
        }

        uint16_t rms = isqrt((uint32_t) (e / AMBE_FRAME_PCM));
        if(raw)
        {
            uint8_t *d = pcmR + AMBE_FRAME_PCM * pN;
            for(int i = 0; i < AMBE_FRAME_PCM; i++) d[i] = ulawEnc(pcm[i]);
        }
        else
        {
            uint32_t t0 = cycles();
            ambe_encode(pcm, rec + AMBE_FRAME_BYTES * pN);
            cyc += cycles() - t0;
            pEncUs = meanUs(cyc, pN + 1);
        }
        pN     = pN + 1;
        pPeak  = (uint16_t) ((peak > 32767) ? 32767 : peak);
        pRms   = rms;
        if(pN > 10)                         /* after the key press and DC settling */
        {
            if(rms < pFloor) pFloor = rms;
            if(rms > pMax)   pMax   = rms;
        }
    }

    if(i2sOn)  { c6000i2s_stop(); i2sOn = false; }
    if(e0Set)  { codecRestore(oldE0); e0Set = false; }
    if(is >= 0) audioStream_terminate(is);
    is = -1;
    ambe_micActive = false;
    if(ip >= 0) audioPath_release(ip);
    ip = -1;
    if((err != NULL) || pAbort || (pN == 0)) goto out;

    /* --- play back through the HR_C6000 DAC --- */
    pState = PARROT_PLAY;
    op = audioPath_request(SOURCE_MCU, SINK_SPK, PRIO_PROMPT);
    if(op < 0)
    {
        err = "speaker busy";
        goto out;
    }

    obuf = adc;                             /* 2 x 160 samples, reused */
    memset(obuf, 0, 2 * AMBE_FRAME_PCM * sizeof(stream_sample_t));
    os = audioStream_start(op, obuf, 2 * AMBE_FRAME_PCM, 8000,
                           STREAM_OUTPUT | BUF_CIRC_DOUBLE);
    if(os < 0)
    {
        err = "speaker stream";
        goto out;
    }

    outputStream_sync(os, false);
    cyc = 0;
    for(uint16_t f = 0; (f < pN + 2) && !pAbort; f++)
    {
        stream_sample_t *b = outputStream_getIdleBuffer(os);
        if(b == NULL) break;
        if((f < pN) && raw)
        {
            const uint8_t *d = pcmR + AMBE_FRAME_PCM * f;
            for(int i = 0; i < AMBE_FRAME_PCM; i++) b[i] = ulawDec(d[i]);
            pPos = f + 1;
        }
        else if(f < pN)
        {
            uint32_t t0 = cycles();
            int st = ambe_decode(rec + AMBE_FRAME_BYTES * f, b);
            cyc += cycles() - t0;
            if(st & 0xC) pBad = pBad + 1;
            pPos   = f + 1;
            pDecUs = meanUs(cyc, pPos);
        }
        else
        {
            /* two silent frames so that the end is heard */
            memset(b, 0, AMBE_FRAME_PCM * sizeof(stream_sample_t));
        }
        outputStream_sync(os, true);
    }

    audioStream_stop(os);
    audioPath_release(op);
    op = -1;

out:
    if(i2sOn) c6000i2s_stop();
    if(e0Set) codecRestore(oldE0);
    ambe_micActive = false;
    if(ip >= 0) audioPath_release(ip);
    if(op >= 0) audioPath_release(op);
    free(adc);
    free(rec);
    free(pcmR);
    ambe_close();
    if(pFloor == 0xFFFF) pFloor = 0;
    if(err != NULL)
    {
        pErr   = err;
        pState = PARROT_ERR;
    }
    else
    {
        pState = PARROT_IDLE;
    }
    return NULL;
}
#endif /* AMBE_HW */

static void parrotJoin(void)
{
    if(pJoin)
    {
        pthread_join(pThr, NULL);
        pJoin = false;
    }
}

void ambe_parrotKey(uint8_t mode)
{
    if(pState == PARROT_REC)  { pNext  = true; return; }
    if(pState == PARROT_PLAY) { pAbort = true; return; }

    parrotJoin();
    pN = pPos = pPeak = pRms = pFloor = pMax = pEncUs = pDecUs = pBad = 0;
    pAdcDc = 0;
    pRmsL = pRmsR = pRate = pLost = 0;
    pRawMax = RAW_MAXFR;
    pNext  = false;
    pAbort = false;
    pErr   = "";
    pMode  = mode;

    if((mode == PARROT_AMBE) && (ambe_status() != AMBE_OK))
    {
        pErr   = (ambe_status() == AMBE_BAD) ? "codec area corrupt" : "no codec flashed";
        pState = PARROT_ERR;
        return;
    }

#if AMBE_HW
    pthread_attr_t attr;
    struct sched_param param;
    pthread_attr_init(&attr);
    pthread_attr_setstacksize(&attr, PAR_STACK);
    param.sched_priority = THREAD_PRIO_HIGH;
    pthread_attr_setschedparam(&attr, &param);

    pState = PARROT_REC;
    if(pthread_create(&pThr, &attr, parrotThread, NULL) != 0)
    {
        pErr   = "no memory (thread)";
        pState = PARROT_ERR;
        return;
    }
    pJoin = true;
#else
    pErr   = "no microphone here";
    pState = PARROT_ERR;
#endif
}

void ambe_parrotSource(void)
{
    if((pState == PARROT_REC) || (pState == PARROT_PLAY)) return;
    pSrc  = (pSrc == PARROT_SRC_I2S) ? PARROT_SRC_ADC : PARROT_SRC_I2S;
    pGain = (pSrc == PARROT_SRC_I2S) ? 0 : 5;         /* x1 / x32 */
}

void ambe_parrotRouting(void)
{
    if((pState == PARROT_REC) || (pState == PARROT_PLAY)) return;
    pE0 = (uint8_t) ((pE0 + 1) % PARROT_ROUTES);
}

void ambe_parrotGain(int dir)
{
    int g = (int) pGain + dir;
    if(g < 0) g = 0;
    if(g >= (int) NGAINS) g = NGAINS - 1;
    pGain = (uint8_t) g;
}

void ambe_parrotExit(void)
{
    pAbort = true;
    parrotJoin();
    pState = PARROT_IDLE;
}

parrotInfo_t ambe_parrotInfo(void)
{
    parrotInfo_t i;
    i.state     = pState;
    i.mode      = pMode;
    i.frames    = pN;
    i.pos       = pPos;
    i.maxFrames = (pMode == PARROT_RAW) ? pRawMax : PAR_MAXFR;
    i.heapKb    = pHeapKb;
    i.src       = pSrc;
    i.e0        = pE0;
    i.chan      = pChan;
    i.rmsL      = pRmsL;
    i.rmsR      = pRmsR;
    i.rate      = pRate;
    i.lost      = pLost;
    i.micDb     = pMicDb;
    i.peak      = pPeak;
    i.rms       = pRms;
    i.floor     = pFloor;
    i.maxRms    = pMax;
    i.adcDc     = pAdcDc;
    i.encUs     = pEncUs;
    i.decUs     = pDecUs;
    i.fecBad    = pBad;
    i.gain      = pGain;
    i.err       = pErr;
    return i;
}
