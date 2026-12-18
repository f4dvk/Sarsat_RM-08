/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * ui_hf.c -- RM-08: the HF receiver, the SI4732 (Modes -> HF).
 *
 * AM, LSB, USB from 150 kHz to 30 MHz and FM broadcast (64-108 MHz). The
 * screen is drawn by the display driver at the panel resolution
 * (rm08_hfSet, rm08_fbMode 6): mode, band and filter, the frequency, the
 * S-meter, then the audio spectrum and its waterfall -- the audio of the
 * SI4732 reaches the ADC input of the decoders (PA2), the spectrum of the FM
 * mode (core/afspec.h) runs on it while this screen is open.
 *
 * The chip itself is driven by its own thread (si4732_RM08.c): this file
 * only says what it wants (si4732_request) and shows what comes back.
 * SSB needs the patch of the user's own stock firmware (tools/rm08_ssb.py);
 * without it LSB / USB say so and AM / FM still work.
 *
 * Keys: knob, up / down: tune by the step; left / right: smaller / larger
 * step; 1 (or MENU): mode; 2: filter; 4 / 6: band down / up; 7 / 9: volume;
 * 8: seek up (held: down), AM and FM; #: frequency in kHz, MENU or # to
 * apply; 3: the decoder, in turn none, FT8 (dec_ft8.c; 0 then sets its
 * clock on a slot boundary, :00 :15 :30 :45, when there is no GPS time),
 * FT4 (the same with slots of 7.5 s; from the FT8 frequency of a band it
 * goes to the FT4 one), SSTV (the picture in place of the waterfall), CW
 * and RTTY (text under the waterfall, the tones followed shown on its
 * scale; 0 acquires the CW tone again, swaps mark and space in RTTY), APRS
 * on HF (300 Bd, dec_hfaprs.c: the frames as text, and to the APRS log and
 * the application; 0 clears the text); EXIT: leave. Transmission is off
 * while the screen is open: the antenna is on the input of the SI4732.
 *
 * Layout and ideas after the CEC firmware of KD8CEC (mode and band chips,
 * the frequency with its 10 Hz digits, the waterfall), not its code.
 */
#ifdef PLATFORM_RM08

#include <stdio.h>
#include <string.h>
#include "ui/ui_default.h"
#include "core/state.h"
#include "core/input.h"
#include "interfaces/delays.h"
#include "core/graphics.h"
#include "interfaces/keyboard.h"
#include "drivers/baseband/si4732_RM08.h"
#include "drivers/display/display_RM08.h"
#include "protocols/DECODERS/dec_ft8.h"
#include "protocols/DECODERS/sstv_view.h"
#include "protocols/DECODERS/dec_hftext.h"
#include "core/hfmem.h"
#include "rtx/decoders.h"
#include "overlay_RM08.h"
#include <malloc.h>
#include <hwconfig.h>

extern volatile uint8_t rm08_fbMode;

/* SSB fine tuning: the BFO of the SI4732 against the part of the frequency
 * under 1 kHz. Its sign is to be checked on the air (a known carrier, the
 * FT8 frequencies): -1 if the waterfall moves the wrong way. */
#define HF_BFO_SIGN  (+1)

typedef struct
{
    const char *name;
    uint32_t    lo, hi, def;            /* kHz                                */
    uint8_t     mode;                   /* enum si4732_mode on entering it    */
}
hfBand_t;

/* by frequency; the amateur bands start on their FT8 frequency */
static const hfBand_t bands[] =
{
    {"LW",    150,    285,    198, SI4732_AM },
    {"MW",    520,   1710,   1215, SI4732_AM },
    {"160m", 1810,   2000,   1840, SI4732_USB},
    {"80m",  3500,   3800,   3573, SI4732_USB},
    {"49m",  5900,   6200,   6070, SI4732_AM },
    {"40m",  7000,   7200,   7074, SI4732_USB},
    {"41m",  7200,   7450,   7300, SI4732_AM },
    {"31m",  9400,   9900,   9600, SI4732_AM },
    {"30m", 10100,  10150,  10136, SI4732_USB},
    {"25m", 11600,  12100,  11800, SI4732_AM },
    {"20m", 14000,  14350,  14074, SI4732_USB},
    {"19m", 15100,  15800,  15400, SI4732_AM },
    {"16m", 17480,  17900,  17600, SI4732_AM },
    {"17m", 18068,  18168,  18100, SI4732_USB},
    {"15m", 21000,  21450,  21074, SI4732_USB},
    {"13m", 21450,  21850,  21600, SI4732_AM },
    {"12m", 24890,  24990,  24915, SI4732_USB},
    {"CB",  26965,  27405,  27205, SI4732_AM },
    {"10m", 28000,  29700,  28074, SI4732_USB},
    {"FM",  64000, 108000,  93600, SI4732_FM },
};
#define NBANDS   (sizeof(bands) / sizeof(bands[0]))
#define BAND_FM  (NBANDS - 1)

/* steps, Hz: AM, SSB, FM */
static const uint32_t stepAm[]  = { 1000, 5000, 9000, 10000 };
static const uint32_t stepSsb[] = { 10, 50, 100, 500, 1000, 5000 };
static const uint32_t stepFm[]  = { 10000, 50000, 100000 };

/* filters: label and value of the chip (AN332: AM_CHANNEL_FILTER, the
 * AUDIOBW field of SSB_MODE) */
static const char   *const bwAmName[]  = { "6k", "4k", "3k", "2.5k", "2k", "1.8k", "1k" };
static const uint8_t       bwAmVal[]   = { 0, 1, 2, 6, 3, 5, 4 };
static const char   *const bwSsbName[] = { "0.5k", "1k", "1.2k", "2.2k", "3k", "4k" };
static const uint8_t       bwSsbVal[]  = { 4, 5, 0, 1, 2, 3 };

#define NITEMS(a) (sizeof(a) / sizeof((a)[0]))

static bool         ready     = false;
static bool         fromMenu  = false;
static uint8_t      mode      = SI4732_USB;
static uint32_t     fHz       = 14074000;
static uint32_t     hfHz      = 14074000;        /* last AM / SSB frequency */
static uint32_t     fmHz      = 93600000;        /* last FM frequency       */
static uint32_t     bandHz[NBANDS];
static uint8_t      bandMode[NBANDS];
static uint8_t      stepIx[3] = { 1, 2, 2 };     /* AM, SSB, FM             */
static uint8_t      bwIx[2]   = { 1, 4 };        /* AM 4k, SSB 3k           */
static uint8_t      vol[2]    = { 63, 30 };      /* AM / SSB, FM (63 clips the ADC in FM) */
static si4732_req_t req;
static uint8_t      seekTaken = 0;
static bool         typing    = false;
static uint8_t      ndig      = 0;
static uint8_t      dig[6];
static uint8_t      hfDec     = 0;               /* decoder: 0 none, 1 FT8, 2 SSTV,
                                                  * 3 CW, 4 RTTY, 5 FT4, 6 APRS
                                                  * (numbers of the application) */
#define NDEC 7
static const uint8_t decKind[NDEC] = { 0, DEC_FT8, DEC_SSTV, DEC_CW, DEC_RTTY, DEC_FT4, DEC_HFAPRS };
/* the order of key 3, and the names of its hint */
static const uint8_t decNext[NDEC] = { 1, 5, 3, 4, 6, 2, 0 };
static const char *const decName[NDEC] = { "aucun", "FT8", "SSTV", "CW", "RTTY", "FT4", "APRS" };

static bool isFtx(uint8_t d)  { return (d == 1) || (d == 5); }
static bool isText(uint8_t d) { return (d == 3) || (d == 4) || (d == 6); }

/* dial frequencies, Hz: FT8 and FT4 of each amateur band (WSJT-X) */
static const uint32_t ftxDial[][2] =
{
    {  3573000,  3575000 }, {  7074000,  7047500 }, { 10136000, 10140000 },
    { 14074000, 14080000 }, { 18100000, 18104000 }, { 21074000, 21140000 },
    { 24915000, 24919000 }, { 28074000, 28180000 },
};
static uint8_t      prevChMode = OPMODE_FM;      /* the VFO, while it runs  */
static uint8_t      prevDecoder = 0;

static bool isSsb(void) { return (mode == SI4732_LSB) || (mode == SI4732_USB); }
static uint8_t fam(void) { return (mode == SI4732_FM) ? 2 : (isSsb() ? 1 : 0); }

static uint32_t stepHz(void)
{
    switch(fam())
    {
        case 0:  return stepAm[stepIx[0]];
        case 1:  return stepSsb[stepIx[1]];
        default: return stepFm[stepIx[2]];
    }
}

static uint8_t stepCount(void)
{
    return (fam() == 0) ? NITEMS(stepAm) : ((fam() == 1) ? NITEMS(stepSsb) : NITEMS(stepFm));
}

static int8_t bandOf(uint32_t hz)
{
    uint32_t k = hz / 1000u;
    for(uint8_t i = 0; i < NBANDS; i++)
        if((k >= bands[i].lo) && (k <= bands[i].hi)) return (int8_t) i;
    return -1;
}

_Static_assert(NBANDS == HFMEM_BANDS, "HFMEM_BANDS: the bands of the HF screen");

static bool okMode(uint8_t m)
{
    return (m == SI4732_FM) || (m == SI4732_AM) || (m == SI4732_LSB) || (m == SI4732_USB);
}

static bool okHz(uint32_t hz, uint8_t m)
{
    return (m == SI4732_FM) ? ((hz >= 64000000u) && (hz <= 108000000u))
                            : ((hz >= 150000u) && (hz <= 30000000u));
}

/* the first opening: the bands as left before the last power-off (record
 * of the emulated EEPROM, core/hfmem.h), each value checked */
static void init(void)
{
    if(ready) return;
    for(uint8_t i = 0; i < NBANDS; i++)
    {
        bandHz[i]   = bands[i].def * 1000u;
        bandMode[i] = bands[i].mode;
    }
    hfMem_t m;
    if(nvm_readHf(&m) == 0)
    {
        for(uint8_t i = 0; i < NBANDS; i++)
        {
            uint8_t bm = m.bandMode[i];
            if(okMode(bm) && okHz(m.bandHz[i], bm) && ((bm == SI4732_FM) == (bands[i].mode == SI4732_FM)))
            {
                bandHz[i]   = m.bandHz[i];
                bandMode[i] = bm;
            }
        }
        if(okHz(m.hfHz, SI4732_AM)) hfHz = m.hfHz;
        if(okHz(m.fmHz, SI4732_FM)) fmHz = m.fmHz;
        if(okMode(m.mode) && okHz(m.fHz, m.mode)) { mode = m.mode; fHz = m.fHz; }
        if(m.stepIx[0] < NITEMS(stepAm))   stepIx[0] = m.stepIx[0];
        if(m.stepIx[1] < NITEMS(stepSsb))  stepIx[1] = m.stepIx[1];
        if(m.stepIx[2] < NITEMS(stepFm))   stepIx[2] = m.stepIx[2];
        if(m.bwIx[0] < NITEMS(bwAmVal))    bwIx[0] = m.bwIx[0];
        if(m.bwIx[1] < NITEMS(bwSsbVal))   bwIx[1] = m.bwIx[1];
        if(m.vol[0] <= 63) vol[0] = m.vol[0];
        if(m.vol[1] <= 63) vol[1] = m.vol[1];
    }
    memset(&req, 0, sizeof(req));
    ready = true;
}

bool hf_memSnapshot(hfMem_t *m)
{
    if(!ready) return false;
    memset(m, 0, sizeof(*m));
    m->magic   = HFMEM_MAGIC;
    m->version = HFMEM_VERSION;
    m->nbands  = HFMEM_BANDS;
    m->mode    = mode;
    memcpy(m->stepIx, stepIx, sizeof(m->stepIx));
    memcpy(m->bwIx, bwIx, sizeof(m->bwIx));
    memcpy(m->vol, vol, sizeof(m->vol));
    m->fHz  = fHz;
    m->hfHz = hfHz;
    m->fmHz = fmHz;
    for(uint8_t i = 0; i < NBANDS; i++)
    {
        m->bandHz[i]   = bandHz[i];
        m->bandMode[i] = bandMode[i];
    }
    /* the band in use as it is now */
    int8_t b = bandOf(fHz);
    if(b >= 0)
    {
        m->bandHz[b]   = fHz;
        m->bandMode[b] = mode;
    }
    return true;
}

/* the frequency inside the limits of the mode */
static void clamp(void)
{
    uint32_t lo = (mode == SI4732_FM) ? 64000000u : 150000u;
    uint32_t hi = (mode == SI4732_FM) ? 108000000u : 30000000u;
    if(fHz < lo) fHz = lo;
    if(fHz > hi) fHz = hi;
    if(mode == SI4732_FM) fHz = ((fHz + 5000u) / 10000u) * 10000u;
    else if(mode == SI4732_AM) fHz = ((fHz + 500u) / 1000u) * 1000u;
    if(mode == SI4732_FM) fmHz = fHz; else hfHz = fHz;
}

/*
 * A change between AM, SSB and FM restarts the SI4732, and SSB sends its
 * patch (about 2 s): browsing the bands with 4 / 6, or the modes with 1,
 * started one per band and held the navigation (user, 2026-12-07). Such a
 * change is asked only once the keys rest for HF_COLD_MS; the screen shows
 * the new band at once. A change within SSB, or of the frequency only,
 * goes at once.
 */
#define HF_COLD_MS 700
static bool      pushPend = false;
static long long pushAt   = 0;

static bool ssbMode(uint8_t m) { return (m == SI4732_LSB) || (m == SI4732_USB); }

/* what the SI4732 must do now */
static void push(void)
{
    pushPend = false;
    clamp();
    req.on   = 1;
    req.mode = mode;
    req.vol  = vol[(mode == SI4732_FM) ? 1 : 0];
    if(mode == SI4732_FM)
    {
        req.khz = fHz / 1000u;
        req.bfo = 0;
        req.bw  = 0;
    }
    else
    {
        req.khz = (fHz + 500u) / 1000u;
        int32_t fine = (int32_t) fHz - (int32_t) (req.khz * 1000u);   /* -500..499 */
        req.bfo = isSsb() ? (int16_t) (HF_BFO_SIGN * fine) : 0;
        req.bw  = isSsb() ? bwSsbVal[bwIx[1]] : bwAmVal[bwIx[0]];
    }
    (void) si4732_request(&req);
}

/* the same, or a little later when it restarts the chip */
static void pushSoon(void)
{
    bool cold = !req.on || ((mode != req.mode) && !(ssbMode(mode) && ssbMode(req.mode)));
    if(!cold) { push(); return; }
    clamp();
    pushPend = true;
    pushAt   = getTick() + HF_COLD_MS;
}

/* a band, with the frequency and mode it was left on */
static void gotoBand(uint8_t b)
{
    int8_t cur = bandOf(fHz);
    if(cur >= 0) { bandHz[cur] = fHz; bandMode[cur] = mode; }
    fHz  = bandHz[b];
    mode = bandMode[b];
    if(b == 1)                      stepIx[0] = 2;        /* MW: 9 kHz */
    else if((mode == SI4732_AM) && (stepIx[0] == 2)) stepIx[0] = 1;
    pushSoon();
}

static void nextMode(void)
{
    uint8_t m = mode;
    switch(m)
    {
        case SI4732_AM:  m = SI4732_LSB; break;
        case SI4732_LSB: m = SI4732_USB; break;
        case SI4732_USB: m = SI4732_FM;  break;
        default:         m = SI4732_AM;  break;
    }
    if(m == SI4732_FM)        fHz = fmHz;
    else if(mode == SI4732_FM) fHz = hfHz;
    mode = m;
    pushSoon();
}

static void seek(bool up)
{
    if(isSsb()) return;
    int8_t b = bandOf(fHz);
    if(mode == SI4732_FM)
    {
        req.seekLo = 87500; req.seekHi = 108000; req.seekStep = 100;
    }
    else if((b >= 0) && (bands[b].mode == SI4732_AM))
    {
        req.seekLo   = bands[b].lo;
        req.seekHi   = bands[b].hi;
        req.seekStep = (b == 1) ? 9 : ((b == 0) ? 9 : 5);
    }
    else
    {
        req.seekLo = 150; req.seekHi = 30000; req.seekStep = 5;
    }
    req.seekUp = up ? 1 : 0;
    req.seekSeq++;
    (void) si4732_request(&req);
}

static void typedApply(void)
{
    uint32_t k = 0;
    for(uint8_t i = 0; i < ndig; i++) k = k * 10u + dig[i];
    typing = false;
    ndig   = 0;
    if((k >= 64000u) && (k <= 108000u))
    {
        if(mode != SI4732_FM) hfHz = fHz;
        mode = SI4732_FM;
        fHz  = k * 1000u;
    }
    else if((k >= 150u) && (k <= 30000u))
    {
        if(mode == SI4732_FM)
        {
            int8_t b = bandOf(k * 1000u);
            mode = (b >= 0) ? bands[b].mode : SI4732_AM;
        }
        fHz = k * 1000u;
    }
    push();
}

/* the decoder of the screen: the radio goes to the decoder operating mode
 * (OpMode_Decoder: capture of the audio input at the rate of the decoder);
 * the SI4732 audio is on that input, the transceivers muted */
static void decSet(uint8_t d, bool *sync_rtx)
{
    if(d == hfDec) return;
    if(d != 0)
    {
        if(state.channel.mode != OPMODE_DECODER)
        {
            prevChMode  = state.channel.mode;
            prevDecoder = state.decoder;
        }
        state.channel.mode = OPMODE_DECODER;
        state.decoder      = decKind[d];
        if(isFtx(d)) ft8_clearMessages();
        hft_setLsb(mode == SI4732_LSB);
        /* FT8, FT4: USB; APRS: LSB from AM or FM (10.1476 MHz LSB); SSTV:
         * USB or LSB as it is (LSB on 40 and 80 m) */
        bool tune = false;
        if((isFtx(d) && (mode != SI4732_USB)) || (mode == SI4732_AM) || (mode == SI4732_FM))
        {
            if(mode == SI4732_FM) fHz = hfHz;
            mode = (d == 6) ? SI4732_LSB : SI4732_USB;
            tune = true;
        }
        /* FT8 <-> FT4: from the dial of the one, to the dial of the other */
        if(isFtx(d))
            for(uint8_t i = 0; i < NITEMS(ftxDial); i++)
            {
                uint32_t from = ftxDial[i][(d == 5) ? 0 : 1];
                if(fHz == from) { fHz = ftxDial[i][(d == 5) ? 1 : 0]; tune = true; break; }
            }
        if(tune) push();
    }
    else
    {
        state.channel.mode = prevChMode;
        state.decoder      = prevDecoder;
    }
    hfDec     = d;
    *sync_rtx = true;
}

bool hf_isOpen(void)
{
    return state.ui_screen == MAIN_HF;
}

/* for the application (btlink HFREAD): the decoder (0 none, 1 FT8, 2 SSTV,
 * 3 CW, 4 RTTY, 5 FT4, 6 APRS), the mode (enum si4732_mode) and the
 * frequency; false when the screen is not open */
bool hf_linkState(uint8_t *dec, uint8_t *md, uint32_t *hz)
{
    *dec = hfDec;
    *md  = mode;
    *hz  = fHz;
    return hf_isOpen();
}

void hf_open(ui_state_t *ui, bool *sync_rtx)
{
    /* (its decoders load their code to the RAM area when they start,
     * overlay_RM08.h) */
    #ifdef RM08_BOOTLOG
    {
        /* bench: the room left on the heap (overlays, 2026-12-07) */
        extern void rm08_log(const char *fmt, ...);
        extern char _end[], _heap_end[];
        struct mallinfo mi = mallinfo();
        long top = (long) (_heap_end - _end) - (long) mi.arena;
        rm08_log("RM08 heap: used %ld, free %ld + %ld at the top",
                  (long) mi.uordblks, (long) mi.fordblks, top);
    }
    #endif
    init();
    (void) ui;
    fromMenu        = (state.ui_screen == MENU_TOP);
    typing          = false;
    ndig            = 0;
    state.txDisable = true;                     /* antenna on the SI4732 */
    state.ui_screen = MAIN_HF;
    *sync_rtx       = true;                     /* audio spectrum on */
    push();
}

static void hfClose(ui_state_t *ui, bool *sync_rtx)
{
    decSet(0, sync_rtx);
    pushPend = false;
    req.on   = 0;
    (void) si4732_request(&req);
    typing          = false;
    state.txDisable = false;
    state.ui_screen = fromMenu ? MENU_TOP : ui->last_main_state;
    *sync_rtx       = true;
}

void hf_key(ui_state_t *ui, kbd_msg_t msg, bool *sync_rtx)
{
    if(msg.keys == 0) return;

    if(typing)
    {
        if(input_isNumberPressed(msg) && !msg.long_press)
        {
            if(ndig < 6) dig[ndig++] = input_getPressedNumber(msg);
            if(ndig >= 6) typedApply();
        }
        else if((msg.keys & (KEY_ENTER | KEY_HASH)) && !msg.long_press)
        {
            if(ndig > 0) typedApply(); else typing = false;
        }
        else if(msg.keys & KEY_ESC)
        {
            if(ndig > 0) ndig--; else typing = false;
        }
        return;
    }

    if(msg.keys & (KEY_UP | KEY_DOWN))
    {
        uint32_t st = stepHz();
        if(msg.keys & KEY_UP) fHz = ((fHz / st) + 1u) * st;
        else                  fHz = (fHz > st) ? (((fHz + st - 1u) / st) - 1u) * st : fHz;
        push();
        return;
    }
    if(msg.keys & KEY_ESC) { hfClose(ui, sync_rtx); return; }
    if((msg.keys & KEY_8) && msg.long_press) { seek(false); return; }
    if(msg.long_press) return;

    if(msg.keys & KEY_LEFT)
    {
        if(stepIx[fam()] > 0) stepIx[fam()]--;
    }
    else if(msg.keys & KEY_RIGHT)
    {
        if(stepIx[fam()] + 1 < stepCount()) stepIx[fam()]++;
    }
    else if(msg.keys & (KEY_1 | KEY_ENTER)) nextMode();
    else if(msg.keys & KEY_2)
    {
        if(fam() == 0)      bwIx[0] = (uint8_t) ((bwIx[0] + 1) % NITEMS(bwAmVal));
        else if(fam() == 1) bwIx[1] = (uint8_t) ((bwIx[1] + 1) % NITEMS(bwSsbVal));
        push();
    }
    else if(msg.keys & (KEY_4 | KEY_6))
    {
        int8_t b = bandOf(fHz);
        if(b < 0)
        {
            /* outside the bands: the next one above or below */
            uint32_t k = fHz / 1000u;
            b = (msg.keys & KEY_6) ? (int8_t) (NBANDS - 1) : 0;
            for(uint8_t i = 0; i < NBANDS; i++)
            {
                if((msg.keys & KEY_6) && (bands[i].lo > k)) { b = (int8_t) i; break; }
                if(!(msg.keys & KEY_6) && (bands[i].hi < k)) b = (int8_t) i;
            }
        }
        else if(msg.keys & KEY_6) b = (int8_t) ((b + 1) % NBANDS);
        else                      b = (int8_t) ((b == 0) ? (NBANDS - 1) : (b - 1));
        gotoBand((uint8_t) b);
    }
    else if(msg.keys & (KEY_7 | KEY_9))
    {
        uint8_t *v = &vol[(mode == SI4732_FM) ? 1 : 0];
        if(msg.keys & KEY_9) *v = (uint8_t) ((*v + 3 > 63) ? 63 : *v + 3);
        else                 *v = (uint8_t) ((*v < 3) ? 0 : *v - 3);
        push();
    }
    else if(msg.keys & KEY_8) seek(true);
    else if(msg.keys & KEY_HASH) { typing = true; ndig = 0; }
    else if(msg.keys & KEY_3)
    {
        /* none -> FT8 -> FT4 -> SSTV -> CW -> RTTY -> APRS -> none: through
         * none, the decoder mode is left and entered again with the new
         * decoder */
        uint8_t next = decNext[hfDec];
        decSet(0, sync_rtx);
        decSet(next, sync_rtx);
    }
    else if((msg.keys & KEY_0) && isFtx(hfDec)) ft8_clockManual();
    else if((msg.keys & KEY_0) && ((hfDec == 3) || (hfDec == 6))) hft_requestReset();
    else if((msg.keys & KEY_0) && (hfDec == 4)) { hft_toggleReverse(); hft_requestReset(); }
}

void hf_draw(ui_state_t *ui)
{
    (void) ui;
    init();
    gfx_clearScreen();
    rm08_fbMode = 6;

    /* a change of mode held while the keys moved: they rest now */
    if(pushPend && (getTick() >= pushAt)) push();

    si4732_stat_t st;
    si4732_getStatus(&st);

    /* a seek finished: its frequency becomes the one shown */
    if((st.seekDone == req.seekSeq) && (seekTaken != req.seekSeq))
    {
        seekTaken = req.seekSeq;
        fHz = st.seekKhz * 1000u;
        clamp();
        req.khz = st.seekKhz;
    }

    /* this screen is the owner while it is open: a request made elsewhere
     * (the bench console) is replaced by its own -- not during a seek, whose
     * frequency is taken above first */
    if(req.on && (st.seekDone == req.seekSeq))
    {
        si4732_req_t w;
        si4732_getRequest(&w);
        if(memcmp(&w, &req, sizeof(req)) != 0) (void) si4732_request(&req);
    }

    static rm08Hf_t h;
    memset(&h, 0, sizeof(h));
    static const char *const mname[] = { "--", "FM", "AM", "LSB", "USB" };
    static const uint16_t    mcol[]  = { 0x6B6D, 0x2FE6, 0xFDA0, 0xC47F, 0x07FF };
    h.accent = mcol[mode];
    snprintf(h.mode, sizeof(h.mode), "%s", mname[mode]);
    int8_t b = bandOf(fHz);
    snprintf(h.band, sizeof(h.band), "%s", (b >= 0) ? bands[b].name : "HF");
    if(fam() == 0)      snprintf(h.filt, sizeof(h.filt), "%s", bwAmName[bwIx[0]]);
    else if(fam() == 1) snprintf(h.filt, sizeof(h.filt), "%s", bwSsbName[bwIx[1]]);
    else                snprintf(h.filt, sizeof(h.filt), "auto");
    snprintf(h.top, sizeof(h.top), "SI4732");

    if(typing)
    {
        char t[8];
        for(uint8_t i = 0; i < ndig; i++) t[i] = (char) ('0' + dig[i]);
        t[ndig] = '\0';
        snprintf(h.freq, sizeof(h.freq), "%s_", t);
        snprintf(h.unit, sizeof(h.unit), "kHz");
        h.input = 1;
    }
    else if((mode == SI4732_AM) && (fHz < 2000000u))
    {
        snprintf(h.freq, sizeof(h.freq), "%lu", (unsigned long) (fHz / 1000u));
        snprintf(h.unit, sizeof(h.unit), "kHz");
    }
    else
    {
        snprintf(h.freq, sizeof(h.freq), "%lu.%03lu", (unsigned long) (fHz / 1000000u),
                 (unsigned long) ((fHz / 1000u) % 1000u));
        if(isSsb()) snprintf(h.sub, sizeof(h.sub), "%02lu", (unsigned long) ((fHz % 1000u) / 10u));
        snprintf(h.unit, sizeof(h.unit), "MHz");
    }

    uint32_t s = stepHz();
    if(s >= 1000u) snprintf(h.step, sizeof(h.step), "%lu kHz", (unsigned long) (s / 1000u));
    else           snprintf(h.step, sizeof(h.step), "%lu Hz", (unsigned long) s);
    snprintf(h.vol, sizeof(h.vol), "%u", (unsigned) vol[(mode == SI4732_FM) ? 1 : 0]);

    h.statusColor = 0x94B2;
    switch(st.state)
    {
        case SI4732_ST_BUSY:
            snprintf(h.status, sizeof(h.status), "%s", isSsb() ? "chargement du patch SSB..." : "demarrage...");
            h.statusColor = 0xFDA0;
            break;
        case SI4732_ST_SEEK:
            snprintf(h.status, sizeof(h.status), "recherche...");
            h.statusColor = 0xFDA0;
            break;
        case SI4732_ST_ERR:
            snprintf(h.status, sizeof(h.status), "%s", (st.err == SI4732_E_NOPATCH) ?
                     "SSB : patch absent (appli, Ecran)" : "SI4732 : pas de reponse");
            h.statusColor = 0xF800;
            break;
        default:
            if(typing) snprintf(h.status, sizeof(h.status), "frequence en kHz, MENU valide");
            break;
    }

    h.dec = hfDec;
    if(isFtx(hfDec))
    {
        const char *nm = decName[hfDec];
        ft8_info_t fi;
        ft8_info(&fi);
        if((st.state == SI4732_ST_ON) && !typing)
        {
            char act[16];
            if(fi.decoding) snprintf(act, sizeof(act), "decodage...");
            else            snprintf(act, sizeof(act), "%u msg / %u", (unsigned) fi.lastCount, (unsigned) fi.lastCand);
            if(fi.clock == FT8_CLK_NONE)
            {
                snprintf(h.status, sizeof(h.status), "%s: heure? GPS, ou 0 a :00/15/30/45", nm);
                h.statusColor = 0xFDA0;
            }
            else if(fi.clock == FT8_CLK_GPS)
            {
                snprintf(h.status, sizeof(h.status), "%s  %02lu:%02lu:%02lu GPS   %s", nm,
                         (unsigned long) ((fi.sod / 3600u) % 24u), (unsigned long) ((fi.sod / 60u) % 60u),
                         (unsigned long) (fi.sod % 60u), act);
                h.statusColor = 0x2FE6;
            }
            else
            {
                snprintf(h.status, sizeof(h.status), "%s  %u.%u s (manuel)   %s", nm,
                         (unsigned) (fi.slotMs / 1000u), (unsigned) ((fi.slotMs / 100u) % 10u), act);
                h.statusColor = 0x07FF;
            }
        }
        ft8_msg_t m[5];
        uint8_t n = ft8_messages(m, 5);
        h.nlines = n;
        for(uint8_t i = 0; i < n; i++)
        {
            snprintf(h.line[i], sizeof(h.line[i]), "%+3d %4u %s", (int) m[i].snr, (unsigned) m[i].hz, m[i].text);
            bool cq   = (strncmp(m[i].text, "CQ ", 3) == 0);
            bool last = (i < fi.lastCount) || fi.decoding;
            h.lineColor[i] = !last ? 0x94B2 : (cq ? 0x2FE6 : 0xFFFF);
        }
    }

    if(hfDec == 2)
    {
        /* SSTV: mode and progress right of the title */
        const sstv_view_t *v = sstv_getView();
        if(v->pix == NULL)
            snprintf(h.top, sizeof(h.top), "SSTV mem!");
        else if(v->inProgress && (v->srcHeight != 0))
            snprintf(h.top, sizeof(h.top), "%.6s %u%%", v->mode,
                     (unsigned) (((uint32_t) (v->srcLine + 1) * 100u) / v->srcHeight));
        else
            snprintf(h.top, sizeof(h.top), "SSTV %lu", (unsigned long) v->images);
    }

    if(isText(hfDec))
    {
        /* CW / RTTY / APRS: the text, oldest line first; status; tones */
        char ln[HFT_LINES][HFT_COLS + 1];
        uint8_t n = hft_lines(ln, 5);
        h.nlines = n;
        for(uint8_t i = 0; i < n; i++)
        {
            snprintf(h.line[i], sizeof(h.line[i]), "%s", ln[i]);
            h.lineColor[i] = (i + 1u == n) ? 0xFFFF : 0xC618;
        }
        if((st.state == SI4732_ST_ON) && !typing)
        {
            hft_status(h.status, sizeof(h.status));
            h.statusColor = (hfDec == 3) ? 0xFDA0 : ((hfDec == 6) ? 0xC47F : 0x07FF);
        }
        hft_marks(&h.markA, &h.markB);
        hft_setLsb(mode == SI4732_LSB);
    }

    snprintf(h.hint1, sizeof(h.hint1), "1 Mode  2 Filtre  4/6 Bande  7/9 Vol");
    if((st.state == SI4732_ST_ERR) && (st.err == SI4732_E_NOPATCH))
        si4732_patchDiag(h.hint1, sizeof(h.hint1));     /* RM-08 diagnostic */
    const char *nx = decName[decNext[hfDec]];
    if(hfDec == 2)
        snprintf(h.hint2, sizeof(h.hint2), "3 %s  </> Pas  # Freq  EXIT", nx);
    else if(hfDec == 3)
        snprintf(h.hint2, sizeof(h.hint2), "</> Pas  3 %s  0 Accroche  # Freq", nx);
    else if(hfDec == 4)
        snprintf(h.hint2, sizeof(h.hint2), "</> Pas  3 %s  0 Inverse  # Freq", nx);
    else if(hfDec == 6)
        snprintf(h.hint2, sizeof(h.hint2), "</> Pas  3 %s  0 Efface  # Freq", nx);
    else if(isFtx(hfDec))
        snprintf(h.hint2, sizeof(h.hint2), "</> Pas  3 %s  0 Synchro  # Freq", nx);
    else
        snprintf(h.hint2, sizeof(h.hint2), isSsb() ? "</> Pas  3 %s  # Freq  EXIT"
                                                   : "</> Pas  3 %s  8 Rech.  # Freq  EXIT", nx);

    h.on    = (st.state == SI4732_ST_ON) && (st.mode == mode);
    h.rssi  = st.rssi;
    h.snr   = st.snr;
    h.valid = st.valid;
    rm08_hfSet(&h);
}

#endif /* PLATFORM_RM08 */
