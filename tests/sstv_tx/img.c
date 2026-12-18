/*
 * Host bench of the SSTV picture of the RD-55 (band + logo):
 *   img <callsign> <out.rgb>      320 x 256 RGB888, as the transmitter gets it
 * Rows are asked the way the PD modes do (pairs), then checked against a
 * plain top-to-bottom reading.
 */
#include <stdio.h>
#include <string.h>
#include "../../openrtx/src/ui/default/ui_font.c"
#include "../../platform/drivers/SSTV/jpgd.c"
#include "../../platform/drivers/SSTV/sstv_image_RD55.c"
#include "../../platform/drivers/BT/btlink_RD55.c"
#include "../../openrtx/src/rtx/aprsmsg.c"
#include "../../openrtx/src/protocols/DECODERS/aprs_tx.c"

/* the bench has no radio position and computes no bearings */
bool declog_herePos(int32_t *lat_e5, int32_t *lon_e5)
{
    (void) lat_e5; (void) lon_e5;
    return false;
}

bool aprs_geo(int32_t a, int32_t b, int32_t c, int32_t d,
              uint32_t *dist_m, uint16_t *brg)
{
    (void) a; (void) b; (void) c; (void) d; (void) dist_m; (void) brg;
    return false;
}

/* what the radio answers on the Bluetooth link, and the state of the transmitter */
static uint8_t ans[64]; static size_t ansLen = 0; static int ansN = 0;
void rd55bt_write(const uint8_t *d, size_t n) { memcpy(ans, d, n); ansLen = n; ansN++; }
static uint8_t txState = 0;
uint8_t sstvsend_state(void) { return txState; }

void gfx_setPixel(point_t p, color_t c) { (void) p; (void) c; }

/* picture area of the external flash, in RAM (drivers/NVM/nvmem_RD55.c on the radio) */
static uint8_t area[RD55_IMG_SIZE];
static uint32_t opened = 0;
int rd55_imgRead(uint32_t off, void *data, size_t len)
{
    if(off + len > sizeof(area)) return -1;
    memcpy(data, area + off, len);
    return 0;
}
int rd55_imgBegin(uint32_t len)
{
    if((len == 0) || (len > sizeof(area))) return -13;
    memset(area, 0xFF, (len + 4095) / 4096 * 4096);
    opened = len;
    return 0;
}
int rd55_imgWrite(uint32_t off, const void *data, size_t len)
{
    if(off + len > opened) return -13;
    for(size_t i = 0; i < len; i++) area[off + i] &= ((const uint8_t *) data)[i];
    return 0;
}
uint16_t crc_ccitt(const void *data, const size_t len)
{
    const uint8_t *p = data; uint16_t c = 0;      /* as openrtx/src/core/crc.c */
    for(size_t i = 0; i < len; i++)
    {
        c ^= (uint16_t) (p[i] << 8);
        for(int k = 0; k < 8; k++) c = (c & 0x8000) ? (uint16_t) ((c << 1) ^ 0x1021) : (uint16_t) (c << 1);
    }
    return c;
}

static uint32_t txMem[(SSTVIMG_MEM_TX + 3) / 4], viewMem[(SSTVIMG_MEM_VIEW + 3) / 4];

/* a JPEG stored as the Bluetooth link does, then seen at the sizes the
 * transmitter and the screen ask for: <jpg> <out prefix> */
static int jpegViews(const char *jpg, const char *prefix, const char *call, int band)
{
    static uint8_t file[RD55_IMG_SIZE];
    FILE *f = fopen(jpg, "rb"); if(!f) return 1;
    size_t n = fread(file, 1, sizeof(file), f); fclose(f);
    uint16_t sum = 0;
    for(size_t o = 0; o < n; o += 64)
    {
        uint8_t blk[66]; size_t k = (n - o > 64) ? 64 : n - o;
        blk[0] = (uint8_t) (sum >> 8); blk[1] = (uint8_t) sum; memcpy(blk + 2, file + o, k);
        sum = crc_ccitt(blk, k + 2);
    }
    if(sstvimg_storeBegin(SSTVIMG_FMT_JPEG, (uint32_t) n, sum) != 0) return 1;
    for(size_t o = 0; o < n; o += 192)
        if(sstvimg_storeData((uint32_t) o, file + o, (n - o > 192) ? 192 : (uint32_t) (n - o)) != 0) return 1;
    if(sstvimg_storeEnd() != 0) return 1;

    static const uint16_t sz[4][2] = { {640, 496}, {320, 256}, {160, 128}, {160, 124} };
    static uint8_t r[640], g[640], b[640];
    int bad = 0;
    for(int k = 0; k < 4; k++)
    {
        sstvimg_t img;
        bool view = (sz[k][0] == 160);
        sstvimg_open(&img, call, band != 0, view ? (void *) viewMem : (void *) txMem,
                     view ? sizeof(viewMem) : sizeof(txMem), sz[k][0]);
        if(img.jpg == NULL) { bad++; continue; }
        char name[300]; snprintf(name, sizeof(name), "%s_%ux%u.rgb", prefix, sz[k][0], sz[k][1]);
        FILE *o = fopen(name, "wb");
        for(int y = 0; y < sz[k][1]; y++)
        {
            sstvimg_rowOf(&img, (uint16_t) y, sz[k][0], sz[k][1], r, g, b);
            for(int x = 0; x < sz[k][0]; x++) { fputc(r[x], o); fputc(g[x], o); fputc(b[x], o); }
        }
        /* a row asked again from further up: the decoder starts over */
        static uint8_t r2[640], g2[640], b2[640];
        sstvimg_rowOf(&img, 5, sz[k][0], sz[k][1], r2, g2, b2);
        sstvimg_rowOf(&img, (uint16_t) (sz[k][1] - 1), sz[k][0], sz[k][1], r2, g2, b2);
        if(memcmp(r, r2, sz[k][0]) || memcmp(g, g2, sz[k][0]) || memcmp(b, b2, sz[k][0])) bad++;
        fclose(o);
        printf("  %ux%u: scale 1/%u, memory %lu of %lu bytes%s\n", sz[k][0], sz[k][1], 1u << img.scale,
               (unsigned long) (sizeof(jpgd_t) + jpgd_stripBytes(img.jpg)),
               (unsigned long) (view ? sizeof(viewMem) : sizeof(txMem)), img.jpgBad ? " DECODE ERROR" : "");
        if(img.jpgBad) bad++;
    }
    /* without working memory: the logo of the firmware instead */
    sstvimg_t img;
    sstvimg_open(&img, call, true, NULL, 0, 320);
    if(img.jpg != NULL || img.flash) bad++;
    return bad;
}

int main(int argc, char **argv)
{
    if(argc >= 5)
    {
        int bad = jpegViews(argv[3], argv[4], argv[1], (argc < 6) || (argv[5][0] != '0'));
        printf("JPEG picture: %d faults\n", bad);
        return bad ? 1 : 0;
    }
    if(argc < 3) return 2;
    static uint8_t a[SSTV_H][3][SSTV_W], b[SSTV_H][3][SSTV_W];
    sstvimg_begin(argv[1], true, txMem, sizeof(txMem), SSTV_W);
    for(int y = 0; y < SSTV_H; y++) sstvimg_row((uint16_t) y, SSTV_W, SSTV_H, a[y][0], a[y][1], a[y][2]);
    /* again from the top, starting at row 4 as PD120 does */
    sstvimg_begin(argv[1], true, txMem, sizeof(txMem), SSTV_W);
    for(int y = 4; y < 252; y++) sstvimg_row((uint16_t) y, SSTV_W, SSTV_H, b[y][0], b[y][1], b[y][2]);
    int bad = 0;
    for(int y = 4; y < 252; y++) if(memcmp(a[y], b[y], sizeof(a[y])) != 0) bad++;
    /* a row asked again (going back) */
    sstvimg_row(100, SSTV_W, SSTV_H, b[0][0], b[0][1], b[0][2]);
    if(memcmp(a[100], b[0], sizeof(a[100])) != 0) bad++;
    FILE *f = fopen(argv[2], "wb");
    for(int y = 0; y < SSTV_H; y++)
        for(int x = 0; x < SSTV_W; x++)
            for(int c = 0; c < 3; c++) fputc(a[y][c][x], f);
    fclose(f);
    printf("rows that differ: %d, table read to %u of %u\n", bad, (unsigned) txImg.logoPos,
           (unsigned) sizeof(sstvLogo));

    /* the same picture from the external flash */
    int bad2 = 0;
    if(sstvimg_inFlash()) bad2++;                           /* nothing stored yet */
    if(sstvimg_install() != 0 || !sstvimg_inFlash()) bad2++;
    sstvimg_begin(argv[1], true, txMem, sizeof(txMem), SSTV_W);
    if(!txImg.flash) bad2++;
    for(int y = 0; y < SSTV_H; y++)
    {
        sstvimg_row((uint16_t) y, SSTV_W, SSTV_H, b[y][0], b[y][1], b[y][2]);
        if(memcmp(a[y], b[y], sizeof(a[y])) != 0) bad2++;
    }
    area[IMG_DATA + 1234] ^= 0x10;                          /* one bit wrong: not valid any more */
    flashState = -1;
    if(sstvimg_inFlash()) bad2++;
    sstvimg_begin(argv[1], true, txMem, sizeof(txMem), SSTV_W);
    sstvimg_row(200, SSTV_W, SSTV_H, b[0][0], b[0][1], b[0][2]);
    if(txImg.flash || memcmp(a[200], b[0], sizeof(a[200])) != 0) bad2++;
    /* a picture stored piece by piece, as the Bluetooth link does */
    {
        static uint8_t pic[30000];
        for(size_t i = 0; i < sizeof(pic); i++) pic[i] = (uint8_t) (i * 31 + (i >> 7));
        uint16_t sum = 0;
        for(size_t o = 0; o < sizeof(pic); o += 64)
        {
            uint8_t blk[66]; size_t n = (sizeof(pic) - o > 64) ? 64 : sizeof(pic) - o;
            blk[0] = (uint8_t) (sum >> 8); blk[1] = (uint8_t) sum; memcpy(blk + 2, pic + o, n);
            sum = crc_ccitt(blk, n + 2);
        }
        uint8_t fmt = 9; uint32_t len = 0;
        if(sstvimg_storeData(0, pic, 100) != -4) bad2++;                     /* not begun */
        if(sstvimg_storeBegin(7, 100, 0) != -4) bad2++;                      /* unknown format */
        if(sstvimg_storeBegin(SSTVIMG_FMT_JPEG, RD55_IMG_SIZE, 0) != -4) bad2++;   /* too long */
        if(sstvimg_storeBegin(SSTVIMG_FMT_JPEG, sizeof(pic), sum) != 0) bad2++;
        if(sstvimg_stored(NULL, NULL)) bad2++;                               /* nothing valid meanwhile */
        if(sstvimg_storeData(192, pic + 192, 192) != -4) bad2++;             /* not in order */
        int r = 0;
        for(size_t o = 0; o < sizeof(pic); o += 192)
            r |= sstvimg_storeData((uint32_t) o, pic + o, (sizeof(pic) - o > 192) ? 192 : (uint32_t) (sizeof(pic) - o));
        if(r != 0) bad2++;
        if(sstvimg_storeData(sizeof(pic), pic, 1) != -4) bad2++;             /* past the end */
        if(sstvimg_storeEnd() != 0) bad2++;
        if(!sstvimg_stored(&fmt, &len) || fmt != SSTVIMG_FMT_JPEG || len != sizeof(pic)) bad2++;
        if(sstvimg_inFlash()) bad2++;                                        /* a JPEG is not a logo */
        if(memcmp(area + IMG_DATA, pic, sizeof(pic)) != 0) bad2++;
        /* wrong checksum announced: refused at the end, nothing valid */
        if(sstvimg_storeBegin(SSTVIMG_FMT_JPEG, 1000, (uint16_t) (sum + 1)) != 0) bad2++;
        if(sstvimg_storeData(0, pic, 1000) != 0 || sstvimg_storeEnd() != -3) bad2++;
        if(sstvimg_stored(NULL, NULL)) bad2++;
        /* cut short: no end, then a restart of the radio */
        if(sstvimg_storeBegin(SSTVIMG_FMT_JPEG, 5000, 0) != 0 || sstvimg_storeData(0, pic, 192) != 0) bad2++;
        flashState = -1; pendOn = false;
        if(sstvimg_stored(NULL, NULL)) bad2++;
    }
    printf("picture from the flash: %d faults (stored, read back, damaged copy refused, piece by piece)\n", bad2);

    /* the transfer protocol, as a phone would speak it */
    int bad3 = 0;
    {
        static uint8_t pic[40000];
        for(size_t i = 0; i < sizeof(pic); i++) pic[i] = (uint8_t) (i * 29 + (i >> 6));
        uint16_t sum = 0;
        for(size_t o = 0; o < sizeof(pic); o += 64)
        {
            uint8_t blk[66]; size_t n = (sizeof(pic) - o > 64) ? 64 : sizeof(pic) - o;
            blk[0] = (uint8_t) (sum >> 8); blk[1] = (uint8_t) sum; memcpy(blk + 2, pic + o, n);
            sum = crc_ccitt(blk, n + 2);
        }
        uint8_t f[220]; uint32_t now = 1000; uint8_t seq = 0;
        #define SEND(type, pl, n, dmg, chunk) do { \
            f[0] = 0xA5; f[1] = (type); f[2] = ++seq; f[3] = (uint8_t) (n); memcpy(f + 4, (pl), (n)); \
            uint16_t c_ = crc_ccitt(f + 1, (size_t) (n) + 3); f[4 + (n)] = (uint8_t) (c_ >> 8); f[5 + (n)] = (uint8_t) c_; \
            if(dmg) f[6] ^= 0x04; \
            ansLen = 0; \
            for(size_t o_ = 0; o_ < (size_t) (n) + 6; o_ += (chunk)) { \
                size_t k_ = ((size_t) (n) + 6 - o_ > (chunk)) ? (chunk) : (size_t) (n) + 6 - o_; \
                btlink_rx(f + o_, k_, now); now += 3; } } while(0)
        #define ANS_OK(type, st) ((ansLen >= 7) && (ans[0] == 0xA5) && (ans[1] == ((type) | 0x80)) && (ans[2] == seq) && (ans[4] == (st)) && \
                                  (crc_ccitt(ans + 1, (size_t) ans[3] + 3) == (uint16_t) ((ans[4 + ans[3]] << 8) | ans[5 + ans[3]])))
        uint8_t pl[200];

        SEND(BTL_HELLO, pl, 0, 0, 20);
        if(!((ansLen == 18) && (ans[1] == 0x81) && (ans[4] == 1) && (ans[5] == BTLINK_MAX_DATA) && (rd32(ans + 6) == RD55_IMG_SIZE - 16))) bad3++;
        memcpy(pl, "\0\0\0\0x", 5);
        SEND(BTL_DATA, pl, 5, 0, 20);              if(!ANS_OK(BTL_DATA, BTL_BADREQ)) bad3++;   /* no BEGIN */
        pl[0] = SSTVIMG_FMT_JPEG; wr32(pl + 1, sizeof(pic)); pl[5] = (uint8_t) sum; pl[6] = (uint8_t) (sum >> 8);
        txState = 1; SEND(BTL_BEGIN, pl, 7, 0, 20); if(!ANS_OK(BTL_BEGIN, BTL_BUSY)) bad3++;   /* picture on the air */
        txState = 0; SEND(BTL_BEGIN, pl, 7, 1, 20); if(ansLen != 0) bad3++;                     /* damaged: no answer */
        SEND(BTL_BEGIN, pl, 7, 0, 7);              if(!ANS_OK(BTL_BEGIN, BTL_OK)) bad3++;
        uint32_t off = 0; int step = 0;
        while(off < sizeof(pic))
        {
            uint32_t n = (sizeof(pic) - off > 192) ? 192 : (uint32_t) (sizeof(pic) - off);
            wr32(pl, off); memcpy(pl + 4, pic + off, n);
            step++;
            if(step % 17 == 3) { SEND(BTL_DATA, pl, n + 4, 1, 50); if(ansLen != 0) bad3++; }          /* damaged on the air */
            if(step % 23 == 5)                                                                       /* a block jumped */
            {
                uint8_t q[8]; wr32(q, off + 192); q[4] = 1;
                SEND(BTL_DATA, q, 5, 0, 50); if(!ANS_OK(BTL_DATA, BTL_BADREQ) || rd32(ans + 5) != off) bad3++;
            }
            if(step % 29 == 7) { f[0] = 0xA5; f[1] = 3; f[2] = 9; btlink_rx(f, 3, now); now += 900; } /* a frame cut short */
            SEND(BTL_DATA, pl, n + 4, 0, (step % 3) ? 200 : 13);
            if(!ANS_OK(BTL_DATA, BTL_OK) || rd32(ans + 5) != off + n) bad3++;
            if(step % 11 == 2)                                                                       /* answer lost: sent again */
            {
                SEND(BTL_DATA, pl, n + 4, 0, 200);
                if(!ANS_OK(BTL_DATA, BTL_OK) || rd32(ans + 5) != off + n) bad3++;
            }
            off += n;
        }
        uint32_t d = 0, t = 0;
        if(!btlink_progress(&d, &t) || d != sizeof(pic) || t != sizeof(pic)) bad3++;
        SEND(BTL_END, pl, 0, 0, 20);               if(!ANS_OK(BTL_END, BTL_OK)) bad3++;
        uint8_t fmt = 9; uint32_t len = 0;
        if(!sstvimg_stored(&fmt, &len) || fmt != SSTVIMG_FMT_JPEG || len != sizeof(pic) ||
           memcmp(area + IMG_DATA, pic, sizeof(pic)) != 0 || btlink_count() != 1 || btlink_progress(NULL, NULL)) bad3++;
        SEND(BTL_END, pl, 0, 0, 20);               if(!ANS_OK(BTL_END, BTL_BADREQ)) bad3++;   /* twice */
        /* wrong checksum announced */
        pl[0] = SSTVIMG_FMT_LOGO; wr32(pl + 1, 300); pl[5] = 1; pl[6] = 2;
        SEND(BTL_BEGIN, pl, 7, 0, 20);             if(!ANS_OK(BTL_BEGIN, BTL_OK)) bad3++;
        wr32(pl, 0); memcpy(pl + 4, pic, 150); SEND(BTL_DATA, pl, 154, 0, 200);
        wr32(pl, 150); memcpy(pl + 4, pic + 150, 150); SEND(BTL_DATA, pl, 154, 0, 200);
        SEND(BTL_END, pl, 0, 0, 20);               if(!ANS_OK(BTL_END, BTL_CHECKSUM)) bad3++;
        if(sstvimg_stored(NULL, NULL)) bad3++;
        /* noise between frames, then a frame */
        uint8_t noise[40]; for(int i = 0; i < 40; i++) noise[i] = (uint8_t) (i * 37 + 0xA0);
        btlink_rx(noise, sizeof(noise), now); now += 700;
        SEND(BTL_HELLO, pl, 0, 0, 200);            if(!((ansLen == 18) && (ans[1] == 0x81) && (ans[10] == 0))) bad3++;
    }
    printf("transfer protocol: %d faults (order, repeats, damaged frames, busy, checksum)\n", bad3);
    bad2 += bad3;
    return (bad || bad2) ? 1 : 0;
}
