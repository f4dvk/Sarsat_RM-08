#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <stdbool.h>
#include "peripherals/gpio.h"
#include "interfaces/nvmem.h"
#include "core/nvmem_access.h"
#include "core/state.h"
#include "interfaces/cps_io.h"
#include "drivers/NVM/nvmem_RD55.h"
#include <setjmp.h>

#define FSZ 0x200000
#define W0 0x1C0000
#define W1 0x1D0000
#define EE1 0x1C4000
#define H0 0x1BE000         /* history sectors, H0 .. W0 */
#define I0 0x1D0000         /* picture area */
#define I1 imgEnd           /* 0x1F0000; 0x1FE000 for the radio that had the old, longer area */
static uint32_t imgEnd = 0x1F0000;
#define OUTSIDE(a) ((((a) < H0) || ((a) >= W1)) && (!imgAllowed || ((a) < I0) || ((a) >= I1)))
static int imgAllowed = 0;  /* the picture tests: writes in the picture area are expected */
static uint8_t mem[FSZ], orig[FSZ];
static uint8_t jedec[3] = {0xC4, 0x60, 0x15};
static int cs = 1, wren = 0, nbyte = 0, cmd = 0, bad = 0;
static uint32_t addr = 0;
static unsigned long nprog = 0, nerase = 0, nout = 0, nunk = 0;
/* power cut: after `cut` more flash modifications, everything stops */
static long cut = -1;
static jmp_buf cutJmp;
static unsigned rnd_s = 12345;
static unsigned rnd(void){ rnd_s = rnd_s * 1103515245u + 12345u; return (rnd_s >> 8) & 0xFFFFFF; }
static void cutCheck(void){ if(cut > 0 && --cut == 0){ cut = -1; cs = 1; wren = 0; longjmp(cutJmp, 1); } }

/* gpio model: only the chip select matters */
static int  g_mode(const struct gpioDev *d, const uint8_t p, const uint16_t m){(void)d;(void)p;(void)m;return 0;}
static void g_set(const struct gpioDev *d, const uint8_t p){ if((d==&GpioA)&&(p==15)){ if(!cs && (cmd==0x06)) wren=1; cs=1; } }
static void g_clr(const struct gpioDev *d, const uint8_t p){ if((d==&GpioA)&&(p==15)){ cs=0; nbyte=0; cmd=0; } }
static bool g_read(const struct gpioDev *d, const uint8_t p){(void)d;(void)p;return false;}
static const struct gpioApi api = { .mode=g_mode, .set=g_set, .clear=g_clr, .read=g_read };
const struct gpioDev GpioA = { .api=&api, .priv=NULL };
const struct gpioDev GpioB = { .api=&api, .priv=NULL };

void gpio_setMode(const void *port, const uint8_t pin, const uint16_t mode){(void)port;(void)pin;(void)mode;}
void delayUs(unsigned int us){(void)us;}
void delayMs(unsigned int ms){(void)ms;}
void sleepFor(unsigned int s, unsigned int ms){(void)s;(void)ms;}
long long getTick(void){ static long long t; return t += 1; }

#include "peripherals/spi.h"
/* as the real driver: (re)creates the bus lock, also after a simulated power cut */
int spiBitbang_init(const void *dev)
{
    const struct spiDevice *d = (const struct spiDevice *) dev;
    if(d->mutex != NULL) pthread_mutex_init(d->mutex, NULL);
    return 0;
}

/* SPI NOR model, one byte per call */
uint8_t spiBitbang_sendRecv(const void *priv, uint8_t d)
{
    (void) priv;
    if(cs) { bad++; return 0xFF; }
    uint8_t out = 0xFF;
    int n = nbyte++;
    if(n == 0) { cmd = d; if((cmd!=0x9F)&&(cmd!=0xAB)&&(cmd!=0xB9)&&(cmd!=0x05)&&(cmd!=0x06)&&(cmd!=0x03)&&(cmd!=0x02)&&(cmd!=0x20)) nunk++; return out; }
    switch(cmd)
    {
        case 0x9F: if(n <= 3) out = jedec[n-1]; break;
        case 0x05: out = 0; break;
        case 0x03:
            if(n <= 3) { addr = (n==1) ? ((uint32_t)d<<16) : addr | ((uint32_t)d << (8*(3-n))); }
            else { out = mem[addr % FSZ]; addr++; }
            break;
        case 0x02:
            if(n <= 3) { addr = (n==1) ? ((uint32_t)d<<16) : addr | ((uint32_t)d << (8*(3-n))); }
            else if(wren)
            {
                if(OUTSIDE(addr)) nout++;
                cutCheck();
                mem[addr % FSZ] &= d; nprog++;
                addr = (addr & ~0xFFu) | ((addr + 1) & 0xFF);
            }
            break;
        case 0x20:
            if(n <= 3) { addr = (n==1) ? ((uint32_t)d<<16) : addr | ((uint32_t)d << (8*(3-n))); }
            if((n == 3) && wren)
            {
                uint32_t s = addr & ~0xFFFu;
                if(OUTSIDE(s)) nout++;
                if(cut == 1)        /* cut during the erase: sector half erased */
                    for(int i = 0; i < 4096; i++) if(rnd() & 1) mem[(s + i) % FSZ] = 0xFF;
                cutCheck();
                memset(&mem[s % FSZ], 0xFF, 4096); nerase++; wren = 0;
            }
            break;
    }
    return out;
}

/* anything changed outside the settings/channels window and the history */
static int outside(void)
{
    return memcmp(mem, orig, H0) || memcmp(mem + W1, orig + W1, FSZ - W1);
}

/* the same, the picture area left out */
static int outsideImg(void)
{
    return memcmp(mem, orig, H0) || memcmp(mem + W1, orig + W1, I0 - W1) ||
           memcmp(mem + I1, orig + I1, FSZ - I1);
}

static int fails = 0;

/* stand-in for core/cps.c */
channel_t cps_getDefaultChannel()
{
    channel_t c; memset(&c, 0, sizeof(c));
    c.rx_frequency = c.tx_frequency = 430000000;
    return c;
}
#define CHECK(c, msg) do { if(!(c)) { printf("ECHEC: %s\n", msg); fails++; } else printf("ok: %s\n", msg); } while(0)

/* ------------------------------------------------------------------------
 * Y: cross-mode history (HISTO) and the EEEP page swap
 * --------------------------------------------------------------------- */
#include "protocols/DECODERS/declog.h"

typedef struct { uint8_t n; declog_histItem_t it[DECLOG_HIST]; } histSnap_t;

static void mkEntry(declog_entry_t *e, uint32_t key, unsigned v)
{
    memset(e, 0, sizeof(*e));
    e->key    = key;
    e->nlines = 2;
    e->rssi   = (int16_t) -(int) (60 + v % 50);
    snprintf(e->line[0], DECLOG_CHARS, "trame %u", v);
    snprintf(e->line[1], DECLOG_CHARS, "cle %08X", (unsigned) key);
}

static void histTake(histSnap_t *s)
{
    s->n = declog_histCount();
    for(uint8_t i = 0; i < s->n; i++) declog_histAt(i, &s->it[i]);
}

/* the history in RAM equals s (what the flash keeps: kind, content, time) */
static int histIs(const histSnap_t *s)
{
    if(declog_histCount() != s->n) return 0;
    for(uint8_t i = 0; i < s->n; i++)
    {
        declog_histItem_t it;
        if(!declog_histAt(i, &it)) return 0;
        if((it.kind != s->it[i].kind) || (it.e.key != s->it[i].e.key) ||
           (it.e.count != s->it[i].e.count) || (it.e.rssi != s->it[i].e.rssi) ||
           memcmp(it.e.line, s->it[i].e.line, sizeof(it.e.line)) ||
           (it.e.utc != declog_entryUtc(&s->it[i].e))) return 0;
    }
    return 1;
}

static void reboot(void)
{
    nvm_terminate(); nvm_init();
    declog_histClear();
    declog_histNvmLoad();
}

static void histTests(void)
{
    /* Y1: more distinct EEEP records than the 8 the page swap used to carry */
    memcpy(mem, orig, FSZ); nout = 0; nvm_terminate(); nvm_init();
    static uint8_t rec[11][200];
    unsigned long e0 = nerase;
    int werr = 0;
    for(unsigned pass = 0; pass < 60; pass++)
        for(int r = 0; r < 11; r++)
        {
            for(int k = 0; k < 200; k++) rec[r][k] = (uint8_t) (pass * 31 + r * 7 + k);
            if(nvm_write(1, 0, (uint32_t) (0x40 + r), rec[r], 200) < 0) werr++;
        }
    nvm_terminate(); nvm_init();
    int rerr = 0;
    for(int r = 0; r < 11; r++)
    {
        uint8_t b[200];
        if((nvm_read(1, 0, (uint32_t) (0x40 + r), b, 200) < 0) || memcmp(b, rec[r], 200)) rerr++;
    }
    CHECK(werr == 0 && rerr == 0 && (nerase - e0) > 30,
          "Y EEEP: 11 enregistrements distincts reecrits 60 fois, relus justes apres plusieurs compactages");

    /* Y2: the three items of the previous firmwares, EEEP records 8..11 */
    memcpy(mem, orig, FSZ); nout = 0; nvm_terminate(); nvm_init();
    histSnap_t old = { 3 };
    for(uint8_t i = 0; i < 3; i++)
    {
        memset(&old.it[i], 0, sizeof(old.it[i]));
        old.it[i].kind = (uint8_t) (2 + i);
        mkEntry(&old.it[i].e, 0x100u + i, 900u + i);
        old.it[i].e.count = (uint16_t) (i + 1);
        nvm_write(1, 0, 0x0008u + i, &old.it[i], 248);
    }
    uint8_t oh[2] = { 3, 248 };
    nvm_write(1, 0, 0x000Bu, oh, 2);
    declog_histClear();
    unsigned long pB = nprog, eB = nerase;
    uint32_t stB = declog_histStamp();
    declog_histNvmLoad();
    CHECK(histIs(&old), "Y migration: les 3 trames de l'ancien format sont reprises");
    CHECK(nprog == pB && nerase == eB && declog_histStamp() != stB,
          "Y migration: aucune ecriture au demarrage, sauvegarde demandee a la tache d'etat");
    CHECK(declog_histNvmSave() == 0, "Y migration: sauvegarde par la tache d'etat");
    uint8_t rh[2] = { 0xAA, 0xAA };
    nvm_read(1, 0, 0x000Bu, rh, 2);
    uint32_t magA, magB;
    memcpy(&magA, mem + H0, 4); memcpy(&magB, mem + H0 + 4096, 4);
    CHECK((rh[0] == 0) && (rh[1] == 0xAA) && ((magA == 0x54534948u) || (magB == 0x54534948u)),
          "Y migration: copie dans les secteurs dedies, anciens enregistrements reduits a 1 octet");
    reboot();
    CHECK(histIs(&old), "Y apres redemarrage: relu depuis les secteurs dedies, pas de 2e migration");

    /* Y3: ten items, the oldest pushed out, the time dated back once known */
    declog_entry_t e;
    for(unsigned v = 0; v < 12; v++)
    {
        mkEntry(&e, 0x200u + v, v);
        declog_histPush((uint8_t) (1 + v % 5), &e);
        if(v == 5) declog_setUtc(1764320000u);         /* GPS time from here */
    }
    histSnap_t s;
    histTake(&s);
    CHECK(s.n == DECLOG_HIST, "Y 12 trames poussees: les 10 plus recentes gardees");
    int dated = 0;
    for(uint8_t i = 0; i < s.n; i++) if(declog_entryUtc(&s.it[i].e) != 0) dated++;
    CHECK(dated == DECLOG_HIST, "Y heure connue pour toutes, y compris celles recues avant l'heure GPS");
    CHECK(declog_histNvmSave() == 0, "Y sauvegarde des 10 trames");
    reboot();
    CHECK(histIs(&s), "Y redemarrage: les 10 trames relues identiques, avec leur heure");

    /* Y4: copies in turn in the two sectors */
    uint32_t sa0, sb0, sa1, sb1;
    memcpy(&sa0, mem + H0 + 4, 4); memcpy(&sb0, mem + H0 + 4096 + 4, 4);
    declog_histNvmSave();
    memcpy(&sa1, mem + H0 + 4, 4); memcpy(&sb1, mem + H0 + 4096 + 4, 4);
    CHECK(((sa1 != sa0) != (sb1 != sb0)), "Y les sauvegardes alternent entre les deux secteurs");

    /* Y5: power cuts anywhere inside a save */
    histSnap_t saved = s, next;
    int cuts = 0, lost = 0;
    for(unsigned t = 0; t < 600; t++)
    {
        mkEntry(&e, 0x300u + (t % 23), 1000u + t);
        declog_histPush((uint8_t) (1 + t % 6), &e);
        histTake(&next);
        cut = 1 + (long) (rnd() % 2700);
        if(setjmp(cutJmp) == 0)
        {
            int r = declog_histNvmSave();
            cut = -1;
            if(r == 0) saved = next;
            continue;
        }
        cuts++;
        reboot();
        if(histIs(&next))       saved = next;
        else if(!histIs(&saved)) { lost++; break; }
    }
    printf("   %d coupures pendant une sauvegarde de l'historique\n", cuts);
    CHECK(cuts > 300 && lost == 0,
          "Y apres chaque coupure: historique d'avant ou d'apres la sauvegarde, jamais abime");
    CHECK(nout == 0 && !outside(), "Y rien hors de la fenetre et des deux secteurs d'historique");
}

/* N: picture area */
static void imageTests(void)
{
    static uint8_t pic[20000], back[20000];
    for(size_t i = 0; i < sizeof(pic); i++) pic[i] = (uint8_t) (i * 37 + (i >> 8));
    unsigned long p0, e0;

    /* factory image: nothing written before a picture is stored */
    memcpy(mem, orig, FSZ); nvm_terminate(); nvm_init();
    static uint8_t win[W1 - W0]; memcpy(win, mem + W0, sizeof(win));    /* as the start leaves it */
    p0 = nprog; e0 = nerase;
    CHECK(rd55_imgWrite(0, pic, 64) < 0 && nprog == p0, "N ecriture sans ouverture: refusee");
    CHECK(rd55_imgBegin(RD55_IMG_SIZE + 1) < 0 && rd55_imgBegin(0) < 0 && nerase == e0, "N taille hors zone: refusee");
    CHECK(rd55_imgRead(RD55_IMG_SIZE - 8, back, 16) < 0, "N lecture au-dela de la zone: refusee");
    CHECK(!outside(), "N rien modifie jusque-la");

    imgAllowed = 1;
    CHECK(rd55_imgBegin(sizeof(pic)) == 0, "N zone vierge d'usine: prise, effacee pour l'image");
    int w = 0;
    for(size_t o = 0; o < sizeof(pic); o += 256)
        w |= rd55_imgWrite((uint32_t) o, pic + o, (sizeof(pic) - o > 256) ? 256 : sizeof(pic) - o);
    CHECK(w == 0, "N image ecrite et relue bloc par bloc");
    CHECK(rd55_imgWrite(sizeof(pic) - 4, pic, 8) < 0, "N ecriture depassant la taille ouverte: refusee");
    CHECK(rd55_imgWrite(RD55_IMG_SIZE - 4, pic, 8) < 0, "N ecriture depassant la zone: refusee");
    CHECK(!memcmp(mem + W0, win, sizeof(win)), "N fenetre des reglages et canaux intacte");
    nvm_terminate(); nvm_init();
    CHECK(rd55_imgRead(0, back, sizeof(back)) == 0 && !memcmp(pic, back, sizeof(pic)), "N image relue identique apres redemarrage");
    CHECK(nout == 0 && !outsideImg(), "N rien hors des deux zones autorisees");

    /* a second, shorter picture over the first one */
    CHECK(rd55_imgBegin(5000) == 0 && rd55_imgWrite(0, pic + 100, 5000) == 0 &&
          rd55_imgRead(0, back, 5000) == 0 && !memcmp(pic + 100, back, 5000), "N seconde image ecrite par-dessus la premiere");
    CHECK(nout == 0 && !outsideImg(), "N rien hors des deux zones autorisees");

    /* the whole area */
    int r = rd55_imgBegin(RD55_IMG_SIZE);
    for(uint32_t o = 0; (r == 0) && (o < RD55_IMG_SIZE); o += sizeof(pic))
        r = rd55_imgWrite(o, pic, (RD55_IMG_SIZE - o > sizeof(pic)) ? sizeof(pic) : RD55_IMG_SIZE - o);
    CHECK(r == 0 && nout == 0 && !outsideImg(), "N image de la taille maximale: tient dans la zone");
    nvm_terminate(); nvm_init();
    CHECK(rd55_imgBegin(100) == 0, "N zone deja prise: reutilisable apres redemarrage");

    /* radio that ran a firmware up to rd55-v1.2.0: old marker at 0x1FD000,
     * a long picture reaching the power-on picture of the stock firmware */
    memcpy(mem, orig, FSZ);
    for(uint32_t a = 0x1D0000; a < 0x1FD000; a++) mem[a] = (uint8_t) (a * 7 + 1);
    memcpy(mem + 0x1FD000, "RD55IMG1", 8);
    static uint8_t before[FSZ]; memcpy(before, mem, FSZ);
    nvm_terminate(); nvm_init();
    imgEnd = 0x1FE000;
    CHECK(rd55_imgBegin(100) == 0 && rd55_imgWrite(0, pic, 100) == 0, "N ancienne zone: reprise, image ecrite");
    int ff = 1;
    for(uint32_t a = 0x1F0000; a < 0x1FE000; a++) if(mem[a] != 0xFF) ff = 0;
    CHECK(ff, "N ancienne zone: 0x1F0000-0x1FDFFF rendue effacee (image de demarrage d'origine)");
    CHECK(!memcmp(mem + 0x1EF000, "RD55IMG1", 8), "N ancienne zone: nouveau marqueur en 0x1EF000");
    CHECK(!memcmp(mem, before, W0) && !memcmp(mem + 0x1FE000, before + 0x1FE000, FSZ - 0x1FE000) && nout == 0,
          "N ancienne zone: rien d'autre modifie hors des zones du firmware");
    imgEnd = 0x1F0000;
    memcpy(before, mem, FSZ);
    nvm_terminate(); nvm_init();
    CHECK(rd55_imgBegin(100) == 0 && rd55_imgWrite(0, pic, 100) == 0 && nout == 0 &&
          !memcmp(mem + 0x1F0000, before + 0x1F0000, FSZ - 0x1F0000),
          "N ancienne zone: plus rien au-dela de 0x1F0000 ensuite");

    /* without the old marker, the same bytes above 0x1F0000 are never erased */
    memcpy(mem, orig, FSZ);
    for(uint32_t a = 0x1F0000; a < 0x1FA000; a++) mem[a] = (uint8_t) (a * 5 + 3);     /* a stock power-on picture */
    memcpy(before, mem, FSZ);
    nvm_terminate(); nvm_init();
    CHECK(rd55_imgBegin(100) == 0 && !memcmp(mem + 0x1F0000, before + 0x1F0000, FSZ - 0x1F0000) && nout == 0,
          "N image de demarrage d'origine presente: intacte");

    /* area holding foreign data: never touched */
    memcpy(mem, orig, FSZ);
    for(int i = 0; i < 300; i++) mem[I0 + 0x9000 + i] = (uint8_t) (i * 11 + 3);
    static uint8_t snap[0x1FE000 - I0]; memcpy(snap, mem + I0, sizeof(snap));
    nvm_terminate(); nvm_init();
    p0 = nprog; e0 = nerase;
    CHECK(rd55_imgBegin(sizeof(pic)) < 0 && rd55_imgWrite(0, pic, 64) < 0, "N zone occupee par des donnees inconnues: refusee");
    CHECK(nprog == p0 && nerase == e0 && !memcmp(snap, mem + I0, sizeof(snap)), "N zone laissee intacte");

    /* another flash chip */
    memcpy(mem, orig, FSZ); jedec[0] = 0xEF;
    nvm_terminate(); nvm_init();
    p0 = nprog; e0 = nerase;
    CHECK(rd55_imgBegin(100) < 0 && rd55_imgRead(0, back, 16) < 0 && nprog == p0 && nerase == e0 &&
          !memcmp(mem, orig, FSZ), "N puce flash non reconnue: ni lecture ni ecriture");
    jedec[0] = 0xC4;
    imgAllowed = 0;
    nvm_terminate();
}

/* ------------------------------------------------------------ channels -- */

static channel_t model[RD55_MAX_CHANNELS];
static int       mcount = 0;

static void mkChan(channel_t *c, unsigned id)
{
    memset(c, 0, sizeof(*c));
    for(size_t i = 0; i < sizeof(*c); i++) ((uint8_t *) c)[i] = (uint8_t) (id * 131u + i * 7u + (id >> 8));
}

static void reopen(void)
{
    cps_close(); nvm_terminate(); nvm_init(); cps_open(NULL);
}

/* list in flash == model */
static int same(const channel_t *m, int n)
{
    if(cps_rd55_channelCount() != n) return 0;
    for(int i = 0; i < n; i++)
    {
        channel_t c;
        if(cps_readChannel(&c, (uint16_t) i) != 0) return 0;
        if(memcmp(&c, &m[i], sizeof(c))) return 0;
    }
    channel_t c;
    if(n == RD55_APRS_POS) return 1;        /* list full: the next one is the APRS channel */
    return cps_readChannel(&c, (uint16_t) n) < 0;
}

/* the APRS channel (200): model, and comparison with what the driver gives */
static channel_t aprsModel;
static int       aprsHas = 0;

static void aprsName(channel_t *c)
{
    memset(c->name, 0, sizeof(c->name));
    memcpy(c->name, "APRS", 4);
}

static int aprsIs(const channel_t *m, int has)
{
    channel_t c;
    if(cps_readChannel(&c, RD55_APRS_POS) != 0) return 0;
    if(strcmp(c.name, "APRS")) return 0;
    if(!has) return (c.rx_frequency == 144800000u) && (c.tx_frequency == 144800000u)
                 && (cps_rd55_aprsTxFreq() == 144800000u);
    return !memcmp(&c, m, sizeof(c)) && (cps_rd55_aprsTxFreq() == m->tx_frequency);
}

static int aprsSame(void) { return aprsIs(&aprsModel, aprsHas); }

static int aprsWrite(unsigned id)
{
    channel_t c; mkChan(&c, id);
    if(cps_writeChannel(c, RD55_APRS_POS) != 0) return 0;
    aprsName(&c);
    aprsModel = c; aprsHas = 1;
    return 1;
}

/* one random operation on flash and model; returns 0 when it was refused */
static int doOp(unsigned id, channel_t *m, int *n)
{
    unsigned r = rnd() % 100;
    channel_t c; mkChan(&c, id);
    if((r < 45) && (*n < RD55_USER_CHANNELS))
    {
        int pos = cps_insertChannel(c, 0);
        if(pos != *n) return 0;
        m[(*n)++] = c;
    }
    else if((r < 80) && (*n > 0))
    {
        int pos = (int) (rnd() % (unsigned) *n);
        if(cps_writeChannel(c, (uint16_t) pos) != 0) return 0;
        m[pos] = c;
    }
    else if(*n > 0)
    {
        int pos = (int) (rnd() % (unsigned) *n);
        if(cps_deleteChannel(c, (uint16_t) pos) != 0) return 0;
        memmove(&m[pos], &m[pos + 1], (size_t) (*n - pos - 1) * sizeof(channel_t));
        (*n)--;
    }
    return 1;
}

static int channelTests(void)
{
    int f0 = fails;
    unsigned long e0 = nerase;

    /* F: factory image, random operations against the model */
    memcpy(mem, orig, FSZ); nout = 0; mcount = 0;
    nvm_init(); cps_open(NULL);
    CHECK(cps_rd55_channelCount() == 0, "F image d'usine: zone des canaux formatee, liste vide");
    aprsHas = 0;
    channel_t dummy; mkChan(&dummy, 3);
    CHECK(aprsSame(), "K canal APRS (200) present d'office: 144.800, nom APRS");
    CHECK(cps_deleteChannel(dummy, RD55_APRS_POS) < 0 && aprsSame(), "K canal APRS: suppression refusee");
    int refused = 0, diff = 0, adiff = 0;
    for(unsigned i = 0; i < 40000; i++)
    {
        if(!doOp(i, model, &mcount)) refused++;
        if((i % 97) == 50) { if(!aprsWrite(500000u + i)) refused++; }
        if((i % 1500) == 0) { reopen(); if(!same(model, mcount)) diff++; if(!aprsSame()) adiff++; }
    }
    reopen();
    CHECK(adiff == 0 && aprsSame(), "K canal APRS reecrit 400 fois au milieu des autres: relu identique, nom toujours APRS");
    printf("   %d canaux a la fin, %lu effacements de secteur\n", mcount, nerase - e0);
    CHECK(refused == 0, "F 40000 creations / modifications / suppressions acceptees");
    CHECK(diff == 0 && same(model, mcount), "F liste relue identique au modele, y compris apres redemarrages");
    CHECK(nerase - e0 > 100, "F les nettoyages de secteur ont bien eu lieu");
    CHECK(nout == 0 && !outside(), "F rien hors de la fenetre");

    /* G: full list */
    while(mcount < RD55_USER_CHANNELS)
    {
        channel_t c; mkChan(&c, 90000u + (unsigned) mcount);
        if(cps_insertChannel(c, 0) != mcount) break;
        model[mcount++] = c;
    }
    channel_t extra; mkChan(&extra, 1);
    CHECK(mcount == RD55_USER_CHANNELS && cps_insertChannel(extra, 0) < 0, "G liste pleine (199 + APRS): canal supplementaire refuse");
    CHECK(aprsWrite(600000u) && aprsSame(), "G liste pleine: le canal APRS reste modifiable");
    int bad2 = 0;
    for(unsigned i = 0; i < 3000; i++)
    {
        channel_t c; mkChan(&c, 70000u + i);
        int pos = (int) (rnd() % RD55_USER_CHANNELS);
        if(cps_writeChannel(c, (uint16_t) pos) != 0) bad2++; else model[pos] = c;
    }
    reopen();
    CHECK(bad2 == 0 && same(model, mcount) && aprsSame(), "G 3000 modifications liste pleine, relues identiques, canal APRS intact");

    /* H: power cuts at random points of random operations */
    static channel_t before[RD55_MAX_CHANNELS], after[RD55_MAX_CHANNELS];
    int nb, na, lost = 0, cuts = 0, alost = 0;
    unsigned long eH = nerase;
    for(unsigned t = 0; t < 12000; t++)
    {
        memcpy(before, model, sizeof(model)); nb = mcount;
        memcpy(after, model, sizeof(model));  na = mcount;
        unsigned save = rnd_s;
        /* the operation the model would get, without touching the flash state: replay after */
        cut = 1 + (long) (rnd() % 118);
        if((t % 7) == 0) cut = 1 + (long) (rnd() % 4500);   /* inside a cleaning too */
        rnd_s = save;
        if(setjmp(cutJmp) == 0)
        {
            doOp(200000u + t, after, &na);
            cut = -1;               /* finished before the cut */
            memcpy(model, after, sizeof(model)); mcount = na;
            continue;
        }
        cuts++;
        /* cut: the model op was applied to `after` only if doOp got that far;
         * rebuild both candidates and accept either */
        memcpy(after, before, sizeof(before)); na = nb;
        {
            unsigned keep = rnd_s; rnd_s = save;
            unsigned r = (rnd(), 0); (void) r;      /* same draw order as doOp */
            rnd_s = save;
            /* candidate after = operation fully applied, computed on the model only */
            unsigned rr = rnd() % 100; channel_t c; mkChan(&c, 200000u + t);
            if((rr < 45) && (na < RD55_USER_CHANNELS)) after[na++] = c;
            else if((rr < 80) && (na > 0)) { int pos = (int) (rnd() % (unsigned) na); after[pos] = c; }
            else if(na > 0) { int pos = (int) (rnd() % (unsigned) na);
                              memmove(&after[pos], &after[pos + 1], (size_t) (na - pos - 1) * sizeof(channel_t)); na--; }
            rnd_s = keep;
        }
        nvm_terminate(); nvm_init(); cps_open(NULL);
        if(!aprsSame()) { alost++; break; }
        if(same(after, na)) { memcpy(model, after, sizeof(model)); mcount = na; }
        else if(same(before, nb)) { memcpy(model, before, sizeof(model)); mcount = nb; }
        else { lost++; memcpy(model, before, sizeof(model)); mcount = nb; break; }
    }
    printf("   %d coupures simulees, %lu effacements pendant cette phase\n", cuts, nerase - eH);
    CHECK(cuts > 500, "H des coupures ont bien ete simulees");
    CHECK(lost == 0, "H apres chaque coupure: liste = etat d'avant ou etat d'apres, jamais autre chose");
    CHECK(alost == 0 && aprsSame(), "H le canal APRS survit a toutes ces coupures");

    /* L: power cuts while the APRS channel itself is written */
    int acuts = 0, abad = 0;
    for(unsigned t = 0; t < 4000; t++)
    {
        channel_t old = aprsModel; int oldHas = aprsHas;
        channel_t nw; mkChan(&nw, 700000u + t); aprsName(&nw);
        cut = 1 + (long) (rnd() % 118);
        if((t % 7) == 0) cut = 1 + (long) (rnd() % 4500);
        if(setjmp(cutJmp) == 0)
        {
            aprsWrite(700000u + t);
            cut = -1;
            continue;
        }
        acuts++;
        nvm_terminate(); nvm_init(); cps_open(NULL);
        if(aprsIs(&nw, 1)) { aprsModel = nw; aprsHas = 1; }
        else if(aprsIs(&old, oldHas)) { aprsModel = old; aprsHas = oldHas; }
        else { abad++; break; }
        if(!same(model, mcount)) { abad++; break; }
    }
    printf("   %d coupures pendant l'ecriture du canal APRS\n", acuts);
    CHECK(acuts > 300 && abad == 0, "L coupure pendant l'ecriture du canal APRS: ancien ou nouveau, liste intacte");
    CHECK(nout == 0 && !outside(), "H rien hors de la fenetre");

    /* I: the settings still work next to the channels */
    settings_t s, s2; memset(&s, 0x5A, sizeof(s));
    channel_t c; memset(&c, 0x21, sizeof(c)); vfoMem_t v; memset(&v, 0x43, sizeof(v));
    CHECK(nvm_writeSettingsAndVfos(&s, &c, &v) == 0, "I reglages enregistres avec la zone canaux en service");
    reopen();
    CHECK(nvm_readSettings(&s2) == 0 && !memcmp(&s, &s2, sizeof(s)) && same(model, mcount), "I reglages et canaux relus identiques");

    /* M: text of the APRS beacon, saved with the settings */
    CHECK(rd55_aprsText()[0] == '\0', "M texte de balise vide au depart");
    rd55_aprsTextSet("RD-55 PRO F4XXX/P");
    CHECK(nvm_writeSettings(&s) == 0, "M texte enregistre par la sauvegarde des reglages");
    reopen();
    CHECK(!strcmp(rd55_aprsText(), "RD-55 PRO F4XXX/P"), "M texte relu identique apres redemarrage");
    rd55_aprsTextSet("ABCDEFGHIJKLMNOPQRSTUVWXYZ");
    CHECK(strlen(rd55_aprsText()) == RD55_APRS_TEXT_LEN, "M texte trop long coupe a 20 caracteres");
    rd55_aprsTextSet("");
    nvm_writeSettingsAndVfos(&s, &c, &v);
    reopen();
    CHECK(rd55_aprsText()[0] == '\0' && nvm_readSettings(&s2) == 0 && !memcmp(&s, &s2, sizeof(s))
          && same(model, mcount), "M texte efface, reglages et canaux intacts");
    CHECK(nout == 0 && !outside(), "M rien hors de la fenetre");

    /* J: channel area holding foreign data */
    memcpy(mem, orig, FSZ);
    for(int i = 0; i < 300; i++) mem[EE1 + 0x2000 + i] = (uint8_t) (i * 13 + 5);
    static uint8_t snap2[W1 - EE1]; memcpy(snap2, mem + EE1, sizeof(snap2));
    nvm_terminate(); nvm_init(); cps_open(NULL);
    mkChan(&c, 5);
    CHECK(cps_insertChannel(c, 0) < 0, "J zone canaux occupee par des donnees inconnues: creation refusee");
    CHECK(cps_writeChannel(c, RD55_APRS_POS) < 0 && aprsIs(&c, 0), "J idem pour le canal APRS, lu a 144.800");
    CHECK(!memcmp(snap2, mem + EE1, sizeof(snap2)) && !outside(), "J zone canaux laissee intacte");
    return fails - f0 - (fails - f0);   /* failures already counted by CHECK */
}

int main(int argc, char **argv)
{
    FILE *f = fopen(argv[1], "rb");
    if(!f || fread(orig, 1, FSZ, f) != FSZ) { puts("image?"); return 2; }
    fclose(f);
    settings_t s, s2; channel_t c, c2; vfoMem_t v, v2;

    /* A: factory image */
    memcpy(mem, orig, FSZ);
    nvm_init();
    CHECK(nvm_readSettings(&s2) < 0, "A image d'usine: aucun reglage enregistre au depart");
    memset(&s, 0x11, sizeof(s)); memset(&c, 0x22, sizeof(c)); memset(&v, 0x33, sizeof(v));
    CHECK(nvm_writeSettingsAndVfos(&s, &c, &v) == 0, "A premiere ecriture acceptee");
    nvm_terminate(); nvm_init();
    CHECK(nvm_readSettings(&s2) == 0 && !memcmp(&s, &s2, sizeof(s)), "A reglages relus identiques apres redemarrage");
    CHECK(nvm_readVfoChannelData(&c2) == 0 && !memcmp(&c, &c2, sizeof(c)), "A VFO relu identique");
    CHECK(nvm_readVfoOther(&v2) == 0 && !memcmp(&v, &v2, sizeof(v)), "A second VFO relu identique");
    int werr = 0;
    for(int i = 0; i < 20000; i++)
    {
        ((uint8_t *) &s)[i % sizeof(s)] ^= (uint8_t) (i * 7 + 1);
        ((uint8_t *) &c)[i % sizeof(c)] ^= (uint8_t) (i * 5 + 3);
        if(nvm_writeSettingsAndVfos(&s, &c, (i & 1) ? &v : NULL) != 0) werr++;
        if((i % 997) == 0) { nvm_terminate(); nvm_init(); }
    }
    nvm_terminate(); nvm_init();
    CHECK(werr == 0, "A 20000 enregistrements sans erreur");
    CHECK(nvm_readSettings(&s2) == 0 && !memcmp(&s, &s2, sizeof(s)), "A derniers reglages relus identiques");
    CHECK(nvm_readVfoChannelData(&c2) == 0 && !memcmp(&c, &c2, sizeof(c)), "A dernier VFO relu identique");
    printf("   octets programmes %lu, secteurs effaces %lu\n", nprog, nerase);
    CHECK(nerase > 8, "A les rotations de secteur ont bien eu lieu");
    CHECK(nout == 0, "A aucune ecriture ni effacement hors fenetre (niveau SPI)");
    CHECK(!outside(), "A image identique a la sauvegarde hors de la fenetre");
    CHECK(nunk == 0 && bad == 0, "A aucune commande flash inattendue");

    /* D: direct attempts on protected addresses through the public API */
    unsigned long p0 = nprog, e0 = nerase;
    uint8_t junk[64]; memset(junk, 0, sizeof(junk));
    int r1 = nvm_write(0, 0, 0xC4C0, junk, sizeof(junk));
    int r2 = nvm_erase(0, 0, 0xC000, 4096);
    int r3 = nvm_write(0, 0, 0x0, junk, sizeof(junk));
    int r4 = nvm_erase(0, 0, 0x1FE000, 4096);
    int r5 = nvm_write(0, 0, W1 - 8, junk, 64);      /* straddles the end of the window */
    int r6 = nvm_erase(0, 0, W0 - 4096, 8192);       /* straddles the start */
    int r7 = nvm_write(0, 0, W0 - 1, junk, 2);
    CHECK(r1 < 0 && r2 < 0 && r3 < 0 && r4 < 0 && r5 < 0 && r6 < 0 && r7 < 0, "D ecritures/effacements interdits tous refuses");
    CHECK(nprog == p0 && nerase == e0 && nout == 0 && !outside(), "D aucune commande d'ecriture emise pour ces tentatives");
    nvm_terminate();

    /* B: window holding foreign data */
    memcpy(mem, orig, FSZ);
    for(int i = 0; i < 4096; i++) mem[W0 + 4096 + i] = (uint8_t) (i * 31 + 7);
    static uint8_t snap[W1 - W0]; memcpy(snap, mem + W0, sizeof(snap));
    p0 = nprog; e0 = nerase;
    nvm_init();
    CHECK(nvm_writeSettingsAndVfos(&s, &c, &v) != 0, "B fenetre occupee par des donnees inconnues: ecriture refusee");
    CHECK(nprog == p0 && nerase == e0 && !memcmp(snap, mem + W0, sizeof(snap)) && !outside(), "B rien n'a ete modifie");
    nvm_terminate();

    /* C: another flash chip */
    memcpy(mem, orig, FSZ);
    jedec[0] = 0xEF; p0 = nprog; e0 = nerase;
    nvm_init();
    CHECK(nvm_writeSettingsAndVfos(&s, &c, &v) != 0, "C puce flash non reconnue: ecriture refusee");
    CHECK(nprog == p0 && nerase == e0 && !memcmp(mem, orig, FSZ), "C rien n'a ete modifie");
    jedec[0] = 0xC4;
    nvm_terminate();

    /* E: window all 0xFF (already erased) */
    memcpy(mem, orig, FSZ); memset(mem + W0, 0xFF, W1 - W0);
    nvm_init();
    CHECK(nvm_writeSettingsAndVfos(&s, &c, &v) == 0 && nvm_readSettings(&s2) == 0 && !memcmp(&s, &s2, sizeof(s)), "E fenetre vierge (0xFF): utilisable");
    CHECK(nout == 0 && !outside(), "E rien hors fenetre");

    fails += channelTests();
    imageTests();
    histTests();

    printf("%s (%d echec)\n", fails ? "ECHEC" : "TOUT EST CORRECT", fails);
    return fails != 0;
}
