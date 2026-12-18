/*
 * aprs_tlm.c -- APRS telemetry with its definitions (see aprs_tlm.h).
 *
 * The definitions are kept as the station sent them (one list per kind) and
 * read when a report is shown: no parsing work and no table per channel in
 * RAM. Small buffers only: the decoder runs on the short rtx thread stack.
 */
#include "protocols/DECODERS/aprs_tlm.h"
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#if defined(PLATFORM_RD55)
#define TLMDEF_N   4            /* stations remembered (RAM is short here) */
#else
#define TLMDEF_N   8
#endif
#define TLMDEF_LEN 63           /* a message body (67) without "PARM."   */

enum { D_PARM = 0, D_UNIT, D_EQNS, D_BITS, D_KINDS };

typedef struct {
    char     call[10];          /* station described, "" = free           */
    uint32_t used;              /* last definition heard (tlmClock)       */
    char     def[D_KINDS][TLMDEF_LEN];
} tlmdef_t;

/* C62: in the PSRAM, as the other large buffers (the internal RAM feeds the
 * decoders' malloc); that section is not cleared at boot: defsReady does it */
#if defined(PLATFORM_C62)
#define TLM_RAM __attribute__((section(".psram_section")))
#else
#define TLM_RAM
#endif
static tlmdef_t        defs[TLMDEF_N] TLM_RAM;
static bool            defsReady;
static uint32_t        tlmClock;

static void defsInit(void)
{
    if(!defsReady)
    {
        memset(defs, 0, sizeof(defs));
        defsReady = true;
    }
}
static aprstlm_lines_t lines;

/* callsign as a key: upper case, no spaces, "-0" = no SSID */
static void callKey(char *d, const char *s)
{
    int n = 0;
    for(; *s && (n < 9); s++)
    {
        char c = *s;
        if(c == ' ') continue;
        if((c >= 'a') && (c <= 'z')) c = (char) (c - 'a' + 'A');
        d[n++] = c;
    }
    d[n] = '\0';
    if((n >= 2) && (d[n - 2] == '-') && (d[n - 1] == '0')) d[n - 2] = '\0';
}

static tlmdef_t *findDef(const char *key)
{
    for(int i = 0; i < TLMDEF_N; i++)
        if((defs[i].call[0] != '\0') && (strcmp(defs[i].call, key) == 0))
            return &defs[i];
    return NULL;
}

/* field idx of a comma separated list, spaces around it taken off;
 * false when absent or empty */
static bool field(const char *list, int idx, char *out, int cap)
{
    out[0] = '\0';
    const char *p = list;
    for(int i = 0; i < idx; i++)
    {
        p = strchr(p, ',');
        if(p == NULL) return false;
        p++;
    }
    while(*p == ' ') p++;
    int n = 0;
    while(*p && (*p != ',') && (n < cap - 1)) out[n++] = *p++;
    while((n > 0) && (out[n - 1] == ' ')) n--;
    out[n] = '\0';
    return n > 0;
}

/* a decimal number of an EQNS list ("-0.0039", "2.5e-5", "40"); false when
 * it is not one (the default coefficient stays) */
static bool number(const char *s, float *v)
{
    bool  neg = false;
    float r   = 0.0f;
    int   dig = 0;
    if((*s == '+') || (*s == '-')) neg = (*s++ == '-');
    while((*s >= '0') && (*s <= '9')) { r = r * 10.0f + (float) (*s++ - '0'); dig++; }
    if(*s == '.')
    {
        float f = 0.1f;
        s++;
        while((*s >= '0') && (*s <= '9')) { r += f * (float) (*s++ - '0'); f *= 0.1f; dig++; }
    }
    if(dig == 0) return false;
    if((*s == 'e') || (*s == 'E'))
    {
        bool en = false;
        int  e  = 0;
        s++;
        if((*s == '+') || (*s == '-')) en = (*s++ == '-');
        while((*s >= '0') && (*s <= '9') && (e < 40)) e = e * 10 + (*s++ - '0');
        while(e-- > 0) r = en ? (r / 10.0f) : (r * 10.0f);
    }
    if(*s != '\0') return false;
    *v = neg ? -r : r;
    return true;
}

/* hundredths as "12", "12.5", "12.55", "-3.07"; "-" for an empty field */
static void fmtVal(char *d, int cap, int32_t v)
{
    if(v == TLM_NONE) { snprintf(d, cap, "-"); return; }
    const char *sg = (v < 0) ? "-" : "";
    long a = (v < 0) ? -(long) v : (long) v;
    if((a % 100) == 0)     snprintf(d, cap, "%s%ld", sg, a / 100);
    else if((a % 10) == 0) snprintf(d, cap, "%s%ld.%ld", sg, a / 100, (a % 100) / 10);
    else                   snprintf(d, cap, "%s%ld.%02ld", sg, a / 100, a % 100);
}

/* append to a line, cut at its end */
static void app(char *d, int cap, const char *fmt, ...)
{
    int n = (int) strlen(d);
    if(n >= cap - 1) return;
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(d + n, (size_t) (cap - n), fmt, ap);
    va_end(ap);
}

char aprstlm_noteDef(const char *to, const char *text)
{
    static const char kinds[D_KINDS][6] = {"PARM.", "UNIT.", "EQNS.", "BITS."};
    int k = 0;
    while((k < D_KINDS) && (strncmp(text, kinds[k], 5) != 0)) k++;
    if(k == D_KINDS) return 0;

    char key[10];
    callKey(key, to);
    if(key[0] == '\0') return 0;
    defsInit();

    tlmdef_t *d = findDef(key);
    if(d == NULL)
    {
        /* a free slot, or the station not heard of for the longest time */
        d = &defs[0];
        for(int i = 0; i < TLMDEF_N; i++)
        {
            if(defs[i].call[0] == '\0') { d = &defs[i]; break; }
            if(defs[i].used < d->used) d = &defs[i];
        }
        memset(d, 0, sizeof(*d));
        strcpy(d->call, key);
    }
    d->used = ++tlmClock;

    const char *s = text + 5;
    while(*s == ' ') s++;
    strncpy(d->def[k], s, TLMDEF_LEN - 1);
    d->def[k][TLMDEF_LEN - 1] = '\0';
    return "PUEB"[k];
}

const char *aprstlm_defName(char kind)
{
    switch(kind)
    {
        case 'P': return "names";
        case 'U': return "units";
        case 'E': return "scaling";
        case 'B': return "bits, title";
        default:  return "";
    }
}

const aprstlm_lines_t *aprstlm_format(const char *src, const aprs_info_t *in)
{
    memset(&lines, 0, sizeof(lines));
    defsInit();

    char key[10];
    callKey(key, src);
    const tlmdef_t *d = findDef(key);
    const char *parm = d ? d->def[D_PARM] : "";
    const char *unit = d ? d->def[D_UNIT] : "";
    const char *eqns = d ? d->def[D_EQNS] : "";
    const char *bitd = d ? d->def[D_BITS] : "";

    char nm[16], un[14], tx[16];

    /* bits with a name: shown by name, else as the raw 0 / 1 string */
    bool named = false;
    for(int j = 0; (j < 8) && !named; j++)
        named = field(parm, 5 + j, nm, sizeof(nm));

    /* BITS.bbbbbbbb,title: the title after the first comma; it heads the
     * report in place of "TLM" (the log has 8 lines an entry) */
    const char *t = strchr(bitd, ',');
    if(t != NULL)
    {
        t++;
        while(*t == ' ') t++;
    }
    bool titled = (t != NULL) && (*t != '\0');
    if(!titled)
        app(lines.head, sizeof(lines.head), "TLM");
    if(in->tlm_seq >= 0)
        app(lines.head, sizeof(lines.head), "%s#%d", titled ? "" : " ", in->tlm_seq);
    if(titled)
        app(lines.head, sizeof(lines.head), "%s%s", (lines.head[0] != '\0') ? " " : "", t);
    else if((in->tlm_bits[0] != '\0') && !named)
        app(lines.head, sizeof(lines.head), " bits %s", in->tlm_bits);

    /* A1..A5: name=value unit, the value through a*x^2 + b*x + c */
    for(int i = 0; i < in->tlm_n; i++)
    {
        int32_t h = in->tlm_a[i];
        if(h == TLM_NONE) continue;
        if(!field(parm, i, nm, sizeof(nm)))
            snprintf(nm, sizeof(nm), "A%d", i + 1);
        field(unit, i, un, sizeof(un));

        if(eqns[0] != '\0')
        {
            float a = 0.0f, b = 1.0f, c = 0.0f, k;
            if(field(eqns, 3 * i,     tx, sizeof(tx)) && number(tx, &k)) a = k;
            if(field(eqns, 3 * i + 1, tx, sizeof(tx)) && number(tx, &k)) b = k;
            if(field(eqns, 3 * i + 2, tx, sizeof(tx)) && number(tx, &k)) c = k;
            float x = (float) h / 100.0f;
            float v = ((a * x) + b) * x + c;
            float q = v * 100.0f;
            if(q >  2.0e9f) q =  2.0e9f;
            if(q < -2.0e9f) q = -2.0e9f;
            h = (int32_t) ((q >= 0.0f) ? (q + 0.5f) : (q - 0.5f));
        }
        /* the unit sticks to the value ("12.6V", "1013hPa"): the log wraps
         * its lines at the spaces, a unit alone on a line reads badly */
        fmtVal(tx, sizeof(tx), h);
        app(lines.vals, sizeof(lines.vals), "%s%s=%s%s",
            (lines.vals[0] != '\0') ? " " : "", nm, tx, un);
    }

    /* B1..B8 with a name: those on (state = the BITS. sense, 1 by default),
     * with their label when the UNIT. list gives one */
    if((in->tlm_bits[0] != '\0') && named)
    {
        char sense[10];
        field(bitd, 0, sense, sizeof(sense));
        bool any = false;
        app(lines.bits, sizeof(lines.bits), "on:");
        for(int j = 0; (j < 8) && (in->tlm_bits[j] != '\0'); j++)
        {
            if(!field(parm, 5 + j, nm, sizeof(nm))) continue;
            char on = ((j < (int) strlen(sense)) && ((sense[j] == '0') || (sense[j] == '1')))
                    ? sense[j] : '1';
            if(in->tlm_bits[j] != on) continue;
            if(field(unit, 5 + j, un, sizeof(un)))
                app(lines.bits, sizeof(lines.bits), " %s=%s", nm, un);
            else
                app(lines.bits, sizeof(lines.bits), " %s", nm);
            any = true;
        }
        if(!any) app(lines.bits, sizeof(lines.bits), " -");
    }

    return &lines;
}
