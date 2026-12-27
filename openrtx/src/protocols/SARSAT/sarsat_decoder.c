/* sarsat_decoder.c — see sarsat_decoder.h. */
#include "protocols/SARSAT/sarsat_decoder.h"
#include "protocols/SARSAT/audio_slicer.h"
#include "protocols/SARSAT/country_codes.h"
#include <stdio.h>
#include <string.h>
#include <math.h>
#include <stdarg.h>

static const char *protocol_name(ProtocolType p)
{
    switch (p) {
    case PROTOCOL_STANDARD_LOCATION: return "Standard Location";
    case PROTOCOL_NATIONAL_LOCATION: return "National Location";
    case PROTOCOL_USER_PROTOCOL:     return "User-Location";
    case PROTOCOL_TEST:              return "Test";
    case PROTOCOL_EMERGENCY_ELT:     return "ELT-DT Location";
    case PROTOCOL_EMERGENCY_EPIRB:   return "Emergency EPIRB";
    case PROTOCOL_EMERGENCY_PLB:     return "Emergency PLB";
    case PROTOCOL_RLS_LOCATION:      return "RLS Location";
    case PROTOCOL_SHIP_SECURITY:     return "Ship Security";
    default:                         return "Unknown";
    }
}

/* |deg| as "DDD.ddddd" with `dec` decimals, integer arithmetic only: the
 * MCU libc is built without float printf support (and we do not want to pull
 * it in just for this). Rounds half away from zero. */
void sarsat_fmt_deg(char *out, int out_sz, double deg, int dec)
{
    double a = fabs(deg);
    long scale = 1;
    for (int i = 0; i < dec; i++) scale *= 10;
    long v = (long)(a * (double)scale + 0.5);
    long ip = v / scale, fp = v % scale;
    snprintf(out, out_sz, "%ld.%0*ld", ip, dec, fp);
}

static void put_line(sarsat_result_t *o, const char *fmt, ...)
{
    if (o->n_lines >= SARSAT_MAX_LINES) return;
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(o->lines[o->n_lines], SARSAT_LINE_CHARS, fmt, ap);
    va_end(ap);
    o->n_lines++;
}

/* Emit `s` across as many lines as needed, breaking on spaces (<= 21 glyphs
 * per line). An optional `prefix` goes on the first line only. */
static void put_wrapped(sarsat_result_t *o, const char *prefix, const char *s)
{
    const int W = SARSAT_LINE_CHARS - 1;
    char buf[SARSAT_LINE_CHARS];
    int col = 0;

    if (prefix && *prefix) {
        col = (int)strlen(prefix);
        if (col > W) col = W;
        memcpy(buf, prefix, col);
    }

    while (*s == ' ') s++;
    while (*s && o->n_lines < SARSAT_MAX_LINES) {
        /* length of the next word */
        int wl = 0;
        while (s[wl] && s[wl] != ' ') wl++;

        if (col > 0 && col + 1 + wl > W) {          /* word won't fit -> flush */
            buf[col] = 0;
            put_line(o, "%s", buf);
            col = 0;
        }
        if (col > 0) buf[col++] = ' ';
        if (wl > W) wl = W;                          /* hard-split huge tokens */
        memcpy(buf + col, s, wl);
        col += wl;
        s += wl;
        while (*s == ' ') s++;
    }
    if (col > 0) { buf[col] = 0; put_line(o, "%s", buf); }
}

void sarsat_format_lines(sarsat_result_t *o)
{
    const BeaconInfo1G *in = &o->info;
    o->n_lines = 0;

    put_line(o, "1G %s%s  proto %u",
             (o->frame_bits == 144) ? "LONG" : "SHORT",
             in->is_test_message ? " TEST" : "", in->protocol_bits);
    if (in->bch1_fixed || in->bch2_fixed)
        /* un peu de bruit sur la liaison (ou l'enregistrement) a abime 1-3
         * bits, dans la marge garantie des codes BCH -- voir fix_crc1()/
         * fix_crc2() dans dec406_v1g.c -- la trame reste fiable. */
        put_line(o, "BCH fixed %u+%u bit", in->bch1_fixed, in->bch2_fixed);
    put_line(o, "ID %s", o->hex_id);
    put_wrapped(o, "", protocol_name(in->protocol));
    put_line(o, "Country %u", in->country_code);
    put_wrapped(o, "", get_country_name(in->country_code));

    if (in->position_default || (!in->has_position)) {
        put_line(o, "Position: none");
    } else if (in->lat != 0.0 || in->lon != 0.0) {
        char la[24], lo[24];
        sarsat_fmt_deg(la, sizeof(la), in->lat, 5);
        sarsat_fmt_deg(lo, sizeof(lo), in->lon, 5);
        put_line(o, "Lat %s %c", la, (in->lat >= 0) ? 'N' : 'S');
        put_line(o, "Lon %s %c", lo, (in->lon >= 0) ? 'E' : 'W');
        /* composite vs base (ELT-DT / National with offsets) */
        if ((in->base_lat != in->lat || in->base_lon != in->lon) &&
            (in->base_lat != 0.0 || in->base_lon != 0.0)) {
            char bla[24], blo[24];
            sarsat_fmt_deg(bla, sizeof(bla), in->base_lat, 3);
            sarsat_fmt_deg(blo, sizeof(blo), in->base_lon, 3);
            put_line(o, "base %s%s %s%s",
                     (in->base_lat < 0) ? "-" : "", bla,
                     (in->base_lon < 0) ? "-" : "", blo);
        }
    } else {
        put_line(o, "Position: invalid");
    }

    if (in->vessel_id[0])
        put_wrapped(o, "", in->vessel_id);
}

/* Energie AC (variance x blk) du bloc de blk echantillons qui commence en p. */
static int64_t blk_energy(const int16_t *p, int blk)
{
    int64_t sum = 0, sq = 0;
    for (int k = 0; k < blk; k++) { sum += p[k]; sq += (int64_t)p[k] * p[k]; }
    return sq - sum * sum / blk;
}

/* Debut de salve dans la fenetre (echantillon ou demarrer le tranchage).
 *
 * Le tranchage (audio_slicer.c, algorithme moricef) seuille a 1 % du plus fort
 * pic de correlation vu depuis le debut, et ce pic ne redescend jamais. Or la
 * fenetre de capture n'est pas calee sur la salve : elle commence souvent par
 * du souffle pleine echelle (pas de porteuse), qui gonfle ce pic au point
 * qu'une salve plus faible ne franchit plus le seuil -- mesure au banc
 * gen406 : 100 % d'echec au niveau PA4, meme sans bruit sur la porteuse.
 *
 * La porteuse non modulee de tete (~160 ms) capture le recepteur : l'energie
 * du discriminateur s'effondre. On cherche le premier bloc de 5 ms dont
 * l'energie est au moins BURST_DROP fois plus faible que le plus fort bloc
 * deja vu, et qui le reste sur BURST_HOLD blocs (20 ms), puis on demarre
 * juste apres (le claquement de capture tombe dans ce premier bloc). Sans
 * chute nette -- fenetre qui commence deja dans la salve, ou souffle faible
 * -- on garde la fenetre entiere : comportement inchange. Pas de tableau
 * (pile du RP2040 serree, voir rp2040/CMakeLists.txt). */
#define BURST_DROP 4    /* rapport d'energie, ~6 dB */
#define BURST_HOLD 4    /* blocs consecutifs sous le seuil */

static int burst_start(const int16_t *s, int n, int rate)
{
    const int blk  = rate / 200;
    const int nblk = n / blk;
    if (blk < 8 || nblk < BURST_HOLD + 2)
        return 0;

    int64_t emax = 0;
    for (int i = 0; i + BURST_HOLD < nblk; i++) {
        int64_t e = blk_energy(s + i * blk, blk);
        if (e > emax) { emax = e; continue; }
        if (e * BURST_DROP >= emax)
            continue;
        int held = 1;
        for (int j = 1; j < BURST_HOLD && held; j++)
            held = blk_energy(s + (i + j) * blk, blk) * BURST_DROP < emax;
        if (held)
            return (i + 1) * blk;
    }
    return 0;
}

/* Un essai de tranchage + decodage sur samples[0..n-1] ; meme retour que
 * sarsat_decode_window(). */
/* Trame tranchee (bits[0..len-1], 112 ou 144) -> BCH, champs, controles ;
 * meme retour que sarsat_decode_window(). */
static int frame_decode(const uint8_t *bits, int len, sarsat_result_t *out)
{
    out->frame_bits = len;

    char frame[145];
    for (int i = 0; i < len; i++) frame[i] = bits[i] ? '1' : '0';
    frame[len] = '\0';

    /* raw hex, 4 bits per nibble, sync bits included (matches dec406_hex) */
    for (int i = 0; i * 4 < len && i < (int)sizeof(out->raw_hex) - 1; i++) {
        int v = 0;
        for (int b = 0; b < 4 && i * 4 + b < len; b++)
            v = (v << 1) | bits[i * 4 + b];
        out->raw_hex[i] = "0123456789ABCDEF"[v & 0xF];
    }

    decode_1g_frame(frame, len, &out->info);
    out->crc_ok = !out->info.crc_error;

    /* Une trame CORRIGEE n'est acceptee qu'avec un mot de synchro de trame
     * exact (bits 16-24 : 000101111 normal, 011010000 test -- C/S T.001). Le
     * tranchage fabrique des trames-dechets a partir du souffle, et la
     * correction BCH en ramene une petite fraction sur un mot de code valide
     * (voir fix_crc1()) : ce mot de synchro, hors de la zone corrigee, les
     * ecarte a 99,6 %. Les trames valides SANS correction ne sont pas
     * concernees : comportement d'avant inchange pour elles. */
    if (out->crc_ok && (out->info.bch1_fixed || out->info.bch2_fixed) &&
        strncmp(frame + 15, "000101111", 9) != 0 &&
        strncmp(frame + 15, "011010000", 9) != 0)
        out->crc_ok = 0;

    if (!out->crc_ok)
        return -1;                      /* frame sliced but BCH uncorrectable */

    out->valid = 1;
    snprintf(out->hex_id, sizeof(out->hex_id), "%s", out->info.hex_id);
    sarsat_format_lines(out);
    return 1;
}

int sarsat_decode_bits(const uint8_t *bits, int len, sarsat_result_t *out)
{
    memset(out, 0, sizeof(*out));
    return frame_decode(bits, len, out);
}

static int decode_slice(const int16_t *samples, int n, int rate,
                        int32_t gnum, int32_t gden, sarsat_result_t *out)
{
    memset(out, 0, sizeof(*out));

    uint8_t bits[SLICER_MAX_BITS];
    int len = slicer_run(samples, n, rate, gnum, gden, bits);
    if (len != 112 && len != 144)
        return 0;                       /* no sync / no frame */
    return frame_decode(bits, len, out);
}

/*
 * Decision synchrone (RM-08, 2026-12-06), un second decodeur sur la meme
 * fenetre, essaye quand le trancheur echoue. Meme mesure que lui : Y1, le
 * produit de chaque bit par le precedent (signe : bit egal ou change). Mais
 * au lieu de deduire les bits des durees entre changements d'etat (une
 * duree mal lue decale toute la trame : 41 a 45 bits faux sur les salves
 * ratees, glissement au passage preambule -> synchro), les decisions sont
 * prises a cadence fixe : 400 bit/s +-1 % (5 debits), la phase et la
 * convention qui donnent un mot de synchro exact et la plus grande somme
 * des |Y1| sur la trame. Sur les salves enregistrees d'une balise d'essai :
 * toutes les salves completes decodees, contre une sur trois du premier coup
 * par le trancheur. Tampon de travail : Y1 normalise sur 16 bits.
 */
/* Y1 n'est garde qu'un echantillon sur SARSAT_BS_DECIM, sur 8 bits : la
 * phase des bits est cherchee par pas de SARSAT_BS_DECIM echantillons (7 a
 * 10 phases par bit au lieu de 30 a 40), Y1 etant une somme sur deux bits,
 * lisse a cette echelle ; banc simule : aussi bon que la copie complete.
 * 2,7 Ko a 12 kHz au lieu de 21,6 : l'arene du RD-55 n'a que ~4 Ko a cote du
 * moteur, le tas du C62 refusait 28,8 Ko d'un bloc (2026-12-06). Le RM-08,
 * ou la copie complete a ete validee sur l'air, la garde. */
#ifndef SARSAT_BS_DECIM
#if defined(PLATFORM_RM08)
#define SARSAT_BS_DECIM 1
#else
#define SARSAT_BS_DECIM 4
#endif
#endif
#if SARSAT_BS_DECIM > 1
typedef int8_t  bs_t;
#define BS_FULL 127
#else
typedef int16_t bs_t;
#define BS_FULL 32767
#endif

#define BS_MAXBITS 400

/* Tout le travail du second decodeur est dans son tampon, rien sur la pile :
 * avec ses tableaux locaux (~1,7 Ko) puis le decodage de la trame appele de
 * l'interieur (~1,6 Ko), il frolait les 4 Ko de la pile du fil rtx, et le
 * DM-1701 (registres flottants sauves en plus a chaque interruption) cessait
 * de decoder des que le second decodeur tournait (2026-12-06). Disposition :
 * en-tete, Y (2 bits d'echantillons, entiers 32 bits), une decision signee
 * par bit (BS_MAXBITS), puis Y1 reduit. Un seul pointeur statique (le tas du
 * RD-55 est compte au plus juste). */
typedef struct { int32_t nwork, ny; } bs_hdr_t;
static bs_hdr_t *bsBuf = NULL;
#define bsLen  ((bsBuf != NULL) ? (int)bsBuf->nwork : 0)
#define bsY    ((int32_t *)(bsBuf + 1))
#define bsBits ((bs_t *)(bsY + bsBuf->ny))
#define bsWork (bsBits + BS_MAXBITS)

int sarsat_decoder_work_bytes(int nsamples, int rate)
{
    return (int)sizeof(bs_hdr_t) + 2 * (rate / 400) * (int)sizeof(int32_t) +
           (BS_MAXBITS + nsamples / SARSAT_BS_DECIM + 1) * (int)sizeof(bs_t);
}

void *sarsat_decoder_set_work(void *buf, int nsamples, int rate)
{
    void *old = bsBuf;
    bsBuf = (bs_hdr_t *)buf;
    if (bsBuf != NULL) {
        bsBuf->ny    = 2 * (rate / 400);
        bsBuf->nwork = nsamples / SARSAT_BS_DECIM + 1;
    }
    return old;
}

/* Y1 de chaque echantillon (un sur SARSAT_BS_DECIM) dans bsWork, normalise.
 * Ni gain d'entree ni division 64 bits par echantillon : Y1 est renormalise
 * par son maximum, le gain n'y changeait rien (sauf a ecreter), et sur le
 * DM-1701 ces 32 000 divisions par fenetre la faisaient durer 90 a 175 ms,
 * plus que les blocs audio de 50 ms : les salves arrivaient trouees et plus
 * rien ne decodait (trace USB, 2026-12-06). */
static void bs_y1(const int16_t *s, int n, int nb)
{
    const int M = 2 * nb;
    const int64_t MM = (int64_t)M * M;
    int32_t *Y = bsY;
    int64_t mx = 1;
    int sh = 0;
    int32_t den = 1;
    for (int pass = 0; pass < 2; pass++) {
        memset(Y, 0, (size_t)M * sizeof(int32_t));
        int64_t P = 0;
        int32_t Ysum = 0;
        int k = 0, kmid = nb;
        for (int i = 0; i < n; i++) {
            if (++k >= M) k = 0;
            if (++kmid >= M) kmid = 0;
            const int32_t old = Y[k], mid = Y[kmid];
            const int32_t nw  = s[i];
            P    += (int64_t)mid * (nw - old);
            Ysum += nw - old;
            Y[k]  = nw;
            int64_t y1 = MM * P - (int64_t)nb * ((int64_t)Ysum * Ysum);
            if (pass == 0) {
                int64_t a = (y1 < 0) ? -y1 : y1;
                if (a > mx) mx = a;
            } else if ((i % SARSAT_BS_DECIM) == 0) {
                /* division 32 bits : |y1| et mx ramenes sous 2^31 / BS_FULL */
                bsWork[i / SARSAT_BS_DECIM] = (bs_t)((int32_t)(y1 >> sh) * BS_FULL / den);
            }
        }
        if (pass == 0) {
            while ((mx >> sh) > (int64_t)(0x7FFFFFFF / BS_FULL)) sh++;
            den = (int32_t)(mx >> sh);
            if (den < 1) den = 1;
        }
    }
}

/* bits 1..23 : bit egal au precedent (1) ou change (0), synchro normale et d'essai */
static uint32_t bs_pattern(const char *sync9)
{
    uint8_t b[24];
    for (int i = 0; i < 15; i++) b[i] = 1;
    for (int i = 0; i < 9; i++)  b[15 + i] = (uint8_t)(sync9[i] - '0');
    uint32_t p = 0;
    for (int k = 1; k < 24; k++) p = (p << 1) | (uint32_t)(b[k] == b[k - 1]);
    return p;
}

typedef struct { int64_t q; int nbq8, ph, conv, st; } bs_cand_t;

/* decision signee de chaque bit : > 0 = bit egal au precedent */
static int bs_eq(int nbq8, int ph, int conv, int n)
{
    bs_t *bv = bsBits;
    int K = 0;
    for (int k = 0; k < BS_MAXBITS; k++) {
        int idx = ph + ((k * nbq8) >> 8);
        if (idx >= n) break;
        bv[k] = (bs_t)(conv * bsWork[idx / SARSAT_BS_DECIM]);
        K = k + 1;
    }
    return K;
}

#define BS_MAG(v) ((v) < 0 ? -(int32_t)(v) : (int32_t)(v))

static int bitsync_try(const int16_t *s, int n, int rate, int32_t gnum, int32_t gden,
                       sarsat_result_t *out)
{
    if (bsBuf == NULL || (n - 1) / SARSAT_BS_DECIM >= bsLen || n < rate) return 0;
    const int nb = rate / 400;
    if (nb < 12 || 2 * nb > bsBuf->ny) return 0;
    (void)gnum; (void)gden;
    bs_y1(s, n, nb);

    const uint32_t pn = bs_pattern("000101111"), pt = bs_pattern("011010000");
    const uint32_t m23 = (1u << 23) - 1;
    static const int ppm[5] = { 0, -5, 5, -10, 10 };      /* pour mille */
    bs_cand_t c[3];
    int nc = 0;
    const bs_t *bv = bsBits;
    for (int r = 0; r < 5; r++) {
        int nbq8 = (int)(((int64_t)rate * 256 * (1000 + ppm[r])) / (400 * 1000));
        for (int ph = 0; ph < nb; ph += SARSAT_BS_DECIM) {
            for (int conv = -1; conv <= 1; conv += 2) {
                int K = bs_eq(nbq8, ph, conv, n);
                uint32_t w = 0;
                for (int k = 1; k < K; k++) {
                    w = ((w << 1) | (uint32_t)(bv[k] > 0)) & m23;
                    int st = k - 23;                     /* bit 0 de la trame */
                    if (st < 0 || st + 112 > K) continue;
                    if (w != pn && w != pt) continue;
                    int len = (st + 144 <= K) ? 144 : 112;
                    int64_t q = 0;
                    for (int j = 1; j < len; j++) q += BS_MAG(bv[st + j]);
                    int slot = -1;
                    if (nc < 3) slot = nc++;
                    else {
                        int lo = 0;
                        for (int i = 1; i < 3; i++) if (c[i].q < c[lo].q) lo = i;
                        if (q > c[lo].q) slot = lo;
                    }
                    if (slot >= 0) {
                        c[slot].q = q; c[slot].nbq8 = nbq8; c[slot].ph = ph;
                        c[slot].conv = conv; c[slot].st = st;
                    }
                }
            }
        }
    }
    int rc = 0;
    for (int pass = 0; pass < nc; pass++) {
        int best = 0;
        for (int i = 1; i < nc; i++) if (c[i].q > c[best].q) best = i;
        bs_cand_t cb = c[best];
        c[best].q = -1;
        if (cb.q < 0) break;
        int K = bs_eq(cb.nbq8, cb.ph, cb.conv, n);
        uint8_t bits[SLICER_MAX_BITS];
        bits[0] = 1;
        int len = 144;
        for (int k = 1; k < 144; k++) {
            if (cb.st + k >= K) { len = 0; break; }
            bits[k] = (bv[cb.st + k] > 0) ? bits[k - 1] : (uint8_t)(1 - bits[k - 1]);
            if (k == 24 && bits[24] == 0) { len = 112; }   /* drapeau de format : trame courte */
            if (len == 112 && k == 111) break;
        }
        if (len == 0) continue;
        memset(out, 0, sizeof(*out));
        int r = frame_decode(bits, len, out);
        if (r == 1) return 1;
        if (r < 0) rc = -1;
    }
    return rc;
}

/* Deux essais, sans regression possible : la fenetre entiere d'abord (le
 * comportement d'origine, qui reste prioritaire), puis, faute de trame
 * valide, depuis le debut de salve (burst_start()). Le seuil du tranchage
 * depend de ce qui precede la salve dans les deux sens : un souffle fort le
 * gonfle et fait rater une salve faible (cas du banc gen406), mais sur une
 * salve forte il evite au contraire de reagir aux petites fluctuations de la
 * porteuse (cas de l'enregistrement reel du 2026-08-13, qui ne decode QUE
 * sur la fenetre entiere). Aucun des deux points de depart ne convient
 * toujours, d'ou les deux essais. Le second ne coute que sur un echec. */
int sarsat_decode_window(const int16_t *samples, int n, int rate,
                         int32_t gain_num, int32_t gain_den,
                         sarsat_result_t *out)
{
    int rc = decode_slice(samples, n, rate, gain_num, gain_den, out);
    if (rc == 1)
        return 1;

    const int start = burst_start(samples, n, rate);
    int rc2 = 0;
    if (start > 0) {
        rc2 = decode_slice(samples + start, n - start, rate, gain_num, gain_den, out);
        if (rc2 == 1)
            return 1;
    }

    /* le second decodeur, a cadence fixe, sur toute la fenetre */
    int rc3 = bitsync_try(samples, n, rate, gain_num, gain_den, out);
    if (rc3 == 1)
        return 1;

    if (start <= 0)
        return (rc != 0) ? decode_slice(samples, n, rate, gain_num, gain_den, out) : rc3;
    if (rc2 != 0)
        return decode_slice(samples + start, n - start, rate, gain_num, gain_den, out);
    if (rc < 0)                         /* le 1er essai etait alle plus loin : */
        return decode_slice(samples, n, rate, gain_num, gain_den, out);   /* on restitue son resultat */
    return rc3;
}
