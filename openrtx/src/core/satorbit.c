/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * satorbit.c -- see core/satorbit.h.
 *
 * SGP4, near-Earth branch, from the equations of Spacetrack Report #3
 * (Hoots and Roehrich, 1980) as revised by Vallado, Crawford, Hujsak and
 * Kelso (AIAA 2006-6753): the un-Kozai of the mean motion, the perigee
 * dependent s and q0 terms, the secular and long-period terms, Kepler's
 * equation by Newton-Raphson, then the short-period terms. Checked against
 * the sgp4 library of Rhodes (Python) on the TLEs of the amateur satellites
 * (bench in the scratchpad of 2026-12-07: positions to the metre).
 */
#include "core/satorbit.h"
#include <math.h>
#include <string.h>

#define PI2     6.283185307179586
#define DEG     0.017453292519943295
#define C_KMS   299792.458

/* WGS-72: the constants the elements are fitted with */
#define RE_KM   6378.135
#define XKE     0.07436691613317342     /* sqrt(mu) in earth radii^1.5 / min */
#define J2      0.001082616
#define J3      (-0.00000253881)
#define J4      (-0.00000165597)
#define J3OJ2   (J3 / J2)
#define X2O3    (2.0 / 3.0)

/* (x)^(2/3) */
static double pow23(double x)
{
    double c = cbrt(x);
    return c * c;
}

int sat_init(sat_sgp4_t *s, const sat_elem_t *e)
{
    memset(s, 0, sizeof(*s));
    if(!(e->nRevDay > 0.5) || !(e->nRevDay < 20.0)) return SAT_E_ELEM;
    if(!(e->ecc >= 0.0f) || !(e->ecc < 0.99f))       return SAT_E_ELEM;

    s->epoch = e->epoch;
    s->inclo = (double) e->inclDeg * DEG;
    s->nodeo = (double) e->raanDeg * DEG;
    s->argpo = (double) e->argpDeg * DEG;
    s->mo    = (double) e->maDeg * DEG;
    s->ecco  = (double) e->ecc;
    s->bstar = (double) e->bstar;
    double noKozai = e->nRevDay * PI2 / 1440.0;            /* rad / min */

    double cosio  = cos(s->inclo);
    double sinio  = sin(s->inclo);
    double cosio2 = cosio * cosio;
    double ecco   = s->ecco;
    double omeosq = 1.0 - ecco * ecco;
    double rteosq = sqrt(omeosq);

    /* the mean motion of the elements is Kozai's: Brouwer's one */
    double ak   = pow23(XKE / noKozai);
    double d1   = 0.75 * J2 * (3.0 * cosio2 - 1.0) / (rteosq * omeosq);
    double del  = d1 / (ak * ak);
    double adel = ak * (1.0 - del * del - del * (1.0 / 3.0 + 134.0 * del * del / 81.0));
    del         = d1 / (adel * adel);
    double no   = noKozai / (1.0 + del);
    double ao   = pow23(XKE / no);

    double po    = ao * omeosq;
    double con42 = 1.0 - 5.0 * cosio2;
    double con41 = -con42 - cosio2 - cosio2;
    double posq  = po * po;
    double rp    = ao * (1.0 - ecco);

    if(rp < 1.0)                return SAT_E_ELEM;     /* perigee underground */
    if((PI2 / no) >= 225.0)     return SAT_E_DEEP;

    s->isimp = (rp < (220.0 / RE_KM + 1.0)) ? 1 : 0;

    /* s and q0, for a low perigee */
    double sfour  = 78.0 / RE_KM + 1.0;
    double qzms24 = pow((120.0 - 78.0) / RE_KM, 4.0);
    double perige = (rp - 1.0) * RE_KM;
    if(perige < 156.0)
    {
        sfour = perige - 78.0;
        if(perige < 98.0) sfour = 20.0;
        qzms24 = pow((120.0 - sfour) / RE_KM, 4.0);
        sfour  = sfour / RE_KM + 1.0;
    }

    double pinvsq = 1.0 / posq;
    double tsi    = 1.0 / (ao - sfour);
    double eta    = ao * ecco * tsi;
    double etasq  = eta * eta;
    double eeta   = ecco * eta;
    double psisq  = fabs(1.0 - etasq);
    double tsi2   = tsi * tsi;
    double coef   = qzms24 * tsi2 * tsi2;
    double coef1  = coef / pow(psisq, 3.5);
    double cc2    = coef1 * no * (ao * (1.0 + 1.5 * etasq + eeta * (4.0 + etasq)) +
                    0.375 * J2 * tsi / psisq * con41 * (8.0 + 3.0 * etasq * (8.0 + etasq)));
    double cc1    = s->bstar * cc2;
    double cc3    = 0.0;
    if(ecco > 1.0e-4) cc3 = -2.0 * coef * tsi * J3OJ2 * no * sinio / ecco;
    double x1mth2 = 1.0 - cosio2;
    double cc4    = 2.0 * no * coef1 * ao * omeosq *
                    (eta * (2.0 + 0.5 * etasq) + ecco * (0.5 + 2.0 * etasq) -
                     J2 * tsi / (ao * psisq) *
                     (-3.0 * con41 * (1.0 - 2.0 * eeta + etasq * (1.5 - 0.5 * eeta)) +
                      0.75 * x1mth2 * (2.0 * etasq - eeta * (1.0 + etasq)) * cos(2.0 * s->argpo)));
    double cc5    = 2.0 * coef1 * ao * omeosq * (1.0 + 2.75 * (etasq + eeta) + eeta * etasq);

    /* secular rates */
    double cosio4 = cosio2 * cosio2;
    double temp1  = 1.5 * J2 * pinvsq * no;
    double temp2  = 0.5 * temp1 * J2 * pinvsq;
    double temp3  = -0.46875 * J4 * pinvsq * pinvsq * no;
    s->mdot    = no + 0.5 * temp1 * rteosq * con41 +
                 0.0625 * temp2 * rteosq * (13.0 - 78.0 * cosio2 + 137.0 * cosio4);
    s->argpdot = -0.5 * temp1 * con42 + 0.0625 * temp2 * (7.0 - 114.0 * cosio2 + 395.0 * cosio4) +
                 temp3 * (3.0 - 36.0 * cosio2 + 49.0 * cosio4);
    double xhdot1 = -temp1 * cosio;
    s->nodedot = xhdot1 + (0.5 * temp2 * (4.0 - 19.0 * cosio2) + 2.0 * temp3 * (3.0 - 7.0 * cosio2)) * cosio;

    s->omgcof = s->bstar * cc3 * cos(s->argpo);
    s->xmcof  = (ecco > 1.0e-4) ? (-X2O3 * coef * s->bstar / eeta) : 0.0;
    s->nodecf = 3.5 * omeosq * xhdot1 * cc1;
    s->t2cof  = 1.5 * cc1;
    double den = (fabs(cosio + 1.0) > 1.5e-12) ? (1.0 + cosio) : 1.5e-12;
    s->xlcof  = -0.25 * J3OJ2 * sinio * (3.0 + 5.0 * cosio) / den;
    s->aycof  = -0.5 * J3OJ2 * sinio;
    double dm = 1.0 + eta * cos(s->mo);
    s->delmo  = dm * dm * dm;
    s->sinmao = sin(s->mo);
    s->x7thm1 = 7.0 * cosio2 - 1.0;

    if(!s->isimp)
    {
        double cc1sq = cc1 * cc1;
        s->d2 = 4.0 * ao * tsi * cc1sq;
        double temp = s->d2 * tsi * cc1 / 3.0;
        s->d3 = (17.0 * ao + sfour) * temp;
        s->d4 = 0.5 * temp * ao * tsi * (221.0 * ao + 31.0 * sfour) * cc1;
        s->t3cof = s->d2 + 2.0 * cc1sq;
        s->t4cof = 0.25 * (3.0 * s->d3 + cc1 * (12.0 * s->d2 + 10.0 * cc1sq));
        s->t5cof = 0.2 * (3.0 * s->d4 + 12.0 * cc1 * s->d3 + 6.0 * s->d2 * s->d2 +
                          15.0 * cc1sq * (2.0 * s->d2 + cc1sq));
    }

    s->no     = no;
    s->cosio  = cosio;
    s->sinio  = sinio;
    s->con41  = con41;
    s->x1mth2 = x1mth2;
    s->cc1    = cc1;
    s->cc4    = cc4;
    s->cc5    = cc5;
    s->eta    = eta;
    return SAT_OK;
}

int sat_propagate(const sat_sgp4_t *s, double t, double r[3], double v[3])
{
    /* secular gravity and drag */
    double xmdf   = s->mo + s->mdot * t;
    double argpdf = s->argpo + s->argpdot * t;
    double nodedf = s->nodeo + s->nodedot * t;
    double argpm  = argpdf;
    double mm     = xmdf;
    double t2     = t * t;
    double nodem  = nodedf + s->nodecf * t2;
    double tempa  = 1.0 - s->cc1 * t;
    double tempe  = s->bstar * s->cc4 * t;
    double templ  = s->t2cof * t2;

    if(!s->isimp)
    {
        double delomg = s->omgcof * t;
        double dmt    = 1.0 + s->eta * cos(xmdf);
        double delm   = s->xmcof * (dmt * dmt * dmt - s->delmo);
        double temp   = delomg + delm;
        mm    = xmdf + temp;
        argpm = argpdf - temp;
        double t3 = t2 * t, t4 = t3 * t;
        tempa = tempa - s->d2 * t2 - s->d3 * t3 - s->d4 * t4;
        tempe = tempe + s->bstar * s->cc5 * (sin(mm) - s->sinmao);
        templ = templ + s->t3cof * t3 + t4 * (s->t4cof + t * s->t5cof);
    }

    double am = pow23(XKE / s->no) * tempa * tempa;
    double nm = XKE / (am * sqrt(am));
    double em = s->ecco - tempe;
    if((em >= 1.0) || (em < -0.001) || (am < 0.95)) return SAT_E_DECAY;
    if(em < 1.0e-6) em = 1.0e-6;
    mm = mm + s->no * templ;
    double xlm = mm + argpm + nodem;
    nodem = fmod(nodem, PI2);
    argpm = fmod(argpm, PI2);
    xlm   = fmod(xlm, PI2);
    mm    = fmod(xlm - argpm - nodem, PI2);
    (void) mm;

    /* long-period periodics */
    double axnl = em * cos(argpm);
    double temp = 1.0 / (am * (1.0 - em * em));
    double aynl = em * sin(argpm) + temp * s->aycof;
    double xl   = xlm + temp * s->xlcof * axnl;

    /* Kepler's equation */
    double u      = fmod(xl - nodem, PI2);
    double eo1    = u;
    double tem5   = 9999.9;
    double sineo1 = 0.0, coseo1 = 0.0;
    for(int k = 0; (k < 10) && (fabs(tem5) >= 1.0e-12); k++)
    {
        sineo1 = sin(eo1);
        coseo1 = cos(eo1);
        tem5   = 1.0 - coseo1 * axnl - sineo1 * aynl;
        tem5   = (u - aynl * coseo1 + axnl * sineo1 - eo1) / tem5;
        if(tem5 >= 0.95)       tem5 = 0.95;
        else if(tem5 <= -0.95) tem5 = -0.95;
        eo1 += tem5;
    }

    /* short-period periodics */
    double ecose = axnl * coseo1 + aynl * sineo1;
    double esine = axnl * sineo1 - aynl * coseo1;
    double el2   = axnl * axnl + aynl * aynl;
    double pl    = am * (1.0 - el2);
    if(pl < 0.0) return SAT_E_DECAY;
    double rl     = am * (1.0 - ecose);
    double rdotl  = sqrt(am) * esine / rl;
    double rvdotl = sqrt(pl) / rl;
    double betal  = sqrt(1.0 - el2);
    temp = esine / (1.0 + betal);
    double sinu  = am / rl * (sineo1 - aynl - axnl * temp);
    double cosu  = am / rl * (coseo1 - axnl + aynl * temp);
    double su    = atan2(sinu, cosu);
    double sin2u = (cosu + cosu) * sinu;
    double cos2u = 1.0 - 2.0 * sinu * sinu;
    temp = 1.0 / pl;
    double temp1 = 0.5 * J2 * temp;
    double temp2 = temp1 * temp;

    double mrt   = rl * (1.0 - 1.5 * temp2 * betal * s->con41) + 0.5 * temp1 * s->x1mth2 * cos2u;
    su           = su - 0.25 * temp2 * s->x7thm1 * sin2u;
    double xnode = nodem + 1.5 * temp2 * s->cosio * sin2u;
    double xinc  = s->inclo + 1.5 * temp2 * s->cosio * s->sinio * cos2u;
    double mvt   = rdotl - nm * temp1 * s->x1mth2 * sin2u / XKE;
    double rvdot = rvdotl + nm * temp1 * (s->x1mth2 * cos2u + 1.5 * s->con41) / XKE;
    if(mrt < 1.0) return SAT_E_DECAY;

    /* orientation */
    double sinsu = sin(su), cossu = cos(su);
    double snod  = sin(xnode), cnod = cos(xnode);
    double sini  = sin(xinc), cosi = cos(xinc);
    double xmx   = -snod * cosi;
    double xmy   = cnod * cosi;
    double ux    = xmx * sinsu + cnod * cossu;
    double uy    = xmy * sinsu + snod * cossu;
    double uz    = sini * sinsu;
    double vx    = xmx * cossu - cnod * sinsu;
    double vy    = xmy * cossu - snod * sinsu;
    double vz    = sini * cossu;

    double mr  = mrt * RE_KM;
    double vkm = RE_KM * XKE / 60.0;
    r[0] = mr * ux;
    r[1] = mr * uy;
    r[2] = mr * uz;
    v[0] = (mvt * ux + rvdot * vx) * vkm;
    v[1] = (mvt * uy + rvdot * vy) * vkm;
    v[2] = (mvt * uz + rvdot * vz) * vkm;
    return SAT_OK;
}

double sat_gmst(double utc)
{
    double jd   = utc / 86400.0 + 2440587.5;
    double tut1 = (jd - 2451545.0) / 36525.0;
    double sec  = -6.2e-6 * tut1 * tut1 * tut1 + 0.093104 * tut1 * tut1 +
                  (876600.0 * 3600.0 + 8640184.812866) * tut1 + 67310.54841;
    double g = fmod(sec * DEG / 240.0, PI2);
    return (g < 0.0) ? g + PI2 : g;
}

void sat_obsSet(sat_obs_t *o, double latDeg, double lonDeg, double altM)
{
    const double a  = 6378.137;                         /* WGS-84 */
    const double f  = 1.0 / 298.257223563;
    const double e2 = f * (2.0 - f);
    o->lat    = latDeg * DEG;
    o->lon    = lonDeg * DEG;
    o->sinLat = sin(o->lat);
    o->cosLat = cos(o->lat);
    double n = a / sqrt(1.0 - e2 * o->sinLat * o->sinLat);
    double h = altM / 1000.0;
    o->rxy = (n + h) * o->cosLat;
    o->z   = (n * (1.0 - e2) + h) * o->sinLat;
}

int sat_look(const sat_sgp4_t *s, const sat_obs_t *o, double utc, sat_look_t *l)
{
    double r[3], v[3];
    int err = sat_propagate(s, (utc - s->epoch) / 60.0, r, v);
    if(err != SAT_OK) return err;

    /* the station in the same frame, turning with the Earth */
    const double w = 7.292115146706979e-5;              /* rad / s */
    double th = sat_gmst(utc) + o->lon;
    double ct = cos(th), st = sin(th);
    double ox = o->rxy * ct, oy = o->rxy * st, oz = o->z;
    double rx = r[0] - ox, ry = r[1] - oy, rz = r[2] - oz;
    double vx = v[0] + w * oy, vy = v[1] - w * ox, vz = v[2];
    double rng = sqrt(rx * rx + ry * ry + rz * rz);

    /* south, east, up */
    double ts = o->sinLat * ct * rx + o->sinLat * st * ry - o->cosLat * rz;
    double te = -st * rx + ct * ry;
    double tz = o->cosLat * ct * rx + o->cosLat * st * ry + o->sinLat * rz;
    double az = atan2(te, -ts);
    if(az < 0.0) az += PI2;

    l->azDeg   = az / DEG;
    l->elDeg   = asin(tz / rng) / DEG;
    l->rangeKm = rng;
    l->rateKmS = (rx * vx + ry * vy + rz * vz) / rng;
    return SAT_OK;
}

uint32_t sat_dopplerRx(uint32_t hz, double rateKmS)
{
    return (uint32_t) ((double) hz * (1.0 - rateKmS / C_KMS) + 0.5);
}

uint32_t sat_dopplerTx(uint32_t hz, double rateKmS)
{
    return (uint32_t) ((double) hz / (1.0 - rateKmS / C_KMS) + 0.5);
}

/* ------------------------------------------------------------------------
 * The next pass
 *
 * Below the horizon the elevation of a low satellite changes by 15 degrees
 * a minute at most (300 km, near the horizon): from an elevation of -e it
 * cannot rise within 4 e seconds, the step is 3.5 e (5 s .. 10 min). In
 * view, 10 s steps; the rise and the set by halving to half a second, the
 * highest point by a golden search around the best step.
 * --------------------------------------------------------------------- */

#define STEP_MIN    5.0
#define STEP_MAX    600.0
#define STEP_PASS   10.0
#define BACK_STEP   20.0
#define BACK_MAX    (30.0 * 60.0)
#define PASS_MAX    (60.0 * 60.0)

static int elev(const sat_sgp4_t *s, const sat_obs_t *o, double t, float *el, float *az)
{
    sat_look_t l;
    int err = sat_look(s, o, t, &l);
    if(err != SAT_OK) return err;
    *el = (float) l.elDeg;
    if(az != NULL) *az = (float) l.azDeg;
    return SAT_OK;
}

/* the crossing of the horizon between a and b (one below, one above) */
static int crossing(const sat_sgp4_t *s, const sat_obs_t *o, double a, double b,
                    bool rising, double *t, float *az)
{
    while((b - a) > 0.5)
    {
        double m = 0.5 * (a + b);
        float el;
        int err = elev(s, o, m, &el, NULL);
        if(err != SAT_OK) return err;
        if((el >= 0.0f) == rising) b = m; else a = m;
    }
    *t = rising ? b : a;
    float el;
    return elev(s, o, *t, &el, az);
}

/* the highest point, between a and b */
static void highest(const sat_sgp4_t *s, const sat_obs_t *o, double a, double b, sat_pass_t *p)
{
    const double g = 0.3819660112501051;
    double c = a + g * (b - a), d = b - g * (b - a);
    float fc, fd;
    if((elev(s, o, c, &fc, NULL) != SAT_OK) || (elev(s, o, d, &fd, NULL) != SAT_OK)) return;
    for(uint8_t i = 0; (i < 12) && ((b - a) > 0.5); i++)
    {
        if(fc > fd) { b = d; d = c; fd = fc; c = a + g * (b - a);
                      if(elev(s, o, c, &fc, NULL) != SAT_OK) return; }
        else        { a = c; c = d; fc = fd; d = b - g * (b - a);
                      if(elev(s, o, d, &fd, NULL) != SAT_OK) return; }
    }
    float best = (fc > fd) ? fc : fd;
    if(best > p->maxEl)
    {
        p->maxEl = best;
        p->tca   = (fc > fd) ? c : d;
    }
}

static double stepBelow(float el)
{
    double dt = -3.5 * (double) el;
    if(dt < STEP_MIN) dt = STEP_MIN;
    if(dt > STEP_MAX) dt = STEP_MAX;
    return dt;
}

void sat_passStart(sat_pass_t *p, double from, double span)
{
    memset(p, 0, sizeof(*p));
    p->from  = from;
    p->until = from + span;
    p->t     = from;
    p->state = SAT_PS_START;
}

static bool passFail(sat_pass_t *p)
{
    p->state = SAT_PS_ERR;
    return true;
}

/* in view from p->prevT (elevation >= 0): the set is next */
static void toLos(sat_pass_t *p)
{
    p->state = SAT_PS_LOS;
    p->t     = p->prevT + STEP_PASS;
}

bool sat_passStep(sat_pass_t *p, const sat_sgp4_t *s, const sat_obs_t *o, uint16_t budget)
{
    while(budget-- > 0)
    {
        float el, az;
        switch(p->state)
        {
            case SAT_PS_START:
                if(elev(s, o, p->from, &el, &az) != SAT_OK) return passFail(p);
                p->prevT  = p->from;
                p->prevEl = el;
                if(el >= 0.0f)
                {
                    p->maxEl = el;
                    p->tca   = p->from;
                    p->state = SAT_PS_BACK;
                    p->t     = p->from - BACK_STEP;
                }
                else
                {
                    p->state = SAT_PS_AOS;
                    p->t     = p->from + stepBelow(el);
                }
                break;

            case SAT_PS_BACK:
                if(elev(s, o, p->t, &el, &az) != SAT_OK) return passFail(p);
                if(el >= 0.0f)
                {
                    if(el > p->maxEl) { p->maxEl = el; p->tca = p->t; }
                    if(p->t < (p->from - BACK_MAX))
                    {
                        p->aos   = p->t;
                        p->aosAz = az;
                        p->prevT = p->from;
                        toLos(p);
                    }
                    else p->t -= BACK_STEP;
                }
                else
                {
                    double t;
                    if(crossing(s, o, p->t, p->t + BACK_STEP, true, &t, &az) != SAT_OK)
                        return passFail(p);
                    p->aos   = t;
                    p->aosAz = az;
                    p->prevT = p->from;
                    toLos(p);
                }
                break;

            case SAT_PS_AOS:
                if(p->t > p->until)
                {
                    p->state = SAT_PS_NONE;
                    return true;
                }
                if(elev(s, o, p->t, &el, &az) != SAT_OK) return passFail(p);
                if(el >= 0.0f)
                {
                    double t;
                    if(crossing(s, o, p->prevT, p->t, true, &t, &az) != SAT_OK) return passFail(p);
                    p->aos   = t;
                    p->aosAz = az;
                    p->maxEl = el;
                    p->tca   = p->t;
                    p->prevT = p->t;
                    toLos(p);
                }
                else
                {
                    p->prevT  = p->t;
                    p->prevEl = el;
                    p->t     += stepBelow(el);
                }
                break;

            case SAT_PS_LOS:
                if(elev(s, o, p->t, &el, &az) != SAT_OK) return passFail(p);
                if((el >= 0.0f) && ((p->t - p->aos) < PASS_MAX))
                {
                    if(el > p->maxEl) { p->maxEl = el; p->tca = p->t; }
                    p->prevT = p->t;
                    p->t    += STEP_PASS;
                }
                else
                {
                    double t = p->t;
                    if(el < 0.0f)
                    {
                        if(crossing(s, o, p->prevT, p->t, false, &t, &az) != SAT_OK)
                            return passFail(p);
                    }
                    p->los   = t;
                    p->losAz = az;
                    double a = p->tca - STEP_PASS, b = p->tca + STEP_PASS;
                    if(a < p->aos) a = p->aos;
                    if(b > p->los) b = p->los;
                    if(b > a) highest(s, o, a, b, p);
                    /* trop bas pour servir : on enchaîne sur le suivant */
                    if((p->maxEl < SAT_MIN_EL) && (p->los < p->until))
                    {
                        p->prevT  = p->los;
                        p->prevEl = 0.0f;
                        p->t      = p->los + STEP_PASS;
                        p->maxEl  = 0.0f;
                        p->aos    = 0.0;
                        p->tca    = 0.0;
                        p->state  = SAT_PS_AOS;
                        break;
                    }
                    p->state = SAT_PS_DONE;
                    return true;
                }
                break;

            default:
                return true;
        }
    }
    return p->state >= SAT_PS_DONE;
}
