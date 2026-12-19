/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * satorbit.h -- orbits of the amateur satellites (Modes -> Satellites).
 *
 * The SGP4 model of the NORAD two-line elements, near-Earth part only
 * (period under 225 minutes: every satellite the radio can work), written
 * from the equations of Spacetrack Report #3 with the corrections of Vallado
 * et al. (AIAA 2006-6753), WGS-72 constants as the elements are made with.
 * Then what the radio needs from it: azimuth, elevation, range and range
 * rate seen from the station, the Doppler shift, and the next pass.
 *
 * Double precision, in software (the firmware is soft-float): about a
 * millisecond a position on the radio. The pass search is cut into steps
 * so that the user interface keeps its pace (sat_passStep).
 *
 * Times are UTC seconds since 1970, as double.
 */
#ifndef SATORBIT_H
#define SATORBIT_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Mean elements of a satellite, as in its TLE */
typedef struct
{
    double epoch;           /* UTC seconds since 1970                     */
    double nRevDay;         /* mean motion, revolutions a day             */
    float  inclDeg;         /* inclination                                */
    float  raanDeg;         /* right ascension of the ascending node      */
    float  ecc;             /* eccentricity                               */
    float  argpDeg;         /* argument of perigee                        */
    float  maDeg;           /* mean anomaly                               */
    float  bstar;           /* drag term, 1 / earth radii                 */
}
sat_elem_t;

/* What the propagation needs, made once from the elements (sat_init) */
typedef struct
{
    double epoch;
    double inclo, nodeo, ecco, argpo, mo, no, bstar;
    double cosio, sinio, con41, x1mth2, x7thm1;
    double cc1, cc4, cc5, d2, d3, d4, delmo, eta, sinmao;
    double argpdot, mdot, nodedot, nodecf, omgcof, xmcof, xlcof, aycof;
    double t2cof, t3cof, t4cof, t5cof;
    uint8_t isimp;
}
sat_sgp4_t;

/* The station */
typedef struct
{
    double lat, lon;        /* radians                                    */
    double sinLat, cosLat;
    double rxy, z;          /* km: distance from the axis, height above
                             * the equator plane (WGS-84)                 */
}
sat_obs_t;

/* The satellite seen from the station */
typedef struct
{
    double azDeg;           /* 0..360, from north through east            */
    double elDeg;           /* -90..90                                    */
    double rangeKm;
    double rateKmS;         /* range rate, > 0 going away                 */
}
sat_look_t;

enum { SAT_OK = 0, SAT_E_DEEP = -1, SAT_E_ELEM = -2, SAT_E_DECAY = -3 };

/* 0, or SAT_E_DEEP (period of 225 min or more: SDP4, not done here) or
 * SAT_E_ELEM (elements out of range) */
int  sat_init(sat_sgp4_t *s, const sat_elem_t *e);

/* Position (km) and velocity (km/s) in the TEME frame, `tsince` minutes
 * after the epoch. 0, or SAT_E_DECAY / SAT_E_ELEM */
int  sat_propagate(const sat_sgp4_t *s, double tsince, double r[3], double v[3]);

/* Greenwich mean sidereal time (IAU-82), radians, at a UTC time */
double sat_gmst(double utc);

void sat_obsSet(sat_obs_t *o, double latDeg, double lonDeg, double altM);

/* The satellite from the station at `utc`: 0, or the error of sat_propagate */
int  sat_look(const sat_sgp4_t *s, const sat_obs_t *o, double utc, sat_look_t *l);

/* Doppler: what the station receives of a downlink sent on `hz`, and on
 * what to send so that the satellite receives `hz` (range rate in km/s) */
uint32_t sat_dopplerRx(uint32_t hz, double rateKmS);
uint32_t sat_dopplerTx(uint32_t hz, double rateKmS);

/*
 * The next pass, searched a few positions at a time. sat_passStart() from
 * `from`, looking `span` seconds ahead at most; then sat_passStep() until it
 * returns true, each call computing `budget` positions at most. A satellite
 * in view at `from` gives the pass going on, its AOS in the past.
 */
enum
{
    SAT_PS_START = 0,       /* not looked at yet                          */
    SAT_PS_BACK,            /* in view: going back to its rise            */
    SAT_PS_AOS,             /* stepping to the next rise                  */
    SAT_PS_LOS,             /* in the pass: stepping to its set           */
    SAT_PS_DONE,            /* aos, los, tca, maxEl, aosAz, losAz         */
    SAT_PS_NONE,            /* no pass within the span                    */
    SAT_PS_ERR              /* elements unusable, or the satellite fell   */
};

typedef struct
{
    double  aos, los, tca;  /* UTC                                        */
    float   maxEl;          /* degrees                                    */
    float   aosAz, losAz;   /* degrees                                    */
    uint8_t state;
    /* search */
    double  t, prevT, from, until;
    float   prevEl;
}
sat_pass_t;

/*
 * Élévation minimale d'un passage montré : l'horizon d'un poste portatif est
 * encombré et un passage qui ne dépasse pas cette hauteur ne sert à rien.
 * La recherche saute donc les passages qui culminent plus bas (demandé le
 * 19/12/2026).
 */
#define SAT_MIN_EL  10.0f

void sat_passStart(sat_pass_t *p, double from, double span);
bool sat_passStep(sat_pass_t *p, const sat_sgp4_t *s, const sat_obs_t *o, uint16_t budget);

#ifdef __cplusplus
}
#endif

#endif /* SATORBIT_H */
