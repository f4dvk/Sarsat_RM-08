/*
 * aprs_tlm.h -- APRS telemetry with its definitions (APRS101 ch.13).
 *
 * A telemetry station describes its "T#" frames (and the base-91 "|..|"
 * telemetry of its comments) in four messages addressed to itself:
 *   PARM.  names of A1..A5 and B1..B8
 *   UNIT.  units of A1..A5, labels of B1..B8 (the meaning of a set bit)
 *   EQNS.  a,b,c for each of A1..A5: value = a*x^2 + b*x + c
 *   BITS.  bbbbbbbb,title: the state of each bit that counts as "on", and
 *          the title of the project
 * The definitions heard are kept in RAM for a few stations (the oldest one
 * makes room), and applied to the telemetry of the station: names, scaled
 * values with their units, the bits that are on, the title. Without them
 * the raw values are shown (A1=.., bits as 0 / 1). Not kept across a power
 * cycle: the stations send them again from time to time.
 */
#ifndef APRS_TLM_H
#define APRS_TLM_H

#include <stdint.h>
#include <stdbool.h>
#include "protocols/DECODERS/aprs_parse.h"

/* Display lines of one telemetry report, each "" when empty */
typedef struct {
    char head[40];      /* "#123 Big Balloon" (title of BITS.), else "TLM  */
                        /* #123", "TLM #123 bits 01101001" (bits without   */
                        /* names); one screen line, cut by the log         */
    char vals[128];     /* "Batt=12.6V Temp=21.5C Pres=1013Mbar" (or       */
                        /* "A1=45 A2=200" without names nor scaling)       */
    char bits[96];      /* "on: Sun Chute=OPEN!" (named bits only)         */
} aprstlm_lines_t;

/*
 * A message: when `text` is a telemetry definition (PARM. UNIT. EQNS. BITS.)
 * for the station `to` (the addressee), it is kept for that station.
 * Returns the kind ('P', 'U', 'E', 'B'), 0 when it is not a definition.
 */
char aprstlm_noteDef(const char *to, const char *text);

/* The telemetry of station `src` (in->has_tlm) as display lines, with its
 * definitions when known. The lines live until the next call. */
const aprstlm_lines_t *aprstlm_format(const char *src, const aprs_info_t *in);

/* What a definition kind holds, for the screen ("names", "units"...) */
const char *aprstlm_defName(char kind);

#endif /* APRS_TLM_H */
