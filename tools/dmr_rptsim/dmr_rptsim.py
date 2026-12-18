#!/usr/bin/env python3
"""
dmr_rptsim.py -- DMR Tier II repeater simulator for a LibreSDR / PlutoSDR
(AD9361, libiio 1.x network context), made to test the repeater mode of the
Sarsat_DM-1701 firmware on the bench.

  input  (MS -> repeater) : received on --fin  (default 431.850 MHz)
  output (repeater -> MS) : sent     on --fout (default 430.250 MHz)

Behaviour, as a real repeater seen from a radio:
  * idle: no transmission (or --always-on);
  * any MS burst of our colour code on the input (the BS_Dwn_Act wake-up CSBK
    first) keys the output: continuous TDMA, CACH with the slot number (TC),
    access bit and a null short LC, idle bursts (data type 9) in both slots;
  * MS bursts of a call (voice LC header, voice superframes, terminator...)
    are repeated in the output timeslot --ts with BS syncs;
  * after the last input burst, --hang seconds of idle bursts, then off.

FEC checked against real captures (AT-D878 / DM-1701, RTL-SDR): slot type
Golay(20,8) = shortened Golay(23,12) 0xC75 + overall parity, BPTC(196,96)
Hamming(15,11) rows / (13,9) columns, interleave 181. CACH TACT Hamming(7,4)
and bit positions as MMDVM.

Only for test transmissions at low power on frequencies you may use
(amateur licence); the output frequency of a real repeater is busy for
the users around: prefer a free pair or a dummy load and attenuators.

usage: python3 dmr_rptsim.py [--uri ip:192.168.2.1] [--fin 431850000]
       [--fout 430250000] [--cc 1] [--ts 1] [--hang 3] [--tx-atten 30]
       [--rx-gain 20 | --rx-agc] [--always-on] [--selftest]
"""
import argparse
import os
import sys
import time

import numpy as np
from scipy import signal as sps

FS      = 2_400_000              # AD9361 rate (>= 2.083 MS/s without FIR)
SYMR    = 4800
SPS     = FS // SYMR             # 500 samples per symbol
SLOTSYM = 144                    # CACH 12 + burst 132 symbols = 30 ms
NBLK    = SLOTSYM * SPS          # 72000 samples per 30 ms block
FSD     = 48_000                 # demodulator rate
DSPS    = FSD // SYMR            # 10
NCO     = 200_000                # LOs 200 kHz away from the channels

SYNC = {'BS_V': 0x755FD7DF75F7, 'BS_D': 0xDFF57D75DF5D,
        'MS_V': 0x7F7D5DD57DFD, 'MS_D': 0xD5D7F77FD757}
DIBIT_SYM = {0b01: 3, 0b00: 1, 0b10: -1, 0b11: -3}
SYM_DIBIT = {3: 0b01, 1: 0b00, -1: 0b10, -3: 0b11}
DT_NAME = {0: 'PI hdr', 1: 'voice LC hdr', 2: 'terminator', 3: 'CSBK', 4: 'MBC hdr',
           5: 'MBC cont', 6: 'data hdr', 7: 'rate 1/2', 8: 'rate 3/4', 9: 'idle',
           10: 'rate 1'}


# ----------------------------------------------------------------- FEC ----
def bits_of_int(v, n):
    return [(v >> (n - 1 - i)) & 1 for i in range(n)]


def int_of_bits(b):
    v = 0
    for x in b:
        v = (v << 1) | int(x)
    return v


def golay2087_parity(d):
    """12 parity bits of the slot type byte d (shortened Golay(23,12) x^11 +
    0x475 = 0xC75, then the overall parity bit), MSB first as sent."""
    r = d << 11
    for i in range(7 + 11, 10, -1):
        if (r >> i) & 1:
            r ^= 0xC75 << (i - 11)
    ov = (bin(d).count('1') + bin(r).count('1')) & 1
    return (r << 1) | ov


_GOLAY_CW = [(d << 12) | golay2087_parity(d) for d in range(256)]


def golay2087_decode(bits20):
    """slot type: (byte, errors corrected) by the nearest codeword, or
    (None, n) beyond 3 errors (the code corrects 3)"""
    v = int_of_bits(bits20)
    best, dist = 0, 99
    for d, cw in enumerate(_GOLAY_CW):
        e = bin(v ^ cw).count('1')
        if e < dist:
            best, dist = d, e
    return (best, dist) if dist <= 3 else (None, dist)


def slot_type_bits(cc, dt):
    d = ((cc & 0x0F) << 4) | (dt & 0x0F)
    return bits_of_int(d, 8) + bits_of_int(golay2087_parity(d), 12)


def h15113(d):
    return [d[0] ^ d[1] ^ d[2] ^ d[3] ^ d[5] ^ d[7] ^ d[8],
            d[1] ^ d[2] ^ d[3] ^ d[4] ^ d[6] ^ d[8] ^ d[9],
            d[2] ^ d[3] ^ d[4] ^ d[5] ^ d[7] ^ d[9] ^ d[10],
            d[0] ^ d[1] ^ d[2] ^ d[4] ^ d[6] ^ d[7] ^ d[10]]


def h1393(d):
    return [d[0] ^ d[1] ^ d[3] ^ d[5] ^ d[6],
            d[0] ^ d[1] ^ d[2] ^ d[4] ^ d[6] ^ d[7],
            d[0] ^ d[1] ^ d[2] ^ d[3] ^ d[5] ^ d[7] ^ d[8],
            d[0] ^ d[2] ^ d[4] ^ d[5] ^ d[8]]


def bptc_encode(info96):
    """96 info bits -> 196 interleaved bits (BPTC(196,96))."""
    de = [0] * 196
    k = 0
    for r in range(9):
        for c in range(11):
            if r == 0 and c < 3:
                continue                       # reserved R(2..0)
            de[1 + r * 15 + c] = int(info96[k])
            k += 1
        row = de[1 + r * 15: 1 + r * 15 + 11]
        de[1 + r * 15 + 11: 1 + r * 15 + 15] = h15113(row)
    for c in range(15):
        col = [de[1 + r * 15 + c] for r in range(9)]
        p = h1393(col)
        for j in range(4):
            de[1 + (9 + j) * 15 + c] = p[j]
    out = [0] * 196
    for i in range(196):
        out[(i * 181) % 196] = de[i]
    return out


def bptc_decode(b196):
    """196 interleaved bits -> 12 bytes (no error correction, logs only)."""
    de = [0] * 196
    for i in range(196):
        de[i] = b196[(i * 181) % 196]
    info = []
    for r in range(9):
        for c in range(11):
            if r == 0 and c < 3:
                continue
            info.append(de[1 + r * 15 + c])
    return bytes(int_of_bits(info[8 * k:8 * k + 8]) for k in range(12))


def crc_ccitt(data, mask):
    """CRC-CCITT of CSBK / data headers (checked on AT-D878 and DM-1701 CSBKs)"""
    c = 0
    for x in data:
        for i in range(8):
            bit = ((x >> (7 - i)) & 1) ^ ((c >> 15) & 1)
            c = ((c << 1) & 0xFFFF) ^ (0x1021 if bit else 0)
    return (c ^ 0xFFFF) ^ mask


def csbk_info(b10):
    """10 CSBK bytes + CRC (mask A5A5) -> 96 info bits"""
    c = crc_ccitt(bytes(b10), 0xA5A5)
    return sum((bits_of_int(x, 8) for x in list(b10) + [c >> 8, c & 0xFF]), [])


def data_burst(cc, dt, info96, sync):
    b196 = bptc_encode(info96)
    st = slot_type_bits(cc, dt)
    return b196[0:98] + st[0:10] + bits_of_int(SYNC[sync], 48) + st[10:20] + b196[98:196]


def cach_bits(at, tc, lcss):
    """24 CACH bits: TACT (AT, TC, LCSS, Hamming(7,4)) at 0, 4, 8, 12, 14, 18,
    22 (MMDVM), the 17 short LC bits zero (null message, LCSS cycling)."""
    ls1, ls0 = (lcss >> 1) & 1, lcss & 1
    h0 = at ^ tc ^ ls1
    h1 = tc ^ ls1 ^ ls0
    h2 = at ^ tc ^ ls0
    b = [0] * 24
    b[0], b[4], b[8], b[12], b[14], b[18], b[22] = at, tc, ls1, ls0, h0, h1, h2
    return b


def to_syms(bits):
    return [DIBIT_SYM[(bits[2 * i] << 1) | bits[2 * i + 1]] for i in range(len(bits) // 2)]


def from_syms(syms):
    out = []
    for s in syms:
        d = SYM_DIBIT[int(s)]
        out += [(d >> 1) & 1, d & 1]
    return out


def sync_syms(v):
    return np.array(to_syms(bits_of_int(v, 48)), float)


# ------------------------------------------------------------ modulator ----
def rrc(alpha, sps, span):
    t = (np.arange(-span * sps // 2, span * sps // 2 + 1)) / sps
    h = np.zeros_like(t)
    for i, x in enumerate(t):
        if abs(x) < 1e-9:
            h[i] = 1 - alpha + 4 * alpha / np.pi
        elif abs(abs(x) - 1 / (4 * alpha)) < 1e-9:
            h[i] = alpha / np.sqrt(2) * ((1 + 2 / np.pi) * np.sin(np.pi / (4 * alpha))
                                         + (1 - 2 / np.pi) * np.cos(np.pi / (4 * alpha)))
        else:
            h[i] = (np.sin(np.pi * x * (1 - alpha)) + 4 * alpha * x * np.cos(np.pi * x * (1 + alpha))) \
                   / (np.pi * x * (1 - (4 * alpha * x) ** 2))
    return h


class Modulator:
    """4FSK: symbols -> RRC (alpha 0.2) -> frequency -> phase, +NCO, int16 IQ."""
    SPAN = 8

    def __init__(self, nco_hz, level):
        self.h = rrc(0.2, DSPS, self.SPAN)
        # scale: outer symbol at +-1944 Hz as an FM demodulator sees it
        rng = np.random.default_rng(1)
        s = rng.choice([-3, -1, 1, 3], 4000).astype(float)
        f = sps.upfirdn(self.h, s, up=DSPS)
        c = (len(self.h) - 1) // 2
        f = np.convolve(f, np.ones(5) / 5, mode='same')
        at = f[c + np.arange(200, 3800) * DSPS]
        k = np.polyfit(s[200:3800], at, 1)[0]
        self.h *= 648.0 / k
        self.hist = [1] * self.SPAN            # previous symbols (filter memory)
        self.phase = 0.0
        # NCO: 200 kHz at 2.4 MS/s repeats every 12 samples and a block holds
        # a whole number of periods: one table for every block
        n = np.arange(NBLK)
        self.ncoTab = np.exp(2j * np.pi * nco_hz * n / FS).astype(np.complex64)
        self.amp = np.float32(level * 2047 * 16)
        self.ncoAmp = (self.ncoTab * self.amp).astype(np.complex64)
        # carrier phase -> IQ by a 16384-entry table (-84 dBc), np.exp being
        # the slowest step on a laptop
        self.lut = np.exp(2j * np.pi * np.arange(16384) / 16384).astype(np.complex64)
        self.t48 = (np.arange(SLOTSYM * DSPS + 1) * (FS // FSD)).astype(np.float64)
        self.tN = np.arange(NBLK, dtype=np.float64)
        self.on = False

    def block(self, syms):
        """30 ms of IQ for 144 symbols (None = off), delayed by SPAN/2 symbols."""
        if syms is None:
            self.hist = [1] * self.SPAN
            self.on = False
            return np.zeros(2 * NBLK, np.int16)
        allsym = np.array(self.hist + list(syms), float)
        f48 = sps.upfirdn(self.h, allsym, up=DSPS)
        c = (len(self.h) - 1) // 2
        # output covers symbol times [-SPAN/2, 144 - SPAN/2) of this block
        st = c + (self.SPAN - self.SPAN // 2) * DSPS
        seg = f48[st: st + SLOTSYM * DSPS + 1]
        self.on = True
        # phase at the 48 kS/s points (frequency integrated over each
        # 1/48000 s), interpolated to the 2.4 MS/s samples
        ph48 = np.empty(len(seg))
        ph48[0] = 0.0
        ph48[1:] = np.cumsum((seg[:-1] + seg[1:]) * (np.pi / FSD))
        ph = self.phase + np.interp(self.tN, self.t48, ph48)
        self.phase = float(np.mod(self.phase + ph48[-1], 2 * np.pi))
        self.hist = list(syms[-self.SPAN:])
        idx = (ph * (16384 / (2 * np.pi))).astype(np.int64) & 16383
        iq = self.lut[idx] * self.ncoAmp
        return iq.view(np.float32).astype(np.int16)


# ---------------------------------------------------------- demodulator ----
class Demod:
    """int16 IQ blocks -> FM discriminator in Hz at 48 kS/s, absolute index."""
    KEEP = FSD * 4

    def __init__(self, nco_hz):
        n = np.arange(NBLK)
        self.ncoTab = np.exp(2j * np.pi * nco_hz * n / FS).astype(np.complex64)
        self.lp = sps.firwin(121, 7000, fs=240_000)
        self.zi = np.zeros(len(self.lp) - 1, complex)
        self.last = 1 + 0j
        self.d = np.zeros(0)
        self.base = 0                           # absolute index of d[0]
        self.pwr = 0.0

    def feed(self, raw):
        z = np.frombuffer(raw, np.int16).astype(np.float32).view(np.complex64)
        z = (z * self.ncoTab[:len(z)]).reshape(-1, 10).mean(axis=1)  # 240 kS/s
        z, self.zi = sps.lfilter(self.lp, 1.0, z, zi=self.zi)
        z = z[::5]                                                   # 48 kS/s
        self.pwr = float(np.mean(np.abs(z) ** 2))
        zz = np.concatenate([[self.last], z])
        self.last = z[-1]
        dd = np.angle(zz[1:] * np.conj(zz[:-1])) * FSD / (2 * np.pi)
        self.d = np.concatenate([self.d, dd])
        if len(self.d) > self.KEEP:
            cut = len(self.d) - self.KEEP
            self.d = self.d[cut:]
            self.base += cut


class BurstRx:
    """MS bursts of the input: sync search (MS data / voice), voice B..F
    predicted 60 ms apart after a voice A, 264 bits each."""

    def __init__(self, demod):
        self.dm = demod
        self.done = 0                  # absolute: searched up to here
        self.lastSync = -10 ** 9
        self.voice = None              # (abs pos of voice A, a, b, next k)
        self.pat = sync_syms(SYNC['MS_D'])
        self.idx = np.arange(24) * DSPS

    def _slice(self, df, h, a, b):
        st = h - 54 * DSPS
        v = df[st + np.arange(132) * DSPS]
        x = (v - b) / a
        s = np.where(x > 2, 3, np.where(x > 0, 1, np.where(x > -2, -1, -3)))
        return from_syms(s)

    def poll(self):
        """list of (abs_pos, kind, bits264, a, b) found since the last call;
        kind = 'data' / 'voiceA' / 'voice'"""
        d = self.dm.d
        base = self.dm.base
        n = len(d)
        if n < 200 * DSPS:
            return []
        out = []
        need = (24 + 54) * DSPS + 3
        lo = max(self.done - base, 54 * DSPS + 3)
        # matched filter (boxcar of 5) only where it is used: the search
        # window and the bursts sliced from it (54 symbols before a sync)
        off = max(0, lo - 60 * DSPS)
        df = np.empty(n)
        df[off:] = np.convolve(d[off:], np.ones(5) / 5, mode='same')
        hi = n - need
        if hi > lo:
            M = np.lib.stride_tricks.sliding_window_view(df[lo:hi + 24 * DSPS], 24 * DSPS)[:, self.idx]
            Mc = M - M.mean(axis=1, keepdims=True)
            Mn = np.linalg.norm(Mc, axis=1) + 1e-9
            sc = self.pat - self.pat.mean()
            cc = (Mc @ sc) / (Mn * np.linalg.norm(sc))
            hits = np.where(np.abs(cc) > 0.85)[0]
            i = 0
            while i < len(hits):
                j = i
                best = hits[i]
                while j + 1 < len(hits) and hits[j + 1] - hits[i] < 50:
                    j += 1
                    if abs(cc[hits[j]]) > abs(cc[best]):
                        best = hits[j]
                i = j + 1
                h = lo + best
                habs = base + h
                if habs - self.lastSync < 1000:
                    continue
                pol = 1 if cc[best] > 0 else -1
                s = self.pat * pol
                v = df[h + self.idx]
                A = np.vstack([s, np.ones(24)]).T
                a, b = np.linalg.lstsq(A, v, rcond=None)[0]
                if a <= 0:
                    continue
                xs = (v - b) / a
                sl = np.where(xs > 2, 3, np.where(xs > 0, 1, np.where(xs > -2, -1, -3)))
                if np.sum(sl != s) > 3:
                    continue
                self.lastSync = habs
                # the fit used the pattern as sent (voice sync = complement
                # of the data sync), so a > 0 and the slicing keeps polarity
                bits = self._slice(df, h, a, b)
                kind = 'data' if pol > 0 else 'voiceA'
                out.append((habs, kind, bits, a, b))
                if kind == 'voiceA':
                    self.voice = (habs, a, b, 1)
            self.done = base + hi
        # voice B..F of the current superframe
        if self.voice is not None:
            pa, a, b, k = self.voice
            while k <= 5:
                pos = pa + k * 2 * SLOTSYM * DSPS
                h = pos - base
                if h + need > n:
                    break
                out.append((pos, 'voice', self._slice(df, h, a, b), a, b))
                k += 1
            self.voice = None if k > 5 else (pa, a, b, k)
        out.sort(key=lambda e: e[0])
        return out


# ------------------------------------------------------------ repeater ----
class Repeater:
    """Outbound scheduler. Each input burst is repeated in the timeslot it
    was sent in: a radio synchronised on our output transmits its TS1 and
    TS2 bursts 30 ms apart, so the phase of an input burst in the 60 ms
    frame tells its slot. The phase of --ts is learnt from the first burst
    received with the output on (the wake-up CSBK excluded: the radio is
    not synchronised yet), the other slot is 30 ms away."""
    FRAME = 2 * SLOTSYM * DSPS          # 60 ms in demodulator samples

    def __init__(self, args, log):
        self.a = args
        self.log = log
        self.on = args.always_on
        self.onT = -1e9 if not args.always_on else 0.0
        self.lastIn = -1e9
        self.slot = 0                       # outbound slot counter
        self.cachN = 0
        self.q = {0: [], 1: []}             # bursts to repeat per slot (bits264)
        self.inCall = {0: False, 1: False}
        self.relaying = {0: False, 1: False}
        self.phase = None                   # input phase of TS --ts, samples
        self.lastPos = {0: None, 1: None}   # last input burst of a call per slot
        self.lastPh = 0                     # phase of the last new call vs TS --ts
        if args.idle_dt == 3:
            # CSBK BS_Dwn_Act (last block), target all, source 0: a data
            # burst every receiver reports, in place of the idle message
            self.idle = data_burst(args.cc, 3, csbk_info([0xB8, 0, 0, 0, 0xFF, 0xFF, 0xFF, 0, 0, 0]),
                                   'BS_D')
        else:
            rng = np.random.default_rng(0x1D1E)
            self.idleInfo = list(rng.integers(0, 2, 96))
            self.idle = data_burst(args.cc, 9, self.idleInfo, 'BS_D')
        self.stats = {'in': 0, 'rep': 0, 'idle': 0}
        self.offs = []                      # input carrier offsets, Hz

    def _slotOf(self, now, pos):
        """outbound slot index (0 = TS1) of an input burst at pos"""
        ref = self.a.ts - 1
        F = self.FRAME
        tol = F // 12                        # 5 ms
        act = [t for t in (0, 1)
               if self.lastPos[t] is not None and 0 <= pos - self.lastPos[t] < FSD // 2]
        # the next burst of a call going on: on its 60 ms grid
        for t in act:
            d = (pos - self.lastPos[t]) % F
            if d < tol or d > F - tol:
                self.lastPos[t] = pos
                return t
        # one call going on and this burst off its grid but not 30 ms away
        # (another radio in the other slot): the timing moved (simulator
        # late, TX underrun): same call, same slot, phase moved with it
        if len(act) == 1:
            t = act[0]
            d = (pos - self.lastPos[t]) % F
            if abs(d - F // 2) >= tol:
                if self.phase is not None:
                    self.phase = (self.phase + d) % F
                self.log('input: timing moved by %.1f ms in the TS%d call (simulator late?), '
                         'slot kept' % (min(d, F - d) * 1000.0 / FSD, t + 1))
                self.lastPos[t] = pos
                return t
        ts = self._phaseSlot(now, pos, ref)
        self.lastPos[ts] = pos
        return ts

    def _phaseSlot(self, now, pos, ref):
        if self.phase is None:
            if not (self.on and now - self.onT > 0.25):
                return ref
            self.phase = pos % self.FRAME
            self.log('input: TS%d phase learnt (%d samples in the 60 ms frame), the other '
                     'slot 30 ms away' % (self.a.ts, self.phase))
        d = (pos - self.phase) % self.FRAME
        self.lastPh = d if d < self.FRAME // 2 else d - self.FRAME   # vs TS --ts, samples
        return ref if (d < self.FRAME // 4 or d > 3 * self.FRAME // 4) else 1 - ref

    def inbound(self, now, kind, bits, a, b, pos=0):
        """an MS burst of the input"""
        rep = list(bits)
        info = ''
        self.offs = (self.offs + [b])[-50:]
        ts = self._slotOf(now, pos)
        if self.a.debug:
            if kind == 'data':
                v, e = golay2087_decode(bits[98:108] + bits[156:166])
                what = ('CC%-2d DT%-2d (%d bit%s corrected)' % (v >> 4, v & 15, e, '' if e == 1 else 's')
                        if v is not None else 'slot type unreadable (%d errors)' % e)
            elif kind == 'voice':
                emb = bits[108:116] + bits[148:156]
                what = 'EMB CC%d' % int_of_bits(emb[0:4])
            else:
                what = 'voice sync'
            self.log('  in %-6s TS%d %-34s off %+5.0f Hz dev %4.0f Hz' % (kind, ts + 1, what, b, 3 * a))
        if kind == 'data':
            v, e = golay2087_decode(bits[98:108] + bits[156:166])
            if v is None:
                self.log('input: data burst, slot type unreadable (%d errors), ignored' % e)
                return
            cc, dt = v >> 4, v & 15
            if e:                               # repeat it with the slot type corrected
                stc = slot_type_bits(cc, dt)
                rep[98:108], rep[156:166] = stc[0:10], stc[10:20]
            if cc != self.a.cc:
                self.log('input: data burst CC%d (ours CC%d) ignored' % (cc, self.a.cc))
                return
            by = bptc_decode(bits[0:98] + bits[166:264])
            info = DT_NAME.get(dt, 'DT%d' % dt)
            if dt == 3:
                csbko = by[0] & 0x3F
                src = (by[7] << 16) | (by[8] << 8) | by[9]
                tgt = (by[4] << 16) | (by[5] << 8) | by[6]
                if csbko == 0x38:
                    self.log('input: wake-up CSBK BS_Dwn_Act from %d (target %06X), '
                             'offset %+.0f Hz dev %.0f Hz' % (src, tgt, b, 3 * a))
                    self._key(now)
                    self.lastIn = now
                    return                  # consumed by the repeater
                info += ' CSBKO %02X src %d' % (csbko, src)
            elif dt in (1, 2):
                flco = by[0] & 0x3F
                dst = (by[3] << 16) | (by[4] << 8) | by[5]
                src = (by[6] << 16) | (by[7] << 8) | by[8]
                info += ' %s %d > %d' % ('private' if flco == 3 else 'group', src, dst)
                if dt == 1 and not self.inCall[ts]:
                    self.inCall[ts] = True
                    self.log('input: TS%d call start %s, offset %+.0f Hz dev %.0f Hz, '
                             'timing %+.2f ms from TS%d'
                             % (ts + 1, info, b, 3 * a, self.lastPh * 1000.0 / FSD, self.a.ts))
                elif dt == 2:
                    self.log('input: TS%d call end (%s), %d bursts repeated'
                             % (ts + 1, info, self.stats['rep']))
                    self.inCall[ts] = False
            rep[108:156] = bits_of_int(SYNC['BS_D'], 48)
        elif kind == 'voiceA':
            rep[108:156] = bits_of_int(SYNC['BS_V'], 48)
            if not self.inCall[ts]:
                self.inCall[ts] = True
                self.log('input: TS%d voice (late entry), offset %+.0f Hz dev %.0f Hz'
                         % (ts + 1, b, 3 * a))
        self.stats['in'] += 1
        if not self.on:
            self._key(now)
        self.lastIn = now
        self.q[ts].append(rep)
        if len(self.q[ts]) > 12:              # never more than ~0.7 s late
            self.q[ts] = self.q[ts][-12:]

    def _key(self, now):
        if not self.on:
            self.on = True
            self.onT = now
            self.log('output ON (%.3f MHz, CC%d)' % (self.a.fout / 1e6, self.a.cc))

    def next_slot(self, now):
        """symbols of the next outbound slot (CACH + burst) or None (off)"""
        k = self.slot
        self.slot += 1
        if self.on and not self.a.always_on and not self.q[0] and not self.q[1] \
                and now - self.lastIn > self.a.hang:
            for t in (0, 1):
                if self.inCall[t]:
                    self.log('input: TS%d call lost (no terminator)' % (t + 1))
                self.inCall[t] = False
                self.relaying[t] = False
            self.on = False
            self.log('output OFF (hang time %.1f s over)' % self.a.hang)
        if not self.on:
            return None
        tc = k & 1
        q = self.q[tc]
        if q and (self.relaying[tc] or len(q) >= 2):
            self.relaying[tc] = True
            burst = q.pop(0)
            self.stats['rep'] += 1
        else:
            if not q:
                self.relaying[tc] = False
            burst = self.idle
            self.stats['idle'] += 1
        lcss = (1, 3, 3, 2)[self.cachN & 3]
        self.cachN += 1
        at = 1 if (self.inCall[tc] or self.relaying[tc]) else 0
        return to_syms(cach_bits(at, tc, lcss)) + to_syms(burst)


# ------------------------------------------------------------- hardware ----
def setup(args):
    import iio
    ctx = iio.Context(args.uri)
    phy = ctx.find_device('ad9361-phy')
    rxd = ctx.find_device('cf-ad9361-lpc')
    txd = ctx.find_device('cf-ad9361-dds-core-lpc')
    rx0 = phy.find_channel('voltage0', False)
    tx0 = phy.find_channel('voltage0', True)
    tx0.attrs['hardwaregain'].value = '-89.75'
    rx0.attrs['sampling_frequency'].value = str(FS)
    # analog filters wide enough for the channel 200 kHz off the LO (at 200 kHz
    # the channel sat on the filter edge: weak, distorted, wrong bits)
    rx0.attrs['rf_bandwidth'].value = '1000000'
    tx0.attrs['rf_bandwidth'].value = '1000000'
    # --ppm: error of the LibreSDR reference (+ = its frequencies come out
    # high): the LOs are programmed that much lower, TX and RX alike
    k = 1.0 + args.ppm * 1e-6
    phy.find_channel('altvoltage0', True).attrs['frequency'].value = str(int(round((args.fin + NCO) / k)))
    phy.find_channel('altvoltage1', True).attrs['frequency'].value = str(int(round((args.fout - NCO) / k)))
    if args.rx_agc:
        rx0.attrs['gain_control_mode'].value = 'slow_attack'
    else:
        rx0.attrs['gain_control_mode'].value = 'manual'
        rx0.attrs['hardwaregain'].value = str(args.rx_gain)
    rm = iio.ChannelsMask(rxd)
    rm.channels = [rxd.find_channel('voltage0', False), rxd.find_channel('voltage1', False)]
    tm = iio.ChannelsMask(txd)
    tm.channels = [txd.find_channel('voltage0', True), txd.find_channel('voltage1', True)]
    rbuf = iio.Buffer(rxd, rm)
    tbuf = iio.Buffer(txd, tm)
    return iio, ctx, phy, rx0, tx0, rbuf, tbuf


def main():
    ap = argparse.ArgumentParser(description='DMR repeater simulator (LibreSDR / PlutoSDR)')
    ap.add_argument('--uri', default='ip:192.168.2.1')
    ap.add_argument('--fin', type=int, default=431_850_000, help='repeater input (MS TX), Hz')
    ap.add_argument('--fout', type=int, default=430_250_000, help='repeater output (MS RX), Hz')
    ap.add_argument('--cc', type=int, default=1, help='colour code')
    ap.add_argument('--ts', type=int, default=1, choices=(1, 2),
                    help='timeslot of the first call heard (the slots are then told apart by their timing)')
    ap.add_argument('--hang', type=float, default=3.0, help='hang time, s')
    ap.add_argument('--tx-atten', type=float, default=30.0, help='TX attenuation, dB (0..89)')
    ap.add_argument('--rx-gain', type=float, default=20.0, help='manual RX gain, dB')
    ap.add_argument('--rx-agc', action='store_true', help='RX AGC (slow attack) instead')
    ap.add_argument('--always-on', action='store_true', help='transmit all the time (no wake-up)')
    ap.add_argument('--selftest', action='store_true', help='software loopback, no hardware')
    ap.add_argument('--debug', action='store_true', help='print every input burst')
    ap.add_argument('--idle-dt', type=int, default=9, choices=(9, 3),
                    help='filler burst of the output: 9 idle message, 3 CSBK')
    ap.add_argument('--ppm', type=float, default=0.0,
                    help='LibreSDR reference error in ppm (+ = it is high), corrected on TX and RX')
    ap.add_argument('--rec', metavar='FILE', help='record the raw input (int16 IQ, 2.4 MS/s, 30 s)')
    ap.add_argument('--logfile', help='journal file (default: logs/rptsim_<date>.log next to this script)')
    args = ap.parse_args()
    t0 = time.time()
    if not args.selftest:
        if args.logfile is None:
            d = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'logs')
            os.makedirs(d, exist_ok=True)
            args.logfile = os.path.join(d, time.strftime('rptsim_%Y%m%d_%H%M%S.log'))
        logf = open(args.logfile, 'a', buffering=1)
    else:
        logf = None

    def log(msg):
        line = '[%8.3f %s] %s' % (time.time() - t0, time.strftime('%H:%M:%S'), msg)
        print(line, flush=True)
        if logf is not None:
            logf.write(line + '\n')

    if args.selftest:
        return selftest(args, log)

    iio, ctx, phy, rx0, tx0, rbuf, tbuf = setup(args)
    mod = Modulator(NCO, 0.8)
    dem = Demod(NCO)
    brx = BurstRx(dem)
    rpt = Repeater(args, log)
    log('journal: %s' % args.logfile)
    log('RX bandwidth %s Hz, TX bandwidth %s Hz, LO RX %s TX %s (ppm %+.1f)'
        % (rx0.attrs['rf_bandwidth'].value, tx0.attrs['rf_bandwidth'].value,
           phy.find_channel('altvoltage0', True).attrs['frequency'].value,
           phy.find_channel('altvoltage1', True).attrs['frequency'].value, args.ppm))
    log('LibreSDR %s: in %.4f MHz, out %.4f MHz, CC%d, first call on TS%d, TX -%.0f dB, RX %s'
        % (args.uri, args.fin / 1e6, args.fout / 1e6, args.cc, args.ts, args.tx_atten,
           'AGC' if args.rx_agc else '%.0f dB' % args.rx_gain))
    # The output runs in its own thread, paced by the hardware (dequeue waits
    # for a block to be sent): the network (Wi-Fi) delivering the input in
    # bursts no longer starves it. 8 blocks queued = 240 ms of output.
    import threading
    ntx = 8
    tblocks = [iio.Block(tbuf, NBLK * 4) for _ in range(ntx)]
    zero = np.zeros(2 * NBLK, np.int16).tobytes()
    for b in tblocks:
        b.write(bytearray(zero))
        b.enqueue()
    tbuf.enabled = True
    tx0.attrs['hardwaregain'].value = '%.2f' % (-abs(args.tx_atten))
    lock = threading.Lock()
    stop = threading.Event()
    txst = {'blocks': 0, 'starved': 0}

    def txLoop():
        k = 0
        while not stop.is_set():
            tb = tblocks[k % ntx]
            t1 = time.time()
            tb.dequeue()
            # steady state: the queue is full and dequeue waits ~30 ms for a
            # block to go out; back at once = the queue had run dry (gap)
            if time.time() - t1 < 0.003 and k >= ntx:
                txst['starved'] += 1
            with lock:
                syms = rpt.next_slot(time.time())
            tb.write(bytearray(mod.block(syms).tobytes()))
            tb.enqueue()
            k += 1
            txst['blocks'] = k

    txThread = threading.Thread(target=txLoop, daemon=True)
    txThread.start()
    stream = iio.Stream(rbuf, NBLK, 16)        # 480 ms of input buffered
    rec = open(args.rec, 'wb') if args.rec else None
    recN = 0
    lastStat = time.time()
    rxN = 0
    rxT0 = time.time()
    procMax = 0.0
    try:
        for blk in stream:
            now = time.time()
            raw = bytes(blk.read())
            rxN += 1
            if rec is not None:
                rec.write(raw)
                recN += 1
                if recN >= 1000:
                    rec.close()
                    rec = None
                    log('recording done: %s' % args.rec)
            dem.feed(raw)
            found = brx.poll()
            with lock:
                for pos, kind, bits, a, b in found:
                    rpt.inbound(now, kind, bits, a, b, pos)
            procMax = max(procMax, (time.time() - now) * 1000.0)
            if now - lastStat > 10:
                lastStat = now
                lvl = 10 * np.log10(dem.pwr + 1e-9) - 10 * np.log10(2048.0 ** 2)
                o = ''
                if rpt.offs:
                    m = float(np.median(rpt.offs))
                    o = ', input offset %+.0f Hz (an exact transmitter would mean --ppm %+.1f)' \
                        % (m, args.ppm - m / args.fin * 1e6)
                # input blocks received vs time elapsed: < 100 % = samples lost
                rate = rxN * 0.030 / (now - rxT0) * 100.0
                log('status: input %.0f dBFS, %d bursts in, %d repeated, output %s%s; input %.1f %%, '
                    'processing max %.0f ms, output gaps %d'
                    % (lvl, rpt.stats['in'], rpt.stats['rep'], 'ON' if rpt.on else 'off', o, rate,
                       procMax, txst['starved']))
                procMax = 0.0
                txst['starved'] = 0
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        try:
            tx0.attrs['hardwaregain'].value = '-89.75'
        except Exception:
            pass
        log('stopped')
        os._exit(0)                 # libiio 1.x: skip destructor ordering issues


def selftest(args, log):
    """modulate a few slots, demodulate them back through the receive chain
    (as if the input), check syncs, slot types, CACH and BPTC"""
    mod = Modulator(NCO, 0.8)
    dem = Demod(-NCO)                # the transmit NCO is +NCO: undo it
    a = argparse.Namespace(**vars(args))
    a.always_on = True
    rpt = Repeater(a, lambda m: None)
    # an MS-like stream: wake CSBK then a voice header, both MS data sync,
    # carried in the outbound slots for the test (CACH ignored here)
    csbk = [0xB8, 0, 0, 0, 0xFF, 0xFF, 0xFF, 0x1F, 0xE0, 0xF2, 0, 0]
    info = sum((bits_of_int(x, 8) for x in csbk), [])
    test = data_burst(args.cc, 3, info, 'MS_D')
    got = []
    brx = BurstRx(dem)
    for k in range(12):
        syms = rpt.next_slot(0.0)
        if k == 4:
            syms = syms[:12] + to_syms(test)
        dem.feed(mod.block(syms).tobytes())
        got += brx.poll()
    ok = False
    for pos, kind, bits, aa, bb in got:
        st = bits[98:108] + bits[156:166]
        by = bptc_decode(bits[0:98] + bits[166:264])
        log('selftest: %s CC%d DT%d payload %s dev %.0f Hz off %+.0f Hz'
            % (kind, int_of_bits(st[0:4]), int_of_bits(st[4:8]), by.hex(), 3 * aa, bb))
        if bits == test:
            ok = True
    # golay / bptc self checks
    assert golay2087_parity(0x13) == 0x2B2 and golay2087_parity(0x11) == 0xB8C
    assert bptc_decode(bptc_encode(info)) == bytes(csbk)
    log('selftest %s' % ('OK: the MS burst came back bit-exact' if ok else 'FAILED'))
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
