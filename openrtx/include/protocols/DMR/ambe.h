/*
 * SPDX-FileCopyrightText: Copyright 2026 Sarsat_DM-1701 contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

/*
 * AMBE+2 (DMR voice) codec access.
 *
 * The codec is NOT part of this firmware: it is the DVSI library of the
 * official Baofeng DM-1701 firmware V02.06 (noCSV), copied by
 * tools/dmr_codec.py from the user's own official file into the flash area
 * AMBE_AREA (sectors 9-10), behind a small header written by the same tool.
 * Without it every call here reports the codec as absent.
 *
 * One frame is 20 ms: 160 samples at 8 kHz <-> 72 bits (9 bytes, MSB first,
 * DMR air order, 49 voice bits + Golay FEC as in the official firmware).
 * The codec functions need ~3.8 KB of stack: call them from a thread with
 * at least 6 KB of stack.
 */

#ifndef AMBE_H
#define AMBE_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define AMBE_AREA        0x080A0000u
#define AMBE_AREA_END    0x080E0000u     /* settings sector 11 starts here */
#define AMBE_MAGIC       0x32424D41u     /* "AMB2" */
#define AMBE_HDR_VERSION 1u
#define AMBE_FRAME_PCM   160
#define AMBE_FRAME_BYTES 9

enum ambeStatus
{
    AMBE_BAD    = -1,   ///< header found but CRC or entries wrong
    AMBE_ABSENT =  0,   ///< no codec in the flash area
    AMBE_OK     =  1    ///< codec present and checked
};

/* Header at AMBE_AREA, written by tools/dmr_codec.py */
typedef struct
{
    uint32_t magic;
    uint32_t version;
    uint32_t start;         ///< first byte covered by the CRC
    uint32_t size;          ///< number of bytes covered by the CRC
    uint32_t crc;           ///< CRC-32 (zlib) of [start, start + size)
    uint32_t enc;           ///< thumb entry points (bit 0 set)
    uint32_t dec;
    uint32_t encInit;
    uint32_t decInit;
    uint32_t auxInit;
    uint32_t ecc;
    uint32_t fecDec;
    uint32_t encSet1;
    uint32_t encSet2;
    uint32_t decSet;
    uint32_t encStateSize;  ///< bytes
    uint32_t decStateSize;
    uint32_t auxStateSize;
    uint32_t stackSize;     ///< measured stack need of one call
    char     source[32];    ///< e.g. "DM-1701 noCSV V02.06"
}
ambeHeader_t;

/** Check the codec area (CRC computed once, ~10 ms). */
int ambe_status(void);

/** Word at AMBE_AREA + offset (diagnostic of the area), 0 off target. */
uint32_t ambe_areaWord(uint32_t offset);

/** Name of the official firmware the codec comes from, "" if absent. */
const char *ambe_source(void);

/** Allocate and initialise encoder and decoder states (~8 KB of heap). */
bool ambe_open(void);

/** Free the codec states. */
void ambe_close(void);

/** Encode 20 ms of speech into one DMR voice frame (72 bits, FEC included). */
void ambe_encode(const int16_t pcm[AMBE_FRAME_PCM], uint8_t air[AMBE_FRAME_BYTES]);

/**
 * Decode one received DMR voice frame (72 bits) into 20 ms of speech.
 * @return FEC status of the frame: 0 = good, bits 2/3 = uncorrectable errors.
 */
int ambe_decode(const uint8_t air[AMBE_FRAME_BYTES], int16_t pcm[AMBE_FRAME_PCM]);

/** 20 ms for a frame that did not arrive (decoder concealment). */
void ambe_decodeLost(int16_t pcm[AMBE_FRAME_PCM]);

/*
 * "Parrot" test (Service -> AMBE): records the microphone through the encoder,
 * then plays the decoded frames back on the speaker. Nothing is transmitted.
 */
enum parrotState
{
    PARROT_IDLE = 0,
    PARROT_REC,
    PARROT_PLAY,
    PARROT_ERR
};

enum parrotSource
{
    PARROT_SRC_I2S = 0, ///< microphone digitised by the HR_C6000, over I2S3
    PARROT_SRC_ADC      ///< STM32 ADC on PA3 (OpenRTX codec2 chain)
};

enum parrotRoute
{
    PARROT_ROUTE_ATX = 0,   ///< analog TX inside the HR_C6000 only (0x60 = 0x80), mic LineIn1
    PARROT_ROUTE_DMR,       ///< DMR mode (0x10 = 0x6C), Mic_p (0xE0 = 0x8B), vocoder I2S encode
    PARROT_ROUTE_V86,       ///< FM mode, Mic_p, vocoder I2S encode (0x22 = 0x86)
    PARROT_ROUTE_KEEP,      ///< codec left as it is
    PARROT_ROUTES
};

enum parrotMode
{
    PARROT_AMBE = 0,    ///< microphone -> AMBE+2 -> speaker
    PARROT_RAW          ///< microphone -> speaker, no codec (mu-law, <= 3 s)
};

typedef struct
{
    uint8_t     state;      ///< enum parrotState
    uint8_t     mode;       ///< enum parrotMode
    uint16_t    frames;     ///< recorded frames (20 ms each)
    uint16_t    pos;        ///< frame being played
    uint16_t    maxFrames;
    uint16_t    peak;       ///< peak of the last mic frame, 0..32767
    uint16_t    rms;        ///< RMS of the last mic frame
    uint16_t    floor;      ///< lowest frame RMS of the recording (noise)
    uint16_t    maxRms;     ///< highest frame RMS of the recording (voice)
    uint16_t    adcDc;      ///< mean raw ADC value of the last frame
    uint16_t    heapKb;     ///< free heap when the test started (KB)
    uint8_t     src;        ///< enum parrotSource
    uint8_t     e0;         ///< enum parrotRoute, HR_C6000 codec during the recording
    int8_t      micDb;      ///< HR_C6000 input gain used (dB)
    uint8_t     chan;       ///< I2S channel used (0 left, 1 right)
    uint16_t    rmsL;       ///< I2S left channel RMS, last block
    uint16_t    rmsR;       ///< I2S right channel RMS, last block
    uint16_t    rate;       ///< I2S frame rate measured (Hz)
    uint16_t    lost;       ///< I2S blocks lost (reader late)
    uint16_t    encUs;      ///< mean encode time of one frame (us)
    uint16_t    decUs;      ///< mean decode time of one frame (us)
    uint16_t    fecBad;     ///< frames with uncorrectable errors
    uint8_t     gain;       ///< mic gain index
    const char *err;        ///< error text when state == PARROT_ERR
}
parrotInfo_t;

/** MENU (AMBE) or 1 (RAW): idle -> record, record -> play, play -> stop. */
void ambe_parrotKey(uint8_t mode);

/** 2: microphone source I2S (HR_C6000) <-> STM32 ADC. */
void ambe_parrotSource(void);

/** 3: next HR_C6000 codec routing for the recording (enum parrotRoute). */
void ambe_parrotRouting(void);

/** UP/DOWN: microphone gain step (+1 / -1). */
void ambe_parrotGain(int dir);

/** Leave the test screen: stops and waits for the test thread. */
void ambe_parrotExit(void);

/** Current state of the test, for the screen. */
parrotInfo_t ambe_parrotInfo(void);

/** Microphone gain of index i (x1 .. x128). */
uint16_t ambe_parrotGainValue(uint8_t i);

#ifdef __cplusplus
}
#endif

#endif /* AMBE_H */
