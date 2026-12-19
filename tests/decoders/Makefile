# Host bench of the decoder plug-ins (see test_dec.c)
R    = ../..
DEC  = $(R)/openrtx/src/protocols/DECODERS
RTL  = $(DEC)/rtl433
SAR  = $(R)/openrtx/src/protocols/SARSAT
INC  = -I$(R)/openrtx/include -Istub
CFLAGS   = -O2 -g -Wall -Wno-unused-function -DSARSAT_QUIET_DECODER $(INC)
CXXFLAGS = $(CFLAGS)
CSRC = test_dec.c $(DEC)/declog.c $(DEC)/dec_mem.c $(DEC)/ismscan.c $(DEC)/decoders.c $(DEC)/dec_sarsat.c $(DEC)/dec_aprs.c \
       $(DEC)/dec_pocsag.c $(DEC)/dec_sonde.c $(DEC)/dec_ism.c $(wildcard $(RTL)/*.c) \
       $(DEC)/dec_marine.c $(DEC)/dec_acars.c $(DEC)/flex.c $(DEC)/ais.c $(DEC)/dsc.c \
       $(DEC)/aprs_rx.c $(DEC)/aprs_parse.c $(DEC)/aprs_tlm.c $(DEC)/aprs_tx.c ../../openrtx/src/rtx/aprsmsg.c \
       $(DEC)/pocsag.c $(DEC)/ookpulse.c $(DEC)/fskburst.c \
       $(DEC)/sonde_demod.c $(DEC)/sonde_sync.c $(DEC)/sonde_rs41.c $(DEC)/sonde_m10.c \
       $(SAR)/sarsat_engine.c $(SAR)/sarsat_decoder.c $(SAR)/audio_slicer.c \
       $(SAR)/dec406_v1g.c $(SAR)/country_codes.c $(SAR)/display_min.c
CXXSRC = $(DEC)/dec_sstv.cpp $(DEC)/sstv_decoder.cpp $(DEC)/half_band_filter2.cpp $(DEC)/cordic.cpp

test_dec: $(CSRC) $(CXXSRC) stub/interfaces/delays.h
	$(CC) $(CFLAGS) -c $(CSRC)
	$(CXX) $(CXXFLAGS) -c $(CXXSRC)
	$(CXX) -o $@ *.o -lm -lpthread
	rm -f *.o

clean:
	rm -f test_dec test_aprstx test_aprsdigi *.o sstv_out.ppm

# APRS transmitter against the APRS receiver (see test_aprstx.c)
test_aprstx: test_aprstx.c $(DEC)/aprs_tx.c $(DEC)/aprs_rx.c $(DEC)/aprs_parse.c
	$(CC) $(CFLAGS) -o $@ $^ -lm

# APRS digipeater rule and KISS framing (see test_aprsdigi.c)
test_aprsdigi: test_aprsdigi.c $(DEC)/aprs_digi.c $(DEC)/aprs_parse.c
	$(CC) $(CFLAGS) -o $@ $^ -lm

# Satellite telemetry: AX.25 over FSK, generated and decoded (test_sattlm.c)
test_sattlm: test_sattlm.c $(DEC)/dec_sattlm.c $(DEC)/sonde_demod.c $(DEC)/aprs_rx.c \
             $(DEC)/declog.c $(DEC)/dec_mem.c
	$(CC) $(CFLAGS) -o $@ $^ -lm

test_shots: test_shots.c $(DEC)/sstv_shots.c
	$(CC) $(CFLAGS) -I$(R)/platform -o $@ $^ -lm
