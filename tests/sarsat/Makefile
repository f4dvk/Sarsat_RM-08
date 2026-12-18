# Host build of the SARSAT receive engine, run against WAV recordings.
#   make            build test_engine_wav
#   make run WAV=/path/to/recording.wav
CC     := gcc
TOP    := ../..
SRC    := $(TOP)/openrtx/src/protocols/SARSAT
CFLAGS := -std=c11 -O2 -Wall -Wextra -I$(TOP)/openrtx/include -DSARSAT_QUIET_DECODER
SRCS   := $(SRC)/audio_slicer.c $(SRC)/dec406_v1g.c $(SRC)/country_codes.c \
          $(SRC)/display_min.c $(SRC)/sarsat_decoder.c $(SRC)/sarsat_engine.c

all: test_engine_wav

test_engine_wav: test_engine_wav.c $(SRCS)
	$(CC) $(CFLAGS) -o $@ $^ -lm

run: test_engine_wav
	./test_engine_wav $(WAV)

clean:
	rm -f test_engine_wav
