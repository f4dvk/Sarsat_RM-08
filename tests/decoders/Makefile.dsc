# Host test of the DSC / ATIS receiver (see test_dsc.c):
#   make -f Makefile.dsc && ./test_dsc
R      = ../..
CFLAGS = -O2 -g -std=c99 -Wall -Wextra -I$(R)/openrtx/include

test_dsc: test_dsc.c $(R)/openrtx/src/protocols/DECODERS/dsc.c
	$(CC) $(CFLAGS) -o $@ $^ -lm

clean:
	rm -f test_dsc
