# Host test of the FLEX pager decoder (see test_flex.c):
#   make -f Makefile.flex && ./test_flex
R      = ../..
CFLAGS = -O2 -g -std=c99 -Wall -Wextra -I$(R)/openrtx/include

test_flex: test_flex.c $(R)/openrtx/src/protocols/DECODERS/flex.c
	$(CC) $(CFLAGS) -o $@ $^ -lm

clean:
	rm -f test_flex
