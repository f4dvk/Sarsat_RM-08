# Host bench of the SSTV transmitter and of its picture (RD-55).
#   make test   the four modes: durations, row order, progress; the picture
# The audio can then be decoded with ../decoders/test_dec sstv file.wav
CFLAGS = -O2 -Wall -Wextra -I../../openrtx/include

all: gen img

gen: gen.c ../../openrtx/src/protocols/DECODERS/sstv_tx.c
	$(CC) $(CFLAGS) -o $@ gen.c

img: img.c ../../platform/drivers/SSTV/jpgd.c ../../platform/drivers/SSTV/sstv_image_RD55.c ../../platform/drivers/BT/btlink_RD55.c ../../openrtx/src/rtx/aprsmsg.c ../../platform/targets/RD-55/sstv_logo.h
	$(CC) $(CFLAGS) -Istub -I../../platform -I../../platform/drivers/SSTV -I../../platform/drivers/BT -I../../platform/targets/RD-55 -o $@ img.c

test: all
	python3 -c "from PIL import Image; Image.open('card.png').convert('RGB').tobytes() and open('card.rgb','wb').write(Image.open('card.png').convert('RGB').tobytes())"
	for m in 0 1 2 3 4; do ./gen $$m card.rgb m$$m.wav || exit 1; done
	./img F4DVK logo.rgb

clean:
	rm -f gen img *.wav *.rgb *.txt
