# Host bench of the JPEG decoder of the SSTV pictures (platform/drivers/SSTV/jpgd.c):
#   make test   decodes pictures written by PIL at several sizes, qualities and
#               samplings, at every scale, and compares with PIL's own decoding
test_jpgd: test.c ../../platform/drivers/SSTV/jpgd.c ../../platform/drivers/SSTV/jpgd.h
	$(CC) -O2 -Wall -Wextra -o $@ test.c

test: test_jpgd
	python3 check.py

clean:
	rm -f test_jpgd
