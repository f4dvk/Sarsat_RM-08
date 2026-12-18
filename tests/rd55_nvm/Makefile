# Host test of the RD-55 settings storage (platform/drivers/NVM/nvmem_RD55.c)
# against a copy of a dump of the external flash, with a model of the SPI NOR
# chip that records every programmed or erased address:
#   make run IMG=/path/to/flash_externe_2Mo_origine.bin
R = ../..
SRC = test.c $(R)/platform/drivers/NVM/nvmem_RD55.c $(R)/platform/drivers/CPS/cps_io_RD55.c $(R)/platform/drivers/NVM/W25Qx.c \
      $(R)/platform/drivers/NVM/eeep.c $(R)/platform/drivers/SPI/spi_custom.c \
      $(R)/openrtx/src/core/nvmem_access.c $(R)/openrtx/src/core/crc.c \
      $(R)/openrtx/src/rtx/aprsmsg.c $(R)/openrtx/src/protocols/DECODERS/aprs_tx.c \
      $(R)/openrtx/src/protocols/DECODERS/aprs_parse.c $(R)/openrtx/src/protocols/DECODERS/declog.c

test_nvm: $(SRC)
	$(CC) -O1 -w -DPLATFORM_RD55 -Istub -I$(R)/openrtx/include -I$(R)/platform \
	      -I$(R)/lib/minmea/include -o $@ $(SRC) -lpthread

run: test_nvm
	./test_nvm $(IMG)

clean:
	rm -f test_nvm
