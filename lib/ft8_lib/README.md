# ft8_lib (part)

From https://github.com/kgoba/ft8_lib (MIT licence, see LICENSE), commit in
VERSION: the FT8 constants (Costas pattern, Gray map, LDPC tables), the CRC
and the packing / unpacking of the 77-bit messages (`message.c`, `text.c`),
unchanged. `encode.c` only serves the host bench (tests/decoders/hf, the
synthetic signals): it is not in the firmware.

The signal processing of the RM-08 decoder (waterfall, synchronisation,
likelihoods, LDPC decoding) is written apart for the memory of the radio:
`openrtx/src/protocols/DECODERS/dec_ft8.c`.
