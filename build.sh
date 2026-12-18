#!/bin/sh
# Build the Sarsat DM-1701 firmware with the OpenRTX devcontainer image
# (Miosix ARM toolchain + meson + radio_tool), no local toolchain needed.
#
#   ./build.sh            -> both firmwares (DM-1701 and RT3S) in release/
#   ./build.sh dm1701     -> DM-1701 only
#   ./build.sh rd55       -> Baofeng RD-55 Pro: release/sarsat_rd55.dat (flash with the
#                            bootloader tool of the RD-55_Pro repository)
#   ./build.sh rm08       -> Radtel RM-08: release/sarsat_rm08.binX (USB HID bootloader,
#                            tools/rm08/rm08_flash.py)
#   ./build.sh rt3s       -> Retevis RT3S / MD-UV380: release/sarsat_rt3s(_wrapped).bin
#   ./build.sh linux      -> build_linux/openrtx_linux (SDL emulator)
#   ./build.sh test       -> host test of the SARSAT engine on a WAV: WAV=file ./build.sh test
#   ./build.sh dmr OFFICIAL.bin [OUTDIR]
#                         -> DM-1701 firmware + the AMBE+2 (DMR) codec copied from
#                            your own "DM-1701(noCSV)-V02.06.bin" (tools/dmr_codec.py),
#                            written to OUTDIR (default: next to OFFICIAL.bin) as
#                            sarsat_dm1701_dmr_wrapped.bin. The codec is Baofeng/DVSI
#                            code: the result is for your own radio, do not share it.
set -e
cd "$(dirname "$0")"
IMG=ghcr.io/openrtx/openrtx-devcontainer:latest
DOCKER="docker run --rm --user $(id -u):$(id -g) -e HOME=/tmp \
        -e PATH=/usr/local/bin:/usr/bin:/bin:/opt/arm-miosix-eabi/bin \
        -v $PWD:/work -w /work $IMG"

case "${1:-firmware}" in
  firmware)
    # both radios: DM-1701 and Retevis RT3S / TYT MD-UV380
    [ -d build_cm4 ] || $DOCKER meson setup --cross-file cross_cm4.txt build_cm4
    $DOCKER meson compile -C build_cm4 openrtx_dm1701_wrap openrtx_mduv3x0_wrap
    mkdir -p release
    cp build_cm4/openrtx_dm1701_bin   release/sarsat_dm1701.bin
    cp build_cm4/openrtx_dm1701_wrap  release/sarsat_dm1701_wrapped.bin
    cp build_cm4/openrtx_mduv3x0_bin  release/sarsat_rt3s.bin
    cp build_cm4/openrtx_mduv3x0_wrap release/sarsat_rt3s_wrapped.bin
    ls -l release/
    ;;
  dm1701)
    [ -d build_cm4 ] || $DOCKER meson setup --cross-file cross_cm4.txt build_cm4
    $DOCKER meson compile -C build_cm4 openrtx_dm1701_wrap
    mkdir -p release
    cp build_cm4/openrtx_dm1701_bin  release/sarsat_dm1701.bin
    cp build_cm4/openrtx_dm1701_wrap release/sarsat_dm1701_wrapped.bin
    ls -l release/
    ;;
  rd55)
    # Baofeng RD-55 Pro: Cortex-M3 build, packaged as a BF_5RH update file
    # for the radio's own bootloader (see tools/rd55_dat.py)
    [ -d build_cm3 ] || $DOCKER meson setup --cross-file cross_cm3.txt build_cm3
    $DOCKER meson compile -C build_cm3 openrtx_rd55_bin
    mkdir -p release
    cp build_cm3/openrtx_rd55_bin release/sarsat_rd55.bin
    python3 tools/rd55_dat.py release/sarsat_rd55.bin release/sarsat_rd55.dat
    ls -l release/sarsat_rd55.*
    ;;
  rm08)
    # Radtel RM-08: the RD-55 firmware on the AT32F403A, Cortex-M3 build,
    # padded to 168 bytes and encrypted as a .binX for the radio's own USB
    # HID bootloader (tools/rm08/rm08_binx.py; see README_RM08.md)
    [ -d build_cm3 ] || $DOCKER meson setup --cross-file cross_cm3.txt build_cm3
    $DOCKER meson compile -C build_cm3 openrtx_rm08_bin
    mkdir -p release
    python3 -c "import sys; d=open(sys.argv[1],'rb').read(); d+=b'\\xff'*((-len(d))%168); open(sys.argv[2],'wb').write(d)" \
        build_cm3/openrtx_rm08_bin release/sarsat_rm08.bin
    python3 tools/rm08/rm08_binx.py --skip release/sarsat_rm08.bin release/sarsat_rm08.binX
    ls -l release/sarsat_rm08.*
    ;;
  rt3s)
    # Retevis RT3S / TYT MD-UV380: same firmware, MD-UV3x0 target
    [ -d build_cm4 ] || $DOCKER meson setup --cross-file cross_cm4.txt build_cm4
    $DOCKER meson compile -C build_cm4 openrtx_mduv3x0_wrap
    mkdir -p release
    cp build_cm4/openrtx_mduv3x0_bin  release/sarsat_rt3s.bin
    cp build_cm4/openrtx_mduv3x0_wrap release/sarsat_rt3s_wrapped.bin
    ls -l release/
    ;;
  dmr)
    OFF="${2:?usage: $0 dmr <DM-1701(noCSV)-V02.06.bin> [output dir]}"
    [ -f "$OFF" ] || { echo "no file: $OFF"; exit 1; }
    OUT="${3:-$(dirname "$OFF")}"
    [ -d build_cm4 ] || $DOCKER meson setup --cross-file cross_cm4.txt build_cm4
    $DOCKER meson compile -C build_cm4 openrtx_dm1701_wrap
    mkdir -p release
    cp build_cm4/openrtx_dm1701_bin  release/sarsat_dm1701.bin
    cp build_cm4/openrtx_dm1701_wrap release/sarsat_dm1701_wrapped.bin
    # work outside the repository: the official firmware never enters it
    TMP=$(mktemp -d)
    trap 'rm -rf "$TMP"' EXIT
    cp "$OFF" "$TMP/official.bin"
    cp release/sarsat_dm1701.bin "$TMP/fw.bin"
    docker run --rm --user $(id -u):$(id -g) -e HOME=/tmp \
        -v "$TMP":/w -v "$PWD/tools":/tools:ro -w /w $IMG sh -c '
        radio_tool --unwrap -i official.bin -o official >/dev/null &&
        python3 -I /tools/dmr_codec.py official_0x0800c000 codec.bin &&
        python3 -I /tools/dmr_codec.py --pad fw.bin &&
        radio_tool --wrap -o dmr_wrapped.bin -r DM1701 \
                   -s 0x0800C000:fw.bin -s 0x080A0000:codec.bin'
    cp "$TMP/dmr_wrapped.bin" "$OUT/sarsat_dm1701_dmr_wrapped.bin"
    ls -l "$OUT/sarsat_dm1701_dmr_wrapped.bin"
    ;;
  linux)
    [ -d build_linux ] || $DOCKER meson setup build_linux
    $DOCKER meson compile -C build_linux openrtx_linux
    ;;
  test)
    make -C tests/sarsat
    ./tests/sarsat/test_engine_wav "${WAV:?WAV=file.wav}"
    ;;
  *)
    echo "usage: $0 [firmware|dm1701|rt3s|linux|test|dmr OFFICIAL.bin [OUTDIR]]"; exit 1 ;;
esac
