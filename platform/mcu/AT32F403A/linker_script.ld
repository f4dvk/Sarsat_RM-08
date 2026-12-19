/*
 * SPDX-FileCopyrightText: Copyright 2020-2026 OpenRTX Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

/*
 * This linker script puts:
 * - read only data and code (.text, .rodata, .eh_*) in flash
 * - stacks, heap and sections .data and .bss in the internal ram
 * - the external ram (if available) is not used.
 */

/*
 * The main stack is used for interrupt handling by the kernel.
 *
 * *** Readme ***
 * This linker script places the main stack (used by the kernel for interrupts)
 * at the bottom of the ram, instead of the top. This is done for two reasons:
 *
 * - as an optimization for microcontrollers with little ram memory. In fact
 *   the implementation of malloc from newlib requests memory to the OS in 4KB
 *   block (except the first block that can be smaller). This is probably done
 *   for compatibility with OSes with an MMU and paged memory. To see why this
 *   is bad, consider a microcontroller with 8KB of ram: when malloc finishes
 *   up the first 4KB it will call _sbrk_r asking for a 4KB block, but this will
 *   fail because the top part of the ram is used by the main stack. As a
 *   result, the top part of the memory will not be used by malloc, even if
 *   available (and it is nearly *half* the ram on an 8KB mcu). By placing the
 *   main stack at the bottom of the ram, the upper 4KB block will be entirely
 *   free and available as heap space.
 *
 * - In case of main stack overflow the cpu will fault because access to memory
 *   before the beginning of the ram faults. Instead with the default stack
 *   placement the main stack will silently collide with the heap.
 * Note: if increasing the main stack size also increase the ORIGIN value in
 * the MEMORY definitions below accordingly.
 */
_main_stack_size = 0x00000200;                     /* main stack = 512Bytes */
_main_stack_top  = 0x20000000 + _main_stack_size;
ASSERT(_main_stack_size   % 8 == 0, "MAIN stack size error");

/* End of the RAM in the 224 KB mode of the chip (option byte EOPB0, set by
 * the firmware itself at its first start, platform.c rm08_ramSet224). In
 * the default 96 KB mode the heap stops at 0x20018000 (_sbrk_r) and the
 * temporary start-up stack sits there too (startup.cpp): everything linked
 * here must fit below 0x20018000 for that first start. */
_heap_end = 0x20038000;

/* identify the Entry Point  */
ENTRY(_Z13Reset_Handlerv)

/* specify the memory areas  */
MEMORY
{
    /* after the 16 KB bootloader of the RM-08, up to the end of the
     * 1 MB flash */
    flash(rx) : ORIGIN = 0x08004000, LENGTH = 1008K
    ram(wx)   : ORIGIN = 0x20000200, LENGTH = 224K - 0x200
}

/* now define the output sections  */
SECTIONS
{
    . = 0;

    /* .text section: code goes to flash */
    .text :
    {
        /* Startup code must go at address 0 */
        KEEP(*(.isr_vector))

        /* Model signatures of the RM-08 bootloader, at the offsets of
         * the stock firmware: 0x3E0 (checked during an update) and 0x7E0
         * (checked before the application starts) */
        . = ORIGIN(flash) + 0x3E0;
        KEEP(*(.model_sig))
        . = ORIGIN(flash) + 0x7E0;
        KEEP(*(.boot_model_sig))

        /*
         * Hot code first. In the 224 KB RAM mode of the AT32F403A only the
         * first 128 KB of the flash (up to 0x08020000) are read without
         * wait states; the rest is several times slower (the radio felt
         * slow once the mode was on, 2026-12-05). The kernel, the interrupt
         * handlers, the display driver with its fonts, the graphics, the
         * receive loop and the decoders that run all the time go there;
         * menus, rare decoders and tables follow. Check with the map file
         * that _hot_end stays below 0x08020000 when adding to this list.
         */
        *miosix-kernel*(.text .text.*)
        *mcu_AT32F403A*(.text .text.*)
        /* called from everywhere: first, never past the fast part */
        *lib_a-memcpy*(.text .text.*)
        *lib_a-memset*(.text .text.*)
        *libgcc.a:*(.text .text.*)
        *core_input*(.text .text.*)
        /* (core_threads, the loop of the user interface: ui.c around it is
         * in the slow area anyway; room for the per-sample code, 2026-12-07) */
        *adc_stream_RM08*(.text .text.*)
        *dac_stream_RM08*(.text .text.*)
        *keyboard_RM08*(.text .text.*)
        *radio_RM08*(.text .text.* .rodata .rodata.*)
        *gpio_air32f103*(.text .text.*)
        *targets_RM-08_platform*(.text .text.*)
        *ST7789V_RM08*(.text .text.*)
        *core_graphics*(.text .text.* .rodata .rodata.*)
        *core_afspec*(.text .text.* .rodata .rodata.*)
        *rtx_rtx.cpp*(.text .text.*)
        *OpMode_FM*(.text .text.*)
        *DECODERS_aprs_rx*(.text .text.* .rodata .rodata.*)
        /* (DECODERS_dec_aprs: slow area on the RM-08, the fast one was full) */
        *OpMode_Decoder*(.text .text.*)
        /* SARSAT: every sample goes through the slicer, in double precision
         * software arithmetic (libgcc): left in the slow area, the decoder
         * stopped decoding once the 224 KB mode was on (2026-12-05) */
        *protocols_SARSAT_audio_slicer*(.text .text.*)
        *protocols_SARSAT_sarsat_decoder*(.text .text.*)
        /* (SARSAT_dec406, the decoding of a frame once per burst every 50 s,
         * left to the slow area: the fast one was full, 2026-12-07) */
        /* (SARSAT_sarsat_engine: slow area on the RM-08, same reason) */
        /* (DECODERS_dec_sarsat, its screen: left to the slow area on the
         * RM-08, whose image starts 4 KB later, 2026-12-14) */
        _hot_end = .;

        /* the satellite screen (SGP4 and the sky plot): out of the fast half,
         * it is drawn once a second (19/12/2026) */
        *(.sattext .sattext.*)
        *core_satorbit*(.text .text.*)

        /* Code of the files above that does not need to be fast: tagged
         * COLD in the source (the status bar and the pop-ups of the display
         * driver, the settings read by the user interface). It is drawn or
         * called a few times a second at most, so the slow half of the
         * flash costs nothing and the fast one stays for the loops. */
        *(.coldtext .coldtext.*)

        /* the decoders that run from the RAM are left out here, see .data */
        *(EXCLUDE_FILE(*DECODERS_sstv_decoder* *DECODERS_dec_sstv* *DECODERS_cordic* *DECODERS_half_band_filter2* *DECODERS_pocsag* *DECODERS_flex* *DECODERS_dec_pocsag* *DECODERS_sonde_* *DECODERS_dec_sonde* *DECODERS_dec_ism* *DECODERS_ookpulse* *DECODERS_fskburst* *DECODERS_ais* *DECODERS_dsc* *DECODERS_dec_marine* *DECODERS_dec_acars* *rtl433_rtl433_glue* *rtl433_bitbuffer* *rtl433_util* *rtl433_bresser_5in1* *rtl433_bresser_6in1* *rtl433_bresser_7in1* *rtl433_lacrosse_tx34* *rtl433_lacrosse_tx35* *DECODERS_dec_ft8.c.o *DECODERS_dec_ft4.c.o *DECODERS_dec_cw* *DECODERS_dec_rtty* *DECODERS_dec_hfaprs* *DECODERS_hfspec*) .text)
        *(EXCLUDE_FILE(*DECODERS_sstv_decoder* *DECODERS_dec_sstv* *DECODERS_cordic* *DECODERS_half_band_filter2* *DECODERS_pocsag* *DECODERS_flex* *DECODERS_dec_pocsag* *DECODERS_sonde_* *DECODERS_dec_sonde* *DECODERS_dec_ism* *DECODERS_ookpulse* *DECODERS_fskburst* *DECODERS_ais* *DECODERS_dsc* *DECODERS_dec_marine* *DECODERS_dec_acars* *rtl433_rtl433_glue* *rtl433_bitbuffer* *rtl433_util* *rtl433_bresser_5in1* *rtl433_bresser_6in1* *rtl433_bresser_7in1* *rtl433_lacrosse_tx34* *rtl433_lacrosse_tx35* *DECODERS_dec_ft8.c.o *DECODERS_dec_ft4.c.o *DECODERS_dec_cw* *DECODERS_dec_rtty* *DECODERS_dec_hfaprs* *DECODERS_hfspec*) .text.*)
        /* what the rest of the firmware calls in an overlay file while that
         * group is not loaded (sstv_getView) */
        *(.restext .restext.*)
        *(.gnu.linkonce.t.*)
        /* these sections for thumb interwork? */
        *(.glue_7)
        *(.glue_7t)
        /* these sections for C++? */
        *(.gcc_except_table)
        *(.gcc_except_table.*)
        *(.ARM.extab*)
        *(.gnu.linkonce.armextab.*)

        . = ALIGN(4);
        /* .rodata: constant data */
        *(EXCLUDE_FILE(*ft8_lib_ft8_constants*) .rodata)
        *(EXCLUDE_FILE(*ft8_lib_ft8_constants*) .rodata.*)
        *(.gnu.linkonce.r.*)

        /* C++ Static constructors/destructors (eabi) */
        . = ALIGN(4);
        KEEP(*(.init))

        . = ALIGN(4);
        __miosix_init_array_start = .;
        KEEP (*(SORT(.miosix_init_array.*)))
        KEEP (*(.miosix_init_array))
        __miosix_init_array_end = .;

        . = ALIGN(4);
        __preinit_array_start = .;
        KEEP (*(.preinit_array))
        __preinit_array_end = .;

        . = ALIGN(4);
        __init_array_start = .;
        KEEP (*(SORT(.init_array.*)))
        KEEP (*(.init_array))
        __init_array_end = .;

        . = ALIGN(4);
        KEEP(*(.fini))

        . = ALIGN(4);
        __fini_array_start = .;
        KEEP (*(.fini_array))
        KEEP (*(SORT(.fini_array.*)))
        __fini_array_end = .;

        /* C++ Static constructors/destructors (elf)  */
        . = ALIGN(4);
        _ctor_start = .;
        KEEP (*crtbegin.o(.ctors))
        KEEP (*(EXCLUDE_FILE (*crtend.o) .ctors))
        KEEP (*(SORT(.ctors.*)))
        KEEP (*crtend.o(.ctors))
       _ctor_end = .;

        . = ALIGN(4);
        KEEP (*crtbegin.o(.dtors))
        KEEP (*(EXCLUDE_FILE (*crtend.o) .dtors))
        KEEP (*(SORT(.dtors.*)))
        KEEP (*crtend.o(.dtors))
    } > flash

    /* .ARM.exidx is sorted, so has to go in its own output section.  */
    __exidx_start = .;
    .ARM.exidx :
    {
        *(.ARM.exidx* .gnu.linkonce.armexidx.*)
    } > flash
    __exidx_end = .;

	/* .data section: global variables go to ram, but also store a copy to
       flash to initialize them */
    .data : ALIGN(8)
    {
        _data = .;
        *(.data)
        *(.data.*)
        /* (The decoders that work sample by sample were copied here at
         * start-up, all of them: 52 kB of the RAM for good. They are now
         * overlays below, one at a time.) */
        . = ALIGN(4);
        _ramcode = .;
        _eramcode = .;
        *(.gnu.linkonce.d.*)
        . = ALIGN(8);
        _edata = .;
    } > ram AT > flash

    _etext = LOADADDR(.data);

    /*
     * Overlays (platform.c, rm08_ov*): code that never runs together shares
     * one RAM area, where it runs without wait states; each group is copied
     * there from the flash when it starts. A decoder works sample by sample:
     * from the slow part of the flash it made the whole radio lag (SSTV,
     * 2026-12-05), and kept in the RAM for good, all of them took 52 kB of
     * it. One decoder runs at a time (OpMode_Decoder loads its group); the
     * satellites screen runs none of these (user, 2026-12-07: what can never
     * run together is not kept in the background). NOCROSSREFS: a group may
     * not call another one. What the rest of the firmware reads of a decoder
     * while it is not running stays in the flash (section .restext).
     */
    OVERLAY : NOCROSSREFS AT (LOADADDR(.data) + SIZEOF(.data))
    {
        .ov_hf
        {
            *DECODERS_dec_ft8.c.o(.text .text.*)
            *DECODERS_dec_ft4.c.o(.text .text.*)
            *DECODERS_dec_cw*(.text .text.*)
            *DECODERS_dec_rtty*(.text .text.*)
            *DECODERS_dec_hfaprs*(.text .text.*)
            *DECODERS_hfspec*(.text .text.*)
            *ft8_lib_ft8_constants*(.rodata .rodata.*)
            . = ALIGN(4);
        }
        .ov_sstv
        {
            *DECODERS_sstv_decoder*(.text .text.*)
            *DECODERS_dec_sstv*(.text .text.*)
            *DECODERS_cordic*(.text .text.*)
            *DECODERS_half_band_filter2*(.text .text.*)
            . = ALIGN(4);
        }
        .ov_pocsag
        {
            *DECODERS_pocsag*(.text .text.*)
            *DECODERS_flex*(.text .text.*)
            *DECODERS_dec_pocsag*(.text .text.*)
            . = ALIGN(4);
        }
        .ov_sonde
        {
            *DECODERS_sonde_*(.text .text.*)
            *DECODERS_dec_sonde*(.text .text.*)
            . = ALIGN(4);
        }
        .ov_ism
        {
            *DECODERS_dec_ism*(.text .text.*)
            *DECODERS_ookpulse*(.text .text.*)
            *DECODERS_fskburst*(.text .text.*)
            /* analysis of an FSK burst: five devices, six phases, two
             * polarities, eight bit flips each -- 450 ms from the slow flash
             * in software floating point, the decoder was deaf most of the
             * time (2026-12-06) */
            *rtl433_rtl433_glue*(.text .text.*)
            *rtl433_bitbuffer*(.text .text.*)
            *rtl433_util*(.text .text.*)
            *rtl433_bresser_5in1*(.text .text.*)
            *rtl433_bresser_6in1*(.text .text.*)
            *rtl433_bresser_7in1*(.text .text.*)
            *rtl433_lacrosse_tx34*(.text .text.*)
            *rtl433_lacrosse_tx35*(.text .text.*)
            . = ALIGN(4);
        }
        .ov_marine
        {
            *DECODERS_ais*(.text .text.*)
            *DECODERS_dsc*(.text .text.*)
            *DECODERS_dec_marine*(.text .text.*)
            . = ALIGN(4);
        }
        .ov_acars
        {
            *DECODERS_dec_acars*(.text .text.*)
            . = ALIGN(4);
        }
    } > ram
    _ov_vma = ADDR(.ov_hf);
    /* end of the image in the flash: the overlays are loaded after .data,
     * the SSB patch of a personal image is appended here (si4732_RM08.c) */
    _image_end = LOADADDR(.ov_acars) + SIZEOF(.ov_acars);

    /* .bss section: uninitialized global variables go to ram */
    _bss_start = .;
    .bss :
    {
        *(.bss)
        *(.bss.*)
        *(.gnu.linkonce.b.*)
        . = ALIGN(8);
    } > ram
    _bss_end = .;

    _end = .;
    PROVIDE(end = .);
}