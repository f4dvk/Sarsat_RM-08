    .syntax unified
    .thumb
    .section .entry, "ax"
    .global stub_entry
    .thumb_func
stub_entry:
    bl      stub_main           /* returns when the processor is in 96 KB */
    ldr     r0, radtel_reset
    bx      r0
    .align  2
radtel_reset:
    .word   0xFFFFFFFF          /* reset handler of the Radtel image, set by the tool */
