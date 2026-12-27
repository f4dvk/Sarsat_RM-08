SECTIONS { . = 0; .text : { *(.entry) *(.text*) *(.rodata*) } /DISCARD/ : { *(.ARM.*) *(.comment) *(.note*) } }
