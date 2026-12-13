/* bird3 v0.1: STM32F405RGT6. Direct boot/ROM DFU, no offset or custom bootloader.
   Use only the contiguous 128 KiB SRAM1+2; CCM is not DMA-accessible. */
ENTRY(Reset_Handler)
MEMORY {
    FLASH (rx)  : ORIGIN = 0x08000000, LENGTH = 1024K
    RAM   (rwx) : ORIGIN = 0x20000000, LENGTH = 128K
}
_stack = ORIGIN(RAM) + LENGTH(RAM);
SECTIONS {
    .isr_vector : { KEEP(*(.isr_vector)) } > FLASH
    .text : {
        *(.text .text.*)
        *(.rodata .rodata.*)
        KEEP(*(.init)) KEEP(*(.fini))
        . = ALIGN(4);
    } > FLASH
    .ARM.extab : { *(.ARM.extab* .gnu.linkonce.armextab.*) } > FLASH
    .ARM.exidx : { __exidx_start = .; *(.ARM.exidx*) __exidx_end = .; } > FLASH
    .data : {
        . = ALIGN(4); _sdata = .;
        *(.data .data.*)
        . = ALIGN(4); _edata = .;
    } > RAM AT > FLASH
    _sidata = LOADADDR(.data);
    .bss (NOLOAD) : {
        . = ALIGN(4); _sbss = .;
        *(.bss .bss.*) *(COMMON)
        . = ALIGN(8); _ebss = .;
    } > RAM
    _end = .;
    end = .;
    ASSERT(_end + 16384 < _stack, "reserve 16 KiB for stack and library scratch")
    ASSERT(SIZEOF(.isr_vector) == 392, "STM32F405 vector table incomplete")
    /DISCARD/ : { *(.note.GNU-stack) }
}
