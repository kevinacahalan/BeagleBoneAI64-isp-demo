/* SPDX-License-Identifier: MIT */
/* Bare-metal Cortex-R5F mcu2_0 (5c00000.r5f) linker script for TI J721E. */

ENTRY(_boot_vectors)

MEMORY
{
    ATCM (rx)   : ORIGIN = 0x00000000, LENGTH = 32K
    RSCTBL (rw) : ORIGIN = 0xA2100000, LENGTH = 4K
    DDR (rwx)   : ORIGIN = 0xA2200000, LENGTH = 2M
}

SECTIONS
{
    .boot_start : {
        KEEP(*(.boot_start))
    } > ATCM

    .resource_table : {
        KEEP(*(.resource_table))
    } > RSCTBL

    .text : ALIGN(16) {
        *(.text.startup*)
        *(.text*)
    } > DDR

    .rodata : ALIGN(16) {
        *(.rodata*)
    } > DDR

    .data : ALIGN(16) {
        *(.data*)
    } > DDR

    .bss (NOLOAD) : ALIGN(16) {
        __bss_start = .;
        *(.bss*)
        *(COMMON)
        . = ALIGN(16);
        __bss_end = .;
    } > DDR

    .stack (NOLOAD) : ALIGN(16) {
        . += 0x10000; /* 64 KB stack */
        __stack_top = .;
    } > DDR

    /DISCARD/ : {
        *(.ARM.exidx*)
        *(.ARM.extab*)
        *(.comment)
        *(.note*)
    }
}
