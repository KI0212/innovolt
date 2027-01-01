/* Linker script for STMicroelectronics STM32L476RG (ARM Cortex-M4, 80 MHz).
 * Physical SRAM: 128 KB (96 KB SRAM1 @ 0x20000000 + 32 KB SRAM2 @ 0x10000000).
 * Linker enforces the PS 01 hard constraint: total SRAM (data + bss + stacks) < 32 KB
 * inside SRAM1 starting at 0x20000000.
 */
MEMORY
{
    FLASH (rx)  : ORIGIN = 0x08000000, LENGTH = 1024K
    SRAM  (rwx) : ORIGIN = 0x20000000, LENGTH = 32K
}

_estack = ORIGIN(SRAM) + LENGTH(SRAM);
_msp_stack_size = 1536;

ENTRY(Reset_Handler)

SECTIONS
{
    .isr_vector :
    {
        KEEP(*(.isr_vector))
    } > FLASH

    .text :
    {
        *(.text*)
        *(.rodata*)
        . = ALIGN(4);
        _etext = .;
    } > FLASH

    .data : AT(_etext)
    {
        . = ALIGN(4);
        _sdata = .;
        *(.data*)
        . = ALIGN(4);
        _edata = .;
    } > SRAM
    _sidata = LOADADDR(.data);

    .bss (NOLOAD) :
    {
        . = ALIGN(4);
        _sbss = .;
        *(.bss*)
        *(COMMON)
        . = ALIGN(4);
        _ebss = .;
    } > SRAM

    ._stack (NOLOAD) :
    {
        . = ALIGN(8);
        _sstack = .;
        . = . + _msp_stack_size;
        . = ALIGN(8);
        _stack_top = .;
    } > SRAM

    /* Hard linker guard: fails build if static RAM + MSP exceeds 32,768 B. */
    ASSERT((_stack_top - ORIGIN(SRAM)) <= 32768, "ERROR: SRAM usage exceeded 32 KB limit!")

    /DISCARD/ :
    {
        *(.ARM.exidx*)
        *(.ARM.extab*)
    }
}
