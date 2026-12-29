/* Linker script for ARM Cortex-M4 on QEMU MPS2-AN386.
 * Enforces the PS 01 hard constraint: total SRAM (data + bss + stacks) < 32 KB.
 */
MEMORY
{
    FLASH (rx)  : ORIGIN = 0x00000000, LENGTH = 256K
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

    /* Hard linker guard: fails build if static RAM + MSP >= 32,768 B. */
    ASSERT((_stack_top - ORIGIN(SRAM)) <= 32768, "ERROR: SRAM usage exceeded 32 KB limit!")

    /DISCARD/ :
    {
        *(.ARM.exidx*)
        *(.ARM.extab*)
    }
}
