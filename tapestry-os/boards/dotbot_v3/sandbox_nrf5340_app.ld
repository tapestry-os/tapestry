/*
 * GNU ld script for a SwarmIT sandbox (TrustZone non-secure) image on the
 * nRF5340 application core. Mirrors DotBot-firmware's SES files:
 *   apps-sandbox/nRF5340_xxAA_Application_MemoryMap.xml   (FLASH1, RAM1)
 *   apps-sandbox/nRF5340_xxAA_Application_flash_placement.xml
 * and defines the SES-style symbols DotBot-libs' startup (nRF/System/cpu.c)
 * expects. The secure bootloader owns flash below 0x10000 (its NSC veneers sit
 * at 0xFF00..0xFFFF) and RAM below 0x20020000.
 */
ENTRY(reset_handler)

/* SES's defaults; an image overrides with -Wl,--defsym=__STACKSIZE__=N. */
__STACKSIZE__         = DEFINED(__STACKSIZE__) ? __STACKSIZE__ : 2048;
__STACKSIZE_PROCESS__ = 0;
__HEAPSIZE__          = DEFINED(__HEAPSIZE__)  ? __HEAPSIZE__  : 1024;

MEMORY
{
    FLASH (rx)  : ORIGIN = 0x00010000, LENGTH = 0x000F0000
    RAM   (rwx) : ORIGIN = 0x20020000, LENGTH = 0x00020000
}

SECTIONS
{
    .vectors ORIGIN(FLASH) : ALIGN(0x100)
    {
        KEEP(*(.vectors))
    } > FLASH

    .text : ALIGN(4)
    {
        __text_load_start__ = .;
        __text_start__ = .;
        *(.init .init.*)
        *(.init_rodata .init_rodata.*)
        *(.text .text.* .gnu.linkonce.t.*)
        *(.glue_7t) *(.glue_7) *(.vfp11_veneer) *(.v4_bx)
        __text_end__ = .;
    } > FLASH

    /* Kept in flash and never copied; cpu.c's loop over them never runs. */
    .dtors : ALIGN(4)
    {
        __dtors_load_start__ = .; __dtors_start__ = .;
        KEEP(*(SORT(.dtors.*))) KEEP(*(.dtors)) KEEP(*(.fini_array*))
        __dtors_end__ = .;
    } > FLASH
    .ctors : ALIGN(4)
    {
        __ctors_load_start__ = .; __ctors_start__ = .;
        KEEP(*(SORT(.ctors.*))) KEEP(*(.ctors)) KEEP(*(.init_array*)) KEEP(*(.preinit_array*))
        __ctors_end__ = .;
    } > FLASH

    .rodata : ALIGN(4)
    {
        __rodata_load_start__ = .;
        __rodata_start__ = .;
        *(.rodata .rodata.* .gnu.linkonce.r.*)
        __rodata_end__ = .;
    } > FLASH

    .ARM.extab : { *(.ARM.extab* .gnu.linkonce.armextab.*) } > FLASH
    .ARM.exidx : ALIGN(4)
    {
        __exidx_start = .;
        *(.ARM.exidx* .gnu.linkonce.armexidx.*)
        __exidx_end = .;
    } > FLASH

    /* RAM-resident code, copied by cpu.c. */
    .fast : ALIGN(4)
    {
        __fast_start__ = .;
        *(.fast .fast.*)
        . = ALIGN(4);
        __fast_end__ = .;
    } > RAM AT > FLASH
    __fast_load_start__ = LOADADDR(.fast);

    .data : ALIGN(4)
    {
        __data_start__ = .;
        *(.data .data.* .gnu.linkonce.d.*)
        . = ALIGN(4);
        __data_end__ = .;
    } > RAM AT > FLASH
    __data_load_start__ = LOADADDR(.data);

    /* Thread-local data must stay empty: cpu.c's .tdata copy loop has an
     * inverted condition and would spin forever on a non-empty section. */
    .tdata : ALIGN(4)
    {
        __tdata_start__ = .;
        *(.tdata .tdata.*)
        __tdata_end__ = .;
    } > RAM AT > FLASH
    __tdata_load_start__ = LOADADDR(.tdata);
    ASSERT(__tdata_end__ == __tdata_start__, "non-empty .tdata: DotBot-libs cpu.c would hang copying it")

    .bss (NOLOAD) : ALIGN(4)
    {
        __bss_start__ = .;
        *(.bss .bss.* .gnu.linkonce.b.*)
        *(COMMON)
        . = ALIGN(4);
        __bss_end__ = .;
    } > RAM

    .tbss (NOLOAD) : ALIGN(4)
    {
        __tbss_start__ = .;
        *(.tbss .tbss.*)
        __tbss_end__ = .;
    } > RAM

    /* Owned by the bootloader in SwarmIT builds (USE_SWARMIT): never zeroed. */
    .shared_data (NOLOAD) : ALIGN(4) { *(.shared_data) } > RAM

    .non_init (NOLOAD) : ALIGN(4) { *(.non_init .non_init.*) } > RAM

    .heap (NOLOAD) : ALIGN(8)
    {
        __heap_start__ = .;
        end = .;
        . += __HEAPSIZE__;
        __heap_end__ = .;
    } > RAM

    .stack_process (NOLOAD) : ALIGN(8)
    {
        __stack_process_start__ = .;
        . += __STACKSIZE_PROCESS__;
        __stack_process_end__ = .;
    } > RAM

    /* Main stack placed at the very end of RAM1, as SES's place_from_segment_end:
     * initial MSP = 0x20040000, matching the released apps' vector table. */
    __stack_end__   = ORIGIN(RAM) + LENGTH(RAM);
    __stack_start__ = __stack_end__ - __STACKSIZE__;
    ASSERT(__stack_process_end__ <= __stack_start__, "RAM overflow: data/bss/heap collide with the stack")

    /DISCARD/ : { *(.ARM.attributes) *(.comment) *(.note*) }
}
