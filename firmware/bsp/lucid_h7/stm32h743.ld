/* Linker script for STM32H743xI (TBS Lucid H7): 2 MiB flash, 128 KiB DTCM, 512 KiB AXI SRAM,
 * 288 KiB D2 SRAM (SRAM1-3), 64 KiB SRAM4. Addresses from RM0433 Rev 9, Table 7.
 *
 * Placement:
 *   - Code and constants in flash, from 0x08000000 (bank 1, then bank 2 if it grows past 1 MiB).
 *   - .data, .bss, .noinit and the stack in DTCM: zero wait states, but only the CPU (and MDMA)
 *     can reach it. DMA1, DMA2, BDMA and SDMMC1 cannot (RM0433 Table 3).
 *   - .dma_buffers in AXI SRAM: reachable by DMA1, DMA2, MDMA and SDMMC1's own DMA, and always
 *     clocked (SRAM1-3 would need RCC_AHB2ENR.SRAMxEN set first, and SDMMC1 cannot reach them).
 *     Put every buffer a DMA stream or the SD card touches here:
 *       alignas(32) [[gnu::section(".dma_buffers")]] std::array<std::uint8_t, 64> spi1_rx;
 *     The section is NOLOAD: the startup code does not zero it, so initialise it in code.
 *     If the D-cache is ever turned on, make this region non-cacheable with the MPU
 *     (it starts at 0x24000000, so a power-of-two MPU region from there covers it).
 *   - .report in the top 4 KiB of DTCM: the page of text a program leaves for the computer to
 *     read back through the chip's USB loader (report.hpp). Not zeroed or copied, and at a fixed
 *     address, 0x2001F000, which scripts/run-selftest-dfu.sh reads. The stack starts below it.
 *   - The last 128 KiB flash sector (bank 2, sector 7) is kept out of FLASH for settings.
 *     It is in bank 2, so it can be erased and written while code runs from bank 1, and so that
 *     saving unlocks only a bank the program isn't in (chip/stm32h7/system.cpp).
 *
 * Symbols used by ST's startup file (startup_stm32h743xx.s):
 *   _estack, _sidata, _sdata, _edata, _sbss, _ebss
 * Symbols for our code:
 *   __settings_start, __settings_end, __dma_buffers_start, __dma_buffers_end
 */

ENTRY(Reset_Handler)

MEMORY
{
  FLASH    (rx) : ORIGIN = 0x08000000, LENGTH = 2048K - 128K
  SETTINGS (r)  : ORIGIN = 0x081E0000, LENGTH = 128K
  ITCM     (rx) : ORIGIN = 0x00000000, LENGTH = 64K   /* unused for now */
  DTCM     (rw) : ORIGIN = 0x20000000, LENGTH = 128K - 4K
  REPORT   (rw) : ORIGIN = 0x2001F000, LENGTH = 4K    /* the top of DTCM */
  AXI_SRAM (rw) : ORIGIN = 0x24000000, LENGTH = 512K
  SRAM1    (rw) : ORIGIN = 0x30000000, LENGTH = 128K  /* unused: needs RCC_AHB2ENR.SRAM1EN */
  SRAM2    (rw) : ORIGIN = 0x30020000, LENGTH = 128K  /* unused: needs RCC_AHB2ENR.SRAM2EN */
  SRAM3    (rw) : ORIGIN = 0x30040000, LENGTH = 32K   /* unused: needs RCC_AHB2ENR.SRAM3EN */
  SRAM4    (rw) : ORIGIN = 0x38000000, LENGTH = 64K   /* unused: the only RAM BDMA can reach */
}

/* The settings sector: one 128 KiB erase unit, written in 32-byte (256-bit) flash words. */
__settings_start = ORIGIN(SETTINGS);
__settings_end   = ORIGIN(SETTINGS) + LENGTH(SETTINGS);

/* The stack starts at the top of DTCM, below the report's page, and grows down. */
_estack = ORIGIN(DTCM) + LENGTH(DTCM);

/* Reserved so the link fails if DTCM is too full to leave this much stack.
 * The heap is zero: the firmware does not allocate memory at run time. */
_Min_Heap_Size  = 0x0;
_Min_Stack_Size = 0x1000;

SECTIONS
{
  /* Interrupt vector table: must be first in flash. */
  .isr_vector :
  {
    . = ALIGN(4);
    KEEP(*(.isr_vector))
    . = ALIGN(4);
  } > FLASH

  .text :
  {
    . = ALIGN(4);
    *(.text)
    *(.text*)
    *(.glue_7)
    *(.glue_7t)
    *(.eh_frame)
    KEEP(*(.init))
    KEEP(*(.fini))
    . = ALIGN(4);
    _etext = .;
  } > FLASH

  .rodata :
  {
    . = ALIGN(4);
    *(.rodata)
    *(.rodata*)
    . = ALIGN(4);
  } > FLASH

  .ARM.extab (READONLY) :
  {
    *(.ARM.extab* .gnu.linkonce.armextab.*)
  } > FLASH

  .ARM (READONLY) :
  {
    __exidx_start = .;
    *(.ARM.exidx*)
    __exidx_end = .;
  } > FLASH

  /* Constructors of global C++ objects, run by __libc_init_array before main(). */
  .preinit_array (READONLY) :
  {
    PROVIDE_HIDDEN(__preinit_array_start = .);
    KEEP(*(.preinit_array*))
    PROVIDE_HIDDEN(__preinit_array_end = .);
  } > FLASH

  .init_array (READONLY) :
  {
    PROVIDE_HIDDEN(__init_array_start = .);
    KEEP(*(SORT(.init_array.*)))
    KEEP(*(.init_array*))
    PROVIDE_HIDDEN(__init_array_end = .);
  } > FLASH

  .fini_array (READONLY) :
  {
    PROVIDE_HIDDEN(__fini_array_start = .);
    KEEP(*(SORT(.fini_array.*)))
    KEEP(*(.fini_array*))
    PROVIDE_HIDDEN(__fini_array_end = .);
  } > FLASH

  /* Initialised variables: stored in flash, copied to DTCM by the startup code. */
  _sidata = LOADADDR(.data);

  .data :
  {
    . = ALIGN(4);
    _sdata = .;
    *(.data)
    *(.data*)
    . = ALIGN(4);
    _edata = .;
  } > DTCM AT > FLASH

  /* Zero-initialised variables: cleared by the startup code. */
  .bss (NOLOAD) :
  {
    . = ALIGN(4);
    _sbss = .;
    __bss_start__ = _sbss;
    *(.bss)
    *(.bss*)
    *(COMMON)
    . = ALIGN(4);
    _ebss = .;
    __bss_end__ = _ebss;
  } > DTCM

  /* Variables the startup code neither copies nor clears, so a restart keeps them: the record
   * the fault handler leaves for the next run (chip/<family>/fault.cpp). In DTCM, which the
   * D-cache never holds.
   *
   * Write them a whole 32-bit word at a time (a volatile std::uint32_t does). This RAM keeps an
   * error-correcting code for each word, and a write of a byte or two waits inside the chip
   * until later ones push it through: a restart loses any still waiting (ST's AN5342). A whole
   * word is in RAM at once. The same goes for .report below. */
  .noinit (NOLOAD) :
  {
    . = ALIGN(4);
    *(.noinit)
    *(.noinit*)
    . = ALIGN(4);
  } > DTCM

  ._user_heap_stack (NOLOAD) :
  {
    . = ALIGN(8);
    PROVIDE(end = .);
    PROVIDE(_end = .);
    . = . + _Min_Heap_Size;
    . = . + _Min_Stack_Size;
    . = ALIGN(8);
  } > DTCM

  /* The report: see the top of this file. */
  .report (NOLOAD) :
  {
    KEEP(*(.report))
  } > REPORT

  /* Buffers that DMA reads or writes. Not zeroed or copied by the startup code.
   * 32-byte aligned so a buffer never shares a cache line with other data. */
  .dma_buffers (NOLOAD) :
  {
    . = ALIGN(32);
    __dma_buffers_start = .;
    *(.dma_buffers)
    *(.dma_buffers*)
    . = ALIGN(32);
    __dma_buffers_end = .;
  } > AXI_SRAM

  .ARM.attributes 0 : { *(.ARM.attributes) }
}
