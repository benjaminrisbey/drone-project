/* Linker script for STM32F411RE: 512 KiB flash, 128 KiB RAM.
 *
 * Symbols used by ST's startup file (startup_stm32f411xe.s):
 *   _estack, _sidata, _sdata, _edata, _sbss, _ebss
 * and by the firmware's flash driver (chip/stm32f4/system.cpp):
 *   __settings_start, __settings_end
 * The .noinit section holds what must outlive a restart (chip/stm32f4/fault.cpp).
 */

ENTRY(Reset_Handler)

/* The flash's last sector, number 7 (128 KiB at 0x08060000), keeps the settings. Flash is erased
 * a whole sector at a time, so the program must not share it: the code gets the first 384 KiB. */
MEMORY
{
  FLASH    (rx) : ORIGIN = 0x08000000, LENGTH = 384K
  SETTINGS (r)  : ORIGIN = 0x08060000, LENGTH = 128K
  RAM      (rw) : ORIGIN = 0x20000000, LENGTH = 128K
}

__settings_start = ORIGIN(SETTINGS);
__settings_end = ORIGIN(SETTINGS) + LENGTH(SETTINGS);


/* The stack starts at the top of RAM and grows down. */
_estack = ORIGIN(RAM) + LENGTH(RAM);

/* Reserved so the link fails if RAM is too full to leave this much stack.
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

  /* Initialised variables: stored in flash, copied to RAM by the startup code. */
  _sidata = LOADADDR(.data);

  .data :
  {
    . = ALIGN(4);
    _sdata = .;
    *(.data)
    *(.data*)
    . = ALIGN(4);
    _edata = .;
  } > RAM AT > FLASH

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
  } > RAM

  /* Variables the startup code neither copies nor clears, so a restart keeps them: the record
   * the fault handler leaves for the next run (chip/stm32f4/fault.cpp). A power cut doesn't keep
   * them, which is why that record carries a marker and a check. */
  .noinit (NOLOAD) :
  {
    . = ALIGN(4);
    *(.noinit)
    *(.noinit*)
    . = ALIGN(4);
  } > RAM

  ._user_heap_stack (NOLOAD) :
  {
    . = ALIGN(8);
    PROVIDE(end = .);
    PROVIDE(_end = .);
    . = . + _Min_Heap_Size;
    . = . + _Min_Stack_Size;
    . = ALIGN(8);
  } > RAM

  .ARM.attributes 0 : { *(.ARM.attributes) }
}
