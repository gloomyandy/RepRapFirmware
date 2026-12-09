/*
* RRF Memory configuration
* The basic memory layout is:
*  Bootloader 128K
*  Entry point and vectors and main RRF code 1024K - 128K
*/

/* Entry Point */
ENTRY(Reset_Handler)

/* Memories definition */
MEMORY
{
    DTCMRAM (xrw) : ORIGIN = 0x20000000,  LENGTH = 128K
    ITCMRAM (xrw) : ORIGIN = 0x00000000,  LENGTH = 64K
    RAM_D1  (xrw) : ORIGIN = 0x24000000,  LENGTH = 320K - 32K
    /* We need buffer space that is not cached in D1 for use with SDIO and DMA */
    RAM_D1NC (xrw): ORIGIN = 0x24048000,  LENGTH = 32K
    RAM_D2  (xrw) : ORIGIN = 0x30000000,  LENGTH = 32K
    RAM_D3  (xrw) : ORIGIN = 0x38000000,  LENGTH = 16K
    BKPSRAM (rw)  : ORIGIN = 0x38800000,  LENGTH = 4K
    /* We need to reserve 128K for the bootloader (below the firmware) and an additional 4K at the end of the firmware for config data */
    FLASH   (rx)  : ORIGIN = 0x08020000,  LENGTH = 1024K - 128K - 4K
}

/* Sections */
SECTIONS
{
  /* The startup code into "FLASH" Rom type memory */
  .isr_vector :
  {
    . = ALIGN(4);
    KEEP(*(.isr_vector)) /* Startup code */
    . = ALIGN(4);
  } >FLASH

  /* The program code and other data into "FLASH" Rom type memory */
  .text :
  {
    __etext_start = .;
    . = ALIGN(4);
    *(.text)           /* .text sections (code) */
    *(.text*)          /* .text* sections (code) */
    *(.glue_7)         /* glue arm to thumb code */
    *(.glue_7t)        /* glue thumb to arm code */
    *(.eh_frame)

    KEEP (*(.init))
    KEEP (*(.fini))

    . = ALIGN(4);
    _etext = .;        /* define a global symbols at end of code */
  } >FLASH

  /* Constant data into "FLASH" Rom type memory */
  .rodata :
  {
    . = ALIGN(4);
    *(.rodata)         /* .rodata sections (constants, strings, etc.) */
    *(.rodata*)        /* .rodata* sections (constants, strings, etc.) */
    . = ALIGN(4);
  } >FLASH

  .ARM.extab   : {
  	. = ALIGN(4);
  	*(.ARM.extab* .gnu.linkonce.armextab.*)
  	. = ALIGN(4);
  } >FLASH

  .ARM : {
    . = ALIGN(4);
    __exidx_start = .;
    *(.ARM.exidx*)
    __exidx_end = .;
    . = ALIGN(4);
  } >FLASH

  .preinit_array     :
  {
    . = ALIGN(4);
    PROVIDE_HIDDEN (__preinit_array_start = .);
    KEEP (*(.preinit_array*))
    PROVIDE_HIDDEN (__preinit_array_end = .);
    . = ALIGN(4);
  } >FLASH

  .init_array :
  {
    . = ALIGN(4);
    PROVIDE_HIDDEN (__init_array_start = .);
    KEEP (*(SORT(.init_array.*)))
    KEEP (*(.init_array*))
    PROVIDE_HIDDEN (__init_array_end = .);
    . = ALIGN(4);
  } >FLASH

  .fini_array :
  {
    . = ALIGN(4);
    PROVIDE_HIDDEN (__fini_array_start = .);
    KEEP (*(SORT(.fini_array.*)))
    KEEP (*(.fini_array*))
    PROVIDE_HIDDEN (__fini_array_end = .);
    . = ALIGN(4);
  } >FLASH

  /* Used by the startup to initialize data */
  _sidata = LOADADDR(.data);
  
  /* Initialized data sections into "RAM_D1" Ram type memory */
  .data :
  {
    . = ALIGN(4);
    _sdata = .;        /* create a global symbol at data start */
    *(.data)           /* .data sections */
    *(.data*)          /* .data* sections */

    . = ALIGN(4);
    _edata = .;        /* define a global symbol at data end */

  } >RAM_D1 AT> FLASH
  _firmware_end = _sidata + (_edata - _sdata);

  /* Uninitialized data section into "RAM_D1" Ram type memory */
  . = ALIGN(4);
  .bss :
  {
    /* This is used by the startup in order to initialize the .bss section */
    _sbss = .;         /* define a global symbol at bss start */
    __bss_start__ = _sbss;
    *(.bss)
    *(.bss*)
    *(COMMON)

    . = ALIGN(4);
    _ebss = .;         /* define a global symbol at bss end */
    __bss_end__ = _ebss;
    . = ALIGN(8);
    PROVIDE ( end = . );
    PROVIDE ( _end = . );
  } >RAM_D1

  /* .stack_dummy section doesn't contains any symbols. It is only
      used for linker to calculate size of stack sections, and assign
      values to stack symbols later */
  .stack_dummy (NOLOAD) :
  {
      KEEP (*(.stack*))
  } > RAM_D1

  .ram_nocache2 (NOLOAD) :
  {
    . = ALIGN(4);
    _szero_nocache2 = .;
    *(.ram_nocache2 .ram_nocache2.*)
    . = ALIGN(4);
    _ezero_nocache2 = .;
  } >RAM_D1NC

  .ram_nocache (NOLOAD) :
  {
    . = ALIGN(4);
    _szero_nocache = .;
    *(.CanMessage .CanMessage.*)
    *(.ram_nocache .ram_nocache.*)
    . = ALIGN(4);
    _ezero_nocache = .;
  } >RAM_D2

  /* Remove information from the compiler libraries */
  /DISCARD/ :
  {
    libc.a ( * )
    libm.a ( * )
    libgcc.a ( * )
  }

  .ram_backup (NOLOAD) :
  {
    . = ALIGN(4);
    *(.ram_backup .ram_backup.*)
  } >BKPSRAM


  .ARM.attributes 0 : { *(.ARM.attributes) }
  PROVIDE(_nocache_ram_start = ORIGIN(RAM_D2));
  PROVIDE(_nocache_ram_end = ORIGIN(RAM_D2) + LENGTH(RAM_D2));
  PROVIDE(_nocache2_ram_start = ORIGIN(RAM_D1NC));
  PROVIDE(_nocache2_ram_end = ORIGIN(RAM_D1NC) + LENGTH(RAM_D1NC));

  /* Set stack top to end of ram, and stack limit move down by
   * size of stack_dummy section */
  __StackTop = ORIGIN(RAM_D1) + LENGTH(RAM_D1);
  __StackLimit = __StackTop - SIZEOF(.stack_dummy);
  PROVIDE(_sstack = __StackLimit);
  PROVIDE(_estack = __StackTop);

  PROVIDE(_firmware_crc = _firmware_end);
  PROVIDE(_flash_start = ORIGIN(FLASH));
  PROVIDE(_flash_size = LENGTH(FLASH));
  PROVIDE(_backup_ram_start = ORIGIN(BKPSRAM));
  PROVIDE(_backup_ram_size = LENGTH(BKPSRAM));
}
