/* SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Alex Beal (beala/lr2021-re). See LICENSE.MIT.
 */
/* PRAM image: everything packed from 0x101000 (mt_sleep_hdr.o first, so its header is at the start).
   .bss isn't uploaded: keep it empty (build_mt_sleep.sh checks), put initialised data in .data instead. */
ENTRY(_start)
SECTIONS
{
  . = 0x101000;
  .text   : { *(.text*) }
  .rodata : { *(.rodata*) }
  .data   : { *(.data*) }
  .bss    : { *(.bss*) *(COMMON) }
}
