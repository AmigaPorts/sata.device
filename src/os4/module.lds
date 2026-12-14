/* SPDX-License-Identifier: MPL-2.0 */
SECTIONS
{
    .text : { *(.text*) }
    .rodata : { *(.rodata*) *(.sdata2*) }
    .data : { *(.data*) *(.sdata*) }
    .bss : { *(.bss*) *(.sbss*) }
}
