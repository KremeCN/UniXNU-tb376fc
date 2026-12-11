// SPDX-License-Identifier: BSD-2-Clause-Patent
.section .text.entry,"ax",%progbits
.balign 4
.global production_boot
.type production_boot, %function
// Linux Image wrapper entry: saved FDT argument is passed as an observation,
// never used as ownership evidence. All subsequent allocation is image-backed.
production_boot:
  cbnz x1, production_boot_stop
  mrs x9, CurrentEL
  cmp x9, #4
  b.ne production_boot_stop
  mrs x9, sctlr_el1
  mov x10, #0x1005
  tst x9, x10
  b.ne production_boot_stop
  mrs x9, daif
  and x9, x9, #0x3c0
  cmp x9, #0x3c0
  b.ne production_boot_stop
  mov x19, x0
  adr x20, production_boot
  ldr x21, production_append_offset
  subs x20, x20, x21
  b.lo production_boot_stop
  cbz x20, production_boot_stop
  tst x20, #0xfff
  b.ne production_boot_stop
  adr x9, production_caller_stack_top
  mov sp, x9
  mov x0, x20
  mov x1, x19
  bl production_boot_entry
.global production_boot_stop
production_boot_stop:
  b production_boot_stop
.size production_boot, . - production_boot
.section .note.GNU-stack,"",%progbits
