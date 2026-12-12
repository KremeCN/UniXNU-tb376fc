// SPDX-License-Identifier: BSD-2-Clause-Patent
.text
.balign 4
.global production_transfer
.type production_transfer, %function
// x0=context, x1=validated SEC entry, x2=validated private stack top.
// Caller proves mappings, ownership, alignment, PE identity and full context.
// Successful transfer does not return or promise Linux state restoration.
production_transfer:
  mrs x9, CurrentEL
  cmp x9, #4
  b.ne 1f
  mrs x9, daif
  and x9, x9, #0x3c0
  cmp x9, #0x3c0
  b.ne 1f
  mrs x9, sctlr_el1
  mov x10, #0x1005
  tst x9, x10
  b.ne 1f
  cbz x0, 1f
  tst x0, #7
  b.ne 1f
  cbz x1, 1f
  tst x1, #3
  b.ne 1f
  cbz x2, 1f
  tst x2, #15
  b.ne 1f
  mrs x9, cpacr_el1
  orr x9, x9, #0x300000
  msr cpacr_el1, x9
  isb
  mrs x9, cpacr_el1
  and x9, x9, #0x300000
  cmp x9, #0x300000
  b.ne 1f
  dsb sy
  ic iallu
  dsb sy
  isb
  mov sp, x2
  adr x30, production_transfer_unexpected_return
  br x1
production_transfer_unexpected_return:
  b production_transfer_unexpected_return
1:
  mov x0, #1
  ret
.size production_transfer, . - production_transfer
.section .note.GNU-stack,"",%progbits
