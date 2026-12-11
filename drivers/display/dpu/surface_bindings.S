// SPDX-License-Identifier: BSD-2-Clause-Patent
.text
.p2align 2
.globl _tb376fc_surface_inc_use_count
_tb376fc_surface_inc_use_count:
 bti c
 b _tb376fc_surface_inc_use_count.original
.globl _tb376fc_surface_dec_use_count
_tb376fc_surface_dec_use_count:
 bti c
 b _tb376fc_surface_dec_use_count.original
.globl _tb376fc_surface_get_use_count
_tb376fc_surface_get_use_count:
 bti c
 b _tb376fc_surface_get_use_count.original
