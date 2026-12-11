// SPDX-License-Identifier: BSD-2-Clause-Patent
// 24A446 com.apple.iokit.IOSurface disassembly-verified entry points:
// - 0xfffffe000a433d14: IOSurface::incrementUseCount() (category=0 -> 0x0a433d20)
// - 0xfffffe000a433e60: IOSurface::decrementUseCount() (category=0 -> 0x0a433e6c)
// - 0xfffffe000a4341e0: IOSurface::getUseCount() (returns uint32_t total useCount)
.globl _tb376fc_surface_inc_use_count.original
.set _tb376fc_surface_inc_use_count.original, 0xfffffff00a433d14
.globl _tb376fc_surface_dec_use_count.original
.set _tb376fc_surface_dec_use_count.original, 0xfffffff00a433e60
.globl _tb376fc_surface_get_use_count.original
.set _tb376fc_surface_get_use_count.original, 0xfffffff00a4341e0
