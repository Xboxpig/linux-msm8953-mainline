/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_TB8703N_BOOT_MARKER_H
#define _LINUX_TB8703N_BOOT_MARKER_H

#include <linux/types.h>

#ifdef CONFIG_ARM64
void tb8703n_boot_mark_identity(u32 stage);
void tb8703n_boot_mark_linear(u32 stage);
#else
static inline void tb8703n_boot_mark_identity(u32 stage) { }
static inline void tb8703n_boot_mark_linear(u32 stage) { }
#endif

#endif
