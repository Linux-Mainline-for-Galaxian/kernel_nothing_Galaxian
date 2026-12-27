/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _LINUX_GOODIX_FP_NOTIFY_H
#define _LINUX_GOODIX_FP_NOTIFY_H

#include <linux/types.h>

#if IS_ENABLED(CONFIG_GOODIX_FP_TEE)
void goodix_fp_notify_screen(bool on);
void goodix_fp_notify_ui(bool lhbm_on);
void goodix_fp_notify_finger(bool down, int x, int y);
#else
static inline void goodix_fp_notify_screen(bool on) {}
static inline void goodix_fp_notify_ui(bool lhbm_on) {}
static inline void goodix_fp_notify_finger(bool down, int x, int y) {}
#endif


#if IS_ENABLED(CONFIG_DRM_PANEL_RAYDIUM_RM69220)
void rm69220_lhbm_control(bool en);
#else
static inline void rm69220_lhbm_control(bool en) {}
#endif

#endif /* _LINUX_GOODIX_FP_NOTIFY_H */
