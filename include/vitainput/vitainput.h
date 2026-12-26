/* SPDX-License-Identifier: MIT */
#ifndef VITAINPUT_H
#define VITAINPUT_H

#include "vitainput_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* =========================================================================
 * Lifecycle & Polling
 * ========================================================================= */

/** Populate `desc` with balanced PS Vita defaults (ANALOG_WIDE, front+back touch). */
void vinp_desc_defaults(VinpDesc *desc);

/** Initialize VitaInput (configures SceCtrl ANALOG_WIDE, SceTouch, and optional SceMotion). */
VinpResult vinp_init(const VinpDesc *desc);

/** Stop motion sampling if started and release internal state. */
void vinp_shutdown(void);

/**
 * Sample hardware inputs for all active ports and compute shaped sticks, gyro deltas,
 * virtual touch buttons, and edge transitions. Pass frame delta time `dt_sec` (e.g. 1/60s).
 */
void vinp_poll(float dt_sec);

/** Retrieve latest polled state for `port` (0 = handheld / P1, 0..3 on PSTV). */
const VinpPadState *vinp_get_state(uint32_t port);

/** Convenience button queries for `port`. */
bool vinp_btn_down(uint32_t port, uint32_t mask);
bool vinp_btn_pressed(uint32_t port, uint32_t mask);
bool vinp_btn_released(uint32_t port, uint32_t mask);

/** Returns true if running on PlayStation TV (Vita TV) hardware. */
bool vinp_is_pstv(void);

/** Returns true if a controller is connected on `port` (0..3). */
bool vinp_port_connected(uint32_t port);

/* =========================================================================
 * Stick Curves, Gyro Aiming, Touch Zones & Presets
 * ========================================================================= */

/** Apply a curated ergonomic preset (deadzones, curves, gyro, rear L2/R2 touch zones). */
void vinp_apply_preset(VinpPreset preset);

/** Configure left (`is_right=false`) or right (`is_right=true`) analog stick shaping. */
void vinp_set_stick_config(bool is_right, const VinpStickConfig *cfg);
void vinp_get_stick_config(bool is_right, VinpStickConfig *out_cfg);

/** Configure rate-based gyro aiming (automatically starts SceMotion & disables HW deadband). */
void vinp_set_gyro_config(const VinpGyroConfig *cfg);
void vinp_get_gyro_config(VinpGyroConfig *out_cfg);

/** Reset gyro smoothing filter and SceMotion orientation origin. */
void vinp_gyro_recenter(void);

/** Configure up to VINP_MAX_TOUCH_ZONES custom virtual touch buttons (front or rear). */
void vinp_set_touch_zones(const VinpTouchZone *zones, uint32_t count);

/** Convenience helper: map rear touchpad left/right halves (or 4 quadrants) to L2/R2 (+ L3/R3). */
void vinp_set_rear_l2r2_preset(bool include_l3_r3);

/** Remap a source button bit `src_btn` to emit `dst_mask` (pass 0 to restore identity). */
void vinp_set_button_remap(VinpButton src_btn, uint32_t dst_mask);
void vinp_clear_button_remaps(void);

/* =========================================================================
 * Profile Persistence (Clean Human-Readable INI)
 * ========================================================================= */

VinpResult vinp_save_profile_ini(const char *path);
VinpResult vinp_load_profile_ini(const char *path);

/* =========================================================================
 * Pure Math Functions (Also Host-Testable)
 * ========================================================================= */

/**
 * Evaluate stick shaping on raw normalized coordinates (`raw_x`, `raw_y` in [-1..+1])
 * using `cfg`, writing shaped coordinates into `out_x`, `out_y`.
 */
void vinp_eval_stick(float raw_x, float raw_y, const VinpStickConfig *cfg,
                     float *out_x, float *out_y);

/**
 * Evaluate rate-based gyro aiming delta from raw angular velocity `omega[3]` (rad/s)
 * and frame delta `dt_sec`, updating smoothing state `smooth_xy[2]`.
 */
void vinp_eval_gyro_delta(const float omega[3], float dt_sec, const VinpGyroConfig *cfg,
                          float smooth_xy[2], float *out_dx, float *out_dy);

/** Evaluate active touch points against `zones` and return combined virtual button bitmask. */
uint32_t vinp_eval_touch_zones(const VinpTouchPoint *front_pts, uint32_t front_count,
                               const VinpTouchPoint *back_pts, uint32_t back_count,
                               const VinpTouchZone *zones, uint32_t zone_count);

/** Apply a 16-entry button remap table to raw hardware button bits. */
uint32_t vinp_apply_remaps(uint32_t raw_buttons, const uint32_t remap_table[16]);

#ifdef __cplusplus
}
#endif

#endif /* VITAINPUT_H */
