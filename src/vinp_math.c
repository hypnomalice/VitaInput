/* SPDX-License-Identifier: MIT */
#include <vitainput/vitainput.h>
#include <math.h>
#include <string.h>

static float clampf(float v, float lo, float hi) {
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

/* Fast unit-interval power avoiding libm powf() for common stick exponents on Cortex-A9 */
static float fast_pow_unit(float m, float e) {
    if (m <= 0.0f) return 0.0f;
    if (m >= 1.0f) return 1.0f;
    if (fabsf(e - 1.0f) < 1e-4f)  return m;
    if (fabsf(e - 1.5f) < 1e-4f)  return m * sqrtf(m);
    if (fabsf(e - 2.0f) < 1e-4f)  return m * m;
    if (fabsf(e - 2.25f) < 1e-4f) {
        float s = sqrtf(m);
        return m * m * sqrtf(s);
    }
    if (fabsf(e - 2.5f) < 1e-4f)  return m * m * sqrtf(m);
    if (fabsf(e - 3.0f) < 1e-4f)  return m * m * m;
    return powf(m, e);
}

static float apply_curve(float mag, const VinpStickConfig *cfg) {
    mag = clampf(mag, 0.0f, 1.0f);
    switch (cfg->curve) {
    case VINP_CURVE_EXPONENTIAL: {
        float expv = (cfg->exponent > 0.1f) ? cfg->exponent : 1.0f;
        return fast_pow_unit(mag, expv);
    }
    case VINP_CURVE_SCURVE: {
        /* Smoothstep cubic S-curve: gentle center, crisp mid-range, smooth outer ramp */
        return mag * mag * (3.0f - 2.0f * mag);
    }
    case VINP_CURVE_VITA_SHORT_THROW: {
        /* Designed specifically for PS Vita's ~6mm stick travel:
         * 65% fine power curve near center + 35% linear responsiveness so outer flicks stay fast */
        float expv = (cfg->exponent > 0.1f) ? cfg->exponent : 1.5f;
        float fine = fast_pow_unit(mag, expv);
        return 0.65f * fine + 0.35f * mag;
    }
    case VINP_CURVE_LINEAR:
    default:
        return mag;
    }
}

static void apply_gate(float *x, float *y, VinpGateMode gate, bool from_radial) {
    const float ax = fabsf(*x);
    const float ay = fabsf(*y);
    const float len = sqrtf((*x) * (*x) + (*y) * (*y));

    if (gate == VINP_GATE_SQUARE) {
        if (from_radial && len > 1e-6f) {
            /* Project circular radial stick output onto unit square so diagonals reach (+/-1, +/-1) */
            float max_xy = (ax >= ay) ? ax : ay;
            if (max_xy > 1e-6f) {
                float s = len / max_xy;
                *x *= s;
                *y *= s;
            }
        }
        *x = clampf(*x, -1.0f, 1.0f);
        *y = clampf(*y, -1.0f, 1.0f);
        return;
    }

    if (gate == VINP_GATE_OCTAGON) {
        /* Regular 8-vertex octagon with cardinals at radius 1 and 45-deg notches at radius 1:
         * boundary satisfies max(|x|,|y|) + (sqrt(2) - 1) * min(|x|,|y|) == 1.0 */
        const float k_oct = 0.41421356f;
        float hi = (ax >= ay) ? ax : ay;
        float lo = (ax >= ay) ? ay : ax;
        float oct_d = hi + k_oct * lo;
        if (from_radial && len > 1e-6f && oct_d > 1e-6f) {
            float s = len / oct_d;
            *x *= s;
            *y *= s;
            oct_d = len;
        }
        if (oct_d > 1.0f) {
            float s = 1.0f / oct_d;
            *x *= s;
            *y *= s;
        }
        return;
    }

    /* VINP_GATE_CIRCLE */
    if (len > 1.0f) {
        *x /= len;
        *y /= len;
    }
}

void vinp_eval_stick(float raw_x, float raw_y, const VinpStickConfig *cfg,
                     float *out_x, float *out_y) {
    if (!out_x || !out_y) return;
    if (!cfg) { *out_x = raw_x; *out_y = raw_y; return; }

    float x = cfg->invert_x ? -raw_x : raw_x;
    float y = cfg->invert_y ? -raw_y : raw_y;

    float inner = clampf(cfg->inner_deadzone, 0.0f, 0.90f);
    float outer = clampf(cfg->outer_deadzone, 0.0f, 0.45f);
    float span  = 1.0f - inner - outer;
    if (span < 0.05f) span = 0.05f;
    float anti  = clampf(cfg->anti_deadzone, 0.0f, 0.60f);
    float sens  = (cfg->sensitivity > 0.0f) ? cfg->sensitivity : 1.0f;

    float rx = 0.0f, ry = 0.0f;
    bool from_radial = (cfg->deadzone_mode != VINP_DZ_AXIAL);

    if (!from_radial) {
        float ax = fabsf(x), ay = fabsf(y);
        if (ax > inner) {
            float m = clampf((ax - inner) / span, 0.0f, 1.0f);
            m = anti + (1.0f - anti) * apply_curve(m, cfg);
            rx = (x < 0.0f ? -m : m) * sens;
        }
        if (ay > inner) {
            float m = clampf((ay - inner) / span, 0.0f, 1.0f);
            m = anti + (1.0f - anti) * apply_curve(m, cfg);
            ry = (y < 0.0f ? -m : m) * sens;
        }
    } else {
        float len = sqrtf(x * x + y * y);
        if (len > inner && len > 1e-6f) {
            float nx = x / len;
            float ny = y / len;
            float m = (cfg->deadzone_mode == VINP_DZ_SCALED_RADIAL)
                    ? clampf((len - inner) / span, 0.0f, 1.0f)
                    : clampf(len / (1.0f - outer), 0.0f, 1.0f);
            m = anti + (1.0f - anti) * apply_curve(m, cfg);
            rx = nx * m * sens;
            ry = ny * m * sens;
        }
    }

    apply_gate(&rx, &ry, cfg->gate, from_radial);
    *out_x = rx;
    *out_y = ry;
}

void vinp_eval_gyro_delta(const float omega[3], float dt_sec, const VinpGyroConfig *cfg,
                          float smooth_xy[2], float *out_dx, float *out_dy) {
    if (!out_dx || !out_dy) return;
    *out_dx = 0.0f;
    *out_dy = 0.0f;
    if (!omega || !cfg || !cfg->enabled || dt_sec <= 0.0f) return;

    /* PS Vita SceMotion angularVelocity (rad/s):
     *   x = pitch (tilt up/down), y = yaw (turn left/right flat), z = roll (steering upright).
     * Combining y and z when use_world_yaw is enabled makes horizontal aiming feel natural
     * whether the player holds the Vita flat or upright. */
    float yaw_rate = cfg->use_world_yaw ? (omega[1] - omega[2] * 0.65f) : omega[1];
    float pitch_rate = omega[0];

    float dz = (cfg->deadzone_rad_s > 0.0f) ? cfg->deadzone_rad_s : 0.0f;
    float mag = sqrtf(yaw_rate * yaw_rate + pitch_rate * pitch_rate);
    if (mag <= dz) {
        yaw_rate = 0.0f;
        pitch_rate = 0.0f;
    } else if (dz > 0.0f) {
        float scale = (mag - dz) / mag;
        yaw_rate   *= scale;
        pitch_rate *= scale;
    }

    /* Smooth angular velocity (not frame delta) with dt-independent decay anchored at 60 Hz */
    float vx = -yaw_rate   * cfg->sens_x;
    float vy = -pitch_rate * cfg->sens_y;
    if (cfg->invert_x) vx = -vx;
    if (cfg->invert_y) vy = -vy;

    float s = clampf(cfg->smoothing, 0.0f, 0.90f);
    if (smooth_xy) {
        float alpha = 0.0f;
        if (s > 1e-5f) {
            float dt60 = dt_sec * 60.0f;
            if (fabsf(dt60 - 1.0f) < 1e-3f) {
                /* 60 Hz fast path: expf(logf(s) * 1.0f) == s (zero transcendental calls) */
                alpha = s;
            } else {
                static float s_cached_s     = -1.0f;
                static float s_cached_log_s = 0.0f;
                if (s != s_cached_s) {
                    s_cached_s     = s;
                    s_cached_log_s = logf(s);
                }
                alpha = expf(s_cached_log_s * dt60);
            }
        }
        smooth_xy[0] = smooth_xy[0] * alpha + vx * (1.0f - alpha);
        smooth_xy[1] = smooth_xy[1] * alpha + vy * (1.0f - alpha);
        *out_dx = smooth_xy[0] * dt_sec;
        *out_dy = smooth_xy[1] * dt_sec;
    } else {
        *out_dx = vx * dt_sec;
        *out_dy = vy * dt_sec;
    }
}

uint32_t vinp_eval_touch_zones(const VinpTouchPoint *front_pts, uint32_t front_count,
                               const VinpTouchPoint *back_pts, uint32_t back_count,
                               const VinpTouchZone *zones, uint32_t zone_count) {
    if (!zones || zone_count == 0u) return 0u;
    uint32_t mask = 0u;
    for (uint32_t z = 0; z < zone_count; ++z) {
        const VinpTouchZone *zn = &zones[z];
        if (!zn->enabled || zn->button_mask == 0u) continue;
        const VinpTouchPoint *pts = (zn->panel == VINP_TOUCH_FRONT) ? front_pts : back_pts;
        uint32_t cnt = (zn->panel == VINP_TOUCH_FRONT) ? front_count : back_count;
        if (!pts || cnt == 0u) continue;
        for (uint32_t p = 0; p < cnt; ++p) {
            if (!pts[p].valid) continue;
            if (pts[p].x >= zn->x0 && pts[p].x <= zn->x1 &&
                pts[p].y >= zn->y0 && pts[p].y <= zn->y1) {
                mask |= zn->button_mask;
                break;
            }
        }
    }
    return mask;
}

uint32_t vinp_apply_remaps(uint32_t raw_buttons, const uint32_t remap_table[16]) {
    if (!remap_table) return raw_buttons;
    uint32_t out = 0u;
    for (uint32_t i = 0; i < 16u; ++i) {
        uint32_t bit = 1u << i;
        if (raw_buttons & bit) {
            out |= remap_table[i] ? remap_table[i] : bit;
        }
    }
    return out;
}
