/* SPDX-License-Identifier: MIT */
#include <vitainput/vitainput.h>
#include <math.h>
#include <string.h>

static float clampf(float v, float lo, float hi) {
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

static float apply_curve(float mag, const VinpStickConfig *cfg) {
    mag = clampf(mag, 0.0f, 1.0f);
    switch (cfg->curve) {
    case VINP_CURVE_EXPONENTIAL: {
        float expv = (cfg->exponent > 0.1f) ? cfg->exponent : 1.0f;
        return powf(mag, expv);
    }
    case VINP_CURVE_SCURVE: {
        /* Smoothstep cubic S-curve: gentle center, crisp mid-range, smooth outer ramp */
        return mag * mag * (3.0f - 2.0f * mag);
    }
    case VINP_CURVE_VITA_SHORT_THROW: {
        /* Designed specifically for PS Vita's ~6mm stick travel:
         * 65% fine cubic micro-aim near center + 35% linear responsiveness so outer flicks stay fast */
        float expv = (cfg->exponent > 0.1f) ? cfg->exponent : 2.1f;
        float fine = powf(mag, expv);
        return 0.65f * fine + 0.35f * mag;
    }
    case VINP_CURVE_LINEAR:
    default:
        return mag;
    }
}

static void apply_gate(float *x, float *y, VinpGateMode gate) {
    if (gate == VINP_GATE_SQUARE) {
        *x = clampf(*x, -1.0f, 1.0f);
        *y = clampf(*y, -1.0f, 1.0f);
        return;
    }
    if (gate == VINP_GATE_OCTAGON) {
        /* GameCube octagonal gate: |x|<=1, |y|<=1, |x|+|y|<=sqrt(2) */
        const float max_sum = 1.41421356f;
        float ax = fabsf(*x);
        float ay = fabsf(*y);
        if (ax > 1.0f) { float s = 1.0f / ax; *x *= s; *y *= s; ax = fabsf(*x); ay = fabsf(*y); }
        if (ay > 1.0f) { float s = 1.0f / ay; *x *= s; *y *= s; ax = fabsf(*x); ay = fabsf(*y); }
        if (ax + ay > max_sum) {
            float s = max_sum / (ax + ay);
            *x *= s;
            *y *= s;
        }
        return;
    }
    /* VINP_GATE_CIRCLE */
    float len = sqrtf((*x) * (*x) + (*y) * (*y));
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

    if (cfg->deadzone_mode == VINP_DZ_AXIAL) {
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

    apply_gate(&rx, &ry, cfg->gate);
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

    float dx = -yaw_rate   * cfg->sens_x * dt_sec;
    float dy = -pitch_rate * cfg->sens_y * dt_sec;
    if (cfg->invert_x) dx = -dx;
    if (cfg->invert_y) dy = -dy;

    float alpha = clampf(cfg->smoothing, 0.0f, 0.90f);
    if (smooth_xy) {
        smooth_xy[0] = smooth_xy[0] * alpha + dx * (1.0f - alpha);
        smooth_xy[1] = smooth_xy[1] * alpha + dy * (1.0f - alpha);
        *out_dx = smooth_xy[0];
        *out_dy = smooth_xy[1];
    } else {
        *out_dx = dx;
        *out_dy = dy;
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
