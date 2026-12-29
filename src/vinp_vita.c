/* SPDX-License-Identifier: MIT */
#include <vitainput/vitainput.h>

#ifndef VITAINPUT_HOST_ONLY
#include <psp2/ctrl.h>
#include <psp2/kernel/sysmem.h>
#include <psp2/motion.h>
#include <psp2/touch.h>
#endif

#include <errno.h>
#include <limits.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef struct {
    bool            initialized;
    VinpDesc        desc;
    bool            is_pstv;
    bool            motion_started;
    int8_t          port0_ext2_support; /* 0 = unknown, 1 = supported, -1 = fallback to PeekBufferPositive */
    VinpStickConfig stick_l;
    VinpStickConfig stick_r;
    VinpGyroConfig  gyro;
    float           gyro_smooth[2];
    VinpTouchZone   zones[VINP_MAX_TOUCH_ZONES];
    uint32_t        zone_count;
    uint32_t        remap[16];
    VinpPadState    pads[VINP_MAX_PORTS];
    uint32_t        prev_buttons[VINP_MAX_PORTS];
#ifndef VITAINPUT_HOST_ONLY
    float           front_min_x, front_min_y, front_span_x, front_span_y, front_max_force;
    float           back_min_x,  back_min_y,  back_span_x,  back_span_y,  back_max_force;
#endif
} VinpState;

static VinpState g_vinp;
static const VinpPadState k_empty_pad;

static void default_stick(VinpStickConfig *c, bool is_right) {
    memset(c, 0, sizeof(*c));
    c->deadzone_mode  = VINP_DZ_SCALED_RADIAL;
    c->curve          = VINP_CURVE_VITA_SHORT_THROW;
    c->gate           = VINP_GATE_CIRCLE;
    c->inner_deadzone = is_right ? 0.10f : 0.08f;
    c->outer_deadzone = 0.05f;
    c->anti_deadzone  = 0.0f;
    c->exponent       = is_right ? 2.1f : 1.6f;
    c->sensitivity    = 1.0f;
}

static void default_gyro(VinpGyroConfig *g) {
    memset(g, 0, sizeof(*g));
    g->enabled             = false;
    g->sens_x              = 1.4f;
    g->sens_y              = 1.1f;
    g->deadzone_rad_s      = 0.015f;
    g->smoothing           = 0.12f;
    g->use_world_yaw       = true;
    g->activate_mask       = 0u;
    g->disable_hw_deadband = true;
}

void vinp_desc_defaults(VinpDesc *desc) {
    if (!desc) return;
    memset(desc, 0, sizeof(*desc));
    desc->enable_analog_wide = true;
    desc->enable_front_touch = true;
    desc->enable_back_touch  = true;
    desc->enable_motion      = false;
    desc->enable_pstv_multi  = true;
    desc->initial_preset     = VINP_PRESET_DEFAULT;
}

static void sync_motion_hw(void) {
#ifndef VITAINPUT_HOST_ONLY
    if (!g_vinp.initialized) return;
    if (g_vinp.gyro.enabled && !g_vinp.motion_started) {
        if (sceMotionStartSampling() >= 0) {
            g_vinp.motion_started = true;
            sceMotionSetTiltCorrection(0);
            sceMotionSetDeadband(g_vinp.gyro.disable_hw_deadband ? 0 : 1);
        }
    } else if (!g_vinp.gyro.enabled && g_vinp.motion_started) {
        sceMotionStopSampling();
        g_vinp.motion_started = false;
        g_vinp.gyro_smooth[0] = 0.0f;
        g_vinp.gyro_smooth[1] = 0.0f;
    } else if (g_vinp.motion_started) {
        sceMotionSetDeadband(g_vinp.gyro.disable_hw_deadband ? 0 : 1);
    }
#endif
}

void vinp_apply_preset(VinpPreset preset) {
    default_stick(&g_vinp.stick_l, false);
    default_stick(&g_vinp.stick_r, true);
    default_gyro(&g_vinp.gyro);
    g_vinp.zone_count = 0u;

    switch (preset) {
    case VINP_PRESET_SHOOTER:
        g_vinp.stick_l.inner_deadzone = 0.08f;
        g_vinp.stick_l.curve          = VINP_CURVE_VITA_SHORT_THROW;
        g_vinp.stick_l.exponent       = 1.5f;
        g_vinp.stick_r.inner_deadzone = 0.09f;
        g_vinp.stick_r.outer_deadzone = 0.04f;
        g_vinp.stick_r.curve          = VINP_CURVE_VITA_SHORT_THROW;
        g_vinp.stick_r.exponent       = 2.25f;
        g_vinp.gyro.enabled           = true;
        g_vinp.gyro.sens_x            = 1.6f;
        g_vinp.gyro.sens_y            = 1.25f;
        g_vinp.gyro.disable_hw_deadband = true;
        vinp_set_rear_l2r2_preset(true);
        break;

    case VINP_PRESET_PRECISION_3D:
        g_vinp.stick_l.curve          = VINP_CURVE_SCURVE;
        g_vinp.stick_l.inner_deadzone = 0.08f;
        g_vinp.stick_r.curve          = VINP_CURVE_VITA_SHORT_THROW;
        g_vinp.stick_r.exponent       = 1.85f;
        vinp_set_rear_l2r2_preset(false);
        break;

    case VINP_PRESET_FIGHTING_GC:
        g_vinp.stick_l.curve          = VINP_CURVE_LINEAR;
        g_vinp.stick_l.gate           = VINP_GATE_OCTAGON;
        g_vinp.stick_l.inner_deadzone = 0.06f;
        g_vinp.stick_l.outer_deadzone = 0.08f;
        g_vinp.stick_r.curve          = VINP_CURVE_LINEAR;
        g_vinp.stick_r.gate           = VINP_GATE_OCTAGON;
        g_vinp.stick_r.inner_deadzone = 0.08f;
        g_vinp.stick_r.outer_deadzone = 0.08f;
        vinp_set_rear_l2r2_preset(false);
        break;

    case VINP_PRESET_DEFAULT:
    default:
        vinp_set_rear_l2r2_preset(false);
        break;
    }
    sync_motion_hw();
}

void vinp_set_rear_l2r2_preset(bool include_l3_r3) {
    memset(g_vinp.zones, 0, sizeof(g_vinp.zones));
    if (!include_l3_r3) {
        g_vinp.zones[0] = (VinpTouchZone){ true, VINP_TOUCH_BACK, 0.00f, 0.00f, 0.45f, 1.00f, VINP_BTN_L2 };
        g_vinp.zones[1] = (VinpTouchZone){ true, VINP_TOUCH_BACK, 0.55f, 0.00f, 1.00f, 1.00f, VINP_BTN_R2 };
        g_vinp.zone_count = 2u;
    } else {
        g_vinp.zones[0] = (VinpTouchZone){ true, VINP_TOUCH_BACK, 0.00f, 0.00f, 0.45f, 0.50f, VINP_BTN_L2 };
        g_vinp.zones[1] = (VinpTouchZone){ true, VINP_TOUCH_BACK, 0.55f, 0.00f, 1.00f, 0.50f, VINP_BTN_R2 };
        g_vinp.zones[2] = (VinpTouchZone){ true, VINP_TOUCH_BACK, 0.00f, 0.50f, 0.45f, 1.00f, VINP_BTN_L3 };
        g_vinp.zones[3] = (VinpTouchZone){ true, VINP_TOUCH_BACK, 0.55f, 0.50f, 1.00f, 1.00f, VINP_BTN_R3 };
        g_vinp.zone_count = 4u;
    }
}

void vinp_set_touch_zones(const VinpTouchZone *zones, uint32_t count) {
    if (!zones || count == 0u) {
        g_vinp.zone_count = 0u;
        return;
    }
    if (count > VINP_MAX_TOUCH_ZONES) count = VINP_MAX_TOUCH_ZONES;
    memcpy(g_vinp.zones, zones, (size_t)count * sizeof(VinpTouchZone));
    g_vinp.zone_count = count;
}

void vinp_set_stick_config(bool is_right, const VinpStickConfig *cfg) {
    if (!cfg) return;
    if (is_right) g_vinp.stick_r = *cfg;
    else          g_vinp.stick_l = *cfg;
}

void vinp_get_stick_config(bool is_right, VinpStickConfig *out_cfg) {
    if (!out_cfg) return;
    *out_cfg = is_right ? g_vinp.stick_r : g_vinp.stick_l;
}

void vinp_set_gyro_config(const VinpGyroConfig *cfg) {
    if (!cfg) return;
    g_vinp.gyro = *cfg;
    sync_motion_hw();
}

void vinp_get_gyro_config(VinpGyroConfig *out_cfg) {
    if (!out_cfg) return;
    *out_cfg = g_vinp.gyro;
}

void vinp_gyro_recenter(void) {
    g_vinp.gyro_smooth[0] = 0.0f;
    g_vinp.gyro_smooth[1] = 0.0f;
#ifndef VITAINPUT_HOST_ONLY
    if (g_vinp.motion_started) sceMotionReset();
#endif
}

void vinp_set_button_remap(VinpButton src_btn, uint32_t dst_mask) {
    for (uint32_t i = 0; i < 16u; ++i) {
        if ((uint32_t)src_btn == (1u << i)) {
            g_vinp.remap[i] = dst_mask;
            return;
        }
    }
}

void vinp_clear_button_remaps(void) {
    memset(g_vinp.remap, 0, sizeof(g_vinp.remap));
}

VinpResult vinp_init(const VinpDesc *desc) {
    if (g_vinp.initialized) return VINP_ERR_ALREADY_INIT;
    memset(&g_vinp, 0, sizeof(g_vinp));
    if (desc) g_vinp.desc = *desc;
    else      vinp_desc_defaults(&g_vinp.desc);

#ifndef VITAINPUT_HOST_ONLY
    g_vinp.is_pstv = (sceKernelGetModelForCDialog() == SCE_KERNEL_MODEL_VITATV);
    sceCtrlSetSamplingModeExt(g_vinp.desc.enable_analog_wide
                                  ? SCE_CTRL_MODE_ANALOG_WIDE
                                  : SCE_CTRL_MODE_ANALOG);
    sceCtrlSetSamplingMode(g_vinp.desc.enable_analog_wide
                               ? SCE_CTRL_MODE_ANALOG_WIDE
                               : SCE_CTRL_MODE_ANALOG);

    g_vinp.front_min_x = 0.0f; g_vinp.front_min_y = 0.0f;
    g_vinp.front_span_x = 1920.0f; g_vinp.front_span_y = 1088.0f; g_vinp.front_max_force = 128.0f;
    g_vinp.back_min_x  = 0.0f; g_vinp.back_min_y  = 108.0f;
    g_vinp.back_span_x  = 1920.0f; g_vinp.back_span_y  = 781.0f;  g_vinp.back_max_force  = 128.0f;

    if (g_vinp.desc.enable_front_touch) {
        sceTouchSetSamplingState(SCE_TOUCH_PORT_FRONT, SCE_TOUCH_SAMPLING_STATE_START);
        SceTouchPanelInfo pi;
        if (sceTouchGetPanelInfo(SCE_TOUCH_PORT_FRONT, &pi) >= 0) {
            if (pi.maxAaX > pi.minAaX) {
                g_vinp.front_min_x  = (float)pi.minAaX;
                g_vinp.front_span_x = (float)(pi.maxAaX - pi.minAaX);
            }
            if (pi.maxAaY > pi.minAaY) {
                g_vinp.front_min_y  = (float)pi.minAaY;
                g_vinp.front_span_y = (float)(pi.maxAaY - pi.minAaY);
            }
            if (pi.maxForce > 0u) {
                g_vinp.front_max_force = (float)pi.maxForce;
            }
        }
    }
    if (g_vinp.desc.enable_back_touch) {
        sceTouchSetSamplingState(SCE_TOUCH_PORT_BACK, SCE_TOUCH_SAMPLING_STATE_START);
        SceTouchPanelInfo pi;
        if (sceTouchGetPanelInfo(SCE_TOUCH_PORT_BACK, &pi) >= 0) {
            if (pi.maxAaX > pi.minAaX) {
                g_vinp.back_min_x  = (float)pi.minAaX;
                g_vinp.back_span_x = (float)(pi.maxAaX - pi.minAaX);
            }
            if (pi.maxAaY > pi.minAaY) {
                g_vinp.back_min_y  = (float)pi.minAaY;
                g_vinp.back_span_y = (float)(pi.maxAaY - pi.minAaY);
            }
            if (pi.maxForce > 0u) {
                g_vinp.back_max_force = (float)pi.maxForce;
            }
        }
    }
#endif

    g_vinp.initialized = true;
    vinp_apply_preset(g_vinp.desc.initial_preset);
    if (g_vinp.desc.enable_motion) {
        g_vinp.gyro.enabled = true;
        sync_motion_hw();
    }
    return VINP_OK;
}

void vinp_shutdown(void) {
    if (!g_vinp.initialized) return;
#ifndef VITAINPUT_HOST_ONLY
    if (g_vinp.motion_started) {
        sceMotionStopSampling();
    }
    if (g_vinp.desc.enable_front_touch) {
        sceTouchSetSamplingState(SCE_TOUCH_PORT_FRONT, SCE_TOUCH_SAMPLING_STATE_STOP);
    }
    if (g_vinp.desc.enable_back_touch) {
        sceTouchSetSamplingState(SCE_TOUCH_PORT_BACK, SCE_TOUCH_SAMPLING_STATE_STOP);
    }
#endif
    memset(&g_vinp, 0, sizeof(g_vinp));
}

#ifndef VITAINPUT_HOST_ONLY
static float clamp01(float v) {
    return (v < 0.0f) ? 0.0f : ((v > 1.0f) ? 1.0f : v);
}

static float norm_axis_u8(uint8_t v) {
    /* Exact 0.0 at neutral 128, -1.0 at 0, +1.0 at 255 */
    int d = (int)v - 128;
    return (d >= 0) ? ((float)d / 127.0f) : ((float)d / 128.0f);
}

/* Note: In VitaSDK <psp2common/ctrl.h>, SCE_CTRL_LTRIGGER == SCE_CTRL_L2 == 0x100
 * and SCE_CTRL_RTRIGGER == SCE_CTRL_R2 == 0x200, while L1 == 0x400 and R1 == 0x800.
 * Ext2 reports shoulder bumpers on L1/R1 and triggers on L2/R2; legacy non-Ext2
 * reports handheld L/R shoulders on LTRIGGER/RTRIGGER only. */
static uint32_t map_sce_buttons(uint32_t b, bool is_ext2) {
    uint32_t m = 0u;
    if (b & SCE_CTRL_SELECT)   m |= VINP_BTN_SELECT;
    if (b & SCE_CTRL_L3)       m |= VINP_BTN_L3;
    if (b & SCE_CTRL_R3)       m |= VINP_BTN_R3;
    if (b & SCE_CTRL_START)    m |= VINP_BTN_START;
    if (b & SCE_CTRL_UP)       m |= VINP_BTN_UP;
    if (b & SCE_CTRL_RIGHT)    m |= VINP_BTN_RIGHT;
    if (b & SCE_CTRL_DOWN)     m |= VINP_BTN_DOWN;
    if (b & SCE_CTRL_LEFT)     m |= VINP_BTN_LEFT;
    if (is_ext2) {
        if (b & SCE_CTRL_L1)   m |= VINP_BTN_L1;
        if (b & SCE_CTRL_R1)   m |= VINP_BTN_R1;
        if (b & SCE_CTRL_L2)   m |= VINP_BTN_L2;
        if (b & SCE_CTRL_R2)   m |= VINP_BTN_R2;
    } else {
        if (b & SCE_CTRL_LTRIGGER) m |= VINP_BTN_L1;
        if (b & SCE_CTRL_RTRIGGER) m |= VINP_BTN_R1;
    }
    if (b & SCE_CTRL_TRIANGLE) m |= VINP_BTN_TRIANGLE;
    if (b & SCE_CTRL_CIRCLE)   m |= VINP_BTN_CIRCLE;
    if (b & SCE_CTRL_CROSS)    m |= VINP_BTN_CROSS;
    if (b & SCE_CTRL_SQUARE)   m |= VINP_BTN_SQUARE;
    return m;
}
#endif

void vinp_poll(float dt_sec) {
    if (!g_vinp.initialized) return;
    if (dt_sec <= 0.0f) dt_sec = 1.0f / 60.0f;

#ifndef VITAINPUT_HOST_ONLY
    uint32_t max_ports = (g_vinp.is_pstv && g_vinp.desc.enable_pstv_multi) ? VINP_MAX_PORTS : 1u;

    /* Touch sampling for Port 0 */
    VinpPadState *p0 = &g_vinp.pads[0];
    p0->front_touch_count = 0u;
    p0->back_touch_count  = 0u;
    memset(p0->front_touch, 0, sizeof(p0->front_touch));
    memset(p0->back_touch,  0, sizeof(p0->back_touch));

    if (g_vinp.desc.enable_front_touch) {
        SceTouchData td;
        if (sceTouchPeek(SCE_TOUCH_PORT_FRONT, &td, 1) >= 0) {
            uint32_t n = td.reportNum < VINP_MAX_TOUCH_POINTS ? td.reportNum : VINP_MAX_TOUCH_POINTS;
            p0->front_touch_count = n;
            for (uint32_t i = 0; i < n; ++i) {
                p0->front_touch[i].valid = true;
                p0->front_touch[i].id    = td.report[i].id;
                p0->front_touch[i].x     = clamp01(((float)td.report[i].x - g_vinp.front_min_x) / g_vinp.front_span_x);
                p0->front_touch[i].y     = clamp01(((float)td.report[i].y - g_vinp.front_min_y) / g_vinp.front_span_y);
                p0->front_touch[i].force = clamp01((float)td.report[i].force / g_vinp.front_max_force);
            }
        }
    }
    if (g_vinp.desc.enable_back_touch) {
        SceTouchData td;
        if (sceTouchPeek(SCE_TOUCH_PORT_BACK, &td, 1) >= 0) {
            uint32_t n = td.reportNum < VINP_MAX_TOUCH_POINTS ? td.reportNum : VINP_MAX_TOUCH_POINTS;
            p0->back_touch_count = n;
            for (uint32_t i = 0; i < n; ++i) {
                p0->back_touch[i].valid = true;
                p0->back_touch[i].id    = td.report[i].id;
                p0->back_touch[i].x     = clamp01(((float)td.report[i].x - g_vinp.back_min_x) / g_vinp.back_span_x);
                p0->back_touch[i].y     = clamp01(((float)td.report[i].y - g_vinp.back_min_y) / g_vinp.back_span_y);
                p0->back_touch[i].force = clamp01((float)td.report[i].force / g_vinp.back_max_force);
            }
        }
    }

    uint32_t touch_btns = vinp_eval_touch_zones(p0->front_touch, p0->front_touch_count,
                                                p0->back_touch,  p0->back_touch_count,
                                                g_vinp.zones,    g_vinp.zone_count);

    for (uint32_t port = 0; port < max_ports; ++port) {
        VinpPadState *ps = &g_vinp.pads[port];
        SceCtrlData ctrl;
        memset(&ctrl, 0, sizeof(ctrl));
        /* Port 0 on PSTV maps to controller port 1 in Ext2; handheld is port 0 */
        int hw_port = g_vinp.is_pstv ? (int)(port + 1u) : (int)port;
        bool is_ext2 = true;
        int rc;
        if (!g_vinp.is_pstv && port == 0u && g_vinp.port0_ext2_support < 0) {
            /* Cached handheld fallback: skip failing sceCtrlPeekBufferPositiveExt2(0) syscall */
            is_ext2 = false;
            rc = sceCtrlPeekBufferPositive(0, &ctrl, 1);
        } else {
            rc = sceCtrlPeekBufferPositiveExt2(hw_port, &ctrl, 1);
            if (rc < 0 && port == 0u) {
                if (!g_vinp.is_pstv) g_vinp.port0_ext2_support = -1;
                is_ext2 = false;
                rc = sceCtrlPeekBufferPositive(0, &ctrl, 1);
            } else if (rc >= 0 && !g_vinp.is_pstv && port == 0u) {
                g_vinp.port0_ext2_support = 1;
            }
        }
        if (rc < 0) {
            uint32_t prev = g_vinp.prev_buttons[port];
            ps->connected   = false;
            ps->raw_buttons = 0u;
            ps->buttons     = 0u;
            ps->pressed     = 0u;
            ps->released    = prev;
            g_vinp.prev_buttons[port] = 0u;
            ps->lx = ps->ly = ps->rx = ps->ry = 0.0f;
            ps->raw_lx = ps->raw_ly = ps->raw_rx = ps->raw_ry = 0.0f;
            ps->l2_analog = ps->r2_analog = 0.0f;
            continue;
        }
        ps->connected   = true;
        ps->raw_buttons = map_sce_buttons(ctrl.buttons, is_ext2);
        if (port == 0u) ps->raw_buttons |= touch_btns;

        uint32_t cur = vinp_apply_remaps(ps->raw_buttons, g_vinp.remap);
        uint32_t prev = g_vinp.prev_buttons[port];
        ps->buttons  = cur;
        ps->pressed  = cur & ~prev;
        ps->released = prev & ~cur;
        g_vinp.prev_buttons[port] = cur;

        /* Normalize [0..255] -> [-1..+1] with exact 0.0 at 128 and +Y UP */
        ps->raw_lx =  norm_axis_u8(ctrl.lx);
        ps->raw_ly = -norm_axis_u8(ctrl.ly);
        ps->raw_rx =  norm_axis_u8(ctrl.rx);
        ps->raw_ry = -norm_axis_u8(ctrl.ry);

        vinp_eval_stick(ps->raw_lx, ps->raw_ly, &g_vinp.stick_l, &ps->lx, &ps->ly);
        vinp_eval_stick(ps->raw_rx, ps->raw_ry, &g_vinp.stick_r, &ps->rx, &ps->ry);

        ps->l2_analog = (is_ext2 && ctrl.lt > 0u) ? ((float)ctrl.lt / 255.0f) : ((cur & VINP_BTN_L2) ? 1.0f : 0.0f);
        ps->r2_analog = (is_ext2 && ctrl.rt > 0u) ? ((float)ctrl.rt / 255.0f) : ((cur & VINP_BTN_R2) ? 1.0f : 0.0f);
    }

    /* SceMotion gyro aiming on Port 0 */
    p0->gyro_dx = 0.0f;
    p0->gyro_dy = 0.0f;
    p0->gyro_active = false;
    if (g_vinp.gyro.enabled && g_vinp.motion_started) {
        SceMotionState ms;
        if (sceMotionGetState(&ms) >= 0) {
            p0->gyro_raw[0] = ms.angularVelocity.x;
            p0->gyro_raw[1] = ms.angularVelocity.y;
            p0->gyro_raw[2] = ms.angularVelocity.z;
            p0->accel[0]    = ms.acceleration.x;
            p0->accel[1]    = ms.acceleration.y;
            p0->accel[2]    = ms.acceleration.z;

            bool act = (g_vinp.gyro.activate_mask == 0u) ||
                       ((p0->buttons & g_vinp.gyro.activate_mask) == g_vinp.gyro.activate_mask);
            p0->gyro_active = act;
            if (act) {
                vinp_eval_gyro_delta(p0->gyro_raw, dt_sec, &g_vinp.gyro,
                                     g_vinp.gyro_smooth, &p0->gyro_dx, &p0->gyro_dy);
            } else {
                g_vinp.gyro_smooth[0] = 0.0f;
                g_vinp.gyro_smooth[1] = 0.0f;
            }
        }
    } else {
        g_vinp.gyro_smooth[0] = 0.0f;
        g_vinp.gyro_smooth[1] = 0.0f;
    }
#else
    (void)dt_sec;
#endif
}

const VinpPadState *vinp_get_state(uint32_t port) {
    if (port >= VINP_MAX_PORTS) return &k_empty_pad;
    return &g_vinp.pads[port];
}

bool vinp_btn_down(uint32_t port, uint32_t mask) {
    return (port < VINP_MAX_PORTS) && ((g_vinp.pads[port].buttons & mask) != 0u);
}
bool vinp_btn_pressed(uint32_t port, uint32_t mask) {
    return (port < VINP_MAX_PORTS) && ((g_vinp.pads[port].pressed & mask) != 0u);
}
bool vinp_btn_released(uint32_t port, uint32_t mask) {
    return (port < VINP_MAX_PORTS) && ((g_vinp.pads[port].released & mask) != 0u);
}
bool vinp_is_pstv(void) { return g_vinp.is_pstv; }
bool vinp_port_connected(uint32_t port) {
    return (port < VINP_MAX_PORTS) ? g_vinp.pads[port].connected : false;
}

/* =========================================================================
 * INI Profile Save / Load
 * ========================================================================= */

static bool parse_float_clamped(const char *s, float lo, float hi, float *out) {
    if (!s || !*s) return false;
    errno = 0;
    char *end = NULL;
    float v = strtof(s, &end);
    if (end == s || errno == ERANGE || !isfinite(v)) return false;
    if (v < lo) v = lo;
    if (v > hi) v = hi;
    *out = v;
    return true;
}

static bool parse_int_clamped(const char *s, int lo, int hi, int *out) {
    if (!s || !*s) return false;
    errno = 0;
    char *end = NULL;
    long v = strtol(s, &end, 10);
    if (end == s || errno == ERANGE) return false;
    if (v < (long)lo) v = (long)lo;
    if (v > (long)hi) v = (long)hi;
    *out = (int)v;
    return true;
}

static bool parse_u32(const char *s, uint32_t *out) {
    if (!s || !*s || *s == '-') return false;
    errno = 0;
    char *end = NULL;
    unsigned long v = strtoul(s, &end, 10);
    if (end == s || errno == ERANGE || v > 0xFFFFFFFFul) return false;
    *out = (uint32_t)v;
    return true;
}

VinpResult vinp_save_profile_ini(const char *path) {
    if (!path) return VINP_ERR_INVALID_ARG;
    FILE *f = fopen(path, "wb");
    if (!f) return VINP_ERR_IO;
    int err = 0;
    if (fprintf(f, "[LeftStick]\n") < 0) err = 1;
    if (!err && fprintf(f, "DeadzoneMode=%d\nCurve=%d\nGate=%d\nInnerDeadzone=%.4f\nOuterDeadzone=%.4f\nAntiDeadzone=%.4f\nExponent=%.4f\nSensitivity=%.4f\nInvertX=%d\nInvertY=%d\n\n",
            (int)g_vinp.stick_l.deadzone_mode, (int)g_vinp.stick_l.curve, (int)g_vinp.stick_l.gate,
            g_vinp.stick_l.inner_deadzone, g_vinp.stick_l.outer_deadzone, g_vinp.stick_l.anti_deadzone,
            g_vinp.stick_l.exponent, g_vinp.stick_l.sensitivity,
            g_vinp.stick_l.invert_x ? 1 : 0, g_vinp.stick_l.invert_y ? 1 : 0) < 0) err = 1;
    if (!err && fprintf(f, "[RightStick]\n") < 0) err = 1;
    if (!err && fprintf(f, "DeadzoneMode=%d\nCurve=%d\nGate=%d\nInnerDeadzone=%.4f\nOuterDeadzone=%.4f\nAntiDeadzone=%.4f\nExponent=%.4f\nSensitivity=%.4f\nInvertX=%d\nInvertY=%d\n\n",
            (int)g_vinp.stick_r.deadzone_mode, (int)g_vinp.stick_r.curve, (int)g_vinp.stick_r.gate,
            g_vinp.stick_r.inner_deadzone, g_vinp.stick_r.outer_deadzone, g_vinp.stick_r.anti_deadzone,
            g_vinp.stick_r.exponent, g_vinp.stick_r.sensitivity,
            g_vinp.stick_r.invert_x ? 1 : 0, g_vinp.stick_r.invert_y ? 1 : 0) < 0) err = 1;
    if (!err && fprintf(f, "[Gyro]\n") < 0) err = 1;
    if (!err && fprintf(f, "Enabled=%d\nSensX=%.4f\nSensY=%.4f\nDeadzone=%.4f\nSmoothing=%.4f\nInvertX=%d\nInvertY=%d\nWorldYaw=%d\nActivateMask=%u\nDisableHwDeadband=%d\n",
            g_vinp.gyro.enabled ? 1 : 0, g_vinp.gyro.sens_x, g_vinp.gyro.sens_y,
            g_vinp.gyro.deadzone_rad_s, g_vinp.gyro.smoothing,
            g_vinp.gyro.invert_x ? 1 : 0, g_vinp.gyro.invert_y ? 1 : 0,
            g_vinp.gyro.use_world_yaw ? 1 : 0, g_vinp.gyro.activate_mask,
            g_vinp.gyro.disable_hw_deadband ? 1 : 0) < 0) err = 1;
    if (fclose(f) != 0) err = 1;
    return err ? VINP_ERR_IO : VINP_OK;
}

VinpResult vinp_load_profile_ini(const char *path) {
    if (!path) return VINP_ERR_INVALID_ARG;
    FILE *f = fopen(path, "rb");
    if (!f) return VINP_ERR_IO;
    char line[160];
    int sec = 0; /* 1=Left, 2=Right, 3=Gyro */
    while (fgets(line, sizeof(line), f)) {
        size_t len = strlen(line);
        while (len > 0u && (line[len - 1u] == '\n' || line[len - 1u] == '\r')) line[--len] = '\0';
        if (len == 0u || line[0] == '#' || line[0] == ';') continue;
        if (line[0] == '[') {
            if (strcmp(line, "[LeftStick]") == 0) sec = 1;
            else if (strcmp(line, "[RightStick]") == 0) sec = 2;
            else if (strcmp(line, "[Gyro]") == 0) sec = 3;
            else sec = 0;
            continue;
        }
        char *eq = strchr(line, '=');
        if (!eq) continue;
        *eq = '\0';
        const char *k = line;
        const char *v = eq + 1;
        int iv = 0;
        if (sec == 1 || sec == 2) {
            VinpStickConfig *sc = (sec == 1) ? &g_vinp.stick_l : &g_vinp.stick_r;
            if (strcmp(k, "DeadzoneMode") == 0 && parse_int_clamped(v, 0, (int)VINP_DZ_AXIAL, &iv))
                sc->deadzone_mode = (VinpDeadzoneMode)iv;
            else if (strcmp(k, "Curve") == 0 && parse_int_clamped(v, 0, (int)VINP_CURVE_VITA_SHORT_THROW, &iv))
                sc->curve = (VinpCurveType)iv;
            else if (strcmp(k, "Gate") == 0 && parse_int_clamped(v, 0, (int)VINP_GATE_OCTAGON, &iv))
                sc->gate = (VinpGateMode)iv;
            else if (strcmp(k, "InnerDeadzone") == 0) parse_float_clamped(v, 0.0f, 0.90f, &sc->inner_deadzone);
            else if (strcmp(k, "OuterDeadzone") == 0) parse_float_clamped(v, 0.0f, 0.45f, &sc->outer_deadzone);
            else if (strcmp(k, "AntiDeadzone") == 0)  parse_float_clamped(v, 0.0f, 0.60f, &sc->anti_deadzone);
            else if (strcmp(k, "Exponent") == 0)      parse_float_clamped(v, 0.1f, 5.0f,  &sc->exponent);
            else if (strcmp(k, "Sensitivity") == 0)   parse_float_clamped(v, 0.05f, 5.0f, &sc->sensitivity);
            else if (strcmp(k, "InvertX") == 0 && parse_int_clamped(v, 0, 1, &iv)) sc->invert_x = iv != 0;
            else if (strcmp(k, "InvertY") == 0 && parse_int_clamped(v, 0, 1, &iv)) sc->invert_y = iv != 0;
        } else if (sec == 3) {
            if (strcmp(k, "Enabled") == 0 && parse_int_clamped(v, 0, 1, &iv))
                g_vinp.gyro.enabled = iv != 0;
            else if (strcmp(k, "SensX") == 0)             parse_float_clamped(v, 0.0f, 20.0f, &g_vinp.gyro.sens_x);
            else if (strcmp(k, "SensY") == 0)             parse_float_clamped(v, 0.0f, 20.0f, &g_vinp.gyro.sens_y);
            else if (strcmp(k, "Deadzone") == 0)          parse_float_clamped(v, 0.0f, 2.0f,  &g_vinp.gyro.deadzone_rad_s);
            else if (strcmp(k, "Smoothing") == 0)         parse_float_clamped(v, 0.0f, 0.90f, &g_vinp.gyro.smoothing);
            else if (strcmp(k, "InvertX") == 0 && parse_int_clamped(v, 0, 1, &iv)) g_vinp.gyro.invert_x = iv != 0;
            else if (strcmp(k, "InvertY") == 0 && parse_int_clamped(v, 0, 1, &iv)) g_vinp.gyro.invert_y = iv != 0;
            else if (strcmp(k, "WorldYaw") == 0 && parse_int_clamped(v, 0, 1, &iv)) g_vinp.gyro.use_world_yaw = iv != 0;
            else if (strcmp(k, "ActivateMask") == 0)      parse_u32(v, &g_vinp.gyro.activate_mask);
            else if (strcmp(k, "DisableHwDeadband") == 0 && parse_int_clamped(v, 0, 1, &iv))
                g_vinp.gyro.disable_hw_deadband = iv != 0;
        }
    }
    fclose(f);
    sync_motion_hw();
    return VINP_OK;
}
