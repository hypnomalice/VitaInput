/* SPDX-License-Identifier: MIT */
#include <vitainput/vitainput.h>

#ifndef VITAINPUT_HOST_ONLY
#include <psp2/ctrl.h>
#include <psp2/kernel/sysmem.h>
#include <psp2/motion.h>
#include <psp2/touch.h>
#endif

#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef struct {
    bool            initialized;
    VinpDesc        desc;
    bool            is_pstv;
    bool            motion_started;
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
    float           front_max_x, front_max_y;
    float           back_max_x,  back_max_y;
#endif
} VinpState;

static VinpState g_vinp;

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
            if (g_vinp.gyro.disable_hw_deadband) {
                sceMotionSetDeadband(0);
            }
        }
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

    g_vinp.front_max_x = 1920.0f; g_vinp.front_max_y = 1088.0f;
    g_vinp.back_max_x  = 1920.0f; g_vinp.back_max_y  = 1088.0f;

    if (g_vinp.desc.enable_front_touch) {
        sceTouchSetSamplingState(SCE_TOUCH_PORT_FRONT, SCE_TOUCH_SAMPLING_STATE_START);
        SceTouchPanelInfo pi;
        if (sceTouchGetPanelInfo(SCE_TOUCH_PORT_FRONT, &pi) >= 0 && pi.maxAaX > pi.minAaX) {
            g_vinp.front_max_x = (float)pi.maxAaX;
            g_vinp.front_max_y = (float)pi.maxAaY;
        }
    }
    if (g_vinp.desc.enable_back_touch) {
        sceTouchSetSamplingState(SCE_TOUCH_PORT_BACK, SCE_TOUCH_SAMPLING_STATE_START);
        SceTouchPanelInfo pi;
        if (sceTouchGetPanelInfo(SCE_TOUCH_PORT_BACK, &pi) >= 0 && pi.maxAaX > pi.minAaX) {
            g_vinp.back_max_x = (float)pi.maxAaX;
            g_vinp.back_max_y = (float)pi.maxAaY;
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
#endif
    memset(&g_vinp, 0, sizeof(g_vinp));
}

#ifndef VITAINPUT_HOST_ONLY
static uint32_t map_sce_buttons(uint32_t b) {
    uint32_t m = 0u;
    if (b & SCE_CTRL_SELECT)   m |= VINP_BTN_SELECT;
    if (b & SCE_CTRL_L3)       m |= VINP_BTN_L3;
    if (b & SCE_CTRL_R3)       m |= VINP_BTN_R3;
    if (b & SCE_CTRL_START)    m |= VINP_BTN_START;
    if (b & SCE_CTRL_UP)       m |= VINP_BTN_UP;
    if (b & SCE_CTRL_RIGHT)    m |= VINP_BTN_RIGHT;
    if (b & SCE_CTRL_DOWN)     m |= VINP_BTN_DOWN;
    if (b & SCE_CTRL_LEFT)     m |= VINP_BTN_LEFT;
    if (b & SCE_CTRL_L1)       m |= VINP_BTN_L1;
    if (b & SCE_CTRL_R1)       m |= VINP_BTN_R1;
    if (b & SCE_CTRL_LTRIGGER) m |= VINP_BTN_L1;
    if (b & SCE_CTRL_RTRIGGER) m |= VINP_BTN_R1;
    if (b & SCE_CTRL_L2)       m |= VINP_BTN_L2;
    if (b & SCE_CTRL_R2)       m |= VINP_BTN_R2;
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
                p0->front_touch[i].x     = (float)td.report[i].x / g_vinp.front_max_x;
                p0->front_touch[i].y     = (float)td.report[i].y / g_vinp.front_max_y;
                p0->front_touch[i].force = (float)td.report[i].force / 255.0f;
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
                p0->back_touch[i].x     = (float)td.report[i].x / g_vinp.back_max_x;
                p0->back_touch[i].y     = (float)td.report[i].y / g_vinp.back_max_y;
                p0->back_touch[i].force = (float)td.report[i].force / 255.0f;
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
        int rc = sceCtrlPeekBufferPositiveExt2(hw_port, &ctrl, 1);
        if (rc < 0 && port == 0u) {
            rc = sceCtrlPeekBufferPositive(0, &ctrl, 1);
        }
        if (rc < 0) {
            ps->connected = false;
            ps->buttons = ps->pressed = ps->released = 0u;
            ps->lx = ps->ly = ps->rx = ps->ry = 0.0f;
            continue;
        }
        ps->connected   = true;
        ps->raw_buttons = map_sce_buttons(ctrl.buttons);
        if (port == 0u) ps->raw_buttons |= touch_btns;

        uint32_t cur = vinp_apply_remaps(ps->raw_buttons, g_vinp.remap);
        uint32_t prev = g_vinp.prev_buttons[port];
        ps->buttons  = cur;
        ps->pressed  = cur & ~prev;
        ps->released = prev & ~cur;
        g_vinp.prev_buttons[port] = cur;

        /* Normalize [0..255] -> [-1..+1] with +Y UP */
        ps->raw_lx = ((float)ctrl.lx - 127.5f) / 127.5f;
        ps->raw_ly = (127.5f - (float)ctrl.ly) / 127.5f;
        ps->raw_rx = ((float)ctrl.rx - 127.5f) / 127.5f;
        ps->raw_ry = (127.5f - (float)ctrl.ry) / 127.5f;

        vinp_eval_stick(ps->raw_lx, ps->raw_ly, &g_vinp.stick_l, &ps->lx, &ps->ly);
        vinp_eval_stick(ps->raw_rx, ps->raw_ry, &g_vinp.stick_r, &ps->rx, &ps->ry);

        ps->l2_analog = (ctrl.lt > 0u) ? ((float)ctrl.lt / 255.0f) : ((cur & VINP_BTN_L2) ? 1.0f : 0.0f);
        ps->r2_analog = (ctrl.rt > 0u) ? ((float)ctrl.rt / 255.0f) : ((cur & VINP_BTN_R2) ? 1.0f : 0.0f);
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
            }
        }
    }
#else
    (void)dt_sec;
#endif
}

const VinpPadState *vinp_get_state(uint32_t port) {
    if (port >= VINP_MAX_PORTS) return &g_vinp.pads[0];
    return &g_vinp.pads[port];
}

bool vinp_btn_down(uint32_t port, uint32_t mask) {
    return (vinp_get_state(port)->buttons & mask) != 0u;
}
bool vinp_btn_pressed(uint32_t port, uint32_t mask) {
    return (vinp_get_state(port)->pressed & mask) != 0u;
}
bool vinp_btn_released(uint32_t port, uint32_t mask) {
    return (vinp_get_state(port)->released & mask) != 0u;
}
bool vinp_is_pstv(void) { return g_vinp.is_pstv; }
bool vinp_port_connected(uint32_t port) {
    return (port < VINP_MAX_PORTS) ? g_vinp.pads[port].connected : false;
}

/* =========================================================================
 * INI Profile Save / Load
 * ========================================================================= */

VinpResult vinp_save_profile_ini(const char *path) {
    if (!path) return VINP_ERR_INVALID_ARG;
    FILE *f = fopen(path, "wb");
    if (!f) return VINP_ERR_IO;
    fprintf(f, "[LeftStick]\n");
    fprintf(f, "DeadzoneMode=%d\nCurve=%d\nGate=%d\nInnerDeadzone=%.4f\nOuterDeadzone=%.4f\nAntiDeadzone=%.4f\nExponent=%.4f\nSensitivity=%.4f\nInvertX=%d\nInvertY=%d\n\n",
            (int)g_vinp.stick_l.deadzone_mode, (int)g_vinp.stick_l.curve, (int)g_vinp.stick_l.gate,
            g_vinp.stick_l.inner_deadzone, g_vinp.stick_l.outer_deadzone, g_vinp.stick_l.anti_deadzone,
            g_vinp.stick_l.exponent, g_vinp.stick_l.sensitivity,
            g_vinp.stick_l.invert_x ? 1 : 0, g_vinp.stick_l.invert_y ? 1 : 0);
    fprintf(f, "[RightStick]\n");
    fprintf(f, "DeadzoneMode=%d\nCurve=%d\nGate=%d\nInnerDeadzone=%.4f\nOuterDeadzone=%.4f\nAntiDeadzone=%.4f\nExponent=%.4f\nSensitivity=%.4f\nInvertX=%d\nInvertY=%d\n\n",
            (int)g_vinp.stick_r.deadzone_mode, (int)g_vinp.stick_r.curve, (int)g_vinp.stick_r.gate,
            g_vinp.stick_r.inner_deadzone, g_vinp.stick_r.outer_deadzone, g_vinp.stick_r.anti_deadzone,
            g_vinp.stick_r.exponent, g_vinp.stick_r.sensitivity,
            g_vinp.stick_r.invert_x ? 1 : 0, g_vinp.stick_r.invert_y ? 1 : 0);
    fprintf(f, "[Gyro]\n");
    fprintf(f, "Enabled=%d\nSensX=%.4f\nSensY=%.4f\nDeadzone=%.4f\nSmoothing=%.4f\nInvertX=%d\nInvertY=%d\nWorldYaw=%d\nActivateMask=%u\nDisableHwDeadband=%d\n",
            g_vinp.gyro.enabled ? 1 : 0, g_vinp.gyro.sens_x, g_vinp.gyro.sens_y,
            g_vinp.gyro.deadzone_rad_s, g_vinp.gyro.smoothing,
            g_vinp.gyro.invert_x ? 1 : 0, g_vinp.gyro.invert_y ? 1 : 0,
            g_vinp.gyro.use_world_yaw ? 1 : 0, g_vinp.gyro.activate_mask,
            g_vinp.gyro.disable_hw_deadband ? 1 : 0);
    fclose(f);
    return VINP_OK;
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
        if (sec == 1 || sec == 2) {
            VinpStickConfig *sc = (sec == 1) ? &g_vinp.stick_l : &g_vinp.stick_r;
            if (strcmp(k, "DeadzoneMode") == 0)       sc->deadzone_mode  = (VinpDeadzoneMode)atoi(v);
            else if (strcmp(k, "Curve") == 0)         sc->curve          = (VinpCurveType)atoi(v);
            else if (strcmp(k, "Gate") == 0)          sc->gate           = (VinpGateMode)atoi(v);
            else if (strcmp(k, "InnerDeadzone") == 0) sc->inner_deadzone = (float)atof(v);
            else if (strcmp(k, "OuterDeadzone") == 0) sc->outer_deadzone = (float)atof(v);
            else if (strcmp(k, "AntiDeadzone") == 0)  sc->anti_deadzone  = (float)atof(v);
            else if (strcmp(k, "Exponent") == 0)      sc->exponent       = (float)atof(v);
            else if (strcmp(k, "Sensitivity") == 0)   sc->sensitivity    = (float)atof(v);
            else if (strcmp(k, "InvertX") == 0)       sc->invert_x       = atoi(v) != 0;
            else if (strcmp(k, "InvertY") == 0)       sc->invert_y       = atoi(v) != 0;
        } else if (sec == 3) {
            if (strcmp(k, "Enabled") == 0)                g_vinp.gyro.enabled             = atoi(v) != 0;
            else if (strcmp(k, "SensX") == 0)             g_vinp.gyro.sens_x              = (float)atof(v);
            else if (strcmp(k, "SensY") == 0)             g_vinp.gyro.sens_y              = (float)atof(v);
            else if (strcmp(k, "Deadzone") == 0)          g_vinp.gyro.deadzone_rad_s      = (float)atof(v);
            else if (strcmp(k, "Smoothing") == 0)         g_vinp.gyro.smoothing           = (float)atof(v);
            else if (strcmp(k, "InvertX") == 0)           g_vinp.gyro.invert_x            = atoi(v) != 0;
            else if (strcmp(k, "InvertY") == 0)           g_vinp.gyro.invert_y            = atoi(v) != 0;
            else if (strcmp(k, "WorldYaw") == 0)          g_vinp.gyro.use_world_yaw       = atoi(v) != 0;
            else if (strcmp(k, "ActivateMask") == 0)      g_vinp.gyro.activate_mask       = (uint32_t)strtoul(v, NULL, 10);
            else if (strcmp(k, "DisableHwDeadband") == 0) g_vinp.gyro.disable_hw_deadband = atoi(v) != 0;
        }
    }
    fclose(f);
    sync_motion_hw();
    return VINP_OK;
}
