/* SPDX-License-Identifier: MIT */
#include <vitainput/vitainput.h>
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

static void make_temp_path(char *buf, size_t cap, const char *name) {
    const char *dir = getenv("TMPDIR");
    if (!dir || !dir[0]) dir = getenv("TEMP");
    if (!dir || !dir[0]) dir = getenv("TMP");
    if (dir && dir[0]) {
        snprintf(buf, cap, "%s/%s", dir, name);
    } else {
        snprintf(buf, cap, "./%s", name);
    }
}

static void test_stick_shaping(void) {
    VinpStickConfig cfg = {
        .deadzone_mode  = VINP_DZ_SCALED_RADIAL,
        .curve          = VINP_CURVE_VITA_SHORT_THROW,
        .gate           = VINP_GATE_CIRCLE,
        .inner_deadzone = 0.10f,
        .outer_deadzone = 0.05f,
        .anti_deadzone  = 0.0f,
        .exponent       = 2.1f,
        .sensitivity    = 1.0f
    };
    float ox = 0.0f, oy = 0.0f;

    /* Inside inner deadzone -> exact 0 */
    vinp_eval_stick(0.06f, 0.06f, &cfg, &ox, &oy);
    assert(ox == 0.0f && oy == 0.0f);

    /* Outer edge (0.96 >= 1 - 0.05) -> full 1.0 reach */
    vinp_eval_stick(0.96f, 0.0f, &cfg, &ox, &oy);
    assert(fabsf(ox - 1.0f) < 1e-4f && fabsf(oy) < 1e-5f);

    /* Mid deflection on short-throw curve < linear for finer aim control */
    vinp_eval_stick(0.525f, 0.0f, &cfg, &ox, &oy);
    assert(ox > 0.25f && ox < 0.45f);

    /* Fast exponent path (1.5) matches powf */
    cfg.exponent = 1.5f;
    vinp_eval_stick(0.525f, 0.0f, &cfg, &ox, &oy);
    float expected = 0.65f * powf(0.5f, 1.5f) + 0.35f * 0.5f;
    assert(fabsf(ox - expected) < 1e-4f);

    /* Anti-deadzone lifts tiny deflections cleanly */
    cfg.anti_deadzone = 0.20f;
    cfg.curve = VINP_CURVE_LINEAR;
    vinp_eval_stick(0.11f, 0.0f, &cfg, &ox, &oy);
    assert(ox >= 0.20f && ox < 0.25f);

    /* Square gate projects full circular diagonal (0.7071, 0.7071) to (1.0, 1.0) */
    cfg.anti_deadzone = 0.0f;
    cfg.outer_deadzone = 0.0f;
    cfg.gate = VINP_GATE_SQUARE;
    const float diag = 0.70710678f;
    vinp_eval_stick(diag, diag, &cfg, &ox, &oy);
    assert(fabsf(ox - 1.0f) < 1e-4f && fabsf(oy - 1.0f) < 1e-4f);

    /* GameCube octagonal gate: 45-deg stays at (0.7071, 0.7071), 22.5-deg hits flat wall */
    cfg.gate = VINP_GATE_OCTAGON;
    vinp_eval_stick(1.0f, 1.0f, &cfg, &ox, &oy);
    assert(fabsf(fabsf(ox) + fabsf(oy) - 1.41421356f) < 1e-4f);

    const float c22 = 0.92387953f;
    const float s22 = 0.38268343f;
    vinp_eval_stick(c22, s22, &cfg, &ox, &oy);
    /* Octagon wall at 22.5 deg satisfies max + (sqrt(2)-1)*min == 1.0 and radius < 1.0 */
    float wall = ox + 0.41421356f * oy;
    float rad  = sqrtf(ox * ox + oy * oy);
    assert(fabsf(wall - 1.0f) < 1e-4f && rad < 0.93f && rad > 0.91f);
}

static void test_gyro_and_touch_and_remap(void) {
    VinpGyroConfig g = {
        .enabled = true,
        .sens_x = 2.0f,
        .sens_y = 1.5f,
        .deadzone_rad_s = 0.02f,
        .smoothing = 0.0f,
        .use_world_yaw = true
    };
    float smooth[2] = { 0.0f, 0.0f };
    float dx = 0.0f, dy = 0.0f;

    /* Below micro-deadzone -> zero */
    float tiny[3] = { 0.005f, 0.005f, 0.0f };
    vinp_eval_gyro_delta(tiny, 1.0f / 60.0f, &g, smooth, &dx, &dy);
    assert(dx == 0.0f && dy == 0.0f);

    /* Active yaw+pitch motion -> non-zero proportional delta */
    float move[3] = { 0.5f, 1.0f, 0.0f };
    vinp_eval_gyro_delta(move, 0.05f, &g, smooth, &dx, &dy);
    assert(dx < -0.09f && dy < -0.03f);

    /* dt-independent smoothing: 2 steps @ 60Hz matches 1 step @ 30Hz */
    g.smoothing = 0.5f;
    float s60[2] = { 0.0f, 0.0f }, s30[2] = { 0.0f, 0.0f };
    float dx60a, dy60a, dx60b, dy60b, dx30, dy30;
    vinp_eval_gyro_delta(move, 1.0f / 60.0f, &g, s60, &dx60a, &dy60a);
    vinp_eval_gyro_delta(move, 1.0f / 60.0f, &g, s60, &dx60b, &dy60b);
    vinp_eval_gyro_delta(move, 1.0f / 30.0f, &g, s30, &dx30,  &dy30);
    assert(fabsf(s60[0] - s30[0]) < 1e-4f && fabsf(s60[1] - s30[1]) < 1e-4f);

    /* Touch zones: rear left -> L2, rear right -> R2 */
    VinpTouchZone zones[2] = {
        { true, VINP_TOUCH_BACK, 0.0f, 0.0f, 0.45f, 1.0f, VINP_BTN_L2 },
        { true, VINP_TOUCH_BACK, 0.55f, 0.0f, 1.0f, 1.0f, VINP_BTN_R2 }
    };
    VinpTouchPoint back[1] = { { true, 0, 0.20f, 0.40f, 0.8f } };
    uint32_t tm = vinp_eval_touch_zones(NULL, 0, back, 1, zones, 2);
    assert(tm == VINP_BTN_L2);

    /* Remap table */
    uint32_t remap[16] = { 0 };
    remap[14] = VINP_BTN_CIRCLE; /* CROSS -> CIRCLE */
    assert(vinp_apply_remaps(VINP_BTN_CROSS | VINP_BTN_START, remap) == (VINP_BTN_CIRCLE | VINP_BTN_START));
}

static void test_profile_ini_roundtrip(void) {
    char ini_path[256];
    make_temp_path(ini_path, sizeof(ini_path), "test_vitainput_profile.ini");

    VinpDesc d;
    vinp_desc_defaults(&d);
    d.initial_preset = VINP_PRESET_SHOOTER;
    assert(vinp_init(&d) == VINP_OK);

    /* Out-of-bounds port must return empty dummy state, not alias port 0 */
    assert(vinp_get_state(99u) != vinp_get_state(0u));
    assert(!vinp_btn_down(99u, VINP_BTN_CROSS));

    assert(vinp_save_profile_ini(ini_path) == VINP_OK);
    vinp_apply_preset(VINP_PRESET_FIGHTING_GC);
    VinpGyroConfig gc;
    vinp_get_gyro_config(&gc);
    assert(!gc.enabled);

    assert(vinp_load_profile_ini(ini_path) == VINP_OK);
    vinp_get_gyro_config(&gc);
    assert(gc.enabled && fabsf(gc.sens_x - 1.6f) < 1e-3f);
    remove(ini_path);

    /* Verify NaN / out-of-range INI values are rejected or clamped safely */
    char bad_path[256];
    make_temp_path(bad_path, sizeof(bad_path), "test_vitainput_bad.ini");
    FILE *bf = fopen(bad_path, "wb");
    assert(bf != NULL);
    fprintf(bf, "[Gyro]\nSensX=nan\nSmoothing=99.0\n");
    fclose(bf);
    assert(vinp_load_profile_ini(bad_path) == VINP_OK);
    vinp_get_gyro_config(&gc);
    assert(isfinite(gc.sens_x) && fabsf(gc.sens_x - 1.6f) < 1e-3f);
    assert(gc.smoothing <= 0.90f);
    remove(bad_path);

    vinp_shutdown();
}

int main(void) {
    test_stick_shaping();
    test_gyro_and_touch_and_remap();
    test_profile_ini_roundtrip();
    printf("[PASS] test_vitainput (stick curves, square/octagonal gates, dt-indep gyro, touch zones, INI roundtrip)\n");
    return 0;
}
