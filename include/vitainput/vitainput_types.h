/* SPDX-License-Identifier: MIT */
#ifndef VITAINPUT_TYPES_H
#define VITAINPUT_TYPES_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define VINP_MAX_PORTS         4u
#define VINP_MAX_TOUCH_POINTS  6u
#define VINP_MAX_TOUCH_ZONES   8u

typedef enum {
    VINP_OK                =  0,
    VINP_ERR_INVALID_ARG   = -1,
    VINP_ERR_ALREADY_INIT  = -2,
    VINP_ERR_NOT_INIT      = -3,
    VINP_ERR_IO            = -4,
    VINP_ERR_SYS           = -5
} VinpResult;

/* Unified button bitmask (matches Vita native buttons + virtual L2/R2/L3/R3) */
typedef enum {
    VINP_BTN_SELECT   = 1u << 0,
    VINP_BTN_L3       = 1u << 1,
    VINP_BTN_R3       = 1u << 2,
    VINP_BTN_START    = 1u << 3,
    VINP_BTN_UP       = 1u << 4,
    VINP_BTN_RIGHT    = 1u << 5,
    VINP_BTN_DOWN     = 1u << 6,
    VINP_BTN_LEFT     = 1u << 7,
    VINP_BTN_L2       = 1u << 8,
    VINP_BTN_R2       = 1u << 9,
    VINP_BTN_L1       = 1u << 10,
    VINP_BTN_R1       = 1u << 11,
    VINP_BTN_TRIANGLE = 1u << 12,
    VINP_BTN_CIRCLE   = 1u << 13,
    VINP_BTN_CROSS    = 1u << 14,
    VINP_BTN_SQUARE   = 1u << 15
} VinpButton;

typedef enum {
    VINP_DZ_SCALED_RADIAL = 0, /* Circular deadzone smoothly rescaled to [0..1] (recommended) */
    VINP_DZ_RADIAL        = 1, /* Unscaled circular deadzone */
    VINP_DZ_AXIAL         = 2  /* Independent per-axis deadzone */
} VinpDeadzoneMode;

typedef enum {
    VINP_CURVE_LINEAR           = 0, /* y = x */
    VINP_CURVE_EXPONENTIAL      = 1, /* y = x^exponent (e.g. 1.6..2.2 for fine aim) */
    VINP_CURVE_SCURVE           = 2, /* Smoothstep blend for fine center + snappy outer turn */
    VINP_CURVE_VITA_SHORT_THROW = 3  /* Tuned specifically for Vita's short-throw sticks */
} VinpCurveType;

typedef enum {
    VINP_GATE_CIRCLE  = 0, /* Standard circular clamp (radius 1.0) */
    VINP_GATE_SQUARE  = 1, /* Full diagonal reach ([-1..1] box, classic console shooters) */
    VINP_GATE_OCTAGON = 2  /* GameCube-style 8-notch gate shaping */
} VinpGateMode;

typedef enum {
    VINP_PRESET_DEFAULT      = 0, /* Balanced radial deadzone + mild Vita short-throw curve */
    VINP_PRESET_SHOOTER      = 1, /* Wide analog + precision right-stick curve + gyro aiming */
    VINP_PRESET_PRECISION_3D = 2, /* Smooth 3D platformer/action movement + rear L2/R2 */
    VINP_PRESET_FIGHTING_GC  = 3  /* Low deadzone + snappy linear/octagonal gate (Smash/fighters) */
} VinpPreset;

typedef enum {
    VINP_TOUCH_FRONT = 0,
    VINP_TOUCH_BACK  = 1
} VinpTouchPanel;

typedef struct {
    VinpDeadzoneMode deadzone_mode;
    VinpCurveType    curve;
    VinpGateMode     gate;
    float            inner_deadzone; /* 0.0..0.5 (default: 0.08 left, 0.10 right) */
    float            outer_deadzone; /* 0.0..0.3 (default: 0.05 -> reaches 1.0 cleanly on Vita sticks) */
    float            anti_deadzone;  /* 0.0..0.5 (pushes small deflections past game inner DZ) */
    float            exponent;       /* Used by EXPONENTIAL / SHORT_THROW (default: 1.75) */
    float            sensitivity;    /* Output scale multiplier (default: 1.0) */
    bool             invert_x;
    bool             invert_y;
} VinpStickConfig;

typedef struct {
    bool     enabled;
    float    sens_x;          /* Horizontal degrees-per-radian / aim scale (default: 1.4) */
    float    sens_y;          /* Vertical aim scale (default: 1.1) */
    float    deadzone_rad_s;  /* Micro-jitter floor in rad/s (default: 0.015) */
    float    smoothing;       /* 0.0 (raw lowest latency) .. 0.85 (default: 0.15) */
    bool     invert_x;
    bool     invert_y;
    bool     use_world_yaw;   /* Blend Y+Z gyro axes so steering works naturally at any tilt */
    uint32_t activate_mask;   /* 0 = always active, else active only while button(s) held (e.g. L1) */
    bool     disable_hw_deadband; /* Calls sceMotionSetDeadband(0) to kill Vita's harsh stutter */
} VinpGyroConfig;

typedef struct {
    bool           enabled;
    VinpTouchPanel panel;
    float          x0, y0, x1, y1; /* Normalized [0..1] panel coordinates */
    uint32_t       button_mask;    /* Virtual VinpButton(s) asserted when touched */
} VinpTouchZone;

typedef struct {
    bool     valid;
    uint8_t  id;
    float    x;       /* Normalized [0..1] */
    float    y;       /* Normalized [0..1] */
    float    force;   /* Normalized [0..1] */
} VinpTouchPoint;

typedef struct {
    bool           connected;
    uint32_t       buttons;          /* Currently held (native + remapped + virtual touch) */
    uint32_t       pressed;          /* Newly pressed this poll */
    uint32_t       released;         /* Newly released this poll */
    uint32_t       raw_buttons;      /* Unremapped hardware buttons */
    /* Shaped analog sticks in [-1.0, +1.0] (+X right, +Y up by default) */
    float          lx, ly;
    float          rx, ry;
    /* Raw normalized sticks in [-1.0, +1.0] before curve/deadzone */
    float          raw_lx, raw_ly;
    float          raw_rx, raw_ry;
    /* Analog triggers in [0.0, 1.0] (native on PSTV DS3/DS4, 0/1 on Vita/touch) */
    float          l2_analog;
    float          r2_analog;
    /* Rate-based gyro aiming delta for this frame (scaled by dt & sensitivity) */
    float          gyro_dx;
    float          gyro_dy;
    float          gyro_raw[3];      /* Raw angular velocity rad/s (x, y, z) */
    float          accel[3];         /* Linear acceleration in G */
    bool           gyro_active;
    /* Multi-touch state (port 0) */
    VinpTouchPoint front_touch[VINP_MAX_TOUCH_POINTS];
    uint32_t       front_touch_count;
    VinpTouchPoint back_touch[VINP_MAX_TOUCH_POINTS];
    uint32_t       back_touch_count;
} VinpPadState;

typedef struct {
    bool       enable_analog_wide;   /* Use SCE_CTRL_MODE_ANALOG_WIDE (default: true) */
    bool       enable_front_touch;   /* Enable front touch panel sampling (default: true) */
    bool       enable_back_touch;    /* Enable rear touchpad sampling (default: true) */
    bool       enable_motion;        /* Start SceMotion gyro/accel sampling (default: false) */
    bool       enable_pstv_multi;    /* Poll ports 0..3 when running on PSTV (default: true) */
    VinpPreset initial_preset;       /* Default: VINP_PRESET_DEFAULT */
} VinpDesc;

#ifdef __cplusplus
}
#endif

#endif /* VITAINPUT_TYPES_H */
