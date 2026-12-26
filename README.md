# VitaInput

**Clean-room MIT-licensed ergonomic input library for PlayStation Vita (`SceCtrl`, `SceTouch`, `SceMotion`, PSTV).**

Built to solve why PlayStation Vita analog sticks often feel awful in homebrew and ports: short ~6 mm stick travel, default axial clamping, harsh hardware gyro deadbands, and missing L2/R2/L3/R3 buttons.

## Features
- **Zero external dependencies, pure C11, MIT-licensed** (`find_package(VitaInput)` / `pkg-config vitainput`).
- **Full `SCE_CTRL_MODE_ANALOG_WIDE` polling** with automatic `Ext2` support and 4-player PSTV DS3/DS4 support (native L2/R2 analog triggers + L3/R3).
- **Precision Stick Shaping (`vinp_eval_stick`):**
  - Scaled radial, radial, and axial deadzones + outer deadzone reach compensation + anti-deadzone.
  - Response curves: `LINEAR`, `EXPONENTIAL`, `SCURVE`, and `VITA_SHORT_THROW` (tuned specifically for Vita's short-throw thumbsticks).
  - Gates: `CIRCLE`, `SQUARE`, and GameCube-style `OCTAGON`.
- **Rate-Based Gyro Aiming (`SceMotion`):** Automatically disables Sony's harsh hardware deadband (`sceMotionSetDeadband(0)`), blends world yaw+roll, supports hold-to-aim activation masks, micro-jitter deadzone, and configurable smoothing.
- **Front & Rear Multi-Touch Virtual Buttons:** One-line `vinp_set_rear_l2r2_preset()` or up to 8 custom normalized touch zones.
- **Curated Presets & INI Persistence:** `DEFAULT`, `SHOOTER`, `PRECISION_3D`, `FIGHTING_GC`, plus `vinp_save_profile_ini()` / `vinp_load_profile_ini()`.

## Building
```bash
cmake -S . -B build \
  -DCMAKE_TOOLCHAIN_FILE="$VITASDK/share/vita.toolchain.cmake" \
  -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
```

### Host Unit Tests
```bash
gcc -std=c11 -O2 -Wall -Wextra -Werror -DVITAINPUT_HOST_ONLY -Iinclude tests/test_vitainput.c src/vinp_math.c src/vinp_vita.c -lm -o /tmp/test_vitainput && /tmp/test_vitainput
```

## License
MIT — see [LICENSE](LICENSE).
