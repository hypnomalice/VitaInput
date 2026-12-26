# Changelog

## v1.0.0 — 2026-12-26
- Initial clean-room MIT release of **VitaInput**.
- `SCE_CTRL_MODE_ANALOG_WIDE`, 4-port PSTV DS3/DS4 passthrough, edge transitions (`pressed`/`released`), and button remapping.
- Scaled radial/axial deadzones, outer reach compensation, anti-deadzone, `VITA_SHORT_THROW` & cubic S-curves, and Circle/Square/GameCube-Octagon gates.
- Rate-based `SceMotion` gyro aiming with `sceMotionSetDeadband(0)`, world-yaw blending, and hold-to-aim activation masks.
- Front & rear `SceTouch` virtual button zones (`L2/R2/L3/R3` presets) and INI profile persistence.
