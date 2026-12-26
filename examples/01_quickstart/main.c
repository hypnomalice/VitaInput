/* SPDX-License-Identifier: MIT */
/* VitaInput Quickstart: shooter preset, gyro aiming, rear L2/R2, INI profile */
#include <psp2/kernel/processmgr.h>
#include <psp2/kernel/threadmgr.h>
#include <vitainput/vitainput.h>

int main(void) {
    VinpDesc desc;
    vinp_desc_defaults(&desc);
    desc.enable_motion = true;
    if (vinp_init(&desc) != VINP_OK) sceKernelExitProcess(1);

    vinp_apply_preset(VINP_PRESET_SHOOTER);
    vinp_set_rear_l2r2_preset(true);

    for (;;) {
        vinp_poll(1.0f / 60.0f);
        const VinpPadState *pad = vinp_get_state(0);
        if (pad && (pad->pressed & VINP_BTN_START)) break;
        sceKernelDelayThread(16666);
    }

    vinp_shutdown();
    sceKernelExitProcess(0);
    return 0;
}
