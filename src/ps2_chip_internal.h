// SPDX-License-Identifier: GPL-3.0+
// What the glue files share.

#pragma once

#include "common/Pcsx2Types.h"

// The IOP's RAM as the bridge reaches it (iop_glue.cpp)
extern u8* g_ps2chip_iop_ram;

// An IOP-side register write, applied on the EE thread (iop_glue.cpp)
void ps2chip_queue_iop_write(u32 iop_addr, u32 value);

// An IOP-side register read (iop_glue.cpp)
u32 ps2chip_iop_read32(u32 iop_addr);

// I_STAT bits for the bridge's interrupt (ps2_chip.cpp)
void ps2chip_iop_interrupt(u32 i_stat_bits);

// The core's log (ps2_chip.cpp)
void ps2chip_log(int level, const char* message);

// Called on every vertical blank start (ps2_chip.cpp)
void ps2chip_vsync();

// Whether the EE thread has been asked to stop (ps2_chip.cpp)
bool ps2chip_stop_requested();

// The GS (gs_glue.cpp): created on the GS registers' memory, and the frame it shows at a vertical blank (nullptr
// when the PCRTC shows nothing)
void ps2chip_gs_open(u8* basemem);
void ps2chip_gs_close();
void ps2chip_gs_frame(const u32* pixels, int width, int height, int pitch, u32 field);
