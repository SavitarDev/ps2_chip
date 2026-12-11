// SPDX-License-Identifier: GPL-3.0+
// What the glue files share.

#pragma once

#include "common/Pcsx2Types.h"

#include <chrono>

// The IOP's RAM as the bridge reaches it (iop_glue.cpp)
extern u8* g_ps2chip_iop_ram;

// An IOP-side register write, carried out on the EE thread after the accesses made before it (iop_glue.cpp)
void ps2chip_queue_iop_write(u32 iop_addr, u32 value);

// An IOP-side register read: waits for the EE thread to carry it out after the accesses made before it
// (iop_glue.cpp)
u32 ps2chip_iop_read32(u32 iop_addr);

// The EE thread waits until a time, carrying out the IOP side's register accesses meanwhile (iop_glue.cpp)
void ps2chip_ee_wait_until(std::chrono::steady_clock::time_point until);

// The EE thread leaves the EE's state alone for a while (the GS's work at the vertical blank): the IOP side's
// register accesses are carried out meanwhile on the threads that make them (iop_glue.cpp)
void ps2chip_ee_away_begin();
void ps2chip_ee_away_end();

// The EE thread waits while the EE is ahead of the console's clock (ps2_chip.cpp)
void ps2chip_ee_pace();

// Whether the EE thread is running (ps2_chip.cpp)
bool ps2chip_ee_running();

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

// The GS's own thread (gs_glue.cpp): a GIF packet, the vertical blank (the GS takes the privileged registers as they
// are then), a reset, and waiting until it has carried out everything given
void ps2chip_gs_transfer(const u8* mem, u32 qwc);
void ps2chip_gs_vsync(bool registers_written);
void ps2chip_gs_reset(bool hardware_reset);
void ps2chip_gs_wait();
// The VU1 thread's next XGKICK packet, and a path's buffer space given back (PCSX2's Gif_AddBlankGSPacket)
void ps2chip_gs_vu1_packet();
void ps2chip_gs_blank(u32 size, u32 path);

// On the GS thread (host_stubs.cpp): the VU1 thread's next XGKICK packet goes to the GS once VU1 has made it, and a
// path's buffer space given back is read
void ps2chip_gif_vu1_packet_to_gs();
void ps2chip_gif_blank_read(u32 size, u32 path);
void ps2chip_gs_field(const u32* pixels, int width, int lines, int pitch, int x0, int y0, u32 background, u32 field, u32 standard, u32 interlaced);
