/* ps2_chip.h - the boundary between RPCS3's lv1 model and an EE+GS core.
 *
 * SPDX-License-Identifier: MIT
 *
 * The CECHA01 carries the PlayStation 2's Emotion Engine and Graphics Synthesizer (CXD2953AGB) behind a bridge
 * chip (CXD9208GP) on the south bridge's PCI bus. ps2_emu.self, running as an lv1 guest operating system,
 * emulates the I/O processor in software and talks to the EE through the bridge. This interface is the
 * EE+GS side: the host gives it the memory the bridge reaches (the IOP's RAM, the boot ROM), the bridge's
 * IOP-side registers (DMA channels 9 and 10, the SIF registers) and a way to raise the bridge's interrupts.
 */
#ifndef PS2_CHIP_H
#define PS2_CHIP_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#if defined(_WIN32) && defined(PS2_CHIP_BUILD)
#define PS2_CHIP_API __declspec(dllexport)
#elif defined(_WIN32)
#define PS2_CHIP_API __declspec(dllimport)
#else
#define PS2_CHIP_API
#endif

#define PS2_CHIP_INTERFACE_VERSION 6

typedef struct ps2_chip_host
{
	void* opaque;

	/* The IOP's 2 MB of RAM and the 4 MB boot ROM as the bridge reaches them in the host's memory. The ROM
	   holds the BIOS ps2_emu copied there from its own image. */
	uint8_t* iop_ram;
	const uint8_t* rom;

	/* An IOP interrupt the EE side causes: bits of the IOP's I_STAT (1 vertical blank start, 2 SBUS (SIF),
	   8 DMA, 0x800 vertical blank end). */
	void (*iop_interrupt)(void* opaque, uint32_t i_stat_bits);

	/* A line of the core's log. */
	void (*log)(void* opaque, int level, const char* message);

	/* A field of the GS's video signal, put out at the vertical blank that ends it: what the PCRTC sends for each
	   video clock (VCK) of each line of the field, the two read circuits merged, 32-bit RGBA. The values cover
	   `width` clocks from clock x0 of a line (counted as DISPLAY's DX counts them) and `lines` lines from line
	   y0 of the field (counted as DY counts them, halved on an interlaced signal); the rest of the field is the
	   background, 0x00BBGGRR. field is the field the vertical blank ends (0 the even lines, 1 the odd ones, as
	   PCSX2's GSvsync gives it, alternating on every interlaced signal, 1080i too, where PCSX2 holds CSR.FIELD
	   at 0); on a signal that is not interlaced both fields have the same lines. standard is
	   the signal's, one of PS2_CHIP_VIDEO_* (from SMODE1's CMOD and LC, as PCSX2's GetVideoMode tells them), and
	   interlaced is SMODE2.INT. */
	void (*field)(void* opaque, const uint32_t* rgba, uint32_t width, uint32_t lines, uint32_t pitch, uint32_t x0,
		uint32_t y0, uint32_t background, uint32_t field, uint32_t standard, uint32_t interlaced);

	/* How the EE (R5900), VU0 and VU1 run: 0 interpreter, 1 recompiler. */
	uint32_t ee_core;
	uint32_t vu0_core;
	uint32_t vu1_core;
} ps2_chip_host;

/* The standard of the GS's video signal (ps2_chip_host::field) */
enum
{
	PS2_CHIP_VIDEO_UNKNOWN = 0,
	PS2_CHIP_VIDEO_NTSC = 1,   /* CMOD 2: 480i, or 240p when not interlaced */
	PS2_CHIP_VIDEO_PAL = 2,    /* CMOD 3: 576i, or 288p when not interlaced */
	PS2_CHIP_VIDEO_480P = 3,   /* CMOD 0, LC 32, not interlaced */
	PS2_CHIP_VIDEO_720P = 4,   /* CMOD 0, LC 22, not interlaced */
	PS2_CHIP_VIDEO_1080I = 5,  /* CMOD 0, LC 22, interlaced */
	PS2_CHIP_VIDEO_VESA = 6    /* CMOD 0, other LC */
};

typedef struct ps2_chip ps2_chip;

PS2_CHIP_API uint32_t ps2_chip_interface_version(void);

PS2_CHIP_API ps2_chip* ps2_chip_create(const ps2_chip_host* host);
PS2_CHIP_API void ps2_chip_destroy(ps2_chip* chip);

/* Reset the EE+GS: the EE starts at the boot ROM's reset vector (0xbfc00000). */
PS2_CHIP_API void ps2_chip_reset(ps2_chip* chip);

/* Run the EE (and everything clocked with it) for about `cycles` EE cycles; returns the cycles run. */
PS2_CHIP_API uint64_t ps2_chip_run(ps2_chip* chip, uint64_t cycles);

/* The IOP side wrote one of its registers the bridge carries: the SIF's (0x1d000000..0x1d00007f) or DMA
   controller 1's and 2's (0x1f801080..0x1f8010ff, 0x1f801500..0x1f80157f). Applied before the EE runs on. */
PS2_CHIP_API void ps2_chip_iop_register_written(ps2_chip* chip, uint32_t iop_addr, uint32_t value);

/* The IOP side reads one of those registers. */
PS2_CHIP_API uint32_t ps2_chip_iop_register_read(ps2_chip* chip, uint32_t iop_addr);

/* Diagnostics: the EE's program counter. */
PS2_CHIP_API uint32_t ps2_chip_ee_pc(ps2_chip* chip);

#ifdef __cplusplus
}
#endif

#endif
