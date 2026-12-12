// SPDX-License-Identifier: GPL-3.0+
//
// ps2_chip.dll: the Emotion Engine and Graphics Synthesizer of PCSX2 as the silicon of the CECHA01's PS2 hardware,
// behind the C interface of include/ps2_chip.h.

#include "Common.h"
#include "R5900.h"
#include "R3000A.h"
#include "VUmicro.h"
#include "MTVU.h"
#include "Memory.h"
#include "Hw.h"
#include "Config.h"
#include "IopMem.h"
#include "IopHw.h"
#include "Sif.h"
#include "GS.h"
#include "DebugTools/Debug.h"
#include "Vif_Dynarec.h"
#include "GS/MultiISA.h"
#include "common/emitter/x86emitter.h"
#include "cpuinfo.h"

#include "ps2_chip.h"
#include "ps2_chip_internal.h"

#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <thread>
#include <vector>

struct ps2_chip
{
	ps2_chip_host host{};
	std::thread ee_thread;
	std::atomic<bool> ee_running{false};
	std::atomic<bool> stop{false};

	// The EE's clock against the host's (ps2chip_ee_pace): a host time and the EE cycle it stands for
	std::chrono::steady_clock::time_point pace_time{};
	u64 pace_cycle = 0;
	bool paced = false;
	u64 frames = 0;
};

static ps2_chip* s_chip = nullptr;

void ps2chip_iop_interrupt(u32 i_stat_bits)
{
	if (s_chip && s_chip->host.iop_interrupt)
		s_chip->host.iop_interrupt(s_chip->host.opaque, i_stat_bits);
}

void ps2chip_log(int level, const char* message)
{
	if (s_chip && s_chip->host.log)
		s_chip->host.log(s_chip->host.opaque, level, message);
}

bool ps2chip_ee_running()
{
	return s_chip && s_chip->ee_running;
}

bool ps2chip_stop_requested()
{
	return s_chip && s_chip->stop.load();
}

void ps2chip_vsync()
{
	if (!s_chip)
		return;

	s_chip->frames++;

	if (s_chip->stop)
		Cpu->ExitExecution();
}

void ps2chip_ee_pace()
{
	if (!s_chip)
		return;

	// The EE runs no faster than the console: its cycles at 294.912 MHz against the host's clock. It is held at
	// every event test, not only from one vertical blank to the next: the IOP side (ps2_emu) runs in real time,
	// and an EE that ran a frame's cycles at once and then slept would answer it a frame later. Ahead of the host
	// by more than a short slice, the EE thread waits until the host catches up or until the IOP side accesses a
	// register, which the EE then answers at once, as the console's would. Without the answer Persona 3 FES's EE and
	// IOP waited for each other about 17 s after the game started, on a black screen.
	constexpr auto slice = std::chrono::microseconds(250);
	const auto now = std::chrono::steady_clock::now();

	if (!s_chip->paced)
	{
		s_chip->pace_time = now;
		s_chip->pace_cycle = cpuRegs.cycle;
		s_chip->paced = true;
		return;
	}

	// The cycles' time in whole seconds and the rest: cycles * 10^9 alone overflows 64 bits after 62.5 s of the EE's
	// time (2^64 / 10^9 cycles), and the EE then seemed 62.5 s behind and its clock was taken again from the host's
	const u64 cycles = cpuRegs.cycle - s_chip->pace_cycle;
	const u64 ns = cycles / PS2CLK * 1'000'000'000 + cycles % PS2CLK * 1'000'000'000 / PS2CLK;
	const auto target = s_chip->pace_time + std::chrono::nanoseconds(ns);

	if (now - target > std::chrono::milliseconds(100))
	{
		// Far behind (a slow stretch of the host): the EE does not try to make it up
		s_chip->pace_time = now;
		s_chip->pace_cycle = cpuRegs.cycle;
		return;
	}

	if (target - now > slice)
		ps2chip_ee_wait_until(target);
}

void ps2chip_gs_field(const u32* pixels, int width, int lines, int pitch, int x0, int y0, u32 background, u32 field, u32 standard, u32 interlaced)
{
	if (!s_chip || !s_chip->host.field)
		return;

	// With both read circuits of the PCRTC off the field is all background
	if (!pixels)
	{
		width = lines = pitch = x0 = y0 = 0;
	}

	s_chip->host.field(s_chip->host.opaque, pixels, width, lines, pitch, x0, y0, background, field, standard, interlaced);
}

// The BIOS ps2_emu placed in the boot ROM the bridge exposes (PCSX2's BiosTools.cpp loads it from a file)
void CopyBIOSToMemory()
{
	if (s_chip && s_chip->host.rom)
		std::memcpy(eeMem->ROM, s_chip->host.rom, sizeof(eeMem->ROM));
}

static void configure(const ps2_chip_host& host)
{
	// The EE and the VUs as the host chose (interpreter or PCSX2's recompilers); no IOP of PCSX2's (ps2_emu's is the
	// IOP), no fastmem (the EE's memory is reached through the vtlb only) and no threads of PCSX2's own: the host
	// decides where the core runs
	EmuConfig.Cpu.Recompiler.EnableEE = host.ee_core != 0;
	EmuConfig.Cpu.Recompiler.EnableIOP = false;
	EmuConfig.Cpu.Recompiler.EnableVU0 = host.vu0_core != 0;
	EmuConfig.Cpu.Recompiler.EnableVU1 = host.vu1_core != 0;
	EmuConfig.Cpu.Recompiler.EnableFastmem = false;
	// VU1 on a thread of its own (PCSX2's MTVU, which needs its recompiler), as on the console VU1 runs beside the EE.
	// VU1 and the GS on the EE thread kept the EE 9 to 18 ms behind the host's clock in Grand Theft Auto: San Andreas,
	// whose traffic depends on a streaming step's time (ps2chip_ee_pace).
	EmuConfig.Speedhacks.vuThread = host.vu1_core != 0;
	EmuConfig.EnableFastBoot = false;
}

// PCSX2's VMManager::InitializeCPUProviders and UpdateCPUImplementations, without the IOP's
static void initialize_cpu_providers()
{
	cpuinfo_initialize();
	x86Emitter::use_avx = g_cpu.vectorISA >= ProcessorFeatures::VectorISA::AVX;

	recCpu.Reserve();
	CpuMicroVU0.Reserve();
	CpuMicroVU1.Reserve();
	VifUnpackSSE_Init();

	Cpu = EmuConfig.Cpu.Recompiler.EnableEE ? &recCpu : &intCpu;
	CpuVU0 = EmuConfig.Cpu.Recompiler.EnableVU0 ? static_cast<BaseVUmicroCPU*>(&CpuMicroVU0) : static_cast<BaseVUmicroCPU*>(&CpuIntVU0);
	CpuVU1 = EmuConfig.Cpu.Recompiler.EnableVU1 ? static_cast<BaseVUmicroCPU*>(&CpuMicroVU1) : static_cast<BaseVUmicroCPU*>(&CpuIntVU1);

	char text[128];
	std::snprintf(text, sizeof(text), "ps2_chip: EE %s, VU0 %s, VU1 %s", EmuConfig.Cpu.Recompiler.EnableEE ? "recompiler" : "interpreter",
		EmuConfig.Cpu.Recompiler.EnableVU0 ? "recompiler (microVU)" : "interpreter",
		EmuConfig.Cpu.Recompiler.EnableVU1 ? "recompiler (microVU)" : "interpreter");
	ps2chip_log(1, text);
}

static void shutdown_cpu_providers()
{
	dVifRelease(1);
	dVifRelease(0);
	CpuMicroVU1.Shutdown();
	CpuMicroVU0.Shutdown();
	recCpu.Shutdown();
}

extern "C"
{
	PS2_CHIP_API uint32_t ps2_chip_interface_version(void)
	{
		return PS2_CHIP_INTERFACE_VERSION;
	}

	PS2_CHIP_API ps2_chip* ps2_chip_create(const ps2_chip_host* host)
	{
		if (s_chip || !host || !host->iop_ram || !host->rom)
			return nullptr;

		s_chip = new ps2_chip;
		s_chip->host = *host;
		g_ps2chip_iop_ram = host->iop_ram;

		configure(*host);

		if (!SysMemory::Allocate())
		{
			ps2chip_log(3, "ps2_chip: failed to allocate the PS2's memory");
			delete s_chip;
			s_chip = nullptr;
			return nullptr;
		}

		initialize_cpu_providers();

		// The GS, software rendering into its local memory, on the registers the EE writes
		ps2chip_gs_open(PS2MEM_GS);
		return s_chip;
	}

	PS2_CHIP_API void ps2_chip_destroy(ps2_chip* chip)
	{
		if (!chip)
			return;

		chip->stop = true;

		if (chip->ee_thread.joinable())
			chip->ee_thread.join();

		// The GS renderer and its local memory go with the chip: the host may start a new one in the same process. The
		// GS thread may still wait for VU1's packets, so VU1 finishes first and stops last.
		vu1Thread.WaitVU();
		ps2chip_gs_close();
		vu1Thread.Close();

		shutdown_cpu_providers();
		SysMemory::Release();
		s_chip = nullptr;
		delete chip;
	}

	PS2_CHIP_API void ps2_chip_reset(ps2_chip* chip)
	{
		if (!chip)
			return;

		// Stop the EE, reset the machine as PCSX2's VMManager does, and start the EE at the reset vector
		chip->stop = true;

		if (chip->ee_thread.joinable())
			chip->ee_thread.join();

		vu1Thread.WaitVU();
		vu1Thread.Reset();
		ps2chip_gs_wait();

		chip->stop = false;
		chip->frames = 0;
		chip->paced = false;

		// PCSX2's VMManager::Reset clears the page tracking before the caches. The table outlives a destroyed chip: a chip
		// created after it in the same process (the next PS2 partition) would take the first one's protected pages for
		// its own and run stale blocks of the boot ROM's kernel code.
		mmap_ResetBlockTracking();
		SysMemory::Reset();
		cpuReset();
		hwReset();
		// PCSX2's VMManager::Internal::ClearCPUExecutionCaches
		Cpu->Reset();
		psxCpu->Reset();

		// mVU's VU0 needs to be properly initialized for macro mode even if it's not used for micro mode
		if (EmuConfig.Cpu.Recompiler.EnableEE && !EmuConfig.Cpu.Recompiler.EnableVU0)
			CpuMicroVU0.Reset();

		CpuVU0->Reset();
		CpuVU1->Reset();
		dVifReset(0);
		dVifReset(1);

		ps2chip_log(1, "ps2_chip: EE reset, starting at the boot ROM");

		chip->ee_running = true;
		chip->ee_thread = std::thread([chip]()
		{
			while (!chip->stop)
				Cpu->Execute();

			chip->ee_running = false;
		});
	}

	PS2_CHIP_API uint64_t ps2_chip_run(ps2_chip*, uint64_t cycles)
	{
		// The EE runs on its own thread, throttled to the console's frame rate
		return cycles;
	}

	PS2_CHIP_API void ps2_chip_iop_register_written(ps2_chip*, uint32_t iop_addr, uint32_t value)
	{
		ps2chip_queue_iop_write(iop_addr, value);
	}

	PS2_CHIP_API uint32_t ps2_chip_iop_register_read(ps2_chip*, uint32_t iop_addr)
	{
		return ps2chip_iop_read32(iop_addr);
	}

	PS2_CHIP_API uint32_t ps2_chip_ee_pc(ps2_chip*)
	{
		return cpuRegs.pc;
	}
}
