// SPDX-License-Identifier: GPL-3.0+
//
// ps2_chip.dll: the Emotion Engine and Graphics Synthesizer of PCSX2 as the silicon of the CECHA01's PS2 hardware,
// behind the C interface of include/ps2_chip.h.

#include "Common.h"
#include "R5900.h"
#include "R3000A.h"
#include "VUmicro.h"
#include "Memory.h"
#include "Hw.h"
#include "Config.h"
#include "IopMem.h"

#include "ps2_chip.h"
#include "ps2_chip_internal.h"

#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <thread>

struct ps2_chip
{
	ps2_chip_host host{};
	std::thread ee_thread;
	std::atomic<bool> stop{false};
	std::chrono::steady_clock::time_point next_vsync{};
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

bool ps2chip_stop_requested()
{
	return s_chip && s_chip->stop.load();
}

void ps2chip_vsync()
{
	if (!s_chip)
		return;

	s_chip->frames++;

	if (s_chip->frames % 60 == 0)
	{
		char text[128];
		std::snprintf(text, sizeof(text), "ps2_chip: %llu frames, EE pc 0x%08x", static_cast<unsigned long long>(s_chip->frames), cpuRegs.pc);
		ps2chip_log(1, text);
	}

	// The EE runs no faster than the console: one frame every 1/59.94 s
	const auto now = std::chrono::steady_clock::now();
	const auto frame = std::chrono::microseconds(16683);

	if (s_chip->next_vsync.time_since_epoch().count() == 0 || now - s_chip->next_vsync > std::chrono::milliseconds(100))
		s_chip->next_vsync = now;

	s_chip->next_vsync += frame;

	if (s_chip->next_vsync > now)
		std::this_thread::sleep_until(s_chip->next_vsync);

	if (s_chip->stop)
		Cpu->ExitExecution();
}

// The BIOS ps2_emu placed in the boot ROM the bridge exposes (PCSX2's BiosTools.cpp loads it from a file)
void CopyBIOSToMemory()
{
	if (s_chip && s_chip->host.rom)
		std::memcpy(eeMem->ROM, s_chip->host.rom, sizeof(eeMem->ROM));
}

static void configure()
{
	// Interpreters only, no threads of PCSX2's own: the host decides where the core runs
	EmuConfig.Cpu.Recompiler.EnableEE = false;
	EmuConfig.Cpu.Recompiler.EnableIOP = false;
	EmuConfig.Cpu.Recompiler.EnableVU0 = false;
	EmuConfig.Cpu.Recompiler.EnableVU1 = false;
	EmuConfig.Cpu.Recompiler.EnableFastmem = false;
	EmuConfig.Speedhacks.vuThread = false;
	EmuConfig.EnableFastBoot = false;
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

		configure();

		if (!SysMemory::Allocate())
		{
			ps2chip_log(3, "ps2_chip: failed to allocate the PS2's memory");
			delete s_chip;
			s_chip = nullptr;
			return nullptr;
		}

		Cpu = &intCpu;
		CpuVU0 = &CpuIntVU0;
		CpuVU1 = &CpuIntVU1;
		return s_chip;
	}

	PS2_CHIP_API void ps2_chip_destroy(ps2_chip* chip)
	{
		if (!chip)
			return;

		chip->stop = true;

		if (chip->ee_thread.joinable())
			chip->ee_thread.join();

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

		chip->stop = false;
		chip->frames = 0;

		SysMemory::Reset();
		cpuReset();
		hwReset();
		Cpu->Reset();
		psxCpu->Reset();
		CpuVU0->Reset();
		CpuVU1->Reset();

		ps2chip_log(1, "ps2_chip: EE reset, starting at the boot ROM");

		chip->ee_thread = std::thread([chip]()
		{
			while (!chip->stop)
				Cpu->Execute();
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
