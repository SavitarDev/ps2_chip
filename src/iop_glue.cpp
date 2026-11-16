// SPDX-License-Identifier: GPL-3.0+
//
// The IOP side of the PlayStation 2, as the EE+GS core sees it on the CECHA01: there is no IOP here. ps2_emu.self
// emulates the IOP in software on the PPE and reaches the EE through the PS2 bridge, which carries:
// - the IOP's RAM (the bridge masters ps2_emu's copy of it, g_ps2chip_iop_ram);
// - the IOP-side registers of the SIF (0x1d000000) and of DMA channels 9 and 10 (0x1f801520, 0x1f801530);
// - the interrupts the EE side gives the IOP (SIF DMA done, SBUS, vertical blank start and end).
//
// The functions PCSX2's EE code calls on its IOP are implemented here on top of that. The IOP "CPU" only keeps the
// IOP's clock running, so that the SIF's IOP-side completion events (PSX_INT) fire as in PCSX2.

#include "Common.h"
#include "R3000A.h"
#include "IopMem.h"
#include "IopHw.h"
#include "IopDma.h"
#include "Hw.h"
#include "Sif.h"
#include "common/AlignedMalloc.h"

#include "ps2_chip_internal.h"

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <mutex>
#include <thread>
#include <vector>

u8* g_ps2chip_iop_ram = nullptr;

// PROOF OF CONCEPT: a minimum time between the IOP starting a SIF0 transfer (its reply to the EE) and the IOP being
// told of the next SIF1 transfer (a new command from the EE). ps2_emu's software IOP needs about 0.5 ms of host time
// per SIF exchange (its hardware accesses are messages to an SPE) while the EE runs at full speed; a game that polls
// an IOP RPC server in a loop (Persona 3 FES asks sdrdrv, RPC 0x90f0, ~1800 times a second) then keeps the
// high-priority server thread busy for good, and the IOP's lower-priority threads (libsd's 240 Hz tick, ADX
// streaming), which the game waits for, never run. On the console the IOP is idle again long before the next
// command comes. The EE thread waits out the rest of the gap.
static std::chrono::steady_clock::time_point s_sif0_started;

static void wait_sif1_gap()
{
	constexpr long long s_gap_us = 500;

	const auto until = s_sif0_started + std::chrono::microseconds(s_gap_us);

	while (std::chrono::steady_clock::now() < until)
		std::this_thread::sleep_until(until);
}

IopVM_MemoryAllocMess* iopMem = nullptr;
alignas(__pagealignsize) u8 iopHw[Ps2MemSize::IopHardware];
uptr* psxMemWLUT = nullptr;
const uptr* psxMemRLUT = nullptr;

psxRegisters psxRegs;
bool iopEventAction = false;
u32 PSXCLK = 36864000;

// -----------------------------------------------------------------------------------------------------------------
// Writes from the IOP side (the bridge), applied on the EE thread where PCSX2 would run its IOP

namespace
{
	struct pending_iop_write
	{
		u32 addr;
		u32 value;
	};

	std::mutex s_iop_writes_mutex;
	std::vector<pending_iop_write> s_iop_writes;

	// The IOP-side SIF registers (PCSX2's iopMemWrite32 for 0x1d000000)
	void sif_write32_from_iop(u32 mem, u32 value)
	{
		switch (mem & 0x8f0)
		{
		case 0x00: // EE write path (EE/IOP readable): read-only for the IOP
			return;
		case 0x10: // IOP write path
			psHu32(SBUS_F210) = value;
			return;
		case 0x20: // bits cleared when written from the IOP
			psHu32(SBUS_F220) &= ~value;
			return;
		case 0x30: // bits set when written from the IOP
			psHu32(SBUS_F230) |= value;
			return;
		case 0x40: // control
		{
			const u32 temp = value & 0xf0;

			if (value & 0x20 || value & 0x80)
			{
				psHu32(SBUS_F240) &= ~0xf000;
				psHu32(SBUS_F240) |= 0x2000;
			}

			if (psHu32(SBUS_F240) & temp)
				psHu32(SBUS_F240) &= ~temp;
			else
				psHu32(SBUS_F240) |= temp;
			return;
		}
		case 0x60:
			psHu32(SBUS_F260) = 0;
			return;
		default:
			psxSu32(mem) = value;
			return;
		}
	}

	u32 dicr_write(u32 old, u32 value)
	{
		// PCSX2's IopHwWrite32 for DICR (0x1f8010f4) and DICR2 (0x1f801574): flags written 1 are acknowledged
		u32 newtmp = (old & 0xff000000) | (value & 0xffffff);
		newtmp &= ~(value & 0x7f000000);

		if (((newtmp >> 15) & 1) || (((newtmp >> 23) & 1) && (((newtmp & 0x7f000000) >> 8) & (newtmp & 0x7f0000))))
			newtmp |= 0x80000000;
		else
			newtmp &= ~0x80000000;

		return newtmp;
	}

	// The IOP-side DMA registers of channels 9 (SIF0) and 10 (SIF1) and the DMA controllers' control
	void dma_write32_from_iop(u32 mem, u32 value)
	{
		switch (mem & 0xffff)
		{
		case 0x1528: // DMA9 CHCR: SIF0, IOP to EE (PCSX2's psxDma9)
			psxHu32(mem) = value;
			if (value & 0x01000000)
			{
				s_sif0_started = std::chrono::steady_clock::now();
				sif0.iop.busy = true;
				sif0.iop.end = false;
				SIF0Dma();
			}
			return;
		case 0x1538: // DMA10 CHCR: SIF1, EE to IOP (PCSX2's psxDma10)
			psxHu32(mem) = value;
			if (value & 0x01000000)
			{
				sif1.iop.busy = true;
				sif1.iop.end = false;
				SIF1Dma();
			}
			return;
		case 0x1574:
			HW_DMA_ICR2 = dicr_write(HW_DMA_ICR2, value);
			return;
		case 0x10f4:
			HW_DMA_ICR = dicr_write(HW_DMA_ICR, value);
			return;
		case 0x1450: // ICFG: bit 1 interrupts the EE (SBUS), as in PCSX2's IopHwWrite32
			psxHu32(mem) = value;
			if (value & (1 << 1))
				hwIntcIrq(INTC_SBUS);
			return;
		default:
			psxHu32(mem) = value;
			return;
		}
	}
}

void ps2chip_queue_iop_write(u32 iop_addr, u32 value)
{
	std::lock_guard lock(s_iop_writes_mutex);
	s_iop_writes.push_back({iop_addr, value});
}

u32 ps2chip_iop_read32(u32 iop_addr)
{
	if ((iop_addr >> 16) == 0x1d00)
	{
		// PCSX2's iopMemRead32 for 0x1d000000
		switch (iop_addr & 0x8f0)
		{
		case 0x00: return psHu32(SBUS_F200);
		case 0x10: return psHu32(SBUS_F210);
		case 0x20: return psHu32(SBUS_F220);
		case 0x30: return psHu32(SBUS_F230);
		case 0x40: return psHu32(SBUS_F240) | 0xf0000002;
		case 0x60: return 0;
		default: return psxSu32(iop_addr);
		}
	}

	if (iop_addr == 0x1f801450)
	{
		// ICFG bit 31 is set on the PS2 hardware of a PS3: the BIOS's XPARAM2 module tests it (its 0x348 returns
		// ICFG & 0x80000000) and skips its whole job, which ends in the SIF register OSDSYS waits for, when clear
		return psxHu32(iop_addr) | 0x80000000;
	}

	return psxHu32(iop_addr);
}

// Apply the writes the IOP made since the last time
static void apply_iop_writes()
{
	std::vector<pending_iop_write> writes;

	{
		std::lock_guard lock(s_iop_writes_mutex);
		writes.swap(s_iop_writes);
	}

	for (const auto& w : writes)
	{
		if ((w.addr >> 16) == 0x1d00)
			sif_write32_from_iop(w.addr, w.value);
		else
			dma_write32_from_iop(w.addr, w.value);
	}
}

// -----------------------------------------------------------------------------------------------------------------
// IOP events (PCSX2's R3000A.cpp, the SIF ones only)

void psxSetNextBranch(u64 startCycle, s32 delta)
{
	if ((int)(psxRegs.iopNextEventCycle - startCycle) > delta)
		psxRegs.iopNextEventCycle = startCycle + delta;
}

void psxSetNextBranchDelta(s32 delta)
{
	psxSetNextBranch(psxRegs.cycle, delta);
}

static int psxTestCycle(u64 startCycle, s32 delta)
{
	return (int)(psxRegs.cycle - startCycle) >= delta;
}

int psxRemainingCycles(IopEventId n)
{
	if (psxRegs.interrupt & (1 << n))
		return ((psxRegs.cycle - psxRegs.sCycle[n]) + psxRegs.eCycle[n]);
	return 0;
}

void PSX_INT(IopEventId n, s32 ecycle)
{
	psxRegs.interrupt |= 1 << n;
	psxRegs.sCycle[n] = psxRegs.cycle;
	psxRegs.eCycle[n] = ecycle;

	psxSetNextBranchDelta(ecycle);
	const float mutiplier = static_cast<float>(PS2CLK) / static_cast<float>(PSXCLK);
	const s32 iopDelta = (psxRegs.iopNextEventCycle - psxRegs.cycle) * mutiplier;

	if (psxRegs.iopCycleEE < iopDelta)
		cpuSetNextEventDelta(iopDelta - psxRegs.iopCycleEE);
}

static void IopTestEvent(IopEventId n, void (*callback)())
{
	if (!(psxRegs.interrupt & (1 << n)))
		return;

	if (psxTestCycle(psxRegs.sCycle[n], psxRegs.eCycle[n]))
	{
		psxRegs.interrupt &= ~(1 << n);
		callback();
	}
	else
		psxSetNextBranch(psxRegs.sCycle[n], psxRegs.eCycle[n]);
}

void iopEventTest()
{
	psxRegs.iopNextEventCycle = psxRegs.cycle + 0x7fffffff;

	IopTestEvent(IopEvt_SIF0, sif0Interrupt);
	IopTestEvent(IopEvt_SIF1, sif1Interrupt);
	IopTestEvent(IopEvt_SIF2, sif2Interrupt);
}

// -----------------------------------------------------------------------------------------------------------------
// The IOP "CPU": the IOP's clock, and the IOP side's register writes

static void bridge_iop_reserve() {}
static void bridge_iop_shutdown() {}
static void bridge_iop_clear(u32, u32) {}

static void bridge_iop_reset()
{
	std::memset(&psxRegs, 0, sizeof(psxRegs));
	psxRegs.iopNextEventCycle = psxRegs.cycle + 4;
}

// Run the IOP for eeCycles EE cycles (8 EE cycles are one IOP cycle): returns the EE cycles left over
static s32 bridge_iop_execute(s32 eeCycles)
{
	apply_iop_writes();

	if (eeCycles > 0)
	{
		const u32 total = eeCycles + psxRegs.iopCycleEECarry;
		psxRegs.cycle += total / 8;
		psxRegs.iopCycleEECarry = total % 8;
	}

	if ((s64)(psxRegs.cycle - psxRegs.iopNextEventCycle) >= 0)
		iopEventTest();

	return 0;
}

R3000Acpu psxBridge = {bridge_iop_reserve, bridge_iop_reset, bridge_iop_execute, bridge_iop_clear, bridge_iop_shutdown};
R3000Acpu* psxCpu = &psxBridge;

void psxReset()
{
	bridge_iop_reset();
}

// -----------------------------------------------------------------------------------------------------------------
// Interrupts the EE side gives the IOP: they are the bridge's (I_STAT bit n)

void iopIntcIrq(uint irq)
{
	psxHu32(0x1070) |= 1 << irq;
	ps2chip_iop_interrupt(1u << irq);
}

void psxDmaInterrupt2(int n)
{
	if (n == 3)
	{
		// The IOP learns of the EE's command once the gap after its last reply has passed
		wait_sif1_gap();
	}

	// SIF0 and SIF1 DMA interrupts cannot be suppressed (PCSX2's IopHw.cpp)
	bool fire_interrupt = n == 2 || n == 3;

	if (n == 33)
	{
		for (int i = 0; i < 6; i++)
		{
			if (HW_DMA_ICR2 & (1 << (24 + i)))
			{
				if (HW_DMA_ICR2 & (1 << (16 + i)) || i == 2 || i == 3)
				{
					fire_interrupt = true;
					break;
				}
			}
		}
	}
	else if (HW_DMA_ICR2 & (1 << (16 + n)))
	{
		fire_interrupt = true;
	}

	if (fire_interrupt)
	{
		if (n != 33)
			HW_DMA_ICR2 |= (1 << (24 + n));

		if (HW_DMA_ICR2 & (1 << 23))
			HW_DMA_ICR2 |= 0x80000000;

		iopIntcIrq(3);
	}
}

void psxVBlankStart()
{
	iopIntcIrq(0);
}

void psxVBlankEnd()
{
	iopIntcIrq(11);
}

void psxHBlankStart() {}
void psxHBlankEnd() {}

// -----------------------------------------------------------------------------------------------------------------
// IOP memory as the EE reaches it (0x1c000000: the IOP's RAM; the IOP's hardware registers)

void iopMemAlloc()
{
	psxMemWLUT = (uptr*)_aligned_malloc(0x2000 * sizeof(uptr) * 2, 16);
	psxMemRLUT = psxMemWLUT + 0x2000;
	iopMem = reinterpret_cast<IopVM_MemoryAllocMess*>(SysMemory::GetIOPMem());
}

void iopMemRelease()
{
	_aligned_free(psxMemWLUT);
	psxMemWLUT = nullptr;
	psxMemRLUT = nullptr;
	iopMem = nullptr;
}

void iopMemReset()
{
	std::memset(psxMemWLUT, 0, 0x2000 * sizeof(uptr) * 2);
	std::memset(iopMem->P, 0, sizeof(iopMem->P));
	std::memset(iopMem->Sif, 0, sizeof(iopMem->Sif));
}

template <typename T>
static T iop_read(u32 mem)
{
	mem &= 0x1fffffff;

	if ((mem >> 16) == 0x1f80)
		return *reinterpret_cast<T*>(&iopHw[mem & 0xffff]);

	if ((mem >> 16) == 0x1d00)
		return static_cast<T>(ps2chip_iop_read32(mem & ~3) >> ((mem & 3) * 8));

	if (mem < 0x800000 && g_ps2chip_iop_ram)
		return *reinterpret_cast<T*>(iopPhysMem(mem));

	return 0;
}

template <typename T>
static void iop_write(u32 mem, T value)
{
	mem &= 0x1fffffff;

	if ((mem >> 16) == 0x1f80)
	{
		*reinterpret_cast<T*>(&iopHw[mem & 0xffff]) = value;
		return;
	}

	if (mem < 0x800000 && g_ps2chip_iop_ram)
		*reinterpret_cast<T*>(iopPhysMem(mem)) = value;
}

u8 iopMemRead8(u32 mem) { return iop_read<u8>(mem); }
u16 iopMemRead16(u32 mem) { return iop_read<u16>(mem); }
u32 iopMemRead32(u32 mem) { return iop_read<u32>(mem); }
void iopMemWrite8(u32 mem, u8 value) { iop_write(mem, value); }
void iopMemWrite16(u32 mem, u16 value) { iop_write(mem, value); }
void iopMemWrite32(u32 mem, u32 value) { iop_write(mem, value); }

u8 psxHw4Read8(u32) { return 0; }
void psxHw4Write8(u32, u8) {}

namespace IopMemory
{
	mem8_t iopHwRead8_Page1(u32 addr) { return psxHu8(addr); }
	mem8_t iopHwRead8_Page3(u32 addr) { return psxHu8(addr); }
	mem8_t iopHwRead8_Page8(u32 addr) { return psxHu8(addr); }
	mem8_t iopHwRead8_generic(u32 addr) { return psxHu8(addr); }
	mem16_t iopHwRead16_Page1(u32 addr) { return psxHu16(addr); }
	mem16_t iopHwRead16_Page3(u32 addr) { return psxHu16(addr); }
	mem16_t iopHwRead16_Page8(u32 addr) { return psxHu16(addr); }
	mem16_t iopHwRead16_generic(u32 addr) { return psxHu16(addr); }
	mem32_t iopHwRead32_Page1(u32 addr) { return psxHu32(addr); }
	mem32_t iopHwRead32_Page3(u32 addr) { return psxHu32(addr); }
	mem32_t iopHwRead32_Page8(u32 addr) { return psxHu32(addr); }
	mem32_t iopHwRead32_generic(u32 addr) { return psxHu32(addr); }
	void iopHwWrite8_Page1(u32 addr, mem8_t v) { psxHu8(addr) = v; }
	void iopHwWrite8_Page3(u32 addr, mem8_t v) { psxHu8(addr) = v; }
	void iopHwWrite8_Page8(u32 addr, mem8_t v) { psxHu8(addr) = v; }
	void iopHwWrite8_generic(u32 addr, mem8_t v) { psxHu8(addr) = v; }
	void iopHwWrite16_Page1(u32 addr, mem16_t v) { psxHu16(addr) = v; }
	void iopHwWrite16_Page3(u32 addr, mem16_t v) { psxHu16(addr) = v; }
	void iopHwWrite16_Page8(u32 addr, mem16_t v) { psxHu16(addr) = v; }
	void iopHwWrite16_generic(u32 addr, mem16_t v) { psxHu16(addr) = v; }
	void iopHwWrite32_Page1(u32 addr, mem32_t v) { psxHu32(addr) = v; }
	void iopHwWrite32_Page3(u32 addr, mem32_t v) { psxHu32(addr) = v; }
	void iopHwWrite32_Page8(u32 addr, mem32_t v) { psxHu32(addr) = v; }
	void iopHwWrite32_generic(u32 addr, mem32_t v) { psxHu32(addr) = v; }
}
