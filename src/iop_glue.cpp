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
#include <atomic>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <mutex>
#include <thread>
#include <vector>

u8* g_ps2chip_iop_ram = nullptr;

IopVM_MemoryAllocMess* iopMem = nullptr;
alignas(__pagealignsize) u8 iopHw[Ps2MemSize::IopHardware];
uptr* psxMemWLUT = nullptr;
const uptr* psxMemRLUT = nullptr;

psxRegisters psxRegs;
bool iopEventAction = false;
u32 PSXCLK = 36864000;

// -----------------------------------------------------------------------------------------------------------------
// Register accesses from the IOP side (the bridge), carried out on the EE thread where PCSX2 would run its IOP
//
// The IOP side is another thread (ps2_emu's, through the bridge). Its accesses are carried out in the order they
// were made: a read waits for the EE thread to reach it, so that it sees every write made before it, as a
// register of the hardware does. When reads were answered at once, with writes still waiting, ps2_emu now and
// then handled one end of a SIF0 transfer twice and started the channel again from the TADR the last chain had
// left, and the EE got packets of zeroes.
//
// While the EE thread waits for the host's clock (ps2chip_ee_pace), between two of its event tests, the core's
// state is not in use: the IOP side's thread then carries its accesses out itself, at once, instead of waking the
// EE thread and waiting to be woken in turn, and the EE thread goes on only once they are done. Each access of the
// IOP side is a message to an SPU program and back already; two more thread wake-ups for each made an IOP RPC
// exchange take about half a millisecond of host time, and a game that asks an IOP RPC server again as soon as it
// answers (Persona 3 FES and sdrdrv) then kept the IOP's higher-priority server thread busy for good, while the
// lower-priority threads the game waits for did not run.

namespace
{
	struct iop_access
	{
		u32 addr;
		u32 value;
		u32* result; // a read: where its value goes
		bool* done;
	};

	std::mutex s_iop_mutex;
	std::condition_variable s_iop_request; // an access is waiting for the EE thread
	std::condition_variable s_iop_reply; // a read was carried out
	std::deque<iop_access> s_iop_accesses;
	bool s_iop_applying = false;

	// The EE thread waits in ps2chip_ee_wait_until or is away from the EE's state (ps2chip_ee_away_begin): the
	// IOP side carries its accesses out itself meanwhile
	bool s_ee_waiting = false;
	// The IOP side carried an access out while the EE thread waited: the EE goes on to answer it
	bool s_ee_woken = false;

	// How many accesses are queued: the EE thread looks at it at every event test (millions of times a second)
	// and takes the lock only when there is something to do
	std::atomic<u32> s_iop_queued{0};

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

// What a register reads as, on the EE thread
static u32 iop_read32(u32 iop_addr)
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

// Carry out the accesses the IOP side made, in their order. With lock held; it is released around each access.
static void apply_iop_accesses(std::unique_lock<std::mutex>& lock)
{
	if (s_iop_applying)
		return;

	s_iop_applying = true;

	while (!s_iop_accesses.empty())
	{
		const iop_access access = s_iop_accesses.front();
		s_iop_accesses.pop_front();
		s_iop_queued--;
		lock.unlock();

		u32 value = 0;

		if (access.result)
			value = iop_read32(access.addr);
		else if ((access.addr >> 16) == 0x1d00)
			sif_write32_from_iop(access.addr, access.value);
		else
			dma_write32_from_iop(access.addr, access.value);

		lock.lock();

		if (access.result)
			*access.result = value;

		if (access.done)
		{
			*access.done = true;
			s_iop_reply.notify_all();
		}
	}

	s_iop_applying = false;

	// A waiting EE thread goes on once no access is being carried out
	s_iop_reply.notify_all();
}

// The IOP side's thread carries the queued accesses out itself while the EE thread waits. With lock held.
static void apply_iop_accesses_while_ee_waits(std::unique_lock<std::mutex>& lock)
{
	if (!s_ee_waiting)
		return;

	apply_iop_accesses(lock);
	s_ee_woken = true;
}

void ps2chip_queue_iop_write(u32 iop_addr, u32 value)
{
	// A start of SIF0 (DMA9 CHCR) returns once the core has carried it out. On the console the EE+GS chip's DMA
	// reads the IOP's RAM as soon as the channel starts, and ps2_emu's IOP fills the buffer it has just handed to
	// SIF0 with the next data right after this store (mcserv reads a file into one 0x2000 buffer at 0x86a00). The
	// store queued and carried out later, when the EE thread reached its next event test (up to milliseconds when
	// it was busy), let the next data overwrite the start of the buffer first: GTA San Andreas then found its save
	// damaged ("Load Failed") when the card was assigned in game.
	// APPROXIMATION: the core moves at once what the channel can move at that moment; the console's DMA takes the
	// time of the bus, which has not been measured.
	if (iop_addr == 0x1f801528 && (value & 0x01000000))
	{
		bool done = false;
		std::unique_lock lock(s_iop_mutex);
		s_iop_accesses.push_back({iop_addr, value, nullptr, &done});
		s_iop_queued++;
		apply_iop_accesses_while_ee_waits(lock);
		s_iop_request.notify_one();

		while (!done)
		{
			if (s_iop_reply.wait_for(lock, std::chrono::milliseconds(1), [&] { return done; }))
				break;

			if (!ps2chip_ee_running())
				apply_iop_accesses(lock);
			else
				apply_iop_accesses_while_ee_waits(lock);
		}

		return;
	}

	{
		std::unique_lock lock(s_iop_mutex);
		s_iop_accesses.push_back({iop_addr, value, nullptr, nullptr});
		s_iop_queued++;
		apply_iop_accesses_while_ee_waits(lock);
	}

	s_iop_request.notify_one();
}

u32 ps2chip_iop_read32(u32 iop_addr)
{
	u32 result = 0;
	bool done = false;

	std::unique_lock lock(s_iop_mutex);
	s_iop_accesses.push_back({iop_addr, 0, &result, &done});
	s_iop_queued++;
	apply_iop_accesses_while_ee_waits(lock);
	s_iop_request.notify_one();

	while (!done)
	{
		if (s_iop_reply.wait_for(lock, std::chrono::milliseconds(1), [&] { return done; }))
			break;

		// Without an EE thread nothing else touches the core: the accesses are carried out here
		if (!ps2chip_ee_running())
			apply_iop_accesses(lock);
		else
			apply_iop_accesses_while_ee_waits(lock);
	}

	return result;
}

void ps2chip_ee_away_begin()
{
	std::unique_lock lock(s_iop_mutex);

	if (!s_iop_accesses.empty() && !s_iop_applying)
		apply_iop_accesses(lock);

	s_ee_waiting = true;
}

void ps2chip_ee_away_end()
{
	std::unique_lock lock(s_iop_mutex);

	// The IOP side may be carrying accesses out: the EE goes on once they are done
	s_iop_reply.wait(lock, [] { return !s_iop_applying; });
	s_ee_waiting = false;
}

void ps2chip_ee_wait_until(std::chrono::steady_clock::time_point until)
{
	std::unique_lock lock(s_iop_mutex);
	s_ee_waiting = true;
	s_ee_woken = false;

	while (std::chrono::steady_clock::now() < until)
	{
		if (!s_iop_accesses.empty() && !s_iop_applying)
		{
			apply_iop_accesses(lock);
			break;
		}
		else if (s_ee_woken)
			break;
		else
			s_iop_request.wait_until(lock, until);
	}

	// The IOP side may be carrying accesses out: the EE goes on once they are done
	s_iop_reply.wait(lock, [] { return !s_iop_applying; });
	s_ee_waiting = false;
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

// PCSX2's iopWaitCycles (R3000A.cpp): with no event pending the IOP is looked at again after that many of its
// cycles, as many EE cycles as eeWaitCycles. The EE's event test converts the distance to EE cycles in an int, so a
// larger one overflows there and the EE takes an event test every 48 cycles.
static constexpr u32 iopWaitCycles = 384;

void iopEventTest()
{
	psxRegs.iopNextEventCycle = psxRegs.cycle + iopWaitCycles;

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
	if (s_iop_queued.load(std::memory_order_acquire))
	{
		std::unique_lock lock(s_iop_mutex);
		apply_iop_accesses(lock);
	}

	ps2chip_ee_pace();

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
