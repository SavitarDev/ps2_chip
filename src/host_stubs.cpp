// SPDX-License-Identifier: GPL-3.0+
//
// What PCSX2's EE+GS code expects of the rest of PCSX2 (its frontend, its IOP-side devices, its threads), answered
// for ps2_chip: the IOP and its devices are ps2_emu's, the host is RPCS3.

#include "Common.h"
#include "Config.h"
#include "Host.h"
#include "VMManager.h"
#include "MTGS.h"
#include "GS.h"
#include "Gif_Unit.h"
#include "MTVU.h"
#include <thread>
#include "Vif.h"
#include "Vif_Dynarec.h"
#include "CDVD/CDVD.h"
#include "SIO/Sio.h"
#include "SIO/Pad/Pad.h"
#include "SIO/Memcard/MemoryCardFile.h"
#include "USB/USB.h"
#include "SPU2/spu2.h"
#include "DEV9/DEV9.h"
#include "ps2/pgif.h"
#include "ps2/BiosTools.h"
#include "Host/AudioStream.h"
#include "SaveState.h"
#include "common/CrashHandler.h"
#include "DebugTools/BiosDebugData.h"

#include "ps2_chip_internal.h"

#include "cpuinfo.h"

#include <cstdarg>
#include <cstdio>

// -----------------------------------------------------------------------------------------------------------------
// VMManager: the virtual machine is the host's

namespace VMManager
{
	void SetPaused(bool) {}

	namespace Internal
	{
		bool HasBootedELF() { return true; }
		bool IsFastBootInProgress() { return false; }
		bool IsExecutionInterrupted() { return ps2chip_stop_requested(); }
		u32 GetCurrentELFEntryPoint() { return 0; }
		std::string GetCurrentRegion() { return {}; }
		const std::string& GetELFOverride()
		{
			static const std::string none;
			return none;
		}
		void DisableFastBoot() {}
		void ELFLoadingOnCPUThread(std::string) {}
		void EntryPointCompilingOnCPUThread() {}
		void FrameRateChanged() {}
		void PollInputOnCPUThread() {}
		void Throttle(bool) {}
		void VSyncOnCPUThread() { ps2chip_vsync(); }
	}
}

// -----------------------------------------------------------------------------------------------------------------
// Host

namespace Host
{
	const char* TranslateToCString(const std::string_view, const std::string_view msg)
	{
		static thread_local std::string s;
		s.assign(msg);
		return s.c_str();
	}

	void ReportErrorAsync(const std::string_view title, const std::string_view message)
	{
		const std::string text = std::string(title) + ": " + std::string(message);
		ps2chip_log(3, text.c_str());
	}
}

void CrashHandler::WriteDumpForCaller() {}

// -----------------------------------------------------------------------------------------------------------------
// The BIOS (BiosTools.cpp): ps2_emu provides it, nothing is read from files here (CopyBIOSToMemory is in
// ps2_chip.cpp)

u32 BiosVersion;
u32 BiosChecksum;
u32 BiosRegion;
ConfigParam configParams1;
Config2Param configParams2;
bool ParamsRead;
bool NoOSD;
bool AllowParams1;
bool AllowParams2;
BiosDebugInformation CurrentBiosInformation;

void ReadOSDConfigParames()
{
	ParamsRead = true;
}

// -----------------------------------------------------------------------------------------------------------------
// The GS. MTGS is PCSX2's GS thread; here the GS has a thread of its own as well (gs_glue.cpp)

namespace MTGS
{
	void WaitGS(bool, bool, bool)
	{
		ps2chip_gs_wait();
	}

	void ResetGS(bool hardware_reset)
	{
		ps2chip_gs_reset(hardware_reset);
	}

	// The GS takes the privileged registers as the EE has written them; CSR's FIELD bit picks the field
	void PostVsyncStart(bool registers_written)
	{
		ps2chip_gs_vsync(registers_written);
	}

	// A transfer out of the GS reads its memory once it has drawn everything given before
	void InitAndReadFIFO(u8* mem, u32 qwc)
	{
		ps2chip_gs_wait();
		GSInitAndReadFIFO(mem, qwc);
	}

	void SetSoftwareRendering(bool, GSInterlaceMode, bool) {}
}

// The VU1 thread's XGKICK packets take their place in the GS thread's queue when the GIF arbitrates path 1
void Gif_AddGSPacketMTVU(GS_Packet&, GIF_PATH)
{
	ps2chip_gs_vu1_packet();
}

// A complete GIF packet goes to the GS thread's queue, which keeps a copy: the path's buffer is the EE's again
void Gif_AddCompletedGSPacket(GS_Packet& gsPack, GIF_PATH path)
{
	ps2chip_gs_transfer((u8*)&gifUnit.gifPath[path].buffer[gsPack.offset], gsPack.size / 16);
}

// As PCSX2's MTGS: the VU1 thread signals each XGKICK it finished; the packet stays in path 1's buffer until the GS
// has read it
void ps2chip_gif_vu1_packet_to_gs()
{
	vu1Thread.semaXGkick.Wait();
	Gif_Path& path = gifUnit.gifPath[GIF_PATH_1];
	const GS_Packet packet = path.GetGSPacketMTVU();

	if (packet.size)
		GSgifTransfer(reinterpret_cast<u8*>(&path.buffer[packet.offset]), packet.size / 16);

	path.readAmount.fetch_sub(packet.size + packet.readAmount, std::memory_order_acq_rel);
	path.PopGSPacketMTVU();
}

void ps2chip_gif_blank_read(u32 size, u32 path)
{
	gifUnit.gifPath[path].readAmount.fetch_sub(size, std::memory_order_acq_rel);
}

void Gif_AddBlankGSPacket(u32 size, GIF_PATH path)
{
	gifUnit.gifPath[path].readAmount.fetch_add(size);
	ps2chip_gs_blank(size, path);
}

// A path waits for the GS to read its buffer (PCSX2's MTGS::WaitGS). The VU1 thread waits only until the GS has taken
// one more of its packets, as PCSX2's weak wait does: the GS may be waiting for the VU1 thread's next XGKICK.
void Gif_MTGS_Wait(bool isMTVU)
{
	Gif_Path& path = gifUnit.gifPath[GIF_PATH_1];

	if (!isMTVU)
	{
		ps2chip_gs_wait();
		return;
	}

	if (const u32 pending = path.GetPendingGSPackets())
	{
		while (path.GetPendingGSPackets() == pending)
			std::this_thread::yield();
	}
}

// -----------------------------------------------------------------------------------------------------------------
// What the EE recompiler shares with PCSX2's IOP recompiler, which is not built (ps2_emu's IOP is the IOP): its
// constant-register tracking, never set here

u32 g_psxConstRegs[32];
u32 g_psxHasConstReg;
u32 g_psxFlushedConstReg;

// Game patches (PCSX2's pnach and GameDB patches) are not applied: the EE runs what the disc has
namespace Patch
{
	void ApplyDynamicPatches(u32) {}
}

// -----------------------------------------------------------------------------------------------------------------
// IOP-side devices: ps2_emu's

cdvdStruct cdvd;

void cdvdGetDiscInfo(std::string* out_serial, std::string* out_elf_path, std::string* out_version, std::string* out_region, u32* out_crc,
	CDVDDiscType* out_disc_type)
{
	if (out_serial) out_serial->clear();
	if (out_elf_path) out_elf_path->clear();
	if (out_version) out_version->clear();
	if (out_region) out_region->clear();
	if (out_crc) *out_crc = 0;
	if (out_disc_type) *out_disc_type = CDVDDiscType::Other;
}

void setPs1CDVDSpeed(int) {}

namespace AutoEject
{
	void CountDownTicks() {}
}

namespace MemcardBusy
{
	void Decrement() {}
}

uint FileMcd_GetMtapPort(uint slot) { return slot & 1; }
uint FileMcd_GetMtapSlot(uint slot) { return slot >> 1; }
bool FileMcd_IsMultitapSlot(uint) { return false; }
std::string FileMcd_GetDefaultName(uint) { return {}; }

void USBreset() {}

namespace USB
{
	s32 DeviceTypeNameToIndex(const std::string_view) { return 0; }
	const char* DeviceTypeIndexToName(s32) { return "None"; }
	std::string GetConfigSection(int port) { return "USB" + std::to_string(port + 1); }
}

namespace Pad
{
	Pad::ControllerType GetDefaultPadType(u32) { return Pad::ControllerType::NotConnected; }
	const ControllerInfo* GetControllerInfo(Pad::ControllerType) { return nullptr; }
	const ControllerInfo* GetControllerInfoByName(const std::string_view) { return nullptr; }
	std::string GetConfigSection(u32 pad_index) { return "Pad" + std::to_string(pad_index + 1); }
}

namespace SPU2
{
	void Reset(bool) {}
}

void SPU2write(u32, u16) {}
u16 SPU2read(u32) { return 0; }

u8 DEV9read8(u32) { return 0; }
u16 DEV9read16(u32) { return 0; }
u32 DEV9read32(u32) { return 0; }
void DEV9write8(u32, u8) {}
void DEV9write16(u32, u16) {}
void DEV9write32(u32, u32) {}

// The PS1 GPU interface (PS1 mode only)
void pgifInit() {}
void PGIFw(int, u32) {}
u32 PGIFr(int) { return 0; }
void PGIFwQword(u32, void* p) {}
void PGIFrQword(u32, void* p) { std::memset(p, 0, 16); }

// -----------------------------------------------------------------------------------------------------------------
// Configuration pieces PCSX2's settings code references

std::optional<AudioBackend> AudioStream::ParseBackendName(const char*) { return std::nullopt; }
const char* AudioStream::GetBackendName(AudioBackend) { return "Null"; }
void AudioStreamParameters::LoadSave(SettingsWrapper&, const char*) {}

bool SaveStateBase::FreezeTag(const char*) { return true; }

// -----------------------------------------------------------------------------------------------------------------
// cpuinfo (PCSX2 uses it for the software renderer's thread placement)

extern "C"
{
	uint32_t cpuinfo_get_processors_count(void) { return 1; }
	uint32_t cpuinfo_get_clusters_count(void) { return 0; }
	const struct cpuinfo_cluster* cpuinfo_get_clusters(void) { return nullptr; }
	const struct cpuinfo_package* cpuinfo_get_package(uint32_t) { return nullptr; }
}

// -----------------------------------------------------------------------------------------------------------------
// The debugger's views of the IOP and of the BIOS's threads: there is no IOP here

#include "DebugTools/MipsStackWalk.h"
#include "IopMem.h"

bool iopMemSafeReadBytes(u32, void* dst, u32 size) { std::memset(dst, 0, size); return false; }
bool iopMemSafeWriteBytes(u32, const void*, u32) { return false; }
int iopMemSafeCmpBytes(u32, const void*, u32) { return -1; }
int psxIsMemcheckNeeded(u32) { return 0; }

std::vector<std::unique_ptr<BiosThread>> getEEThreads() { return {}; }
std::vector<std::unique_ptr<BiosThread>> getIOPThreads() { return {}; }
std::vector<IopMod> getIOPModules() { return {}; }

namespace MipsStackWalk
{
	std::vector<StackFrame> Walk(DebugInterface*, u32, u32, u32, u32) { return {}; }
}

namespace VMManager
{
	bool HasValidVM() { return true; }
	VMState GetState() { return VMState::Running; }
}

// The debugger's symbol importer is not built; only its object is
#include "DebugTools/SymbolImporter.h"

SymbolImporter::SymbolImporter(SymbolGuardian& guardian)
	: m_guardian(guardian)
{
}

SymbolImporter R5900SymbolImporter(R5900SymbolGuardian);

extern "C"
{
	struct cpuinfo_x86_isa cpuinfo_isa = {};
	bool cpuinfo_initialize(void) { return false; }
	const struct cpuinfo_core* cpuinfo_get_core(uint32_t) { return nullptr; }
	const struct cpuinfo_uarch_info* cpuinfo_get_uarch(uint32_t) { return nullptr; }
	uint32_t cpuinfo_get_cores_count(void) { return 0; }
	uint32_t cpuinfo_get_uarchs_count(void) { return 0; }
}
