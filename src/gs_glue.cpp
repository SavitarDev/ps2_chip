// SPDX-License-Identifier: GPL-3.0+
//
// PCSX2's GS on the EE thread, without a render device: GSRendererSW draws into the GS's local memory, and at every
// vertical blank the buffer the PCRTC displays is read out of it and handed to the host. Takes the place of
// PCSX2's GS/GS.cpp (the GS entry points) and of GSRenderer.cpp (whose presentation needs a device); the
// functions kept are PCSX2's.

#include "GS/GS.h"
#include "GS/GSState.h"
#include "GS/GSPerfMon.h"
#include "GS/MultiISA.h"
#include "GS/Renderers/Common/GSRenderer.h"
#include "GS/Renderers/Common/GSDevice.h"
#include "GS/Renderers/SW/GSVertexSW.h"

#include "common/Timer.h"

#include "ps2_chip_internal.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <vector>

std::unique_ptr<GSRenderer> g_gs_renderer;
std::unique_ptr<GSDevice> g_gs_device;
Pcsx2Config::GSOptions GSConfig;

static GSRendererType s_renderer = GSRendererType::SW;

// -----------------------------------------------------------------------------------------------------------------
// GSRenderer, the parts that have nothing to present (PCSX2's GSRenderer.cpp)

GSRenderer::GSRenderer()
	: m_shader_time_start(Common::Timer::GetCurrentValue())
{
}

GSRenderer::~GSRenderer() = default;

void GSRenderer::Reset(bool hardware_reset)
{
	GSState::Reset(hardware_reset);
}

void GSRenderer::Destroy()
{
}

void GSRenderer::UpdateRenderFixes()
{
}

GSVector2i GSRenderer::GetInternalResolution()
{
	return m_real_size;
}

float GSRenderer::GetModXYOffset()
{
	return 0.0f;
}

GSTexture* GSRenderer::LookupPaletteSource(u32, u32, u32, GSVector2i&, float*, const GSVector2i&)
{
	return nullptr;
}

bool GSRenderer::IsIdleFrame() const
{
	return (m_last_draw_n == s_n && m_last_transfer_n == s_transfer_n);
}

void GSRenderer::VSync(u32 field, bool registers_written, bool idle_frame)
{
	m_last_draw_n = s_n;
	m_last_transfer_n = s_transfer_n;

	// The read circuits the PCRTC has enabled (PMODE.EN1/EN2); circuit 2 is preferred, as PCSX2's
	// GetOutput(-1) does
	const u8* pixels = nullptr;
	int width = 0;
	int height = 0;
	int pitch = 0;

	const bool en1 = m_regs->PMODE.EN1;
	const bool en2 = m_regs->PMODE.EN2;

	if ((en2 && ReadDisplay(1, pixels, width, height, pitch)) || (en1 && ReadDisplay(0, pixels, width, height, pitch)))
	{
		ps2chip_gs_frame(reinterpret_cast<const u32*>(pixels), width, height, pitch, field);
	}
	else
	{
		ps2chip_gs_frame(nullptr, 0, 0, 0, field);
	}

	g_perfmon.EndFrame(idle_frame);
}

// -----------------------------------------------------------------------------------------------------------------
// The GS entry points the EE side uses (PCSX2's GS/GS.cpp)

GSRendererType GSGetCurrentRenderer()
{
	return s_renderer;
}

bool GSIsHardwareRenderer()
{
	return false;
}

void ps2chip_gs_open(u8* basemem)
{
	GSConfig = EmuConfig.GS;
	GSVertexSW::InitStatic();

	// No rasterizer threads besides the EE's: the EE thread draws every primitive itself. PCSX2's extra threads
	// did not make a full-screen movie faster here, and the EE recompiler crashed twice in movies while they ran.
	g_gs_renderer = std::unique_ptr<GSRenderer>(MULTI_ISA_SELECT(makeGSRendererSW)(0));
	g_gs_renderer->SetRegsMem(basemem);
	g_gs_renderer->ResetPCRTC();
	g_gs_renderer->UpdateRenderFixes();
	g_perfmon.Reset();
}

void ps2chip_gs_close()
{
	if (g_gs_renderer)
	{
		g_gs_renderer->Destroy();
		g_gs_renderer.reset();
	}
}

void GSreset(bool hardware_reset)
{
	g_gs_renderer->Reset(hardware_reset);
}

void GSgifSoftReset(u32 mask)
{
	g_gs_renderer->SoftReset(mask);
}

void GSwriteCSR(u32 csr)
{
	g_gs_renderer->WriteCSR(csr);
}

void GSInitAndReadFIFO(u8* mem, u32 size)
{
	g_gs_renderer->InitReadFIFO(mem, size);
	g_gs_renderer->ReadFIFO(mem, size);
}

void GSReadLocalMemoryUnsync(u8* mem, u32 qwc, u64 BITBLITBUF, u64 TRXPOS, u64 TRXREG)
{
	g_gs_renderer->ReadLocalMemoryUnsync(mem, qwc, GIFRegBITBLTBUF{BITBLITBUF}, GIFRegTRXPOS{TRXPOS}, GIFRegTRXREG{TRXREG});
}

void GSgifTransfer(const u8* mem, u32 size)
{
	g_gs_renderer->Transfer<3>(mem, size);
}

void GSgifTransfer1(u8* mem, u32 addr)
{
	g_gs_renderer->Transfer<0>(const_cast<u8*>(mem) + addr, (0x4000 - addr) / 16);
}

void GSgifTransfer2(u8* mem, u32 size)
{
	g_gs_renderer->Transfer<1>(const_cast<u8*>(mem), size);
}

void GSgifTransfer3(u8* mem, u32 size)
{
	g_gs_renderer->Transfer<2>(const_cast<u8*>(mem), size);
}

void GSvsync(u32 field, bool registers_written)
{
	g_gs_renderer->PCRTCDisplays.SetVideoMode(g_gs_renderer->GetVideoMode());
	g_gs_renderer->PCRTCDisplays.EnableDisplays(g_gs_renderer->m_regs->PMODE, g_gs_renderer->m_regs->SMODE2, g_gs_renderer->isReallyInterlaced());
	g_gs_renderer->PCRTCDisplays.SetRects(0, g_gs_renderer->m_regs->DISP[0].DISPLAY, g_gs_renderer->m_regs->DISP[0].DISPFB);
	g_gs_renderer->PCRTCDisplays.SetRects(1, g_gs_renderer->m_regs->DISP[1].DISPLAY, g_gs_renderer->m_regs->DISP[1].DISPFB);
	g_gs_renderer->PCRTCDisplays.CheckSameSource();
	g_gs_renderer->PCRTCDisplays.CalculateDisplayOffset(g_gs_renderer->m_scanmask_used);
	g_gs_renderer->PCRTCDisplays.CalculateFramebufferOffset(g_gs_renderer->m_scanmask_used, g_gs_renderer->m_regs->DISP[0].DISPFB, g_gs_renderer->m_regs->DISP[1].DISPFB);

	g_gs_renderer->Flush(GSState::VSYNC);
	g_gs_renderer->VSync(field, registers_written, g_gs_renderer->IsIdleFrame());
}

// -----------------------------------------------------------------------------------------------------------------
// The GS's local memory, mapped several times in a row so that wrapping accesses need no checks (PCSX2's GS.cpp)

#include "common/RedtapeWindows.h"
#include "common/Console.h"
#include "common/Assertions.h"

static HANDLE s_fh = NULL;

void* GSAllocateWrappedMemory(size_t size, size_t repeat)
{
	pxAssertRel(!s_fh, "Has no file mapping");

	s_fh = CreateFileMapping(INVALID_HANDLE_VALUE, nullptr, PAGE_READWRITE, 0, size, nullptr);
	if (s_fh == NULL)
	{
		Console.Error("Failed to create file mapping of size %zu. WIN API ERROR:%u", size, GetLastError());
		return nullptr;
	}

	// Reserve the whole area with repeats.
	u8* base = static_cast<u8*>(VirtualAlloc2(
		GetCurrentProcess(), nullptr, repeat * size,
		MEM_RESERVE | MEM_RESERVE_PLACEHOLDER, PAGE_NOACCESS,
		nullptr, 0));
	if (base)
	{
		bool okay = true;
		for (size_t i = 0; i < repeat; i++)
		{
			// Everything except the last needs the placeholders split to map over them. Then map the same file over the region.
			u8* addr = base + i * size;
			if ((i != (repeat - 1) && !VirtualFreeEx(GetCurrentProcess(), addr, size, MEM_RELEASE | MEM_PRESERVE_PLACEHOLDER)) ||
				!MapViewOfFile3(s_fh, GetCurrentProcess(), addr, 0, size, MEM_REPLACE_PLACEHOLDER, PAGE_READWRITE, nullptr, 0))
			{
				Console.Error("Failed to map repeat %zu of size %zu.", i, size);
				okay = false;

				for (size_t j = 0; j < i; j++)
					UnmapViewOfFile2(GetCurrentProcess(), addr, MEM_PRESERVE_PLACEHOLDER);
			}
		}

		if (okay)
		{
			DbgCon.WriteLn("fifo_alloc(): Mapped %zu repeats of %zu bytes at %p.", repeat, size, base);
			return base;
		}

		VirtualFreeEx(GetCurrentProcess(), base, 0, MEM_RELEASE);
	}

	Console.Error("Failed to reserve VA space of size %zu. WIN API ERROR:%u", size, GetLastError());
	CloseHandle(s_fh);
	s_fh = NULL;
	return nullptr;
}

void GSFreeWrappedMemory(void* ptr, size_t size, size_t repeat)
{
	pxAssertRel(s_fh, "Has a file mapping");

	for (size_t i = 0; i < repeat; i++)
	{
		u8* addr = (u8*)ptr + i * size;
		UnmapViewOfFile2(GetCurrentProcess(), addr, MEM_PRESERVE_PLACEHOLDER);
	}

	VirtualFreeEx(GetCurrentProcess(), ptr, 0, MEM_RELEASE);

	// PCSX2 frees this once per process and leaves the mapping's handle open; ps2_chip frees it every time the
	// host stops the chip, so the handle is closed
	CloseHandle(s_fh);
	s_fh = NULL;
}

// -----------------------------------------------------------------------------------------------------------------
// The render device, GS dumps and PNG saving are not built: without a device, nothing reaches these

#include "GS/GSDump.h"
#include "GS/GSPng.h"
#include "GS/Renderers/DX11/D3D.h"
#include "PerformanceMetrics.h"
#include "VMManager.h"

GSTexture* GSDevice::CreateRenderTarget(int, int, GSTexture::Format, bool, bool) { return nullptr; }
GSTexture* GSDevice::CreateFeedbackTarget(int, int, GSTexture::Format, bool, bool) { return nullptr; }
void GSDevice::InvalidateDSAsRT(GSTexture*) {}
void GSDevice::Recycle(GSTexture*) {}
void GSDevice::StretchRectAuto(GSTexture*, GSTexture*, Filter, u32, u32) {}

void GSDumpBase::ReadFIFO(u32) {}
void GSDumpBase::Transfer(int, const u8*, size_t) {}

bool GSPng::Save(GSPng::Format, const std::string&, const u8*, int, int, int, int, bool) { return false; }

GSRendererType D3D::GetPreferredRenderer() { return GSRendererType::SW; }

void PerformanceMetrics::SetGSSWThreadCount(u32) {}
void PerformanceMetrics::SetGSSWThread(u32, Threading::ThreadHandle) {}

const std::vector<u32>& VMManager::Internal::GetSoftwareRendererProcessorList()
{
	static const std::vector<u32> none;
	return none;
}
