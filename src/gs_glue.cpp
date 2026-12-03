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

#include "ps2_chip.h"
#include "ps2_chip_internal.h"

#include <algorithm>
#include <emmintrin.h>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <climits>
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

	// The field of the video signal the PCRTC put out: each read circuit's buffer placed on the signal by its
	// DISPLAY register (DX and DW in video clocks, MAGH + 1 clocks a pixel; DY and DH in lines, MAGV + 1 lines a
	// buffer line), then merged as PCSX2's merge circuit does (GSDevice::Merge, the merge shaders): circuit 2, or
	// with SLBG the background colour, is the background, and circuit 1 is blended over it with ALP (MMOD 1) or
	// its pixels' alpha doubled (MMOD 0). On an interlaced signal (SMODE2.INT) DY and DH count the lines of both
	// fields, the field's lines being every other one; a buffer in field mode (FFMD) holds the field's lines only.
	struct circuit
	{
		bool used = false;
		std::vector<u32> pixels;
		int width = 0, height = 0, offset_x = 0, offset_y = 0;
		int dx = 0, dy = 0, magh = 1, magv = 1, dw = 0, dh = 0;
	};

	circuit circuits[2];
	const bool interlaced = m_regs->SMODE2.INT;
	const bool field_mode = interlaced && m_regs->SMODE2.FFMD;

	// The signal's field. PCSX2 flips CSR.FIELD only when SMODE1's CMOD is not 0 (Counters.cpp,
	// IsProgressiveVideoMode), so with a 1080i signal (CMOD 0) every field it gives is field 0; the signal is
	// interlaced (SMODE2.INT, two fields of 1125 half-lines a frame), and its fields alternate here.
	// APPROXIMATION: CSR.FIELD as the EE reads it still follows PCSX2; whether the PCRTC reads a frame buffer's odd
	// lines for the second field of a 1080i signal has not been determined.
	static u32 s_hd_field = 0;
	if (interlaced && GetVideoMode() == GSVideoMode::HDTV_1080I)
		field = s_hd_field ^= 1;

	for (int i = 0; i < 2; i++)
	{
		const bool enabled = i == 0 ? m_regs->PMODE.EN1 : m_regs->PMODE.EN2 && !m_regs->PMODE.SLBG;
		const u8* pixels = nullptr;
		int width = 0, height = 0, pitch = 0, offset_x = 0, offset_y = 0;

		if (!enabled || !ReadDisplay(i, pixels, width, height, pitch, offset_x, offset_y) || width <= 0 || height <= 0)
			continue;

		circuit& c = circuits[i];
		const auto& display = m_regs->DISP[i].DISPLAY;
		c.used = true;
		c.width = width;
		c.height = height;
		c.offset_x = offset_x;
		c.offset_y = offset_y;
		c.pixels.resize(static_cast<size_t>(width) * height);

		for (int y = 0; y < height; y++)
			std::memcpy(&c.pixels[static_cast<size_t>(y) * width], pixels + static_cast<size_t>(y) * pitch, static_cast<size_t>(width) * 4);

		c.dx = display.DX;
		c.dy = display.DY;
		c.magh = display.MAGH + 1;
		c.magv = display.MAGV + 1;
		c.dw = display.DW + 1;
		c.dh = display.DH + 1;
	}

	// The buffer line a circuit shows on line l of the field, or -1
	const auto buffer_line = [&](const circuit& c, int l) -> int
	{
		const int d = (interlaced ? l * 2 + static_cast<int>(field & 1) : l) - c.dy;

		if (d < 0 || d >= c.dh)
			return -1;

		const int line = c.offset_y + (field_mode ? d >> 1 : d) / c.magv;
		return line < c.height ? line : -1;
	};

	// The clocks and lines either circuit covers
	int x0 = INT_MAX, x1 = 0, y0 = INT_MAX, y1 = 0;

	for (const circuit& c : circuits)
	{
		if (!c.used)
			continue;

		x0 = std::min(x0, c.dx);
		x1 = std::max(x1, c.dx + c.dw);

		for (int l = 0; l < 1024; l++)
		{
			if (buffer_line(c, l) >= 0)
			{
				y0 = std::min(y0, l);
				y1 = std::max(y1, l + 1);
			}
		}
	}

	const u32 background = m_regs->BGCOLOR.R | m_regs->BGCOLOR.G << 8 | m_regs->BGCOLOR.B << 16;

	// The signal's standard, as PCSX2 tells it from SMODE1 (GSState::GetVideoMode)
	u32 standard = PS2_CHIP_VIDEO_UNKNOWN;

	switch (GetVideoMode())
	{
	case GSVideoMode::NTSC: standard = PS2_CHIP_VIDEO_NTSC; break;
	case GSVideoMode::PAL: standard = PS2_CHIP_VIDEO_PAL; break;
	case GSVideoMode::SDTV_480P: standard = PS2_CHIP_VIDEO_480P; break;
	case GSVideoMode::HDTV_720P: standard = PS2_CHIP_VIDEO_720P; break;
	case GSVideoMode::HDTV_1080I: standard = PS2_CHIP_VIDEO_1080I; break;
	case GSVideoMode::VESA: standard = PS2_CHIP_VIDEO_VESA; break;
	default: break;
	}

	if (x0 >= x1 || y0 >= y1)
	{
		ps2chip_gs_field(nullptr, 0, 0, 0, 0, 0, background, field, standard, interlaced);
		g_perfmon.EndFrame(idle_frame);
		return;
	}

	static std::vector<u32> s_signal;
	const int width = x1 - x0;
	const int lines = y1 - y0;
	s_signal.assign(static_cast<size_t>(width) * lines, background);

	const bool alp_mode = m_regs->PMODE.MMOD;
	const u32 alp = m_regs->PMODE.ALP;

	// The buffer column a circuit shows at each of its clocks (MAGH + 1 clocks a pixel), or -1 past the buffer
	const auto columns = [](const circuit& c, std::vector<int>& col)
	{
		col.resize(c.dw);

		for (int x = 0, px = c.offset_x, n = 0; x < c.dw; x++)
		{
			col[x] = px < c.width ? px : -1;

			if (++n == c.magh)
			{
				n = 0;
				px++;
			}
		}
	};

	static std::vector<int> s_columns[2];

	for (int i = 0; i < 2; i++)
	{
		if (circuits[i].used)
			columns(circuits[i], s_columns[i]);
	}

	// Circuit 1 over the background: (top * a + bottom * (255 - a) + 127) / 255 for each of R, G and B, two of them
	// at once in the lanes of a word; (v + 1 + (v >> 8)) >> 8 is v / 255 for every v these sums reach (up to 65152)
	const auto blend = [](u32 top, u32 bottom, u32 a) -> u32
	{
		const u32 na = 255 - a;
		const u32 rb = (top & 0xff00ff) * a + (bottom & 0xff00ff) * na + 0x7f007f;
		const u32 g = ((top >> 8) & 0xff) * a + ((bottom >> 8) & 0xff) * na + 0x7f;
		const u32 rb_q = ((rb + 0x10001 + ((rb >> 8) & 0xff00ff)) >> 8) & 0xff00ff;
		const u32 g_q = (g + 1 + (g >> 8)) >> 8;
		return rb_q | g_q << 8;
	};

	for (int l = y0; l < y1; l++)
	{
		u32* const out = &s_signal[static_cast<size_t>(l - y0) * width];

		// Circuit 2: the background where it shows
		if (const circuit& c = circuits[1]; c.used)
		{
			if (const int line = buffer_line(c, l); line >= 0)
			{
				const u32* const src = &c.pixels[static_cast<size_t>(line) * c.width];
				const int* const col = s_columns[1].data();
				u32* const dst = &out[c.dx - x0];

				for (int x = 0; x < c.dw; x++)
					dst[x] = col[x] >= 0 ? src[col[x]] : 0;
			}
		}

		// Circuit 1 blended over it
		if (const circuit& c = circuits[0]; c.used)
		{
			if (const int line = buffer_line(c, l); line >= 0)
			{
				const u32* const src = &c.pixels[static_cast<size_t>(line) * c.width];
				const int* const col = s_columns[0].data();
				u32* const dst = &out[c.dx - x0];

				// Four clocks at a time: the same sums in 16-bit lanes, each at most 65152, so the same results
				const __m128i zero = _mm_setzero_si128();
				const __m128i one = _mm_set1_epi16(1);
				const __m128i half = _mm_set1_epi16(0x7f);
				const __m128i full = _mm_set1_epi16(255);
				const __m128i rgb = _mm_set1_epi32(0xffffff);
				int x = 0;

				for (; x + 4 <= c.dw; x += 4)
				{
					const u32 t0 = col[x] >= 0 ? src[col[x]] : 0;
					const u32 t1 = col[x + 1] >= 0 ? src[col[x + 1]] : 0;
					const u32 t2 = col[x + 2] >= 0 ? src[col[x + 2]] : 0;
					const u32 t3 = col[x + 3] >= 0 ? src[col[x + 3]] : 0;
					const __m128i top = _mm_setr_epi32(t0, t1, t2, t3);
					const __m128i bottom = _mm_loadu_si128(reinterpret_cast<const __m128i*>(dst + x));
					__m128i a_lo, a_hi;

					if (alp_mode)
					{
						a_lo = a_hi = _mm_set1_epi16(static_cast<short>(alp));
					}
					else
					{
						const auto pixel_alpha = [](u32 t) { return static_cast<short>(std::min<u32>((t >> 24) * 2, 255)); };
						const short a0 = pixel_alpha(t0), a1 = pixel_alpha(t1), a2 = pixel_alpha(t2), a3 = pixel_alpha(t3);
						a_lo = _mm_setr_epi16(a0, a0, a0, a0, a1, a1, a1, a1);
						a_hi = _mm_setr_epi16(a2, a2, a2, a2, a3, a3, a3, a3);
					}

					const auto mix = [&](__m128i t, __m128i b, __m128i a)
					{
						const __m128i v = _mm_add_epi16(_mm_add_epi16(_mm_mullo_epi16(t, a), _mm_mullo_epi16(b, _mm_sub_epi16(full, a))), half);
						return _mm_srli_epi16(_mm_add_epi16(_mm_add_epi16(v, one), _mm_srli_epi16(v, 8)), 8);
					};

					const __m128i lo = mix(_mm_unpacklo_epi8(top, zero), _mm_unpacklo_epi8(bottom, zero), a_lo);
					const __m128i hi = mix(_mm_unpackhi_epi8(top, zero), _mm_unpackhi_epi8(bottom, zero), a_hi);
					_mm_storeu_si128(reinterpret_cast<__m128i*>(dst + x), _mm_and_si128(_mm_packus_epi16(lo, hi), rgb));
				}

				for (; x < c.dw; x++)
				{
					const u32 top = col[x] >= 0 ? src[col[x]] : 0;
					dst[x] = blend(top, dst[x], alp_mode ? alp : std::min<u32>((top >> 24) * 2, 255));
				}
			}
		}
	}

	ps2chip_gs_field(s_signal.data(), width, lines, width * 4, x0, y0, background, field, standard, interlaced);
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

	// Each read circuit reads its buffer from DISPFB's DBX and DBY, as the console's PCRTC does. PCSX2's
	// anti-blur, on by default, moves a circuit read one line off the other back onto it, which undoes the
	// flicker filter of games that blend two circuits a line apart (Persona 3 FES: DBY 0 and 1, ALP 128).
	GSConfig.PCRTCAntiBlur = false;

	GSVertexSW::InitStatic();

	// PCSX2's rasterizer threads (its default number of extra threads). Without them the EE thread draws every
	// primitive itself, and meanwhile it carries out none of the IOP side's register accesses, which wait for it.
	g_gs_renderer = std::unique_ptr<GSRenderer>(MULTI_ISA_SELECT(makeGSRendererSW)(GSConfig.SWExtraThreads));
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
