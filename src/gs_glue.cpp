// SPDX-License-Identifier: GPL-3.0+
//
// PCSX2's GS on a thread of its own, without a render device: GSRendererSW draws into the GS's local memory, and at
// every vertical blank the buffers the PCRTC displays are read out of it; a thread of the PCRTC's makes the field of
// the video signal from them and hands it to the host. Takes the place of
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
#include "MemoryTypes.h"

#include <algorithm>
#include <emmintrin.h>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <climits>
#include <vector>
#include <condition_variable>
#include <deque>
#include <memory>
#include <mutex>
#include <thread>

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

namespace
{
	// What the PCRTC reads at a vertical blank, for the field it puts out
	struct circuit
	{
		bool used = false;
		GSRenderer::ChipDisplayRead read;
		std::vector<u32> pixels; // read on the GS thread at the vertical blank
		int width = 0, height = 0, offset_x = 0, offset_y = 0;
		int dx = 0, dy = 0, magh = 1, magv = 1, dw = 0, dh = 0;
	};

	struct pcrtc_job
	{
		circuit circuits[2];
		bool interlaced = false;
		bool field_mode = false;
		u32 field = 0;
		u32 background = 0;
		u32 standard = PS2_CHIP_VIDEO_UNKNOWN;
		bool alp_mode = false;
		u32 alp = 0;
	};

	// The field of the video signal from what the circuits read: each read circuit's buffer placed on the signal by
	// its DISPLAY register (DX and DW in video clocks, MAGH + 1 clocks a pixel; DY and DH in lines, MAGV + 1 lines a
	// buffer line), then merged as PCSX2's merge circuit does (GSDevice::Merge, the merge shaders): circuit 2, or
	// with SLBG the background colour, is the background, and circuit 1 is blended over it with ALP (MMOD 1) or
	// its pixels' alpha doubled (MMOD 0). On an interlaced signal (SMODE2.INT) DY and DH count the lines of both
	// fields, the field's lines being every other one; a buffer in field mode (FFMD) holds the field's lines only.
	void compose_field(pcrtc_job& job)
	{
		const circuit (&circuits)[2] = job.circuits;
		const bool interlaced = job.interlaced;
		const bool field_mode = job.field_mode;
		const u32 field = job.field;
		const u32 background = job.background;
		const u32 standard = job.standard;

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

		if (x0 >= x1 || y0 >= y1)
		{
			ps2chip_gs_field(nullptr, 0, 0, 0, 0, 0, background, field, standard, interlaced);
			return;
		}

		static std::vector<u32> s_signal;
		const int width = x1 - x0;
		const int lines = y1 - y0;
		s_signal.assign(static_cast<size_t>(width) * lines, background);

		const bool alp_mode = job.alp_mode;
		const u32 alp = job.alp;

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
	}

	// The PCRTC's own thread. On the console the PCRTC is circuitry of the GS that puts the signal out while the EE
	// runs; here the GS thread reads what the circuits show at the vertical blank, as the GS's state is then, and
	// this thread merges the field and hands it to the host. The merge (a millisecond or two) on the EE thread held
	// up the IOP side's accesses and the EE: Grand Theft Auto: San Andreas times a streaming step that waits for
	// its CD stream module on the IOP (CDSTREAM.IRX, RPC 4) and generates traffic only when it takes less than 4 ms.
	struct pcrtc_thread
	{
		std::mutex mutex;
		std::condition_variable cv;
		std::deque<pcrtc_job> jobs;
		bool stop = false;
		std::thread thread;

		pcrtc_thread()
		{
			thread = std::thread([this]
			{
				std::unique_lock lock(mutex);

				while (true)
				{
					cv.wait(lock, [this] { return stop || !jobs.empty(); });

					if (jobs.empty())
						return;

					pcrtc_job job = std::move(jobs.front());
					jobs.pop_front();
					lock.unlock();
					compose_field(job);
					lock.lock();
				}
			});
		}

		// The fields given before are put out first
		~pcrtc_thread()
		{
			{
				std::lock_guard lock(mutex);
				stop = true;
			}

			cv.notify_one();
			thread.join();
		}

		void put(pcrtc_job&& job)
		{
			{
				std::lock_guard lock(mutex);
				jobs.push_back(std::move(job));
			}

			cv.notify_one();
		}
	};

	std::unique_ptr<pcrtc_thread> s_pcrtc;
}

void GSRenderer::VSync(u32 field, bool registers_written, bool idle_frame)
{
	m_last_draw_n = s_n;
	m_last_transfer_n = s_transfer_n;

	// What the read circuits show now, read here: the GS goes on drawing the next frame's commands, which may draw into
	// the buffers shown. The PCRTC thread makes the field of it (compose_field).
	pcrtc_job job;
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
		circuit& c = job.circuits[i];

		if (!enabled || !PrepareDisplayRead(i, c.read) || c.read.width <= 0 || c.read.height <= 0)
			continue;

		const auto& display = m_regs->DISP[i].DISPLAY;
		c.used = true;
		c.width = c.read.width;
		c.height = c.read.height;
		c.offset_x = c.read.offset_x;
		c.offset_y = c.read.offset_y;

		// The circuit's buffer as the GS's memory holds it now
		static std::vector<u8> s_read(1024 * 1024 * 4);
		ExecuteDisplayRead(c.read, s_read.data());
		c.pixels.resize(static_cast<size_t>(c.width) * c.height);

		for (int y = 0; y < c.height; y++)
			std::memcpy(&c.pixels[static_cast<size_t>(y) * c.width], &s_read[static_cast<size_t>(y) * 1024 * 4], static_cast<size_t>(c.width) * 4);

		c.dx = display.DX;
		c.dy = display.DY;
		c.magh = display.MAGH + 1;
		c.magv = display.MAGV + 1;
		c.dw = display.DW + 1;
		c.dh = display.DH + 1;
	}

	job.interlaced = interlaced;
	job.field_mode = field_mode;
	job.field = field;
	job.background = m_regs->BGCOLOR.R | m_regs->BGCOLOR.G << 8 | m_regs->BGCOLOR.B << 16;
	job.alp_mode = m_regs->PMODE.MMOD;
	job.alp = m_regs->PMODE.ALP;

	// The signal's standard, as PCSX2 tells it from SMODE1 (GSState::GetVideoMode)
	switch (GetVideoMode())
	{
	case GSVideoMode::NTSC: job.standard = PS2_CHIP_VIDEO_NTSC; break;
	case GSVideoMode::PAL: job.standard = PS2_CHIP_VIDEO_PAL; break;
	case GSVideoMode::SDTV_480P: job.standard = PS2_CHIP_VIDEO_480P; break;
	case GSVideoMode::HDTV_720P: job.standard = PS2_CHIP_VIDEO_720P; break;
	case GSVideoMode::HDTV_1080I: job.standard = PS2_CHIP_VIDEO_1080I; break;
	case GSVideoMode::VESA: job.standard = PS2_CHIP_VIDEO_VESA; break;
	default: break;
	}

	if (!s_pcrtc)
		s_pcrtc = std::make_unique<pcrtc_thread>();

	s_pcrtc->put(std::move(job));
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

// -----------------------------------------------------------------------------------------------------------------
// The GS's own thread. On the console the GS is a chip of its own: the EE hands it GIF packets and goes on. Here the
// GS (PCSX2's renderer) runs on a thread of its own, fed in order through a queue, as PCSX2's MTGS does. The GS on
// the EE thread took a quarter of its time in Grand Theft Auto: San Andreas, and the EE fell 10 to 18 ms behind the
// host's clock every frame; it then made the time up in its idle loop while it waited for the IOP, and the game,
// which times a streaming step with timer 2 and generates traffic only when it takes less than 4 ms, never did.

namespace
{
	alignas(64) u8 s_gs_regs[Ps2MemSize::GSregs];
	u8* s_gs_basemem = nullptr;

	class gs_thread
	{
		enum : u32
		{
			cmd_transfer, // a GIF packet (path 3's entry point, as GSgifTransfer)
			cmd_vsync, // the privileged registers at the vertical blank, then GSvsync
			cmd_reset,
			cmd_vu1_packet, // the next packet the VU1 thread's XGKICK made (path 1), in its place among the others
			cmd_blank, // a path's buffer space given back without a transfer
		};

		// A command in the queue, its data (a multiple of 16 bytes) after it
		struct command
		{
			u32 type;
			u32 size;
			u64 arg;
			u64 pad[2];
		};

		static_assert(sizeof(command) % 16 == 0);

		// The EE gets no more than this many vertical blanks ahead of the GS (PCSX2's VsyncQueueSize is 2): a field
		// is put out no later than one field after the EE finished it
		static constexpr u32 max_vsyncs = 1;
		// Nor more than this many bytes of commands
		static constexpr size_t max_bytes = 32 * 1024 * 1024;

		std::mutex m_mutex;
		std::condition_variable m_work; // a command for the GS thread
		std::condition_variable m_done; // the GS thread carried a batch or a vertical blank out
		std::vector<u8> m_queue;
		std::vector<u8> m_batch;
		bool m_idle = false; // the GS thread waits for work
		bool m_busy = false; // the GS thread carries a batch out
		bool m_stop = false;
		u32 m_vsyncs = 0; // vertical blanks given and not carried out yet
		std::thread m_thread;

		void run()
		{
			std::unique_lock lock(m_mutex);

			while (true)
			{
				m_idle = true;
				m_work.wait(lock, [this] { return m_stop || !m_queue.empty(); });
				m_idle = false;

				if (m_queue.empty())
					return;

				std::swap(m_queue, m_batch);
				m_busy = true;
				lock.unlock();

				for (size_t pos = 0; pos < m_batch.size();)
				{
					const command& cmd = *reinterpret_cast<const command*>(&m_batch[pos]);
					u8* const data = &m_batch[pos + sizeof(command)];
					pos += sizeof(command) + cmd.size;

					switch (cmd.type)
					{
					case cmd_transfer:
						g_gs_renderer->Transfer<3>(data, cmd.size / 16);
						break;
					case cmd_vsync:
						std::memcpy(s_gs_regs, data, sizeof(s_gs_regs));
						GSvsync((reinterpret_cast<const u32&>(s_gs_regs[0x1000]) & 0x2000) ? 0 : 1, cmd.arg != 0);
						{
							std::lock_guard l(m_mutex);
							m_vsyncs--;
						}
						m_done.notify_all();
						break;
					case cmd_reset:
						g_gs_renderer->Reset(cmd.arg != 0);
						break;
					case cmd_vu1_packet:
						ps2chip_gif_vu1_packet_to_gs();
						break;
					case cmd_blank:
						ps2chip_gif_blank_read(static_cast<u32>(cmd.arg), static_cast<u32>(cmd.arg >> 32));
						break;
					}
				}

				m_batch.clear();
				lock.lock();
				m_busy = false;
				m_done.notify_all();
			}
		}

	public:
		gs_thread()
		{
			m_queue.reserve(1024 * 1024);
			m_batch.reserve(1024 * 1024);
			m_thread = std::thread([this] { run(); });
		}

		~gs_thread()
		{
			{
				std::lock_guard lock(m_mutex);
				m_stop = true;
			}

			m_work.notify_one();
			m_thread.join();
		}

		void put(u32 type, u64 arg, const void* data, u32 size)
		{
			std::unique_lock lock(m_mutex);

			if (type == cmd_vsync && m_vsyncs >= max_vsyncs)
			{
				// The EE thread waits for the GS at a vertical blank, an event test: the IOP side's accesses are
				// carried out meanwhile
				lock.unlock();
				ps2chip_ee_away_begin();
				lock.lock();
				m_done.wait(lock, [this] { return m_vsyncs < max_vsyncs; });
				lock.unlock();
				ps2chip_ee_away_end();
				lock.lock();
			}

			m_done.wait(lock, [this] { return m_queue.size() < max_bytes; });

			const size_t pos = m_queue.size();
			const u32 padded = (size + 15) & ~15u;
			m_queue.resize(pos + sizeof(command) + padded);
			command& cmd = *reinterpret_cast<command*>(&m_queue[pos]);
			cmd = {type, padded, arg, {}};

			if (size)
				std::memcpy(&m_queue[pos + sizeof(command)], data, size);

			if (type == cmd_vsync)
				m_vsyncs++;

			if (m_idle)
				m_work.notify_one();
		}

		void transfer(const u8* mem, u32 qwc) { put(cmd_transfer, 0, mem, qwc * 16); }
		void vsync(bool registers_written) { put(cmd_vsync, registers_written, s_gs_basemem, Ps2MemSize::GSregs); }
		void reset(bool hardware_reset) { put(cmd_reset, hardware_reset, nullptr, 0); }
		void vu1_packet() { put(cmd_vu1_packet, 0, nullptr, 0); }
		void blank(u32 size, u32 path) { put(cmd_blank, u64{path} << 32 | size, nullptr, 0); }

		// Until the GS thread has carried out every command given
		void wait()
		{
			std::unique_lock lock(m_mutex);
			m_done.wait(lock, [this] { return m_queue.empty() && !m_busy; });
		}
	};

	std::unique_ptr<gs_thread> s_gs;
}

void ps2chip_gs_transfer(const u8* mem, u32 qwc)
{
	s_gs->transfer(mem, qwc);
}

void ps2chip_gs_vsync(bool registers_written)
{
	s_gs->vsync(registers_written);
}

void ps2chip_gs_reset(bool hardware_reset)
{
	s_gs->reset(hardware_reset);
}

void ps2chip_gs_wait()
{
	if (s_gs)
		s_gs->wait();
}

void ps2chip_gs_vu1_packet()
{
	s_gs->vu1_packet();
}

void ps2chip_gs_blank(u32 size, u32 path)
{
	s_gs->blank(size, path);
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

	// The GS reads its privileged registers from its own copy, which each vertical blank brings up to date, as
	// PCSX2's MTGS does: the EE writes them while the GS thread is still on the commands given before
	s_gs_basemem = basemem;
	std::memcpy(s_gs_regs, basemem, sizeof(s_gs_regs));
	g_gs_renderer->SetRegsMem(s_gs_regs);
	g_gs_renderer->ResetPCRTC();
	g_gs_renderer->UpdateRenderFixes();
	g_perfmon.Reset();
	s_gs = std::make_unique<gs_thread>();
}

void ps2chip_gs_close()
{
	// The GS thread finishes what it was given first
	s_gs.reset();

	// The fields the PCRTC thread still has go out before the GS goes away
	s_pcrtc.reset();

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
