# ps2_chip

An implementation of the EE+GS core interface (`include/ps2_chip.h`, MIT): the PlayStation 2's Emotion Engine,
its vector units and the Graphics Synthesizer as they sit behind the PS2 bridge of a PlayStation 3 with the PS2
chip (CECHA01). A host that models the bridge loads the core as `ps2_chip.dll` and drives it through that
interface; the I/O processor is not part of it.

This core is built from PCSX2's sources. The emulator that loads it does not include it and is not distributed
with it.

## Licence

GPL-3.0-or-later (`COPYING.GPLv3`), as the PCSX2 sources it is built from. The interface header,
`include/ps2_chip.h`, is MIT so that any host and any core can use it. The libraries under `3rdparty/` keep their
own licences, given in their folders and file headers.

## Changes from PCSX2

- `pcsx2/` and `common/` were imported unmodified from https://github.com/PCSX2/pcsx2 at
  82cac38b2af19d593dedfd9ddaa63448e7ec493c (first commit of this repository); every change made since is in this
  repository's history.
- The ARM64 vector and code generator files and `pcsx2/USB/usb-pad/lg/lg_ff.h`, licensed GPL-3.0-only, were
  removed: the core is built for x64 and does not use them.
- `src/` is the glue between the interface and PCSX2's EE, VUs and GS; `src/host_stubs.cpp` stands in for the
  parts of PCSX2 the core does not build (its IOP, its frontend).

## Building

Windows, Visual Studio 2022 or later: `powershell -ExecutionPolicy Bypass -File build.ps1`. The sources compiled
are listed in `sources.txt`; the output is `build/ps2_chip.dll`.
