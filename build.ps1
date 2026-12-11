# Build ps2_chip.dll with MSVC: compiles the sources listed in sources.txt that changed (or whose object is
# missing), then links the DLL. Usage: .\build.ps1 [-Clean] [-NoLink] [-Jobs n]
param([switch]$Clean, [switch]$NoLink, [int]$Jobs = 12)

$ErrorActionPreference = 'Stop'
$root = $PSScriptRoot
$out = Join-Path $root 'build'
$obj = Join-Path $out 'obj'

# The Visual Studio developer environment, captured once and cached
$envCache = Join-Path $out 'vsenv.txt'
New-Item -ItemType Directory -Force $obj | Out-Null

if (-not (Test-Path $envCache))
{
	# The newest Visual Studio with the x64 C++ tools, found by vswhere (installed with every edition)
	$vswhere = Join-Path ${env:ProgramFiles(x86)} 'Microsoft Visual Studio\Installer\vswhere.exe'
	if (-not (Test-Path $vswhere)) { throw 'vswhere.exe was not found: install Visual Studio 2022 or later with the C++ workload' }
	$vs = & $vswhere -latest -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath
	if (-not $vs) { throw 'No Visual Studio with the x64 C++ tools was found' }
	$vcvars = Join-Path $vs 'VC\Auxiliary\Build\vcvars64.bat'
	cmd /c "`"$vcvars`" >nul 2>nul && set" 2>$null | Set-Content $envCache
}

Get-Content $envCache | ForEach-Object {
	if ($_ -match '^([^=]+)=(.*)$') { [Environment]::SetEnvironmentVariable($Matches[1], $Matches[2]) }
}

if ($Clean) { Remove-Item "$obj\*" -Recurse -Force -ErrorAction SilentlyContinue }

$sources = Get-Content (Join-Path $root 'sources.txt') | Where-Object { $_ -and -not $_.StartsWith('#') } | ForEach-Object { $_.Trim() }

$defines = @(
	'/DPS2_CHIP_BUILD', '/D__WIN32__', '/DWIN32', '/D_WINDOWS', '/DWIN32_LEAN_AND_MEAN', '/DNOMINMAX', '/D_CRT_NONSTDC_NO_WARNINGS', '/D_CRT_SECURE_NO_WARNINGS', '/D_SCL_SECURE_NO_WARNINGS', '/DWINVER=0x0A00', '/D_WIN32_WINNT=0x0A00', '/D_M_X86', '/D__SSE4_1__',
	'/DXBYAK_NO_EXCEPTION', '/DZYCORE_STATIC_BUILD', '/DZYDIS_STATIC_BUILD', '/DFMT_HEADER_ONLY',
	'/DPCSX2_CORE', '/DNDEBUG', '/D_ITERATOR_DEBUG_LEVEL=0'
)

$includes = @(
	"/I$root", "/I$root\pcsx2", "/I$root\include", "/I$root\src\shim",
	"/I$root\3rdparty\fmt\include", "/I$root\3rdparty\xbyak", "/I$root\3rdparty\fast_float\include",
	"/I$root\3rdparty\include", "/I$root\3rdparty\zydis\include", "/I$root\3rdparty\zydis\dependencies\zycore\include",
	"/I$root\3rdparty\cpuinfo\include", "/I$root\3rdparty\ccc\src", "/I$root\3rdparty\imgui\include", "/I$root\3rdparty\winwil\include"
)

$flags = @('/nologo', '/c', '/std:c++20', '/permissive-', '/Zc:__cplusplus', '/Zc:preprocessor', '/EHsc', '/O2', '/Oi',
	'/arch:AVX2', '/MD', '/Zi', '/FS', '/W0', '/utf-8', '/bigobj', "/Fd$out\ps2_chip_cc.pdb")

# Sources whose object is missing or older than the source
$stale = @()
$objects = @()

foreach ($s in $sources)
{
	$src = Join-Path $root $s
	$o = Join-Path $obj (($s -replace '[\\/]', '_') -replace '\.(cpp|asm)$', '.obj')
	$objects += $o

	if (-not (Test-Path $o) -or (Get-Item $src).LastWriteTime -gt (Get-Item $o).LastWriteTime)
	{
		$stale += [pscustomobject]@{ Src = $src; Obj = $o }
	}
}

$sw = [Diagnostics.Stopwatch]::StartNew()
$failed = $false

if ($stale.Count)
{
	"compiling $($stale.Count) of $($sources.Count) sources"

	# One cl per source, at most $Jobs at a time
	$running = @()

	foreach ($item in $stale)
	{
		while (($running | Where-Object { -not $_.HasExited }).Count -ge $Jobs) { Start-Sleep -Milliseconds 100 }

		$log = $item.Obj -replace '\.obj$', '.log'
		if ($item.Src.EndsWith('.asm'))
		{
			$running += Start-Process ml64.exe -ArgumentList @('/nologo', '/c', "/Fo$($item.Obj)", $item.Src) -NoNewWindow -PassThru -RedirectStandardOutput $log
			continue
		}

		$args = $flags + $defines + $includes + @("/Fo$($item.Obj)", $item.Src)
		$running += Start-Process cl.exe -ArgumentList $args -NoNewWindow -PassThru -RedirectStandardOutput $log
	}

	$running | ForEach-Object { $_.WaitForExit() }

	foreach ($item in $stale)
	{
		$log = $item.Obj -replace '\.obj$', '.log'
		$errors = Select-String $log -Pattern ': (fatal )?error' -ErrorAction SilentlyContinue

		if ($errors -or -not (Test-Path $item.Obj))
		{
			$failed = $true
			Remove-Item $item.Obj -ErrorAction SilentlyContinue
			"--- $($item.Src.Substring($root.Length + 1))"
			$errors | Select-Object -First 8 | ForEach-Object { '  ' + $_.Line.Trim() }
		}
	}
}

"compile done in $([int]$sw.Elapsed.TotalSeconds)s"

if ($failed -or $NoLink)
{
	if ($failed) { 'COMPILE FAILED' }
	return
}

$linkLog = Join-Path $out 'link.log'
$libs = @('kernel32.lib', 'user32.lib', 'advapi32.lib', 'winmm.lib', 'ole32.lib', 'shell32.lib', 'ws2_32.lib', 'Synchronization.lib', 'onecore.lib', 'shlwapi.lib', 'dbghelp.lib')
& link.exe /nologo /DLL /DEBUG /OUT:"$out\ps2_chip.dll" /PDB:"$out\ps2_chip.pdb" /IMPLIB:"$out\ps2_chip.lib" @objects @libs *> $linkLog
$code = $LASTEXITCODE

if ($code -ne 0)
{
	$unresolved = Select-String $linkLog -Pattern 'LNK2019|LNK2001' | ForEach-Object {
		if ($_.Line -match 'unresolved external symbol (".*?"|\S+)') { $Matches[1] }
	} | Sort-Object -Unique

	"LINK FAILED: $($unresolved.Count) unresolved symbols (full list in build\unresolved.txt)"
	$unresolved | Set-Content (Join-Path $out 'unresolved.txt')
	Select-String $linkLog -Pattern 'error LNK' | Where-Object { $_.Line -notmatch 'LNK2019|LNK2001' } | Select-Object -First 10 | ForEach-Object { $_.Line }
	return
}

Remove-Item (Join-Path $out 'unresolved.txt') -ErrorAction SilentlyContinue
"LINK OK: $out\ps2_chip.dll"






