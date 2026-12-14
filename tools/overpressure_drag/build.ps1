param([switch]$Uninstall, [switch]$NoInstall)
# Builds the drag plugin (overpressure_drag.cpp + ragdrag.cpp + the ragdoll physics in rd/) with Visual Studio's MSVC and the
# Windows SDK (static CRT, /MT) into tools/overpressure_drag/bin/overpressure_drag.dll, and installs it in the Overpressure_Drag mod (AppData mods folder)
# (the game must be closed), and is built into OVERPRESSURE AIO. -NoInstall only builds. -Uninstall removes it.
# Needs: Visual Studio 2022 (C++ build tools) and a Windows 10/11 SDK (winget install --id Microsoft.WindowsSDK.10.0.26100 -e).
$ErrorActionPreference = 'Stop'
$here = Split-Path -Parent $MyInvocation.MyCommand.Path
$out  = Join-Path $here 'bin'
$game = 'F:\SteamLibrary\steamapps\common\DoorKickers2\mods_native'   # where it used to go (always loaded): an old copy there is removed
# Since 2026-12-09 it's the Overpressure_Drag mod (repo root\Overpressure_Drag), switched in the game's Mods menu
$modDir = "$env:LOCALAPPDATA\KillHouseGames\DoorKickers2\mods\Overpressure_Drag"
if ($Uninstall) { Remove-Item "$modDir\native\overpressure_drag.dll" -ErrorAction SilentlyContinue; Remove-Item "$game\overpressure_drag.dll" -ErrorAction SilentlyContinue; Remove-Item 'F:\SteamLibrary\steamapps\common\DoorKickers2\data\textures\gui_ingame\waypoints\overpressure_drag_*.tga' -ErrorAction SilentlyContinue; 'removed from the Overpressure_Drag mod (and any old copy in mods_native)'; return }
$msvc = Get-ChildItem 'C:\Program Files\Microsoft Visual Studio\2022\*\VC\Tools\MSVC\*' -Directory | Sort-Object Name | Select-Object -Last 1
if (-not $msvc) { throw 'Visual Studio 2022 C++ tools not found' }
$bin = Join-Path $msvc.FullName 'bin\Hostx64\x64'
$kits = 'C:\Program Files (x86)\Windows Kits\10'
$sdk = Get-ChildItem "$kits\Include" -Directory -ErrorAction SilentlyContinue | Where-Object { Test-Path "$($_.FullName)\ucrt\stdio.h" } |
       Sort-Object { [version]$_.Name } | Select-Object -Last 1
if (-not $sdk) { throw "Windows SDK not found under $kits (winget install --id Microsoft.WindowsSDK.10.0.26100 -e)" }
$v = $sdk.Name
$env:INCLUDE = "$($msvc.FullName)\include;$kits\Include\$v\ucrt;$kits\Include\$v\um;$kits\Include\$v\shared"
$env:LIB = "$($msvc.FullName)\lib\x64;$kits\Lib\$v\ucrt\x64;$kits\Lib\$v\um\x64"
$obj = Join-Path $env:TEMP 'overpressure_drag_build'; New-Item -ItemType Directory -Force $obj, $out | Out-Null
$src = @("$here\overpressure_drag.cpp", "$here\ragdrag.cpp", "$here\drag_hand.cpp", "$here\rd\ragdoll.cpp", "$here\rd\xpbd.cpp", "$here\rd\skeleton.cpp")
& "$bin\cl.exe" /nologo /Zi "/Fd$obj\vc.pdb" /std:c++17 /O2 /W3 /EHsc /MT /utf-8 /DNDEBUG "/I$here" "/Fo$obj\\" /c @src
if ($LASTEXITCODE -ne 0) { throw "compile failed" }
$objs = $src | ForEach-Object { Join-Path $obj ([IO.Path]::GetFileNameWithoutExtension($_) + '.obj') }
& "$bin\link.exe" /nologo /DLL /DEBUG /OPT:REF /OPT:ICF "/OUT:$out\overpressure_drag.dll" "/IMPLIB:$obj\overpressure_drag.lib" @objs user32.lib kernel32.lib
if ($LASTEXITCODE -ne 0) { throw "link failed" }
if ($NoInstall) { Get-Item "$out\overpressure_drag.dll" | Select-Object FullName, Length, LastWriteTime; return }
Remove-Item "$game\overpressure_drag.dll" -ErrorAction SilentlyContinue
& (Join-Path (Split-Path $here -Parent) 'shared\install_mod.ps1') -Name Overpressure_Drag -Dll "$out\overpressure_drag.dll" | Out-Null
# the Drag waypoint icons are the mod's own (Overpressure_Drag\textures\gui_ingame\waypoints, icons/make_icons.py); copies the
# old install left in the game's folder go
$wp = 'F:\SteamLibrary\steamapps\common\DoorKickers2\data\textures\gui_ingame\waypoints'
foreach ($f in 'overpressure_drag_normal.tga', 'overpressure_drag_disabled.tga', 'cpg_drag_normal.tga', 'cpg_drag_disabled.tga') { Remove-Item "$wp\$f" -ErrorAction SilentlyContinue }
& (Join-Path (Split-Path $here -Parent) 'shared\save_symbols.ps1') -Dll "$out\overpressure_drag.dll"
Get-Item "$modDir\native\overpressure_drag.dll" | Select-Object FullName, Length, LastWriteTime
