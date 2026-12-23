@echo off
setlocal
rem Starts Cemu with the FPV drone mod. Put this file and the BotwFpv folder next to Cemu.exe,
rem or pass the path of Cemu.exe as first argument.

set "MOD=%~dp0BotwFpv"
set "CEMU=%~f1"
if "%~1"=="" set "CEMU=%~dp0Cemu.exe"

if not exist "%CEMU%" (
    echo Cemu.exe not found. Put this file and the BotwFpv folder next to Cemu.exe.
    pause
    exit /b 1
)
if not exist "%MOD%\layer\BotwFpv.dll" (
    echo The BotwFpv folder is missing next to this file. Extract the whole ZIP next to Cemu.exe.
    pause
    exit /b 1
)
tasklist /FI "IMAGENAME eq Cemu.exe" 2>nul | find /I "Cemu.exe" >nul
if not errorlevel 1 (
    echo Cemu is already open, without the mod or from an earlier start. Close it, then start this file again.
    pause
    exit /b 1
)

rem Windows doesn't let programs started as administrator load the mod.
set "ADMIN="
fltmc >nul 2>&1 && set "ADMIN=1"
reg query "HKCU\Software\Microsoft\Windows NT\CurrentVersion\AppCompatFlags\Layers" /v "%CEMU%" 2>nul | find "RUNASADMIN" >nul && set "ADMIN=1"
reg query "HKLM\Software\Microsoft\Windows NT\CurrentVersion\AppCompatFlags\Layers" /v "%CEMU%" 2>nul | find "RUNASADMIN" >nul && set "ADMIN=1"
if defined ADMIN (
    echo Cemu is about to run as administrator: the mod won't load. Start this file normally, and untick
    echo "Run this program as an administrator" in the properties of Cemu.exe, Compatibility tab.
    pause
)

rem Same places as Cemu, in the same order
for %%I in ("%CEMU%") do set "CEMU_DIR=%%~dpI"
set "DATA=%APPDATA%\Cemu"
if exist "%CEMU_DIR%settings.xml" set "DATA=%CEMU_DIR:~0,-1%"
if exist "%CEMU_DIR%portable\" set "DATA=%CEMU_DIR%portable"
set "PACKS=%DATA%\graphicPacks"

rem A second copy of the pack would be applied twice.
set "EXTRA="
for /d %%D in ("%PACKS%\*") do (
    if /I not "%%~nxD"=="BotwFpv" if exist "%%D\patch_BotwFpv.asm" set "EXTRA=%%D"
    if exist "%%D\graphicPack\patch_BotwFpv.asm" set "EXTRA=%%D\graphicPack"
)
if exist "%PACKS%\patch_BotwFpv.asm" set "EXTRA=%PACKS%\patch_BotwFpv.asm and rules.txt"
if defined EXTRA (
    echo There is another copy of the graphic pack. Delete it, this file installs it by itself:
    echo "%EXTRA%"
    pause
    exit /b 1
)

xcopy "%MOD%\graphicPack" "%PACKS%\BotwFpv\" /E /I /Y /Q >nul
if errorlevel 1 (
    echo Could not copy the graphic pack to "%PACKS%".
    pause
    exit /b 1
)

rem Vulkan can't load the mod from a folder with an accent or any other special letter in its path. Give it
rem the short name of the folder then, or a link to it when the disk has no short names.
set "LAYER=%MOD%\layer"
call :plain
if not errorlevel 1 goto start
for %%I in ("%LAYER%") do set "LAYER=%%~sI"
call :plain
if not errorlevel 1 goto start
set "LAYER=%PUBLIC%\BOTW-FPV-link"
rmdir "%LAYER%" >nul 2>&1
mklink /J "%LAYER%" "%MOD%\layer" >nul 2>&1
if not exist "%LAYER%\BotwFpv.dll" (
    echo Move Cemu to a folder without accents or special letters in its path, then start this file again:
    echo "%CEMU_DIR%"
    pause
    exit /b 1
)

:start
set "VK_LAYER_PATH=%LAYER%"
set "VK_INSTANCE_LAYERS=VK_LAYER_ANTONE_botwfpv"
start "" /D "%CEMU_DIR%." "%CEMU%"
exit /b

:plain
powershell -NoProfile -Command "if ($env:LAYER -cmatch '[^\x20-\x7E]') { exit 1 }"
exit /b
