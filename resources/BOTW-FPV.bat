@echo off
setlocal
rem Starts Cemu with the FPV drone mod. Put this file and the BotwFpv folder next to Cemu.exe,
rem or pass the path of Cemu.exe as first argument.

set "MOD=%~dp0BotwFpv"
set "CEMU=%~1"
if "%CEMU%"=="" set "CEMU=%~dp0Cemu.exe"

if not exist "%CEMU%" (
    echo Cemu.exe not found. Put this file and the BotwFpv folder next to Cemu.exe.
    pause
    exit /b 1
)
if not exist "%MOD%\layer\BotwFpv.dll" (
    echo The BotwFpv folder is missing next to this file.
    pause
    exit /b 1
)

for %%I in ("%CEMU%") do set "CEMU_DIR=%%~dpI"
set "DATA=%APPDATA%\Cemu"
if exist "%CEMU_DIR%portable\" set "DATA=%CEMU_DIR%portable"

xcopy "%MOD%\graphicPack" "%DATA%\graphicPacks\BotwFpv\" /E /I /Y /Q >nul
if errorlevel 1 (
    echo Could not copy the graphic pack to "%DATA%\graphicPacks".
    pause
    exit /b 1
)

set "VK_LAYER_PATH=%MOD%\layer"
set "VK_INSTANCE_LAYERS=VK_LAYER_ANTONE_botwfpv"
start "" /D "%CEMU_DIR%." "%CEMU%"
