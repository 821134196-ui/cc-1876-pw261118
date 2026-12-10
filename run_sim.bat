@echo off
rem ============================================================================
rem run_sim.bat - Build and run the self-checking simulation (Icarus Verilog)
rem
rem Requirements (already installed and on PATH):
rem   * Icarus Verilog for Windows (iverilog.exe, vvp.exe)
rem     https://bleyer.org/icarus/  (or the official Icarus Verilog build)
rem
rem Usage:
rem   run_sim.bat            run all self-checks
rem   run_sim.bat +vcd      also dump build\wave.vcd for GTKWave
rem
rem Exit code 0 means the TB printed "ALL SELF-CHECK TESTS PASSED".
rem ============================================================================
setlocal enabledelayedexpansion
cd /d "%~dp0"
if not exist build mkdir build

echo [1/2] Compiling rtl\window_capture.v + tb\tb_window_capture.v ...
iverilog -g2012 -Wall -o build\sim.vvp rtl\window_capture.v tb\tb_window_capture.v
if errorlevel 1 (
    echo.
    echo [ERROR] iverilog compilation failed.
    exit /b 1
)

echo [2/2] Running vvp self-checking testbench ...
vvp build\sim.vvp %* > build\sim.log 2>&1
set VVP_RC=%ERRORLEVEL%
type build\sim.log

findstr /C:"ALL SELF-CHECK TESTS PASSED" build\sim.log >nul
if errorlevel 1 (
    echo.
    echo [FAIL] Simulation did not report PASS ^(vvp exit %VVP_RC%^). See build\sim.log
    exit /b 1
)

echo.
echo [PASS] Simulation completed successfully.
if /I "%~1"=="+vcd" echo       Waveform: wave.vcd in the current directory (open with GTKWave)
exit /b 0
