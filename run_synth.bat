@echo off
rem ============================================================================
rem run_synth.bat - Synthesize window_capture with Yosys (Windows)
rem
rem Requirements (already installed and on PATH):
rem   * Yosys (yosys.exe), e.g. https://yosyshq.net/yosys/
rem
rem Outputs:
rem   build\synth.log                  full Yosys log (incl. stat)
rem   build\window_capture_synth.v    structural Verilog netlist
rem
rem The script runs `check` and fails if Yosys reports an error or any latch
rem cell is present in the statistics.
rem ============================================================================
setlocal
cd /d "%~dp0"
if not exist build mkdir build

echo Running Yosys synthesis (synth\synth.ys) ...
yosys -s synth\synth.ys > build\synth.log 2>&1
set YOSYS_RC=%ERRORLEVEL%
type build\synth.log

if not "%YOSYS_RC%"=="0" (
    echo.
    echo [ERROR] Yosys exited with code %YOSYS_RC%. See build\synth.log
    exit /b 1
)

findstr /I /R /C:"ERROR" build\synth.log >nul
if not errorlevel 1 (
    echo.
    echo [ERROR] Yosys log contains ERROR lines. See build\synth.log
    exit /b 1
)

rem Latch cells would appear as $_DLATCH_* / $latch in the statistics and in
rem the emitted netlist.  Use literal matching (/L) so '$' is not a regex.
findstr /I /L /C:"$_DLATCH" /C:"$latch" build\synth.log >nul
if not errorlevel 1 (
    echo.
    echo [FAIL] Latch cell found in Yosys log - RTL must be latch-free.
    exit /b 1
)
findstr /I /L /C:"$_DLATCH" /C:"$latch" build\window_capture_synth.v >nul
if not errorlevel 1 (
    echo.
    echo [FAIL] Latch cell found in build\window_capture_synth.v - RTL must be latch-free.
    exit /b 1
)

if not exist build\window_capture_synth.v (
    echo.
    echo [ERROR] Netlist build\window_capture_synth.v was not produced.
    exit /b 1
)

echo.
echo [PASS] Synthesis completed without errors or latches.
echo        Netlist: build\window_capture_synth.v
exit /b 0
