@echo off
setlocal
cd /d "%~dp0"
where cmake >nul 2>&1
if errorlevel 1 (
    echo [FAILURE] cmake not found on PATH.
    if /i not "%~1"=="/nopause" pause
    exit /b 1
)
echo [1/3] Configuring CMake build files...
cmake -B build -S . -DCMAKE_BUILD_TYPE=Release
if errorlevel 1 goto :failed
echo [2/3] Building all targets in Release mode...
cmake --build build --config Release --parallel
if errorlevel 1 goto :failed
echo [3/3] Running test suite...
ctest --test-dir build -C Release --output-on-failure
if errorlevel 1 goto :failed
echo [SUCCESS] All tests compiled and passed.
if /i not "%~1"=="/nopause" pause
exit /b 0
:failed
set ERR=%ERRORLEVEL%
if "%ERR%"=="0" set ERR=1
echo [FAILURE] Build or tests failed with error %ERR%.
if /i not "%~1"=="/nopause" pause
exit /b %ERR%
