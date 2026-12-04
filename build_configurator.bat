@echo off
setlocal
cd /d "%~dp0"
where cmake >nul 2>&1
if errorlevel 1 (
    echo [FAILURE] cmake not found on PATH.
    if /i not "%~1"=="/nopause" pause
    exit /b 1
)
echo [1/2] Configuring CMake build files...
cmake -B build -S . -DCMAKE_BUILD_TYPE=Release
if errorlevel 1 goto :failed
echo [2/2] Building SidecarConfigurator in Release mode...
cmake --build build --config Release --target SidecarConfigurator --parallel
if errorlevel 1 goto :failed
if not exist build\Release\SidecarConfigurator.exe (
    echo [FAILURE] Expected executable build\Release\SidecarConfigurator.exe was not produced.
    goto :failed
)
echo [SUCCESS] SidecarConfigurator built: build\Release\SidecarConfigurator.exe
if /i not "%~1"=="/nopause" pause
exit /b 0
:failed
set ERR=%ERRORLEVEL%
if "%ERR%"=="0" set ERR=1
echo [FAILURE] Build failed with error %ERR%.
if /i not "%~1"=="/nopause" pause
exit /b %ERR%
