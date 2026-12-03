@echo off
cd /d "%~dp0"

echo ========================================================
echo        FRCBananaSim - Sidecar Configurator Build
echo ========================================================
echo.

if not exist build\CMakeCache.txt (
    echo [1/2] Generating CMake build files...
    cmake -B build -S . -DCMAKE_BUILD_TYPE=Release
    if errorlevel 1 goto :failed
)

echo [2/2] Building SidecarConfigurator in Release mode...
cmake --build build --config Release --target SidecarConfigurator
if errorlevel 1 goto :failed

echo --------------------------------------------------------
echo [SUCCESS] SidecarConfigurator built successfully!
echo Executable: build\Release\SidecarConfigurator.exe
echo ========================================================
goto :end

:failed
echo ========================================================
echo [FAILURE] Build encountered errors.
echo ========================================================

:end
echo.
pause
