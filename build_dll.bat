@echo off
setlocal
cd /d "%~dp0"
where cmake >nul 2>&1
if errorlevel 1 (
    echo [FAILURE] cmake not found on PATH.
    if /i not "%~1"=="/nopause" pause
    exit /b 1
)
if not exist build\CMakeCache.txt (
    echo [1/3] Configuring CMake build files...
    cmake -B build -S . -DCMAKE_BUILD_TYPE=Release
    if errorlevel 1 goto :failed
) else (
    echo [1/3] CMake build files already configured.
)
echo [2/3] Building halsim_bananasim in Release mode...
cmake --build build --config Release --target halsim_bananasim --parallel
if errorlevel 1 goto :failed
if not exist build\Release\halsim_bananasim.dll (
    echo [FAILURE] Expected DLL build\Release\halsim_bananasim.dll was not produced.
    goto :failed
)
echo [SUCCESS] halsim_bananasim built: %CD%\build\Release\halsim_bananasim.dll
echo [3/3] Copying DLL to C:\Rototics\FRC\Libs...
if exist "C:\Rototics\FRC\Libs\" (
    copy /Y "build\Release\halsim_bananasim.dll" "C:\Rototics\FRC\Libs\halsim_bananasim.dll" >nul
    if errorlevel 1 (
        echo [FAILURE] Could not copy DLL to C:\Rototics\FRC\Libs\halsim_bananasim.dll.
        echo [FAILURE] If robot simulation is running, stop it first so the DLL is not locked.
        goto :failed
    )
    echo [SUCCESS] DLL copied to: C:\Rototics\FRC\Libs\halsim_bananasim.dll
) else (
    echo [WARNING] C:\Rototics\FRC\Libs does not exist, so the DLL was not copied.
    echo [WARNING] Copy it manually from: %CD%\build\Release\halsim_bananasim.dll
)
if /i not "%~1"=="/nopause" pause
exit /b 0
:failed
set ERR=%ERRORLEVEL%
if "%ERR%"=="0" set ERR=1
echo [FAILURE] DLL build failed with error %ERR%.
if /i not "%~1"=="/nopause" pause
exit /b %ERR%
