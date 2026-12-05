@echo off
setlocal
set "probeSource=%~dp0"
set "probeOutput=%~1"
if not exist "%VULKAN_SDK%\Include\vulkan\vulkan.h" exit /b 2
set "probeVsWhere=%ProgramFiles(x86)%\Microsoft Visual Studio\Installer\vswhere.exe"
for /f "usebackq delims=" %%i in (`"%probeVsWhere%" -latest -prerelease -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath`) do set "probeVs=%%i"
if not defined probeVs exit /b 2
call "%probeVs%\VC\Auxiliary\Build\vcvars64.bat" >nul
if errorlevel 1 exit /b %errorlevel%
pushd "%probeOutput%"
cl /nologo /std:c++20 /EHsc /O2 /W4 /I"%VULKAN_SDK%\Include" "%probeSource%Main.cpp" /Fe:M1GpuProbe.exe /link /LIBPATH:"%VULKAN_SDK%\Lib" vulkan-1.lib d3d12.lib dxgi.lib
set "probeExit=%errorlevel%"
popd
exit /b %probeExit%
