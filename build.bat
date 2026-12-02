@echo off
setlocal
rem ---- Build APEXSIM with MSVC (Visual Studio 2022 Build Tools) ----
rem   build.bat          -> build\APEXSIM.exe + build\physics_test.exe + build\audio_test.exe + build\profile_test.exe
rem   build.bat debug    -> unoptimised with debug info
set "VSWHERE=%ProgramFiles(x86)%\Microsoft Visual Studio\Installer\vswhere.exe"
if not exist build mkdir build
if not exist build\obj mkdir build\obj
"%VSWHERE%" -latest -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath > build\vsdir.txt
set /p VSDIR=<build\vsdir.txt
if not defined VSDIR ( echo Visual Studio C++ Build Tools not found. & exit /b 1 )
call "%VSDIR%\VC\Auxiliary\Build\vcvars64.bat" >nul 2>nul || exit /b 1

set "OPT=/O2 /Oi /fp:fast /GL"
set "LOPT=/LTCG"
if /i "%1"=="debug" ( set "OPT=/Od /Zi" & set "LOPT=/DEBUG" )
set "CF=/nologo /std:c++20 %OPT% /EHsc /W3 /MT /MP /DUNICODE /D_UNICODE /DNOMINMAX /DWIN32_LEAN_AND_MEAN /D_CRT_SECURE_NO_WARNINGS /Ithird_party\imgui"

set CORE=src\core\ini.cpp src\physics\car_params.cpp src\physics\tyre.cpp src\physics\car.cpp src\track\track.cpp src\track\track_load.cpp src\track\surface_map.cpp src\track\racing_line.cpp src\sim\autopilot.cpp src\sim\assist.cpp

rem ---- physics test (headless) ----
cl %CF% tools\physics_test.cpp %CORE% src\ffb\ffb.cpp /Fo:build\obj\ /Fe:build\physics_test.exe /link %LOPT% || goto :fail

rem ---- audio test (headless, offline render + analysis) ----
cl %CF% tools\audio_test.cpp src\audio\audio.cpp src\audio\miniaudio_impl.cpp %CORE% /Fo:build\obj\ /Fe:build\audio_test.exe /link %LOPT% ole32.lib winmm.lib user32.lib || goto :fail

rem ---- build id for settings profiles (the git commit, if git is available) ----
set "GITREV="
for /f %%i in ('git rev-parse --short HEAD 2^>nul') do set "GITREV=%%i"
if not defined GITREV set "GITREV=unknown"
set "VERDEF=/DAPEXSIM_COMMIT=\"%GITREV%\""

rem ---- settings profile test (headless: save/load round trip, clamping, cross-PC defaults) ----
cl %CF% %VERDEF% tools\profile_test.cpp src\app\profiles.cpp src\app\settings.cpp src\core\ini.cpp src\core\log.cpp /Fo:build\obj\ /Fe:build\profile_test.exe /link %LOPT% shell32.lib ole32.lib user32.lib || goto :fail

rem ---- game ----
set IMGUI=third_party\imgui\imgui.cpp third_party\imgui\imgui_draw.cpp third_party\imgui\imgui_tables.cpp third_party\imgui\imgui_widgets.cpp third_party\imgui\imgui_impl_win32.cpp third_party\imgui\imgui_impl_dx11.cpp
set APP=src\app\main.cpp src\app\settings.cpp src\app\profiles.cpp src\app\ui.cpp src\app\menu.cpp src\core\log.cpp src\platform\input.cpp src\ffb\ffb.cpp src\sim\sim.cpp src\render\renderer.cpp src\render\texture.cpp src\render\mesh.cpp src\render\scene.cpp src\render\vegetation.cpp src\render\trackside.cpp src\render\cockpit.cpp src\render\car_model.cpp src\render\particles.cpp src\app\displays.cpp src\audio\audio.cpp src\audio\miniaudio_impl.cpp
if exist src\app\main.cpp (
  cl %CF% %VERDEF% %APP% %CORE% %IMGUI% /Fo:build\obj\ /Fe:build\APEXSIM.exe /link %LOPT% /SUBSYSTEM:WINDOWS user32.lib gdi32.lib d3d11.lib dxgi.lib d3dcompiler.lib dinput8.lib dxguid.lib xinput.lib winmm.lib ole32.lib windowscodecs.lib shell32.lib uuid.lib || goto :fail
)
echo BUILD OK
exit /b 0
:fail
echo BUILD FAILED
exit /b 1
