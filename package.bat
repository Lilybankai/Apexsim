@echo off
setlocal EnableDelayedExpansion
rem ---- Package the APEXSIM demo ----
rem   package.bat                 public demo: builds Release, assembles dist\APEXSIM\, zips dist\APEXSIM-demo.zip
rem   package.bat private         PRIVATE build for personal use: also bundles the local-only third-party assets
rem                               (data\sounds\, and from M6 the car model into data\cars\bmw_m4_gt3\model\) into
rem                               dist\APEXSIM-PRIVATE\ and dist\APEXSIM-demo-PRIVATE-do-not-distribute.zip
rem   add "nobuild" to either to skip the build (use build\APEXSIM.exe as it is)
rem Public package: APEXSIM.exe, data\ (shaders, textures, tracks, credits) WITHOUT data\sounds\ and WITHOUT any
rem data\cars\*\model\ (the procedural synth and the procedural car are the shipped defaults), README_PLAYER.txt,
rem licenses\, and a warm shader cache (build\shadercache; stale entries are ignored at run time).
rem Private car model source: %APEXSIM_ASSETS%\bmw_m4_gt3_evo (default: %USERPROFILE%\Documents\apexsim_assets).
cd /d "%~dp0"
set "PRIVATE=0"
set "NOBUILD=0"
for %%A in (%*) do (
  if /i "%%~A"=="private" set "PRIVATE=1"
  if /i "%%~A"=="nobuild" set "NOBUILD=1"
)
if "%NOBUILD%"=="0" (
  call "%~dp0build.bat" || goto :fail
)
if not exist build\APEXSIM.exe ( echo build\APEXSIM.exe missing & goto :fail )
if not defined APEXSIM_ASSETS set "APEXSIM_ASSETS=%USERPROFILE%\Documents\apexsim_assets"

if "%PRIVATE%"=="1" (
  set "OUT=dist\APEXSIM-PRIVATE"
  set "ZIP=dist\APEXSIM-demo-PRIVATE-do-not-distribute.zip"
) else (
  set "OUT=dist\APEXSIM"
  set "ZIP=dist\APEXSIM-demo.zip"
)
if exist "!OUT!" rmdir /s /q "!OUT!"
if exist "!ZIP!" del /q "!ZIP!"
if not exist dist mkdir dist
mkdir "!OUT!" || goto :fail

copy /y build\APEXSIM.exe "!OUT!\" >nul || goto :fail
rem data without local-only assets (robocopy exit codes below 8 are success)
robocopy data "!OUT!\data" /E /XD "%CD%\data\sounds" model /XF *.tmp /NFL /NDL /NJH /NJS /NP >nul
if errorlevel 8 goto :fail
if exist "!OUT!\data\sounds" ( echo data\sounds must not be in the base copy & goto :fail )
if exist "!OUT!\data\cars\bmw_m4_gt3\model" ( echo the car model must not be in the base copy & goto :fail )
copy /y tools\package\README_PLAYER.txt "!OUT!\README_PLAYER.txt" >nul || goto :fail
mkdir "!OUT!\licenses"
copy /y tools\package\licenses\*.txt "!OUT!\licenses\" >nul || goto :fail
if exist build\shadercache (
  robocopy build\shadercache "!OUT!\shadercache" *.cso /NFL /NDL /NJH /NJS /NP >nul
)

if "%PRIVATE%"=="1" (
  echo PRIVATE package: adding local-only third-party assets
  if exist data\sounds (
    robocopy data\sounds "!OUT!\data\sounds" /E /XF *.tmp /NFL /NDL /NJH /NJS /NP >nul
    if errorlevel 8 goto :fail
    echo   + data\sounds
  ) else echo   ^(no data\sounds: synth only^)
  if exist "!APEXSIM_ASSETS!\bmw_m4_gt3_evo" (
    robocopy "!APEXSIM_ASSETS!\bmw_m4_gt3_evo" "!OUT!\data\cars\bmw_m4_gt3\model" /E /NFL /NDL /NJH /NJS /NP >nul
    if errorlevel 8 goto :fail
    copy /y tools\package\private\LICENSE_NOTE.txt "!OUT!\data\cars\bmw_m4_gt3\model\LICENSE_NOTE.txt" >nul
    rem the preprocessed model cache (geometry + BC7/BC5 textures), so the first start does not rebake
    if exist data\cars\bmw_m4_gt3\model\cache\car.bin (
      robocopy data\cars\bmw_m4_gt3\model\cache "!OUT!\data\cars\bmw_m4_gt3\model\cache" car.bin *.dds /NFL /NDL /NJH /NJS /NP >nul
      if errorlevel 8 goto :fail
      echo   + data\cars\bmw_m4_gt3\model\cache ^(preprocessed^)
    )
    echo   + data\cars\bmw_m4_gt3\model ^(the real car model, M6^)
  ) else echo   ^(no car model found in !APEXSIM_ASSETS!\bmw_m4_gt3_evo^)
  copy /y tools\package\private\README_PRIVATE.txt "!OUT!\README_PRIVATE.txt" >nul || goto :fail
  copy /y tools\package\private\LICENSE_NOTE.txt "!OUT!\LICENSE_NOTE.txt" >nul || goto :fail
)

powershell -NoProfile -Command "Compress-Archive -Path '!OUT!' -DestinationPath '!ZIP!' -CompressionLevel Optimal -Force" || goto :fail
for %%F in ("!ZIP!") do echo PACKAGE OK: %%~fF  (%%~zF bytes)
exit /b 0
:fail
echo PACKAGE FAILED
exit /b 1
