@echo off
setlocal

set "ENGINE_ROOT=C:\Program Files\Epic Games\UE_5.8"
set "UBT_BATCH=%ENGINE_ROOT%\Engine\Build\BatchFiles\Build.bat"
set "PROJECT_FILE=C:\Users\AldertLake\Documents\Unreal Projects\CombatZone\CombatZone.uproject"
set "TARGET=CombatZoneEditor"
set "PLATFORM=Win64"
set "CONFIG=Development"

if not exist "%UBT_BATCH%" (
    echo Unreal Build.bat not found:
    echo %UBT_BATCH%
    exit /b 1
)

if not exist "%PROJECT_FILE%" (
    echo Unreal project not found:
    echo %PROJECT_FILE%
    exit /b 1
)

echo Building %TARGET% %PLATFORM% %CONFIG%...
call "%UBT_BATCH%" %TARGET% %PLATFORM% %CONFIG% "%PROJECT_FILE%" -NoHotReloadFromIDE
set "BUILD_EXIT=%ERRORLEVEL%"

if not "%BUILD_EXIT%"=="0" (
    echo.
    echo Build failed with exit code %BUILD_EXIT%.
    exit /b %BUILD_EXIT%
)

echo.
echo Build succeeded.
exit /b 0
