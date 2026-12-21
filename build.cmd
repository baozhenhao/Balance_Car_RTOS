@echo off
cd /d "%~dp0"
where arm-none-eabi-gcc >nul 2>nul
if errorlevel 1 (
  echo arm-none-eabi-gcc not found in PATH.
  echo Please install GNU Arm Embedded Toolchain / STM32CubeIDE and add its bin to PATH.
  pause
  exit /b 1
)
cmake --preset Debug
if errorlevel 1 (echo CONFIGURE FAILED & pause & exit /b 1)
cmake --build build\Debug
if errorlevel 1 (echo BUILD FAILED & pause & exit /b 1)
echo BUILD OK
pause
