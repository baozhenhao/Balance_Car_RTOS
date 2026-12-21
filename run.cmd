@echo off
cd /d "%~dp0"
cmake --build build\Debug
if errorlevel 1 (echo BUILD FAILED & pause & exit /b 1)
echo.
echo ==== FLASHING ====
where STM32_Programmer_CLI >nul 2>nul
if errorlevel 1 (
  set "CLI=C:\ST\STM32CubeIDE_1.19.0\STM32CubeIDE\plugins\com.st.stm32cube.ide.mcu.externaltools.cubeprogrammer.win32_2.2.200.202503041107\tools\bin\STM32_Programmer_CLI.exe"
) else (
  set "CLI=STM32_Programmer_CLI"
)
if not exist "%CLI%" (
  if not "%CLI%"=="STM32_Programmer_CLI" echo STM32_Programmer_CLI not found. Edit run.cmd or add it to PATH. & pause & exit /b 1
)
"%CLI%" -c port=SWD -w "%~dp0build\Debug\car_rtos.elf" -v -rst
echo.
echo ==== DONE ====
pause
