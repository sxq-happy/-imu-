@echo off
setlocal
set ARMCC_BIN=C:\Users\25764\AppData\Local\Keil_v5\ARM\ARMCC\bin
set OUT=%~dp0Output
if not exist "%OUT%" mkdir "%OUT%"

echo [1/3] Assembling startup...
"%ARMCC_BIN%\armasm.exe" --cpu Cortex-M3 --apcs=interwork --pd "__MICROLIB SETA 1" "%~dp0Drivers\CMSIS\startup_stm32f10x_md.s" -o "%OUT%\startup_stm32f10x_md.o" || goto :err

echo [2/3] Compiling C sources...
set CFLAGS=-c --cpu Cortex-M3 -DSTM32F10X_MD -D__MICROLIB -O2 --c99 --apcs=interwork -I"%~dp0Drivers\CMSIS" -I"%~dp0Drivers\BMI270" -I"%~dp0User"
"%ARMCC_BIN%\armcc.exe" %CFLAGS% "%~dp0Drivers\CMSIS\system_stm32f10x.c" -o "%OUT%\system_stm32f10x.o" || goto :err
"%ARMCC_BIN%\armcc.exe" %CFLAGS% "%~dp0Drivers\BMI270\bmi270_driver.c"   -o "%OUT%\bmi270_driver.o"   || goto :err
"%ARMCC_BIN%\armcc.exe" %CFLAGS% "%~dp0User\bsp_time.c"                  -o "%OUT%\bsp_time.o"        || goto :err
"%ARMCC_BIN%\armcc.exe" %CFLAGS% "%~dp0User\bsp_usart1.c"                -o "%OUT%\bsp_usart1.o"      || goto :err
"%ARMCC_BIN%\armcc.exe" %CFLAGS% "%~dp0User\bsp_spi1.c"                  -o "%OUT%\bsp_spi1.o"        || goto :err
"%ARMCC_BIN%\armcc.exe" %CFLAGS% "%~dp0User\bsp_tmc2209.c"               -o "%OUT%\bsp_tmc2209.o"     || goto :err
"%ARMCC_BIN%\armcc.exe" %CFLAGS% "%~dp0User\bsp_flash.c"                 -o "%OUT%\bsp_flash.o"       || goto :err
"%ARMCC_BIN%\armcc.exe" %CFLAGS% "%~dp0User\main.c"                      -o "%OUT%\main.o"            || goto :err

echo [3/3] Linking and generating HEX/BIN...
"%ARMCC_BIN%\armlink.exe" --cpu Cortex-M3 --library_type=microlib --strict --ro-base 0x08000000 --entry 0x08000000 --rw-base 0x20000000 --entry Reset_Handler --first __Vectors --summary_stderr --info summarysizes -o "%OUT%\stepper_imu_f103.axf" "%OUT%\startup_stm32f10x_md.o" "%OUT%\system_stm32f10x.o" "%OUT%\bmi270_driver.o" "%OUT%\bsp_time.o" "%OUT%\bsp_usart1.o" "%OUT%\bsp_spi1.o" "%OUT%\bsp_tmc2209.o" "%OUT%\bsp_flash.o" "%OUT%\main.o" || goto :err
"%ARMCC_BIN%\fromelf.exe" --i32combined --output="%OUT%\stepper_imu_f103.hex" "%OUT%\stepper_imu_f103.axf" || goto :err
"%ARMCC_BIN%\fromelf.exe" --bin --output="%OUT%\stepper_imu_f103.bin" "%OUT%\stepper_imu_f103.axf" || goto :err

echo.
echo [SUCCESS] Built: %OUT%\stepper_imu_f103.hex
exit /b 0

:err
echo [FAILED] Build stopped with error %errorlevel%.
exit /b %errorlevel%
