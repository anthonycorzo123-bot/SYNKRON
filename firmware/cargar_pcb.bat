@echo off
rem Sube build_pcb\sincronizacion_pcb.ino.merged.bin a la ESP32 con esptool.
rem Uso: cargar_pcb.bat COM3 [baudios]   (por defecto COM3 y 460800)
rem esptool debe estar en el PATH (pip install esptool), o indicar su ruta en la variable ESPTOOL.
rem Antes: poner la placa en modo carga (mantener BOOT, presionar y soltar EN, soltar BOOT).
setlocal
cd /d "%~dp0"
set PUERTO=%1
if "%PUERTO%"=="" set PUERTO=COM3
set BAUD=%2
if "%BAUD%"=="" set BAUD=460800
if "%ESPTOOL%"=="" set ESPTOOL=esptool
"%ESPTOOL%" --chip esp32 --port %PUERTO% --baud %BAUD% --before no-reset --after hard-reset write-flash 0x0 "build_pcb\sincronizacion_pcb.ino.merged.bin" > carga_pcb.log 2>&1
echo TERMINADO %ERRORLEVEL% >> carga_pcb.log
type carga_pcb.log
