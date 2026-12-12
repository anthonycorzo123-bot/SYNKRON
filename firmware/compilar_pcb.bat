@echo off
rem Compila firmware\sincronizacion_pcb con arduino-cli (paquete esp32 de Espressif, placa "ESP32 Dev Module").
rem arduino-cli debe estar en el PATH, o indicar su ruta en la variable ARDUINO_CLI.
setlocal
cd /d "%~dp0"
if "%ARDUINO_CLI%"=="" set ARDUINO_CLI=arduino-cli
"%ARDUINO_CLI%" compile -b esp32:esp32:esp32 --warnings default --output-dir build_pcb sincronizacion_pcb > compilacion_pcb.log 2>&1
echo TERMINADO %ERRORLEVEL% >> compilacion_pcb.log
type compilacion_pcb.log
