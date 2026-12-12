@echo off
cd /d "%~dp0"
python hmi_sincronizacion.py
if errorlevel 1 pause
