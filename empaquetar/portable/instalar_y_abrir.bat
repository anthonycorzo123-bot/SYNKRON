@echo off
setlocal
cd /d "%~dp0"
title HMI Sincronizacion
set VENV=%~dp0.venv
if exist "%VENV%\listo.txt" goto abrir

echo ============================================
echo  HMI Sincronizacion - primera instalacion
echo ============================================
set PY=
for %%P in ("%LOCALAPPDATA%\Programs\Python\Python313\python.exe" "%LOCALAPPDATA%\Programs\Python\Python312\python.exe" "%LOCALAPPDATA%\Programs\Python\Python311\python.exe") do if not defined PY if exist %%P set PY=%%~P
if not defined PY (py -3 -c "import sys" >nul 2>&1 && set PY=py -3)
if not defined PY (python -c "import sys" >nul 2>&1 && set PY=python)
if defined PY goto venv

echo No se encontro Python. Instalando Python 3.12 con winget...
winget install -e --id Python.Python.3.12 --scope user --silent --accept-package-agreements --accept-source-agreements
if exist "%LOCALAPPDATA%\Programs\Python\Python312\python.exe" set PY=%LOCALAPPDATA%\Programs\Python\Python312\python.exe
if defined PY goto venv
echo.
echo No se pudo instalar Python automaticamente.
echo Instale Python 3.12 desde la Microsoft Store o python.org y vuelva a ejecutar este archivo.
pause
exit /b 1

:venv
echo Usando: %PY%
if not exist "%VENV%\Scripts\python.exe" (
  "%PY%" -m venv "%VENV%" 2>nul || %PY% -m venv "%VENV%"
)
if not exist "%VENV%\Scripts\python.exe" (echo No se pudo crear el entorno. & pause & exit /b 1)
echo Instalando librerias (requiere internet, solo la primera vez)...
"%VENV%\Scripts\python.exe" -m pip install --upgrade pip --disable-pip-version-check -q
"%VENV%\Scripts\python.exe" -m pip install -r requirements.txt --disable-pip-version-check
if errorlevel 1 (echo Fallo la instalacion de librerias. Revise la conexion a internet. & pause & exit /b 1)
echo ok> "%VENV%\listo.txt"
powershell -NoProfile -ExecutionPolicy Bypass -Command "$s=(New-Object -ComObject WScript.Shell).CreateShortcut([Environment]::GetFolderPath('Desktop')+'\HMI Sincronizacion.lnk');$s.TargetPath='%~dp0instalar_y_abrir.bat';$s.WorkingDirectory='%~dp0';$s.IconLocation='%~dp0icono.ico';$s.WindowStyle=7;$s.Save()"
echo Instalacion completa. Se creo un acceso directo en el escritorio.

:abrir
start "" "%VENV%\Scripts\pythonw.exe" "%~dp0hmi\hmi_sincronizacion.py"
exit /b 0
