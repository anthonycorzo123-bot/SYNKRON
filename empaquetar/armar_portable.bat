@echo off
cd /d "%~dp0"
set R=%~dp0..
set T=%~dp0build\HMI_Sincronizacion
if exist "%~dp0build\HMI_Sincronizacion" rmdir /s /q "%~dp0build\HMI_Sincronizacion"
mkdir "%T%\hmi" "%T%\impresion\3d" "%T%\datos\hmi"
for %%F in (hmi_sincronizacion.py enlace.py simulador.py vista.py vista3d.py DOCUMENTACION_HMI.md) do copy /y "%R%\hmi\%%F" "%T%\hmi\" >nul
copy /y "%R%\impresion\3d\*.stl" "%T%\impresion\3d\" >nul
copy /y "%R%\impresion\3d\ensamble_3d.json" "%T%\impresion\3d\" >nul
copy /y "%~dp0portable\*.*" "%T%\" >nul
copy /y "%~dp0icono.ico" "%T%\" >nul
if not exist salida mkdir salida
if exist "salida\HMI_Sincronizacion_portable.zip" del "salida\HMI_Sincronizacion_portable.zip"
powershell -NoProfile -Command "Compress-Archive -Path '%T%' -DestinationPath '%~dp0salida\HMI_Sincronizacion_portable.zip' -CompressionLevel Optimal"
echo TERMINADO %ERRORLEVEL%
