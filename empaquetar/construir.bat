@echo off
cd /d "%~dp0"
set HMI=%~dp0..\hmi
set M3D=%~dp0..\impresion\3d
set LOG=%~dp0construir.log
echo INICIO > "%LOG%"
python -m PyInstaller --noconfirm --clean --windowed --name HMI_Sincronizacion --icon "%~dp0icono.ico" ^
 --distpath dist --workpath build --specpath build ^
 --paths "%HMI%" ^
 --add-data "%M3D%\*.stl;impresion\3d" ^
 --add-data "%M3D%\ensamble_3d.json;impresion\3d" ^
 --collect-submodules pyqtgraph --collect-submodules OpenGL ^
 --hidden-import serial.tools.list_ports ^
 --exclude-module tkinter --exclude-module matplotlib --exclude-module scipy --exclude-module pandas ^
 "%HMI%\hmi_sincronizacion.py" >> "%LOG%" 2>&1
if errorlevel 1 (echo FALLO_PYINSTALLER >> "%LOG%" & exit /b 1)
"%LOCALAPPDATA%\Programs\Inno Setup 6\ISCC.exe" instalador.iss >> "%LOG%" 2>&1
if errorlevel 1 (echo FALLO_INNO >> "%LOG%" & exit /b 2)
echo TERMINADO 0 >> "%LOG%"
