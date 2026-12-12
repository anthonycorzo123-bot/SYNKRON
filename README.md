# Sincronización llave–disco con inserción automática

Proyecto de **Control Industrial I** · Ingeniería Mecatrónica · Universidad de Pamplona
Competencia: XIX Olimpiadas de Robótica, categoría Control Automático (diciembre de 2026)
Desarrollo: Juan

<p align="center">
  <img src="docs/figuras/ensamble_iso.png" width="520" alt="Modelo 3D del mecanismo">
</p>

Un disco con una ranura gira de forma continua. Una llave montada en un carro tiene que entrar en esa ranura **sin detener el disco**. Para eso, el sistema hace girar la llave a la misma velocidad y en la misma fase que el disco. Cuando el error de fase se mantiene pequeño durante un tiempo, una cremallera empuja la llave a través de la ranura, la deja salir por detrás del disco y la retira. Todo funciona en lazo cerrado y de forma automática.

Es el mismo problema que resuelven en la industria las levas electrónicas y la sincronización de ejes: corte al vuelo, etiquetado, envasado o ensamble de piezas en movimiento.

📄 **Informe completo:** [`docs/Informe_proyecto_control.pdf`](docs/Informe_proyecto_control.pdf)

---

## Resultados principales (pruebas reales en la PCB)

- Inserción completa al primer intento con las estrategias **a**, **b** y **d**. Error de fase de **4–6° rms** (máximo de 12–25°).
- Velocidad máxima confiable: disco a **~105 rad/s** (M3 a −220 rad/s, su máximo físico), con inserción a 160 mm/s. Resultado: 4 de 4 repeticiones con la estrategia a.
- Lazos de velocidad: M1 sigue 150 rad/s con 151,2 ± 2,7 rad/s; M3 sigue 55 rad/s con 54,7 ± 4,4 rad/s.
- Maestro virtual (estrategia b): si se perturba el disco, la llave mantiene su velocidad y el disco se realinea en 1–2 s.
- Paro de emergencia físico con enclavamiento: corta la potencia de los motores por hardware y exige rearme manual.

<p align="center">
  <img src="docs/figuras/real_estrategia_b.png" width="720" alt="Estrategia b con inserción, prueba real">
</p>

## El sistema

| Eje | Motor | Variable controlada | Controlador |
|---|---|---|---|
| M3 · disco | JGB37-520, piñón 12 → disco 25 (θ_disco = −0,48·θ_M3) | Velocidad | PI + feedforward |
| M1 · llave | JGB37-520, llave directa en el eje (1:1), montado en el carro | Fase respecto al disco | Cascada PI (fase) + PI (velocidad) + feedforward |
| M2 · cremallera | JGB37-520 con reductora 56:1, engrane de 24 dientes | Posición del carro | PID + perfil trapezoidal |

- **Controlador:** ESP32 DevKit de 30 pines con 2 drivers TB6612FNG. Lazo de 10 ms en FreeRTOS (núcleo 0), PWM de 20 kHz y 11 bits, y encoders leídos con el contador por hardware (PCNT).
- **Sensores:** encoders Hall de 44 cuentas por vuelta en M1 y M3 (8,2° por cuenta) y de 2464 cuentas por vuelta de salida en M2.
- **Holgura de la ranura:** unos ±5°. La inserción arranca cuando el error filtrado está dentro de ±4° durante 0,3 s, y aborta por encima de 8° (histéresis).
- **Supervisión:** HMI de escritorio en Python con gráficas en vivo, gemelo digital 3D y un simulador de la planta.

### Estrategias de sincronización

| | Estrategia | Idea | Estado |
|---|---|---|---|
| a | Maestro–esclavo | El disco gira a su velocidad y la llave lo sigue en fase | Probada, la más robusta |
| b | Maestro virtual | Ambos siguen un eje virtual; si se perturba el disco, la llave no se entera y el disco se realinea | Probada |
| c | Sentidos contrarios | La llave arranca girando al revés, invierte y engancha la fase | Funciona en simulación; en la placa falló por una falla de hardware en el canal de M1 |
| d | Encuentro planificado | Trayectoria de tiempo mínimo para coincidir en fase y velocidad sin detenerse | Probada |

## Estructura del repositorio

```
├── firmware/
│   ├── sincronizacion_pcb/      Firmware v0.10 de la ESP32 (C++ / Arduino-ESP32) + DOCUMENTACION.md
│   ├── compilar_pcb.bat         Compila con arduino-cli
│   ├── cargar_pcb.bat           Sube el binario con esptool
│   └── historico/               Firmwares anteriores (montaje con L298N/DRV8833 y prueba de vibración)
├── hmi/                         HMI en Python (PyQt6 + pyqtgraph), simulador y gemelo 3D + DOCUMENTACION_HMI.md
├── empaquetar/                  Scripts para generar el instalador (PyInstaller + Inno Setup) y la versión portable
├── scripts/                     Scripts de MATLAB: modelos, validación, sintonía (ZN, relé, LGR, AG), simulación
├── modelos/                     Modelos de Simulink (plantas y lazos de control)
├── datos/                       Constantes finales, identificación, sintonía y CSV de las pruebas reales
│   ├── ident_inicial/           Datos crudos de la identificación inicial (los usan scripts/paso01–03)
│   ├── hmi/                     Registros guardados por la HMI
│   └── respaldo_L298N/          Scripts y resultados de la etapa con drivers L298N/DRV8833
├── imagenes/                    Gráficas generadas por los scripts (validación, sintonía, Simulink, real vs. simulación)
├── impresion/                   STL de impresión del montaje (los usa el gemelo 3D de la HMI) y disco con embudo
├── cad/                         Diseño mecánico en Fusion 360: .f3d, ensamble STEP, STL, planos PDF y renders
├── pcb/version_L298N_DRV8833/   Proyecto KiCad de la placa de la etapa anterior (ver nota abajo)
└── docs/                        Informe del proyecto, guía de comandos serial y figuras
```

## Cómo usarlo

### Firmware (ESP32)

Requisitos: [arduino-cli](https://arduino.github.io/arduino-cli/) con el paquete `esp32` de Espressif (desarrollado con la versión 3.3.12, placa *ESP32 Dev Module*). No usa librerías externas. Para subir el binario hace falta `esptool` (`pip install esptool`).

```bat
firmware\compilar_pcb.bat
:: poner la placa en modo carga: mantener BOOT, presionar y soltar EN, soltar BOOT
firmware\cargar_pcb.bat COM3
```

El puerto serial trabaja a **921 600 baudios**. Los comandos están en [`docs/Guia_comandos_serial.txt`](docs/Guia_comandos_serial.txt) y la explicación completa del firmware en [`firmware/sincronizacion_pcb/DOCUMENTACION.md`](firmware/sincronizacion_pcb/DOCUMENTACION.md).

Secuencia típica: `k` (rearme) → `h` (cero del carro) → `a` … `a` (alinear la llave a mano) → `ma` (estrategia) → `w-50` (velocidad del disco) → `e` (sincronización con inserción).

### HMI

```bat
cd hmi
python -m pip install -r requirements.txt
python hmi_sincronizacion.py
```

En la lista de puertos aparece **"Simulador"**: es una ESP32 virtual con el modelo no lineal de los tres motores y la misma lógica del firmware. Sirve para practicar sin la placa. La placa usa el chip USB CH340; si Windows no muestra el puerto COM, hay que instalar el driver CH341SER de WCH. Documentación completa: [`hmi/DOCUMENTACION_HMI.md`](hmi/DOCUMENTACION_HMI.md).

El instalador para Windows (`Instalador_HMI_Sincronizacion.exe`) y la versión portable se generan con `empaquetar\construir.bat` y `empaquetar\armar_portable.bat`.

### MATLAB / Simulink

Todos los scripts calculan las rutas a partir de su propia ubicación, así que se pueden correr desde cualquier carpeta.

```matlab
addpath('scripts')
[P, Ls] = cargar_proyecto();          % parámetros de los motores + lazos
sim_sincronizacion(...)               % sincronización completa con la máquina de inserción
esp('baud', 921600); esp('?')         % hablar con la ESP32 desde MATLAB (esp('com','COM4') cambia el puerto)
```

- Parámetros de las plantas: `scripts/plantas_motores.m`.
- Ganancias elegidas: `datos/eleccion.mat`.
- Valores finales medidos en la placa: `datos/constantes_finales_20261205.txt` y `datos/sintonia_tb6612_20261205.txt`.

## Limitaciones conocidas

- **Resolución del encoder** (8,2° por cuenta): el error de fase no baja mucho de ~4° rms. Para mejorarlo se podría interpolar la fase por tiempo entre flancos o usar un encoder de más resolución.
- **Estrategia c:** el canal de M1 no conducía en sentido negativo (falla de conexión, no del algoritmo).
- **Fuente:** con M2 y M3 exigiendo corriente a la vez, la velocidad del disco cae de −220 a −174 rad/s.
- **Carrera:** a máxima velocidad, el carro llega a 0,6 mm del corte de seguridad.

## Notas

- **PCB:** el proyecto KiCad incluido (`pcb/version_L298N_DRV8833`) es de la placa de la etapa anterior (L298N + módulos DRV8833 HW-627 + INA219). El conexionado de la placa actual con TB6612FNG está en [`docs/figuras/cableado_pcb.png`](docs/figuras/cableado_pcb.png) y en la sección 3 del informe. El rótulo "6 V" del diagrama viene del diseño original; el sistema se opera a 12 V.
- Los números de este README salen del informe y de los archivos de `datos/` (pruebas del 4 y 5 de diciembre de 2026). Si cambia el montaje, pueden dejar de ser exactos.
