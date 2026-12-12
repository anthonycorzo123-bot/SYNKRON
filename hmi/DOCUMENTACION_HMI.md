# HMI de sincronización llave–disco: documentación

App de escritorio en Python para controlar y mostrar el sistema. Habla con la ESP32 (firmware `sincronizacion_pcb` v0.10) por USB, o con un simulador de las plantas cuando no hay placa.
El código no lleva comentarios; toda la explicación está en este archivo.

---

## 1. Cómo abrirla

- **Doble clic en `hmi\abrir_hmi.bat`** (o `python hmi_sincronizacion.py` desde la carpeta `hmi`).
- **Requisitos (los del desarrollo):** Python 3.12, PyQt6 6.12, pyqtgraph 0.14, numpy 2.5, pyserial 3.5 y PyOpenGL.
  En otro PC: `python -m pip install PyQt6 pyqtgraph numpy pyserial PyOpenGL`.
- **Antes de conectar a la ESP32:** si MATLAB tiene el puerto abierto, ejecutar `esp('cerrar')`. Un puerto COM solo lo puede usar un programa a la vez.
- Al abrir el puerto, la HMI apaga DTR y RTS (igual que `esp.m`), para no resetear la ESP32.

---

## 2. Archivos

| Archivo | Contenido |
|---|---|
| `hmi_sincronizacion.py` | Ventana principal: controles, gráficas, consola, resultados y registro de datos |
| `vista3d.py` | Gemelo digital 3D: carga los STL de `impresion\3d` según `ensamble_3d.json` y los mueve con la telemetría |
| `vista.py` | Vista virtual 2D (respaldo si no hay OpenGL o faltan los STL) |
| `enlace.py` | Conexión: `EnlaceSerial` (ESP32 por COM, en un hilo aparte) y `EnlaceSimulador` (ESP32 virtual en tiempo real) |
| `simulador.py` | ESP32 virtual: plantas no lineales de los 3 motores + la misma lógica del firmware |
| `abrir_hmi.bat` | Lanzador |

Datos que guarda (en `datos\hmi\` del repositorio; la versión instalada usa `Documentos\HMI_Sincronizacion`):

| Archivo | Cuándo |
|---|---|
| `telemetria_<fecha>_<puerto>.csv` | Toda la sesión, cada 50 ms (los mismos campos de la telemetría) |
| `<fecha>_prueba<n>[_<estrategia>][_sim].csv` | Al terminar cada prueba: el CSV completo de 10 ms que envía la ESP32 |
| `resultados.csv` | Una fila por prueba terminada: fecha, hora, prueba, estrategia, velocidad, resultado, rms y máximo del error |

---

## 3. Pantalla

**Estilo visual:** regla 60-30-10 con Basalto (`#24272b`, fondos y paneles), Hueso (`#e9e3d7`, textos y botón PARADA) y Azul glaciar (`#a7d8ea`, acentos: botones principales, estado de inserción activo y curvas). Los botones tienen un glassmorfismo sutil (degradado translúcido con borde superior más claro). Los colores de estado se mantienen por seguridad: verde LISTO, rojo PARO, ámbar SIN DATOS. Todo el estilo está en `ESTILO` y en las constantes `BASALTO`, `HUESO` y `GLACIAR` de `hmi_sincronizacion.py`. Cada gráfica tiene un botón ⛶ para ampliarla o restaurarla. Los mandos se deshabilitan mientras no hay conexión.

**Panel izquierdo:**

| Control | Envía | Nota |
|---|---|---|
| Puerto + Conectar | `T1`, `?` | La lista incluye los COM disponibles y "Simulador". ↻ refresca la lista |
| Indicador de estado | — | DESARMADO (gris), LISTO (verde), PARO (rojo), SIN DATOS (amarillo: no llega telemetría hace 0,6 s), SIN CONEXIÓN |
| Paro virtual | — | Solo con el simulador: hace de botón de paro físico |
| Estrategia, Velocidad M3, Duración, Con inserción, Profundidad | — | Se envían al pulsar Inicio |
| Rearme | `k` | |
| Alinear | `a`, diálogo, `a` | Si se cancela el diálogo, envía `x` |
| Cero M2 | `h` | Con el carro retraído. Obligatorio antes de insertar |
| Inicio | `w<v>`, `m<e>`, y luego `p<mm>` + `e` (con inserción) o `l<duración>` | |
| PARADA (o tecla **Esc**) | `x` | La protección real sigue siendo el paro físico |
| Perturbación | `P<duty>,<ms>` | Solo durante una sincronización |
| Pruebas de lazo | `1`, `3`, `4`, `2`, `s` | |

**Gemelo digital 3D (arriba).** Lo usa si existen `impresion\3d\ensamble_3d.json` y PyOpenGL; si no, muestra la vista 2D de más abajo.
- Carga los 16 STL del JSON con sus colores, en coordenadas del ensamble. Convierte los ejes de Fusion (Y arriba) a los de pyqtgraph (Z arriba): (x, y, z) → (x, −z, y).
- Movimientos, a partir de la telemetría:
  - el disco gira `thd_deg` sobre su eje;
  - el piñón de M3 gira `thd_deg / −0,48`;
  - el carro se traslada `x2_mm` hacia el disco;
  - la llave gira `th1_deg` sobre su eje y avanza con el carro;
  - el engrane de M2 gira `x2 / 21,7 mm` rad.
- Entre lecturas de telemetría extrapola el ángulo con la velocidad (hasta 100 ms) y se dibuja a 60 cuadros por segundo.
- **Barra superior:**
  - vistas Iso, Lado, Disco (desde atrás del disco, para ver la llave entrar en la ranura), Llave (desde el lado de la llave) y Arriba;
  - selector de llave: **un plano** (`llave_v10.stl`, por defecto; profundidad 48 mm) o **dos hojas** (`llave.stl`; profundidad 48,34 mm);
  - **Invertir giro**, por si en la PCB algo gira al revés que en la realidad;
  - texto con los ángulos, el error, la posición de M2 y el estado de inserción.
- Con el ratón: arrastrar para rotar, rueda para zoom, Ctrl + arrastrar para desplazar.
- La llave se pone **roja** si la hoja está dentro de la ranura (11,42 < x2 < 46,42 mm) con |error| > 5° o sin sincronización. El marco se pone rojo con PARO.
- **Iluminación:** shader propio (`taller`: luz desde la cámara más una de relleno y luz ambiente), porque con el `shaded` de pyqtgraph las piezas negras no se veían. Los colores del JSON se aclaran un 12 % por la misma razón.
- Probado en este PC con la NVIDIA RTX 2050 (OpenGL 4.6): fluido, unos 138 000 triángulos.

**Vista 2D (respaldo):**
- **Frontal:** el disco con su ranura gira con el ángulo medido del disco (`thd_deg`) y la llave con el de M1 (`th1_deg`). Los 3 rodamientos están fijos.
  - Color de la llave según el error de fase: verde < 4°, ámbar < 8°, rojo ≥ 8°, gris sin sincronización.
  - Como la telemetría llega cada 50 ms, la animación extrapola con la velocidad (hasta 100 ms) para moverse a 60 cuadros por segundo.
- **Lateral:** la cremallera avanza según `x2_mm`. Muestra la llave de un plano (hoja de 17 mm, cuello y carro), el disco de 18 mm y las marcas de 11,42 mm (entra) y 46,42 mm (libre: la hoja ya salió por detrás).
  - Llave azul fuera de la ranura; verde dentro con |error| < 5°; roja dentro con |error| ≥ 5° (posible choque).
- Las dos vistas se enmarcan en rojo con PARO.
- **Medidas solo de dibujo** (`vista.py`): disco de 80 mm, ranura de 34 × 10 mm, llave de 30 × 6 mm y 82 mm de largo total. La vista 3D con los STL las reemplazará.

**Gráficas (centro, últimos 20 s):** velocidad de la llave y del disco (rad/s), error de fase con bandas de ±4° (verde) y ±8° (rojo), y posición de M2 con las líneas de 11,42 mm (entra) y 46,42 mm (libre). El eje Y se puede ampliar con la rueda del ratón.

**Abajo:**
- Estado de inserción, con 6 casillas: retraída, avanzando, atravesada, regresando, abortando, recuperando (solo se iluminan durante una prueba).
- Pestaña **Consola**: mensajes de la ESP32 y una línea de comando manual (por ejemplo `?`, `g1,2,10,0`, `G`).
- Pestaña **Resultados**: tabla de las pruebas terminadas.

---

## 4. Protocolo que interpreta

| Línea recibida | Qué hace la HMI |
|---|---|
| `T,...` (15 campos) | Actualiza gráficas, estado, vistas y el archivo de telemetría |
| `TH,...` | La ignora (es el encabezado) |
| `INICIO_DATOS ...` … `FIN_DATOS` | Captura el CSV completo y lo guarda en un archivo (no lo muestra línea por línea) |
| `Prueba N terminada: motivo. Error de fase: X grados rms, Y maximo.` | Agrega una fila a Resultados |
| Cualquier otra | La muestra en la consola |

Los campos de `T` están en `firmware\sincronizacion_pcb\DOCUMENTACION.md`, sección 8.

---

## 5. Simulador (`simulador.py`)

Es una ESP32 virtual: acepta los mismos comandos y responde con los mismos mensajes, la misma telemetría y el mismo CSV que el firmware. La HMI no distingue entre la placa y el simulador.

**Plantas.** Mismo modelo que `sim_lazo.m` y `sim_sincronizacion.m`:
- parte eléctrica R–L y parte mecánica J, B;
- fricción seca `Tf·tanh(w/2)`;
- punto duro del disco `Tf·(1 + 0,55·sin(0,48·θ))`;
- integración a 0,25 ms (40 pasos por ciclo de 10 ms).

Parámetros de `plantas_motores.m` (2026-12-05), calibrados con los ensayos en la PCB (TB6612 a 12 V): R y B de antes; K, J y Tf ajustados a la pendiente, la zona muerta y τ medidos.

| Motor | R (Ω) | K | J (kg·m²) | B | Tf (N·m) | Nota |
|---|---|---|---|---|---|---|
| M1 llave | 12,785 | 0,00975 | 1,342e-6 | 9,482e-7 | 2,80e-4 | 4,28 rad/s por duty, τ 0,16 s |
| M2 cremallera | 5,363 | 0,01232 | 1,722e-6 | 3,739e-7 | 4,65e-3 | En el eje del motor, reductora 56:1; el carro ya está incluido en J y Tf (identificado con carro) |
| M3 disco | 5,063 | 0,00748 | 1,102e-5 | 6,239e-5 | 2,71e-3 | 0,95 rad/s por duty, τ 0,15 s |

**Encoders:** cuantización real (44 cuentas por vuelta en M1 y M3, 2464 en M2), velocidad de 2 periodos y centro de la cuenta, igual que el firmware. Escala de M2: 21,7 mm/rad.

**Control:** el mismo del firmware v0.10 (PID, feedforward, cascada, lazo 5, rampa de duty, estrategias a–d, máquina de inserción, perturbación, paro y rearme), con las mismas ganancias por defecto: M1 vel PI 0,8/2, M1 fase PI 16/20, M2 PID 1700/1000/100, M3 vel PI 5,888/10,32, lazo 5 PI 5/3, FF M1 1091·D − 33, M3 242·D − 37. Inserción a 60 mm/s con perfil trapezoidal (600 mm/s², comando `B`), con la referencia de M2 que arranca en la posición actual del carro; solo aborta con la llave fuera del disco; error de fase filtrado a 150 ms.

Verificación sin interfaz (2026-12-05): pruebas 1, 3 y 2 terminan bien; `e` con M3 a −50 rad/s da inserción completa con 5,3° rms, y a −160 rad/s con 3,2° rms. En la placa: 7–8° rms en todo el rango (la diferencia es el ruido real del encoder de M1 y el punto duro del disco).

**Alinear:** en el simulador, el segundo `a` alinea la llave solo.

**Choque:** si la hoja está dentro de la ranura (11,42 < x < 46,42 mm) y el error **real** supera ±5° (holgura de la ranura), avisa `SIM: CHOQUE ...`. El error real viene del modelo, no del encoder.

**Resultados del simulador** (M3 a −50 rad/s, `s` de 8 s, después de alinear):

| Estrategia | rms | máx | Nota |
|---|---|---|---|
| a | 4,6° | 11,0° | La prueba real con el montaje viejo dio 4,6° rms |
| b | 4,7° | 12,6° | Con `P120,300`, la llave mantiene su velocidad; el disco se atrasa unos 55° y se realinea en 1–2 s |
| c | 4,8° | 11,0° | |
| d | 4,7° | 11,6° | |

Con `e` la llave atraviesa el disco, se realinea detrás y vuelve (estados 0 → 1 → 2 → 3 → 0) con las cuatro estrategias, en 5 a 8 s. Pero suele avisar choque: el error real llega a 5–8° con la hoja dentro, más que la holgura de ±5°. Coincide con lo que ya mostraba `sim_sincronizacion.m` y es el motivo del `Disco_embudo` (captura ~±12°).

**Limitaciones:**
- Los parámetros salen de la identificación de 2026-12-04/05; si cambia el montaje hay que repetirla (constructor de `EspVirtual`).
- No modela el contacto llave–disco.
- `G`, `D`, `v` y `u` solo se confirman, sin efecto.

---

## 6. Pendiente

- Empaquetar como `.exe` portátil con PyInstaller (`pyinstaller --onefile --windowed hmi_sincronizacion.py`) para usarla en un PC sin Python.
- Si se cambia el ensamble en Fusion, volver a exportar a `impresion\3d` con el mismo `ensamble_3d.json`: la HMI lo toma sola al abrirse.


## Instalador y ejecutable

- Generar: ejecutar `empaquetar\construir.bat` (PyInstaller + Inno Setup). Registro en `empaquetar\construir.log`.
- Resultado: `empaquetar\salida\Instalador_HMI_Sincronizacion.exe` (~41 MB). Incluye Python, librerias y modelos 3D; no requiere administrador ni internet.
- Se instala en `%LOCALAPPDATA%\Programs\HMI_Sincronizacion`, con accesos en menu Inicio y escritorio.
- Como ejecutable, los datos se guardan en `Documentos\HMI_Sincronizacion` (en desarrollo siguen en `datos\hmi`).
- La placa usa CH340: si el otro PC no muestra puerto COM, instalar el driver CH341SER de WCH.
- Tras cambiar el codigo de la HMI, volver a ejecutar `construir.bat`.
