# Firmware `sincronizacion_pcb`: documentación

Firmware de la PCB nueva: ESP32 DevKit de 30 pines, 2× TB6612FNG, motores de 12 V con encoder y paro NC de 2 contactos.
Paquete de placas `esp32` de Espressif 3.3.12, placa "ESP32 Dev Module". No usa librerías externas.
El código no lleva comentarios; toda la explicación está en este archivo.

Versión 0.10 (2026-12-05). La 0.10 agrega una protección de M2: si empuja con |u2| ≥ 200 y el encoder no cambia durante 0,5 s (tope o traba), corta con "M2 empujando sin moverse". La 0.9 cambia la rampa de M2 en la inserción por un perfil trapezoidal: acelera y frena con `B` (600 mm/s² por defecto) y llega a la profundidad sin pasarse. La 0.8 inserta a 60 mm/s por defecto (máximo controlado de M2) y arranca la referencia de M2 en la posición actual del carro al iniciar `e` (antes empezaba en 0 y podía jalar el carro de golpe a través del disco). La 0.7 solo aborta la inserción con la llave fuera del disco y filtra el error de fase con 150 ms (sección 14). La 0.6 es igual que la 0.5, con la escala de M2 medida (21,7 mm/rad), las ganancias y el feedforward reidentificados con TB6612 a 12 V, inserción a 30 mm/s y feedforward de velocidad opcional en M2. Ver la sección 14.

---

## 1. Archivos

| Archivo | Contenido |
|---|---|
| `sincronizacion_pcb.ino` | `setup()` y `loop()`. Orden de arranque: paro → serial → signos → sintonía → motores → encoders → registro → tarea de control |
| `config.h` | Todos los números fijos: pines, PWM, mecánica, tiempos, tolerancias, serial |
| `motores.h` | Driver TB6612: PWM de 11 bits + IN1/IN2, rampa de duty, freno y motor suelto |
| `encoder.h` | Encoders de cuadratura con el contador por hardware (PCNT), velocidad y ángulo |
| `paro.h` | Paro de emergencia: estados, interrupción y control de STBY |
| `control.h` | PID de velocidad y de posición, lazo de fase en cascada, feedforward, sintonía guardable |
| `registro.h` | CSV en RAM a 10 ms y su envío por serial |
| `ident.h` | Identificación en lazo abierto: escalones (`i`) y rampa lenta (`j`) |
| `sincronizacion.h` | Pruebas 1–4, sincronización (`s`, `l`, `e`), máquina de inserción, estrategias a–d, perturbación |
| `nucleo.h` | Tarea de control de 10 ms: modos, solicitudes, avisos y foto del estado |
| `comandos.h` | Lado del loop: lectura del serial, comandos, monitor, telemetría, flash y watchdog |
| `../compilar_pcb.bat` | Compila con `arduino-cli` en `firmware\build_pcb` y escribe `compilacion_pcb.log` |
| `../cargar_pcb.bat` | Sube `build_pcb\sincronizacion_pcb.ino.merged.bin` con `esptool` (`cargar_pcb.bat COM3`) y escribe `carga_pcb.log` |

---

## 2. Arquitectura

```
 núcleo 1 (loop de Arduino)                       núcleo 0 (tarea "control", prioridad 20)
 ─────────────────────────                        ──────────────────────────────────────────
 Serial → comando() ── cola de solicitudes ──►   cada 10 ms (xTaskDelayUntil):
                                                   1. medir encoders
 Serial ◄── avisos ◄────── cola de mensajes ──     2. revisar el paro
 monitor / ? / telemetría ◄── foto (spinlock) ──   3. atender solicitudes
 CSV ◄── buffer de registro (al terminar) ──       4. correr el modo activo
 watchdog: vigila el "latido" de la tarea          5. rampa + escribir los drivers
 guarda signos y sintonía en la flash              6. registrar, latido, publicar foto
```

- Solo la tarea de control toca motores, encoders y STBY. Las únicas excepciones son la interrupción del paro y el watchdog, que pueden bajar STBY.
- La tarea nunca escribe en el serial. Envía avisos por una cola y el loop los imprime.
- Los comandos no actúan directamente: dejan una solicitud, y la tarea la toma al inicio del siguiente ciclo (≤ 10 ms).
- Si un ciclo empieza más de 11 ms después del anterior, cuenta como "atrasado". `?` muestra los ciclos atrasados y el tiempo máximo de ejecución.
- **Watchdog:** si el latido de la tarea no cambia durante 50 ms con el sistema LISTO, el loop baja STBY y la tarea entra en PARO.
- Escribir la flash (signos o sintonía) detiene ambos núcleos unos milisegundos. Por eso `G` y `D` solo se aceptan en reposo, y el watchdog se reinicia después de cada escritura.

---

## 3. Configuración (`config.h`)

### Pines

| Señal | M1 llave (U1 A) | M2 cremallera (U1 B) | M3 disco (U2 A) |
|---|---|---|---|
| PWM | 27 | 14 | 23 |
| IN1 / IN2 | 25 / 26 | 32 / 33 | 16 / 17 |
| Encoder A / B | 34 / 35 | 36 / 39 | 18 / 19 |

- Paro: `PIN_STBY` = 13 (contacto 2 → STBY de U1 y U2, R7 de 10k a GND) y `PIN_ESTOP_SNS` = 4 (lee STBY a través de R17 de 1k).
- GPIO 34–39 no tienen pull-up interno; los encoders traen el suyo.

### Valores

| Constante | Valor | Nota |
|---|---|---|
| `PWM_FREQ`, `PWM_BITS` | 20 kHz, 11 bits (0–2047) | Máximo a 20 kHz: 80 MHz / 20 kHz = 4000 |
| `U_MAX` | 255 | Escala del control. Se convierte a 11 bits solo al final |
| `T_RAMPA_MS_DEF` | 50 ms | Rampa de 0 a 255. Se cambia con `u<ms>` |
| `RELACION` | −0,48 | θ_disco = −0,48·θ_M3 (piñón 12/25) |
| `SIMETRIA_LLAVE` | 2 | La llave entra cada 180° |
| `CPR` | M1 44, M2 2464, M3 44 | Confirmado con `n<m>` (M1 44,2, M3 44,2, disco 91,8 c/vuelta → relación 0,481). M2 = 44 × 56 |
| `I_EXTRA_M2` | 1 | Sin reductora extra. `R_MM = 21,7 / I_EXTRA_M2` mm/rad, medido con regla (20 mm en 362 cuentas, 33 mm en 605, 60 mm entre topes en ~1090): 0,0552 mm/cuenta. Antes era 24 (10 % de más) |
| `CARRERA_UTIL` | 49,34 mm | Carrera del carro desde retraído. Carrera física entre topes: 60 mm |
| `X_LLAVE_ENTRA`, `GROSOR_DISCO`, `HOJA_LLAVE` | 11,42, 18, 17 mm | Llave de un plano (v10). `X_LLAVE_LIBRE` = 11,42 + 18 + 17 = 46,42 mm: a partir de ahí la hoja ya salió por detrás del disco |
| `X_IN_DEF` | 48 mm | Profundidad de inserción por defecto (la llave atraviesa el disco) |
| `TS_MS` | 10 ms | Periodo de control |
| `T_TELEM_MS`, `T_MONITOR_MS`, `T_WATCHDOG_MS` | 50, 250, 50 ms | |
| `TOL_IN`, `TOL_OUT`, `T_OK`, `TAU_EF` | 4°, 8°, 0,3 s, 150 ms | Máquina de inserción. `TAU_EF` era 50 ms: no alcanzaba a promediar el salto de ±1 cuenta de M1 (8,2°) |
| `BAUDIOS` | 921600 | En MATLAB: `esp('baud', 921600)` |
| `PCNT_LIM`, `PCNT_FILTRO_NS` | 30000, 1000 ns | Contador por hardware y filtro de pulsos falsos |

---

## 4. Motores (`motores.h`)

Tabla del TB6612 (con STBY alto):

| IN1 | IN2 | PWM | Salida |
|---|---|---|---|
| H | L | H | adelante |
| L | H | H | atrás |
| x | x | L | freno corto (en cada pulso bajo del PWM) |
| H | H | x | freno |
| L | L | H | suelto (alta impedancia) |

Con STBY bajo (paro), el driver queda suelto sin importar el software.

- **Modo NORMAL:** el signo del duty fija IN1/IN2 y `|duty|` va al PWM. Con duty 0 queda en freno corto, igual que en la identificación vieja (slow decay).
- **Cambio de sentido:** antes de invertir IN1/IN2 se baja el PWM a 0.
- **Rampa:** el duty aplicado `u` sigue al pedido `uObj` con un cambio máximo de `255·10 ms / T_rampa` por ciclo. Al invertir el sentido pasa por cero. Con `u0` no hay rampa.
- **Usos:**
  - `frenar()` (IN1 = IN2 = H) lo usa `x`;
  - `soltar()` (L L, PWM alto) lo usan el paro, el rearme y el conteo a mano;
  - `pedirDuty()` lo usa el control.
- `sgnOut` invierte la salida (comando `y<m>`). Se guarda en la flash.
- La conversión a 11 bits es `round(|u| · 2047 / 255)`. Tarda menos de 1 µs.

---

## 5. Encoders (`encoder.h`)

- Cada encoder usa una unidad PCNT con dos canales: A cuenta con B como nivel, y B con A como nivel. Eso da decodificación x4 sin interrupciones.
- En GPIO18/19 (encoder de M3) se activa el pull-up interno, porque sin encoder conectado esas entradas quedan flotando y cuentan ruido (se vio en la PCB: unas 20 cuentas/s con J9 vacío). GPIO34–39 no tienen pull-up interno: con el encoder desconectado también flotan.
- El contador vuelve a 0 al llegar a ±30000. La tarea acumula la diferencia módulo 30000 en `acum` (32 bits).
- Medición en cada ciclo (igual que el firmware viejo y `sim_lazo.m`):
  - `w = (c[k] − c[k−2]) / 20 ms · 2π / CPR` en rad/s del eje de salida;
  - `th = c[k] · 2π / CPR`; en M1 y M3 se suma media cuenta (centro de la cuenta).
- `sgnEnc` invierte el conteo (comando `z<m>`), invirtiendo también c[k−1] y c[k−2] para que la velocidad no dé un salto. Se guarda en la flash.
- **Pendiente** (para mejorar la resolución): capturar el tiempo de cada flanco con el MCPWM, interpolar la fase entre flancos y calibrar los 44 flancos con una tabla.

---

## 6. Paro de emergencia (`paro.h`, `nucleo.h`)

Estados: **DESARMADO** al encender, **LISTO** y **PARO**.

1. Al encender, GPIO13 queda bajo antes de cualquier otra cosa (R7 ya mantiene STBY bajo mientras arranca). Nada se mueve sin `k`.
2. Si GPIO4 lee bajo con el sistema LISTO, por flanco (interrupción) o por nivel (cada ciclo):
   - la interrupción baja GPIO13 en el acto (escritura directa al registro);
   - en el ciclo siguiente la tarea suelta los motores, borra las integrales, termina el registro (envía lo grabado) y pasa a PARO con un aviso.
3. Al soltar el botón sigue en PARO.
4. **Rearme con `k`:**
   - como GPIO13 alimenta el contacto 2, con GPIO13 bajo GPIO4 siempre lee bajo;
   - por eso `k` suelta los motores y sube GPIO13;
   - si GPIO4 lee alto durante los ciclos 2 a 5 (30 ms), pasa a LISTO;
   - si lee bajo, baja GPIO13 y responde "suelte el boton".
5. GPIO4 tiene pull-down interno: si el cable se suelta, lee bajo y entra en PARO.
6. El watchdog también lleva a PARO.
7. Los encoders siguen contando en PARO, así que no se pierde la posición. Si se movió algo a mano, hay que volver a alinear.

---

## 7. Control (`control.h`)

| Lazo (`g<l>`) | Motor | Tipo | Por defecto | Feedforward |
|---|---|---|---|---|
| 1 | M1 velocidad (interno) | PI | Kp 0,8, Ki 2 | sí (`f1`: 1091, 33) |
| 4 | M1 fase (externo, cascada) | PI | Kp 16, Ki 20 | velocidad del disco |
| 2 | M2 posición | PID | Kp 1700, Ki 1000, Kd 100 | opcional en la inserción (`f2`, apagado por defecto) |
| 3 | M3 velocidad | PI | Kp 5,888, Ki 10,32 | sí (`f3`: 242, 37) |
| 5 | M3 fase (solo estrategia b) | PI | Kp 5, Ki 3 (**POR SINTONIZAR**; valores iniciales tomados del simulador) | velocidad del maestro virtual |

- **Velocidad:** `u = ff(wr) + Kp·e + I + Kd·df`, con la derivada filtrada a N = 100 rad/s.
  - Anti-windup: la integral solo se actualiza si `|u| < 255`.
  - Saturación ±255 con decimales.
  - `ceroPara`: si wr = 0, la salida es 0 y la integral se borra.
- **Posición de M2:** igual, con zona muerta de ±1 cuenta. En la inserción (`e`) se suma `feedforward(2, v_ref)`, con `v_ref` la pendiente de la referencia en rad/s de salida; vale 0 mientras `FF[2]` = (0, 0). Para probarlo: `f2,17.2,2.9` (recta medida de M2 en rad/s de salida: w = 0,0673·u − 2,9).
- **Fase (`pidFase`):** `wr_llave = w_disco + Kp·ef + I`.
- **Fase del disco (`pidFaseDisco`, lazo 5):** corrección de velocidad de M3 = `Kp·(θ_virtual − θ_M3) + I`, limitada a ±20 % de |w|, con anti-windup.
- **Aceleración máxima de la llave (`accMax`, comando `A`):** 150 rad/s² por defecto (**POR SINTONIZAR**). La usan las estrategias c y d.
- **Feedforward:** con la recta medida `w = a·D − b`, `duty = signo(wr)·(|wr| + b)/a·255`. Vale 0 si `|wr| ≤ 1` o `a = 0`.
- Un paro o `x` borra todas las integrales y filtros. `g` borra el estado del lazo cambiado.
- **Sintonía en la flash:** `G` guarda ganancias (lazos 1 a 5), feedforward y `accMax` (bloque `Sintonia`, versión 3, clave `sint`). Al encender se cargan si existen. `D` los borra y vuelve a los valores del código.

> Valores reidentificados y probados en la PCB (2026-12-05); el detalle está en la sección 14.

---

## 8. Registro y telemetría (`registro.h`)

- **Memoria:** se piden hasta 6 bloques de 1000 muestras de 28 bytes cada uno (unos 168 kB) al arrancar. Eso da 60 s a 10 ms. El mensaje de inicio y `?` muestran cuántas muestras cupieron.
- **Pruebas largas:** si la prueba dura más que la capacidad, se guarda 1 de cada N muestras y el encabezado lo indica (`Ts = N·10 ms`).
- **Envío:** al terminar la prueba (también por paro o `x`), el loop envía el CSV y pausa la telemetría. A 921600 baudios, 60 s de datos tardan unos 4 s.

**CSV de pruebas de control (pruebas 1 a 7)**, mismas columnas que el firmware viejo. `u` es la salida del controlador (antes de la rampa), `e_fase_rad` el error real llave–disco y `w3_ref` la referencia de M3 (en la estrategia b incluye la corrección de fase):
```
INICIO_DATOS prueba=<n> Ts=<ms>ms
k,c1,c2,c3,u1,u2,u3,w1_ref,w3_ref,x2_ref_mm,e_fase_rad,i1_A,estado
...
FIN_DATOS
```
`u` va con 1 decimal e `i1_A` siempre es 0 (ya no hay INA219).

**CSV de identificación (pruebas 8 y 9):**
```
INICIO_DATOS prueba=8 motor=<m> Ts=10ms
k,t_s,c,w_rad_s,u
...
FIN_DATOS
```
`c` son las cuentas con signo, `w` la velocidad de 2 periodos y `u` el duty aplicado en ese ciclo (después de la rampa).

**Telemetría** (`T1` / `T0`, apagada al encender). Al encenderla se envía el encabezado y luego una línea cada 50 ms:
```
TH,t_ms,sis,modo,est,w1,w3,w_disco,e_fase_deg,x2_mm,u1,u2,u3,paro,th1_deg,thd_deg
T,12340,1,5,0,24.10,-50.10,24.05,1.20,0.00,120.3,0.0,-95.1,0,183.4,182.2
```
- `sis`: 0 DESARMADO, 1 LISTO, 2 PARO.
- `modo`: 0 reposo, 1 sentido, 2 lazo abierto, 3 conteo, 4 identificación, 5 prueba o sincronización, 6 alineando a mano.
- `est`: estado de inserción (0 retraída, 1 avanzando, 2 atravesada, 3 regresando, 4 abortando, 5 recuperando).
- `e_fase_deg` sale `nan` si no hay sincronización.
- `th1_deg` y `thd_deg` son los ángulos de la llave y del disco (0–360°). La HMI los usa para la vista virtual. Con la llave alineada, `th1 ≡ thd` (mod 180°).

---

## 9. Identificación (`ident.h`)

**Escalones (`i`, prueba 8):**
- Forma: `i<m>[,t_escalon,d1,d2,...]`, con hasta 12 duty (de −255 a 255) y 60 s en total.
- Sin argumentos usa 0, 100, 200, 100, 0, −100, −200, −100, 0, con 1,5 s por escalón (13,5 s).
- Ejemplo: `i3,2,0,60,120,180,240,0`.

**Rampa lenta (`j`, prueba 9):**
- Forma: `j<m>[,T,duty_max]`. Recorre 0 → +dmax → −dmax → 0 en T segundos (triangular). Por defecto T = 40 s y dmax = 255.
- Sirve para medir la zona muerta y la recta del feedforward.
- No se permite en M2.

**Comportamiento:**
- Usa la misma rampa de duty que el control, así que el modelo la incluye.
- Al terminar frena, envía el CSV y avisa el motivo:
  - `fin`;
  - `motor trabado o encoder sin senal`: |duty| ≥ 150 y |w| < 2 rad/s durante 0,5 s;
  - `M2 llego al limite de carrera`;
  - paro o `x`.

**M2:**
- Exige `h` con el carro retraído.
- Se corta si va hacia adelante con x ≥ 49,34 − 3 mm, o hacia atrás con x ≤ 3 mm.
- Usar escalones cortos y duty bajos: a 12 V con 56:1, el carro recorre la carrera en fracciones de segundo.

---

## 10. Sincronización (`sincronizacion.h`)

### Pruebas (compatibles con el firmware viejo)

| Comando | Prueba | Qué hace | Duración |
|---|---|---|---|
| `1` | 1 | M1 velocidad: 150 rad/s (0,3–1,8 s), luego 80 | 3,3 s |
| `2` | 2 | M2 posición: 6 mm, luego 2 mm (exige `h`) | 3,3 s |
| `3` | 3 | M3 velocidad: 55 rad/s, luego 35 | 3,3 s |
| `4` | 4 | M1 cascada: disco virtual a 48 rad/s y salto de 60° a los 2 s | 3,5 s |
| `e` | 5 | Sincronización con inserción (exige `h`) | hasta 25 s |
| `s` | 6 | Sincronización sin M2 | 8 s |
| `l<seg>` | 7 | Sincronización larga sin M2 (5–600 s, por defecto 60) | seg + 2 |

### Secuencia de una sincronización

1. **0,2 s:** arranca el disco a `w` (por defecto −50 rad/s del motor = 24 rad/s del disco).
2. **0,8 s:** arranca la llave según la estrategia. La posición de la llave (simetría de 180°) se elige automáticamente.
3. **`tFin`:** el disco se detiene (`s` a los 7 s; `l` y `e` 1 s antes del final).
4. **Error de fase:** `ef = −0,48·θ_M3 + offset − θ_M1`, filtrado con τ = 150 ms. Al terminar se informa el error rms y el máximo. Se mide desde 1 s después de enganchar la fase (en c, después de invertir) y, en d, después de completar la trayectoria.

### Máquina de inserción (solo con `e`): la llave atraviesa el disco y vuelve

Llave de un plano (hoja de 17 mm), disco de 18 mm. La hoja está dentro de la ranura entre 11,42 y 46,42 mm. Pasando 46,42 mm queda libre detrás del disco.

| Estado | M2 va a | Condición de salida |
|---|---|---|
| 0 retraída | 0 | \|ef\| < 4° durante 0,3 s → 1. Si a los 20 s no ha avanzado → aborta la prueba |
| 1 avanzando (atraviesa) | `p` | \|ef\| > 8° con la llave todavía fuera del disco (x < `X_LLAVE_ENTRA`) → 4; ya dentro, la ranura la guía y sigue. Al llegar a ±0,5 mm de `p` → 2 |
| 2 atravesada (detrás del disco) | `p` | Tras 1 s y con \|ef\| < 4° durante 0,3 s (realineada) → 3 |
| 3 regresando (atraviesa de vuelta) | 0 | \|ef\| > 8° con la punta pasando 11,42 mm → 5. Al llegar a 0 → fin: "insercion completa" |
| 4 abortando | 0 | Al llegar a 0 → 0 (vuelve a intentar) |
| 5 recuperando (vuelve a la zona libre) | `p` | Al llegar → 2 (se realinea y lo intenta otra vez) |

Profundidad por defecto: 48 mm (se cambia con `p<mm>`; tiene que ser mayor que 46,42 para que la hoja salga por detrás). La referencia de M2 no salta: avanza y retrocede a `V` mm/s (60 por defecto, **POR SINTONIZAR**). Sin esto, M2 con 56:1 a 12 V se pasa del tope (se vio en el simulador).

> El PD de M2 es del montaje sin reductora: hay que resintonizarlo antes de usar `e`.

### Estrategias (`m<a|b|c|d>`)

- **a) Maestro–esclavo** (la probada): el disco sigue `w` con su P + feedforward. La llave sigue la fase medida del disco en cascada (lazo 4 → lazo 1), con la velocidad del disco filtrada (30 ms) como feedforward.
- **b) Maestro virtual con sincronización de fase:**
  - un maestro virtual sube a `w` con 200 rad/s² y gira a velocidad constante;
  - la llave sigue al maestro virtual, así que mantiene su velocidad aunque se perturbe el disco;
  - el disco sigue al maestro virtual con el lazo 5 (corrección limitada a ±20 % de |w|) y se realinea después de la perturbación;
  - la inserción usa el error real llave–disco.
- **c) Sentidos contrarios:**
  - la llave gira 2 s en sentido contrario al disco;
  - luego invierte con aceleración `A`;
  - cuando su velocidad coincide con la del disco (±0,5 rad/s), engancha la fase en la posición más cercana y sigue como en a.
- **d) Encuentro planificado al vuelo:**
  - al empezar, con el estado medido (fase y velocidad de la llave y del disco), se calcula la trayectoria de tiempo mínimo con |aceleración relativa| ≤ `A`, que lleva a la vez el error de fase y de velocidad a cero (doble integrador bang-bang: una aceleración y una desaceleración);
  - se prueban las tres posiciones de simetría más cercanas y se elige la de menor tiempo;
  - la llave sigue la referencia `θ_disco + offset + r(τ)` con feedforward `w_disco + v(τ)`;
  - al terminar la trayectoria sigue como en a, y la máquina de inserción actúa sin detenerse;
  - el cálculo se verificó numéricamente: en 10 000 casos aleatorios termina con error < 1e-6.
  - **Fecha límite: 5 de diciembre.** Si no está estable, d queda como simulación en MATLAB y en la competencia se usa a, b o c.

### Otros comandos de sincronización

| Comando | Qué hace |
|---|---|
| `a` … `a` | Alinear: suelta M1 y M3; se alinea la llave con la ranura a mano y el segundo `a` pone M1 y M3 en cero |
| `w<rad/s>` | Velocidad de M3 (motor, con signo). Por defecto −50 |
| `p<mm>` | Profundidad de inserción (0 a 49,34; por defecto 48) |
| `V<mm/s>` | Velocidad de inserción y retiro de M2 (por defecto 60, el máximo controlado; con las ganancias de v0.5 avanzaba a tirones) |
| `B<mm/s²>` | Aceleración y frenado del perfil de M2 en la inserción (por defecto 600). Desde v0.9 |
| `A<rad/s²>` | Aceleración máxima de la llave (c y d) |
| `P<duty>,<ms>` | Perturbación: suma un duty que frena el disco durante `ms` (máximo 5000). Solo durante una sincronización |

### Protecciones durante las pruebas

Todas terminan la prueba, frenan y envían el CSV:
- M2 fuera de −2 a 50,34 mm;
- M2 saturado sin avanzar (\|u2\| ≥ 250 a más de 5 mm de la referencia durante 0,4 s);
- M2 empujando sin moverse (\|u2\| ≥ 200 sin cambio de cuentas durante 0,5 s; desde v0.10);
- M3 trabado (\|u3\| ≥ 200 y \|w3\| < 5 durante 0,5 s);
- M1 trabado (\|u1\| ≥ 250 y \|w1\| < 5 durante 0,5 s, después de 0,5 s).

---

## 11. Comandos (921600 baudios, "Nueva línea")

| Comando | Necesita LISTO | Qué hace |
|---|---|---|
| `?` | no | Ayuda y estado: sistema, modo, signos, CPR, rampa, ciclos, registro, ganancias, feedforward |
| `k` | — | Rearme (verifica que el paro esté suelto) |
| `x` | no | Parada con freno, borra integrales y envía lo grabado |
| `h` | no | M2 en 0 mm (con el carro retraído) |
| `t<m>` | sí | Prueba de sentido: duty +100 hasta 6 cuentas o 0,3 s; dice si el conteo sube |
| `z<m>` / `y<m>` | no | Invierte el signo del encoder o de la salida (se guarda) |
| `o<m>,<duty>` | sí | Lazo abierto con duty fijo y rampa. Se pueden combinar varios motores |
| `n<m>` … `n<m>,N` | no | Conteo a mano: suelta el motor; después de N vueltas del eje de salida da las cuentas por vuelta |
| `u<ms>` | no | Rampa de 0 a 255 en `ms` (0 = sin rampa, máximo 2000) |
| `v` | no | Monitor cada 250 ms |
| `T1` / `T0` | no | Telemetría para la HMI |
| `g<l>,kp,ki,kd` | no | Ganancias en vivo (l = 1, 2, 3, 4 o 5) |
| `f<m>,a,b` | no | Feedforward en vivo (`a = 0` lo quita) |
| `G` / `D` | no (en reposo) | Guardar sintonía en la flash / volver a los valores del código |
| `i<m>[,t,d1,...]` | sí | Identificación por escalones |
| `j<m>[,T,dmax]` | sí | Identificación por rampa lenta |
| `a` … `a` | no | Alinear a mano (ver sección 10) |
| `1` `2` `3` `4` `s` `e` `l<seg>` | sí | Pruebas y sincronización (ver sección 10) |
| `m<a\|b\|c\|d>` `w` `p` `A` | no | Estrategia, velocidad, profundidad, aceleración |
| `P<duty>,<ms>` | durante una sincronización | Perturbación del disco |

Los signos se guardan en el espacio `sincpcb` de la flash, separado del firmware viejo (`sinc3m`), porque el cableado cambió.

---

## 12. Puesta en marcha con la PCB

1. **Compilar:** `compilar_pcb.bat` y revisar `compilacion_pcb.log` (termina en `TERMINADO 0`).
2. **Subir:** `esp('cerrar')` en MATLAB; poner la placa en modo carga (BOOT, presionar y soltar EN, soltar BOOT); correr `cargar_pcb.bat <puerto>` y revisar `carga_pcb.log`.
3. **Primer arranque:** en MATLAB `esp('baud', 921600)` y luego `esp('?')`. Revisar que diga `hardware: ok` y que el registro tenga unas 6000 muestras.
4. **Paro:**
   - `k` con el botón suelto debe dar "REARMADO";
   - al presionar el botón debe aparecer el aviso de PARO;
   - al soltarlo debe seguir en PARO;
   - `k` con el botón presionado no debe rearmar.
5. **Sentido de cada motor:** `t1`, `t2`, `t3`. Si el conteo baja, `z<m>`. Si M2 retrocede con duty +, `y2` y luego `z2`.
6. **Cuentas por vuelta:** `n1`, girar 10 vueltas y `n1,10`. Repetir con M2 y M3. Si no coinciden, cambiar `CPR` en `config.h`.
7. **Identificar:** `i1`, `j1`, `i3`, `j3`, y M2 con `h` y escalones cortos. Pasar los CSV al chat de sintonización.
8. **Sintonizar:** probar con `g` y `f`; si sirve, `G`. Al final, actualizar los valores por defecto en `control.h`.
9. **Validar los lazos:** `1`, `3`, `4` (y `2` con M2 resintonizado), comparando con Simulink.
10. **Sincronizar:**
    - alinear con `a` … `a`;
    - `ma` y `s`, luego `l60`;
    - probar b, c y d con `P` para la perturbación;
    - por último `e` con inserción.

---

## 13. Pendiente

- Estrategia c: reparar el canal de M1, que no gira en sentido negativo (revisar GPIO25/AIN1, GPIO26/AIN2 y J7), y repetir `mc` con `s` y `e`. El lazo 5 y `A` ya funcionan en b y d.
- Probar inserción por encima de 60 mm/s con el perfil trapezoidal de v0.9 (`V`, `B`) y el FF de M2 (`f2,17.2,2.9`).
- Encoder de M1 con más resolución: hoy limita el error de fase a ~8° rms (8,2° por cuenta).
- `pcnt_new_channel` intenta poner pull-up en GPIO34–39 y deja 8 errores `gpio_pullup_en` al arrancar; no afecta.
- La protección de atasco de `i` se reinicia con el ruido del encoder: un motor que vibra sin girar no la dispara.
- Simulación de respaldo de la estrategia d en MATLAB.
- Encoder con captura de tiempos de flanco (MCPWM), interpolación y calibración.
- HMI en PyQt + pyqtgraph usando los comandos y la telemetría de este documento.

---

## 14. Reidentificación con TB6612 a 12 V (2026-12-04/05)

Sin sensor de corriente: modelos de primer orden con retardo a partir del encoder y del duty (`i`, `j` y pasadas de M2). θ incluye la rampa de salida de 50 ms y la ventana de velocidad de 20 ms. Datos en `datos\ident_*` y `datos\placa_*`.

| Motor | K (rad/s por duty) | τ | θ | Zona muerta | Feedforward (w = a·D − b) | Máximo en lazo abierto |
|---|---|---|---|---|---|---|
| M1 llave | 4,28 | 0,16 s | 0,02 s | ~8 | 1091·D − 33 | ±1050 rad/s |
| M2 cremallera (salida) | 0,066 | 0,07 s | 0,015 s | 36 ida / 50 vuelta | 17,2·D − 2,9 (rad/s de salida); ida 362·D − 52 mm/s, vuelta 381·D − 74 mm/s | 178 mm/s probado (+160); ~310 mm/s extrapolado |
| M3 disco | 0,95 | 0,15 s | 0,03 s | 33 / 45 | 242·D − 37 | +210 / −190 rad/s (disco ~100 rad/s) |

Ganancias probadas en la placa (pruebas 1, 3 y 2):

| Lazo | Antes | Ahora | Resultado en la placa |
|---|---|---|---|
| 1 M1 velocidad | PI 6 / 28,3 | PI 0,8 / 2 | 150 → 151,2 ± 2,7 rad/s, sobrepaso 14 %, t90 0,06 s |
| 3 M3 velocidad | P 9,321 | PI 5,888 / 10,32 | 55 → 54,7 ± 4,4, 35 → 34,5 ± 3,8 rad/s |
| 2 M2 posición | PD 838,4 / 25,87 | PID 1700 / 1000 / 100 | sigue la rampa de 30 mm/s a menos de 1 mm sin saturar; con 5600/5000/840 o Kd ≥ 200 hay bang-bang ±255 |
| 4 M1 fase | P 8 | PI 16 / 20 | inserción a 8 mm con 4,1° rms |

Observaciones:
- M1 tiene una resonancia del soporte (efecto Sommerfeld): en sentido negativo se queda en ~515 rad/s entre duty −130 y −210, y salta a −915 con −220. Sujetando el soporte la meseta baja a ~420 rad/s. No afecta la sincronización (la llave va a ~24–48 rad/s).
- M2 se pega al regresar cerca de 10–11 mm (donde la llave sale del disco).
- Al reconectar motores se invirtió el sentido relativo llave–disco; se corrigió con `z1` + `y1` (signos M1 1/−1, M2 −1/1, M3 −1/1). Después de cualquier cambio de conectores: girar llave y disco a mano en el mismo sentido y revisar que las cuentas de M1 y del disco (−0,48·M3) tengan el mismo signo; luego `a` … `a`.
- Respaldo de v0.5 en `firmware/respaldo_v0.5`.
- v0.7: con v0.6 la llave atravesó el disco 5 veces (44–48 mm) sin trabarse, pero la máquina abortaba al llegar porque el error filtrado pasaba 8° por el ruido de ±1 cuenta de M1. Abortar con la llave dentro es lo que la trabó en v0.5, así que ahora solo se aborta antes de entrar y `TAU_EF` sube a 150 ms. Respaldo de v0.6 en `firmware/respaldo_v0.6`.
- v0.8: `V_INS` = 60 mm/s y `x2rf` arranca en la posición actual del carro. Respaldo de v0.7 en `firmware/respaldo_v0.7`.

### Encaje y velocidades máximas (v0.7)

Prueba `e` (inserción a 48 mm, 30 mm/s), estrategia a, subiendo la velocidad de M3:

| M3 (motor) | Disco | Resultado | Error de fase rms | u3 saturado |
|---|---|---|---|---|
| −50 rad/s | 24 rad/s | completa, 1.er intento | 7,2° | 0 % |
| −80 | 38 | completa | 8,2° | 0 % |
| −120 | 58 | completa | 8,0° | 0 % |
| −160 | 77 | completa | 7,8° | 0,5 % (un pico) |
| −175 | 84 | completa | 8,4° | 5 % |
| −190 | 91 | completa | 7,3° | 61 % (no llega a −190) |

- **Velocidad máxima controlada del sistema:** M3 a −160 rad/s de motor (disco 77 rad/s). La llave sigue al disco a la misma velocidad, lejos de su resonancia.
- **M1:** controlada hasta ~300 rad/s (por encima aparece la resonancia del soporte).
- **M2:** velocidad máxima controlada de inserción **60 mm/s** (30, 45 y 60 completas sin saturar, error ≤ 2,2 mm). A 80 mm/s con `p47` completa, pero satura, el error llega a 3,9 mm y al volver golpea el tope (−2,2 mm); con `p48` se pasa del corte de 50,34 mm al frenar.
- Desde v0.8 la referencia de M2 arranca en la posición actual del carro. Aun así, si el carro quedó adelante con la llave dentro del disco y desalineada (por una falla), conviene retraerlo a mano y realinear antes de otra prueba.
- El carro llega a 49,5 mm como máximo; el corte por carrera está en 50,34 mm.
- Tabla completa de constantes: `datos/constantes_finales_20261205.txt`.

### Encaje a la velocidad más alta con v0.8 (inserción a 60 mm/s)

| M3 (motor) | Disco | Resultado | Fase rms / máx | u3 saturado | M2: error / saturado | Duración |
|---|---|---|---|---|---|---|
| −50 rad/s | 24 rad/s | completa | 6,5° / 20,8° | 0 % | 3,0 mm / 0 % | — |
| **−160** | **77** | **completa, 1.er intento** | 6,8° / 19,5° | 0,7 % (pico) | 2,3 mm / 0 % | 5,6 s |
| −190 | 91 | completa | 8,6° / 37,1° | 51 % | 6,3 mm / 2,6 % | 10,2 s |

**Punto de operación más rápido con todo controlado:** M3 a −160 rad/s (disco 77 rad/s) e inserción a 60 mm/s. A −190 rad/s también encaja, pero M3 va saturado, el error de M2 sube a 6 mm y la fase llega a 37°.

### Hasta dónde encaja (v0.8)

| M3 (motor) | Inserción | Resultado | Fase rms / máx | M3 saturado | M2: error / saturado |
|---|---|---|---|---|---|
| −220 (llega a −216, el máximo físico) | 60 mm/s, p48 | completa | 7,5° / 22,8° | 100 % | — |
| −220 | 80 mm/s, p47 | completa | 7,3° / 19,8° | 100 % | 4,6 mm / 4,6 % |
| −220 | 100 mm/s, p47 | **falla**: al frenar el carro se pasa de 50,34 mm y corta (queda en ~54 mm, detrás del disco) | 6,3° / 16,5° | 100 % | 4,5 mm / 16 % |

- **M3 no limita el encaje:** a su velocidad máxima física (−216 rad/s de motor, ~104 rad/s de disco) todavía encaja, aunque en lazo abierto.
- **El límite lo pone M2:** a 100 mm/s no alcanza a frenar antes del corte de carrera. El último encaje completo fue a **80 mm/s con p47** y M3 al máximo.
- Para pasar de ahí haría falta un perfil de frenado (trapezoidal) en la rampa de M2.

### Estrategias a–d en la placa (v0.8, M3 −50 rad/s, inserción 60 mm/s)

| Estrategia | `s` (6 s, sin inserción): fase rms / máx | `e` (inserción) |
|---|---|---|
| a maestro-esclavo | 4,4° / 12,6° | completa (6,5° rms) |
| b maestro virtual | 4,0° / 12,3° | completa, 1.er intento, 4,0 s, 4,6° rms / 13,6° |
| c sentidos contrarios | **28,6° / 50,6° (falla)** | no probada |
| d encuentro planificado | 4,1° / 12,9° | completa, 1.er intento, 4,5 s, 6,0° rms / 16,5° |

- Lazo 5 (PI 5/3) y `A` = 150 rad/s² funcionan sin cambios en b y d.
- **c falla por hardware, no por sintonía:** en la fase en sentido contrario M1 no gira (w1 = 0 con u1 llegando a −129). Con `o1`: +60 → 224 rad/s, pero −60 y −120 → 0. El canal de M1 no conduce en un sentido (con salida −1, ese sentido usa AIN1 = GPIO25 en alto). Antes de la reconexión M1 giraba en los dos sentidos (identificación a ±255), así que apunta a un falso contacto en GPIO25/AIN1, AIN2 o J7.
- v0.9: perfil trapezoidal en la referencia de M2 (`perfilM2`): la velocidad de la referencia sube y baja con `A_INS` (comando `B`, 600 mm/s²) y se limita a `sqrt(2·a·distancia)`, así frena antes de la profundidad. Con 100 mm/s frena en ~8 mm. Respaldo de v0.8 en `firmware/respaldo_v0.8`.

### Inserción con perfil trapezoidal (v0.9, M3 −50 rad/s, p48)

| `B` (mm/s²) | `V` (mm/s) | Resultado | Velocidad real | Error de seguimiento | u2 saturado | Carro máx | Fase rms | Ida |
|---|---|---|---|---|---|---|---|---|
| 600 | 60 | completa | 61 | 3,1 mm | 0 % | 48,6 mm | 5,9° | 1,40 s |
| 600 | 80 | completa | 81 | 3,5 | 0 % | 48,7 | 5,5° | 1,16 s |
| 600 | 100 | completa | 100 | 3,3 | 0 % | 47,8 | 5,5° | 0,61 s |
| 600 | 130 | completa | 130 | 3,5 | 0 % | 48,2 | 5,3° | 0,54 s |
| 600 | 160 | completa | 158 | 3,8 | 0,5 % | 49,0 | 5,2° | 0,58 s |
| 600 | 200 | completa | 150 (lo limita `B`) | 3,2 | 1,9 % | 49,5 | 5,2° | 0,58 s |
| 1200 | 200 | completa | 214 | 4,0 | 5,7 % | 48,4 | 5,4° | 0,37 s |
| 1200 | 250 | completa | 231 | 3,6 | 8,3 % | 48,0 | 4,9° | 0,37 s |
| 2000 | 300 | **falla**: M2 no sigue (74 % saturado, 17,7 mm de error), se pasa y choca contra el tope físico (61,5 mm) | 231 | 17,7 | 74 % | 61,5 | 6,7° | — |

- **Máxima controlada de M2 con v0.9: 130 mm/s con `B600`** (sin saturar, ida en 0,54 s). Hasta 160 mm/s la saturación es mínima (0,5 %).
- **Máxima con la que todavía encaja: ~230 mm/s reales** (`V250 B1200`, ida en 0,37 s), con u2 saturado 8 %.
- M2 no puede pasar de ~230 mm/s con carga: es su velocidad máxima física a 12 V con el carro.
- Por defecto queda `V60 B600`. Para más rapidez: `V130 B600`.

### Límite de encaje por estrategia (v0.9, p48) con repeticiones

Protocolo: si la llave se queda quieta, se alinea a mano, a los ~12 s se toma esa posición como nuevo cero (`a` … `a`), se retrae el carro y se hace `h`.

| Estrategia | Configuración límite confiable | Repeticiones | Fase rms / máx | M2 | Duración |
|---|---|---|---|---|---|
| a maestro-esclavo | disco −220 (máximo físico, ~105 rad/s de disco), **V160 B600** | **4 de 4** | 4,7–5,9° / 13–20° | error 2,4 mm, 0 % saturado, máx 49,7 mm | 4,7 s |
| b maestro virtual | disco **−190**, **V160 B600** | **4 de 4** | 4,8–6,1° / 15–25° | error 3,9–4,3 mm, 0 % | 4,5 s |
| d encuentro planificado | disco −220, **V160 B900** | **4 de 4** | 5,4–5,8° / 18–22° | error 2,6 mm, 0 % | 6,0 s |

Por encima del límite:
- a: V160 B900 encajó 2 de 3; la 3.ª, al volver, la cremallera saltó dientes contra el tope (el encoder quedó en 4,8 mm con el carro en 0). V200 B900: M2 satura 84 %, el disco cae a −174 rad/s (la fuente no da para los dos) y no completa.
- b: a −220 el disco no alcanza al maestro virtual (llega a −196) y nunca alinea.
- d: V200 B900 encajó 1 de 2 (la otra se pasó del corte de 50,34 mm); V250 B1200 se pasa del corte.

Observaciones:
- Con a, el carro llega a 49,7 mm: queda solo 0,6 mm hasta el corte de 50,34 mm.
- Con M2 saturado contra el tope y menos de 5 mm de error, la protección "M2 saturado sin avanzar" no actúa (umbral de 5 mm): M2 estuvo 20 s a −255 contra el tope. Corregido en v0.10 con la detección por encoder.
- Cuando M2 y M3 piden mucha corriente a la vez, la velocidad del disco cae (−174 rad/s): la fuente limita.
- v0.10: protección nueva en pruebas con M2 (`2` y `e`): |u2| ≥ 200 sin cambio de cuentas en 20 ms durante 50 ciclos → "FALLA: M2 empujando sin moverse (tope o traba)". Cubre el caso del carro contra el tope con menos de 5 mm de error. Respaldo de v0.9 en `firmware/respaldo_v0.9`.
