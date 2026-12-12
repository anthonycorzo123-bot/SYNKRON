# Modelo virtual 3D - sincronizacion llave-disco

Version Markdown del archivo `ensamble_3d.txt` (mismo contenido). Para el programa usar `ensamble_3d.json`.

![iso](vista_iso.png)

![lado](vista_lado.png)

![frente](vista_frente.png)

```text
MODELO VIRTUAL 3D - SINCRONIZACION LLAVE-DISCO (para el gemelo digital en la HMI)
==================================================================================
Fuente: Fusion 360, ENSAMBLE_CON_BASE v47 (proyecto "Mecanismo Llave-Rotor (final)").
El diseño real NO se modificó ni se guardó. Todos los cambios (tabla nueva, colores y tornillos recortados) existen solo en estos archivos.

Archivo para leer desde el programa: ensamble_3d.json. Tiene lo mismo que este texto, ordenado: archivos, colores, ejes y relaciones.

Unidades y coordenadas:
- Todo está en mm, en coordenadas del ensamble.
- X va a la derecha y Y hacia arriba. Y = 0 es la cara de arriba de la tabla.
- Z va a lo largo del eje de la llave. El disco queda hacia -Z.
- Todos los STL están en la "pose cero": basta cargarlos y aplicar los movimientos de abajo.


CAMBIOS DEL MODELO VIRTUAL (frente al ensamble real)
----------------------------------------------------
- SIN DESFASE: en el ensamble real, el lado del rotor está corrido 1,1 mm en X para compensar una desviación del montaje. En el modelo virtual se quitó ese desfase.
  - Se movieron -1,1 mm en X: BASE_MOTOR_DISCO_2, el disco, el piñón M3, el motor M3, los sostenes y tapas grandes, los rodamientos del disco y su tornillería.
  - Ahora el eje del disco queda exactamente sobre el eje de la llave: X = -29,26, Y = 31,40.
- Se quitaron la tabla grande, la caja y la fuente ATX.
- Tabla nueva más delgada y más corta: 175 x 345 x 6 mm (X -130 a 45, Z -215 a 130, Y -6 a 0). Es la huella del mecanismo y de todo el recorrido del carro, más 15 mm de margen.
- Tornillos recortados al ras (los del lado del rotor, con el corrimiento de -1,1 mm en X incluido):
  - Los 8 M4 de la cremallera, al ras de la tuerca exterior: X = 14,24 y X = -77,26.
  - Los 3 M4 del disco, al ras de la tuerca de atrás: Z = -174,97.
  - Los 8 de tabla y el M4 del engrane, a ras de la cara de abajo de la tabla: Y = -6.
- Colores elegidos para que contraste. Lo negro es como lo pediste.


POSE CERO
---------
- x2 = 0 mm: carro retraído contra el tope de los rodamientos. La punta de la llave queda 11,42 mm antes de la cara del disco (Z -130,84 frente a -142,26).
- Llave = 0°: la hoja 1 está paralela a la ranura del disco (el ancho de la hoja va a lo largo de X).
- Disco = 0°: la ranura va a lo largo de X.
- Piñón M3 = 0° y engrane M2 = 0°, tomados como están en los archivos.
- En Fusion, el ensamble guardado está en otra posición: la junta del carro en 0 equivale a x2 = 8,92 mm, y el engrane M2 queda a +21,30° del de estos archivos.


ARCHIVOS (grupo de movimiento, color en hex, piezas)
----------------------------------------------------
FIJOS
  fijo_tabla.stl         #B08A5A madera    Tabla virtual de 175 x 345 x 6 mm.
  fijo_estructura.stl    #1C1C1C negro     Bases donde van los motores y el disco (base-BASE, BASE_RODAMIENTOS_UNIDA_3, SOPORTE_MOTOR_ENGRANE, BASE_MOTOR_DISCO_2), los 8 separadores de los rodillos, los 3 separadores grandes y las 3 tapas de rodamiento.
  fijo_tornilleria.stl   #8C8C8C gris      Tornillos M4, de tabla y del motor M3, tuercas y arandelas.
  fijo_rodamientos.stl   #C8C8C8 acero     8 rodillos de la cremallera, 3 rodamientos del disco y el rodamiento INT10. En la realidad giran sobre su sitio; aquí se dibujan fijos.
  fijo_motores.stl       #9AA0A6 metal     Cuerpo del motor M3 y el motorreductor JGB37 (M2) con su encoder, sin el eje de salida.

DISCO (gira con M3)
  disco.stl              #1F7A8C azul petróleo   Disco o rotor, con el engrane de 25 dientes.

PIÑON M3 (gira con M3)
  pinon_m3.stl           #6B4226 café      ACOMPANANTE_DISCO (piñón de 12 dientes).
  pinon_m3_eje.stl       #9AA0A6 metal     Piñón metálico del eje del motor M3.

CARRO (se traslada, no gira)
  carro.stl              #6B4226 café      Cremallera y AGARRE_CREMALLERA (donde se sostiene el motor M1).
  carro_motor.stl        #9AA0A6 metal     Cuerpo del motor M1.
  carro_tornilleria.stl  #8C8C8C gris      6 tornillos del motor M1 y 2 tornillos M3x6.

LLAVE (gira con M1 y avanza con el carro)
  llave.stl              #D4AF37 dorado    LLAVE_2 (dos hojas). Es la que está en el ensamble.
  llave_v10.stl          #D4AF37 dorado    Llave v10, la anterior, de una sola punta. Es la alternativa: se carga una o la otra, nunca las dos.
  llave_eje.stl          #9AA0A6 metal     Piñón metálico del eje del motor M1.

ENGRANE M2 (gira con M2)
  engrane_m2.stl         #6B4226 café      ENGRANE (24 dientes).
  engrane_m2_eje.stl     #9AA0A6 metal     Eje de salida del JGB37.

Malla: refinamiento medio, binario, en mm.
- Todos los archivos están cerrados, sin aristas abiertas ni triángulos degenerados, salvo fijo_motores.stl.
- fijo_motores.stl junta varias piezas del motor que se tocan entre sí. Eso no afecta para visualizarlo.


MOVIMIENTOS (ejes en coordenadas del ensamble, pose cero)
---------------------------------------------------------
El sentido positivo es la regla de la mano derecha alrededor de la dirección dada.

Disco       giro theta_disco      eje por (-29,26; 31,40; -144,26)      dirección (0, 0, 1)
            Lo mueve M3: theta_disco = -(12/25) * theta_pinon_m3 = -0,48 * theta_pinon_m3.
Piñón M3    giro theta_pinon_m3   eje por (-64,971; 54,442; -161,755)   dirección (0, 0, 1)   motor M3
Carro       traslación x2         desplazamiento = x2 * (0, 0, -1), con x2 de 0 a 49,34 mm (hacia el disco)
Llave       giro theta_llave      eje por (-29,26; 31,40; -49,03) cuando x2 = 0   dirección (0, 0, 1)   motor M1
            Primero se gira theta_llave alrededor de su eje y luego se traslada con el carro: x2 * (0, 0, -1).
Engrane M2  giro theta_m2         eje por (-80,27; 28,40; -34,255)      dirección (0, 1, 0)   motor M2
            x2 = 24,0 mm/rad * theta_m2 (un giro positivo hace avanzar el carro hacia el disco).
            Por el eje del motor de M2, antes de la reductora 56:1: 0,4286 mm/rad (2,693 mm/vuelta).

Sentido visto de frente: mirando el disco desde el lado de la llave (de +Z hacia -Z), el giro positivo de disco, llave y piñón M3 es ANTIHORARIO. El piñón y el disco giran en sentidos contrarios.
Engrane M2: su eje es +Y. Mirándolo desde arriba, el positivo es antihorario.


MEDIDAS DEL MECANISMO
---------------------
- Disco: Ø60 (rebordes y puntas del engrane de 25 dientes). El carril de los rodamientos es de Ø56. Grosor 18 mm (Z -160,26 a -142,26).
- Ranura del disco: 36 x 10 mm, con puntas redondas R5 y un agujero central de Ø12. Es recta en los 18 mm. En el modelo no hay embudo.
- Llave LLAVE_2:
  - Hojas de 30 x 8 mm con puntas R4.
  - Hoja 1 (punta) de 8 mm de largo.
  - Cuello de Ø8 x 20 mm.
  - Hoja 2 (girada 90°) de 17 mm.
- Llave v10: una sola punta de 30 x 8 x 17 mm con ranuritas.
- Recorrido, en x2 desde la pose cero (LLAVE_2):
  - La llave empieza a entrar al disco a 11,42 mm.
  - La hoja 1 sale por detrás a 37,43 mm.
  - La hoja 2 empieza a entrar a 39,43 mm.
  - La carrera útil termina en 49,34 mm, y ahí la hoja 2 queda 9,91 mm dentro.
- Transmisión:
  - Disco/M3 = 12/25 (-0,48).
  - Engrane M2 de 24 dientes, módulo 2, diámetro primitivo 48 mm: 150,80 mm/vuelta = 24,0 mm/rad.
  - M2 no tiene reductora extra; solo la 56:1 del JGB37.
- Rodamientos del disco, vistos de frente (ángulo desde +X en sentido antihorario, todos a 41,0 mm del eje del disco):
  - Arriba (sostén excéntrico 1 mm): (-30,26; 72,39), 91,4°.
  - Abajo a la derecha: (8,09; 14,50), -24,3° (335,7°).
  - Abajo a la izquierda: (-66,61; 14,50), 204,3°.
  - Estas posiciones ya incluyen el desfase quitado. Los ángulos no cambian.


IMAGENES (en esta carpeta, 1600 x 1000, fondo claro, modelo virtual con sus colores, pose cero)
------------------------------------------------------------------------------------------------
vista_frente.png  Ortográfica sobre el eje de la llave, desde +Z.
vista_lado.png    Ortográfica desde -X: se ve el carro y la llave frente al disco.
vista_iso.png     Perspectiva.


ARCHIVOS DE ESTA CARPETA
------------------------
fijo_tabla.stl 0,00 MB | fijo_estructura.stl 0,90 MB | fijo_tornilleria.stl 1,25 MB | fijo_rodamientos.stl 1,11 MB | fijo_motores.stl 0,50 MB
disco.stl 0,19 MB | pinon_m3.stl 0,10 MB | pinon_m3_eje.stl 0,46 MB
carro.stl 0,22 MB | carro_motor.stl 0,29 MB | carro_tornilleria.stl 0,27 MB
llave.stl 0,24 MB | llave_v10.stl 0,24 MB | llave_eje.stl 0,46 MB
engrane_m2.stl 0,29 MB | engrane_m2_eje.stl 0,04 MB
vista_frente.png | vista_lado.png | vista_iso.png
ensamble_3d.json (para el programa) | ensamble_3d.txt (este archivo) | ensamble_3d.md (lo mismo en Markdown)

```

