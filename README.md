# Robot móvil ESP32: navegación autónoma y control remoto por WiFi

Robot móvil con **ESP32** que se controla desde el navegador, sin aplicaciones adicionales. El propio robot crea una red WiFi y sirve una página web con dos modos de uso:

- **Autónomo:** avanza en línea recta, detecta obstáculos, activa los 4 sensores, elige el lado libre y gira exactamente 90°.
- **Control remoto:** conducción manual con botones táctiles o teclado, con protección contra choques.

La página incluye un **radar de proximidad 360°** en tiempo real y paneles de ajuste, de modo que se puede calibrar el robot sin reprogramar el ESP32.

![Robots robotica movil](assets/Robots.jpeg)

---

## Características

- Punto de acceso WiFi propio (no necesita router ni internet).
- Interfaz web adaptada a móvil con dos pestañas: *Autónomo* y *Control remoto*.
- **Radar 360°** con 2 ultrasonidos (delante/detrás) y 2 sensores Sharp (izquierda/derecha).
- **Avance recto con PID** usando los encoders de ambos motores.
- **Giro de 90° por cuentas de encoder**, con calibración independiente para izquierda y derecha.
- Botón de prueba de giro para calibrar desde la web.
- Parámetros (PID, calibración de giro, velocidad remota, protección) **guardados en memoria no volátil**.
- Seguridad en control remoto: parada automática si se pierde la comunicación y protección contra obstáculos.

---

## Cómo funciona

### Modo autónomo

El robot funciona como una máquina de estados no bloqueante:

| Estado | Qué hace |
|---|---|
| `AVANZANDO` | Avanza recto con PID. Solo lee el ultrasonido delantero; los demás sensores quedan apagados. |
| `EVALUANDO` | Se detiene y activa los 4 sensores. Elige el lado libre; si ambos están libres, alterna el sentido. |
| `GIRANDO 90` | Gira 90° midiendo las cuentas de los encoders, con velocidad reducida al final para ganar precisión. |
| `RETROCEDIENDO` | Si ambos lados están bloqueados y hay espacio atrás, retrocede y vuelve a evaluar. |
| `ERROR ENCODER` | Si durante un giro no llegan pulsos del encoder, el robot se detiene y avisa. |

### Modo control remoto

Mantén pulsado un botón para mover el robot; al soltar, se detiene. Dispone de adelante, atrás, giro sobre el eje, 4 curvas diagonales y STOP. La velocidad es ajustable, y al ir recto (adelante/atrás) se usa el mismo PID que en modo autónomo.

También se puede conducir con el teclado: **flechas** o **W A S D**.

---

## Hardware

| Componente | Cantidad | Notas |
|---|---|---|
| ESP32 NodeMCU (38 pines) | 1 | Arduino core 2.x |
| Driver de motores L298N | 1 | Un canal por lado |
| Motores DC con encoder (tipo JGA-370) | 2 canales (izq./der.) | Chasis con ruedas mecanum |
| Sensor Sharp analógico | 2 | Izquierda y derecha |
| Sensor ultrasónico HC-SR04 | 2 | Delante y detrás |
| Batería | 1 | Para motores y ESP32 |

### Conexiones

| Función | Pin ESP32 |
|---|---|
| Motor izquierdo: IN1 / IN2 / ENA | 26 / 27 / 25 |
| Motor derecho: IN3 / IN4 / ENB | 22 / 23 / 21 |
| Encoder izquierdo: A / B | 13 / 14 |
| Encoder derecho: A / B | 33 / 32 |
| Sharp izquierdo | 34 |
| Sharp derecho | 35 |
| HC-SR04 delantero: TRIG / ECHO | 18 / 19 |
| HC-SR04 trasero: TRIG / ECHO | 16 / 17 |

### Precauciones eléctricas

- Alimenta los **encoders con 3,3 V**. Con 5 V sus salidas pueden dañar los GPIO del ESP32.
- La salida **ECHO del HC-SR04 es de 5 V**. Usa un divisor de tensión o un adaptador de nivel antes de conectarla al ESP32.
- Une las masas (GND) del ESP32, el L298N, la batería y los sensores.

---

## Instalación

1. Instala el [Arduino IDE](https://www.arduino.cc/en/software).
2. Añade el soporte para ESP32 desde el *Gestor de tarjetas*. **Se requiere el core 2.x** (ver notas más abajo).
3. Selecciona la placa **ESP32 Dev Module**.
4. Abre `robot_autonomo_remoto/robot_autonomo_remoto.ino` y súbelo al ESP32.

No necesita librerías externas: usa `WiFi`, `WebServer` y `Preferences`, incluidas en el core de ESP32.

---

## Uso

1. Enciende el robot y conéctate a la red WiFi:
   - **SSID:** `ROBOT_ESP32`
   - **Contraseña:** `robot1234`
2. Abre el navegador en **http://192.168.4.1**
3. Elige la pestaña **Autónomo** o **Control remoto**.

> Cambia el SSID y la contraseña en el código antes de usarlo en un entorno compartido.
---
## Diagrama de Estados

![Diagrama de estados para el movimiento autonomo](autonomo-diagrama.png)

![Diagrama de estados para el control remoto](controlremote-diagram.png)

---

## Calibración

### 1. Verifica los encoders

Con el robot elevado, mueve las ruedas con la mano o arranca los motores y comprueba en la web que los contadores de **ENCODER IZQ** y **ENCODER DER** aumentan.

### 2. Sentido de giro

Si el robot gira hacia el lado contrario al indicado en la web, cambia en el código:

```cpp
const bool INVERTIR_GIRO = true;
```

### 3. Giro de 90°

El valor inicial (500 cuentas) es solo un punto de partida, porque depende de la reducción de los motores y del patinaje de las ruedas.

1. En la pestaña *Autónomo*, pulsa **Probar giro IZQ**.
2. Mide el ángulo real que ha girado el robot.
3. Calcula: `cuenta nueva = cuenta actual × 90 / ángulo real`.
4. Escribe el valor, pulsa **Guardar cuentas** y repite hasta lograr 90°.
5. Haz lo mismo con el giro a la derecha.

Calibra sobre la misma superficie en la que vas a usar el robot.

### 4. PID de línea recta

El PID usa como error la diferencia de pulsos entre ambas ruedas en cada periodo de 50 ms:

```
error = pulsosIzq - pulsosDer
corrección = Kp·error + Ki·∫error·dt + Kd·d(error)/dt
```

Valores por defecto, ajustables desde la web: **Kp = 1.0, Ki = 0.08, Kd = 0.5**.

| Síntoma | Ajuste |
|---|---|
| Oscila o hace eses | Baja `Kd` y/o `Kp` |
| Se desvía lentamente | Sube `Ki` |
| Reacciona con brusquedad | Baja `Kd` (es el más sensible al ruido de los pulsos) |

---

## Seguridad en control remoto

- **Parada por pérdida de conexión:** la web envía una orden cada 120 ms. Si el ESP32 no recibe nada durante 400 ms, detiene los motores.
- **Parada al perder el foco:** la web envía STOP al minimizar el navegador o cambiar de ventana.
- **Protección contra choques** (activable): frena ante obstáculos delante o detrás (15 cm). El estado pasa a `BLOQUEADO` y hay que soltar y volver a pulsar para moverse.
- Las órdenes de un modo se rechazan mientras está activo el otro.

---

## API HTTP

| Ruta | Descripción |
|---|---|
| `/` | Página web |
| `/data` | Estado completo en JSON (sensores, encoders, PWM, parámetros) |
| `/mode?m=auto\|remote` | Cambia de modo (detiene el robot) |
| `/auto?on=1\|0` | Inicia o detiene el modo autónomo |
| `/turn?dir=-1\|1` | Giro de prueba de 90° (izquierda / derecha) |
| `/cmd?c=F&v=180` | Orden remota: `F B L R I G J H S` y velocidad PWM (90–255) |
| `/config?...` | Ajustes: `threshold`, `stop`, `kp`, `ki`, `kd`, `c90i`, `c90d`, `prot` |

Órdenes remotas: `F` adelante, `B` atrás, `L`/`R` giro sobre el eje, `G`/`I` curva adelante izq./der., `H`/`J` curva atrás izq./der., `S` parar.

---

## Estructura del repositorio

```
.
├── README.md
└── robot_autonomo_remoto/
    └── robot_autonomo_remoto.ino   # Código final: autónomo + control remoto
```

El IDE de Arduino exige que el sketch esté dentro de una carpeta con su mismo nombre.

---

## Notas y limitaciones

- **Core de ESP32:** el código usa `ledcSetup` / `ledcAttachPin` (core 2.x). Con el core 3.x hay que cambiar a `ledcAttach(pin, frecuencia, resolución)` y `ledcWrite(pin, valor)`.
- **Ruedas mecanum:** patinan, sobre todo en superficies lisas o con polvo. Los encoders no detectan el patinaje lateral, por lo que la precisión del giro depende del suelo. Para un control de rumbo más robusto se puede añadir un giroscopio (por ejemplo, un MPU6050).
- **Sensores:** los HC-SR04 fallan con superficies muy inclinadas o blandas, y los Sharp se ven afectados por la luz solar directa.
- **Conteo de encoders:** solo se cuentan los flancos del canal A, y el sentido se deduce de los pines de dirección del motor.
- **Frenado:** a más velocidad se necesita más distancia de parada. Ajusta *Distancia de parada frontal* según la velocidad real.

---

## Licencia

Define aquí la licencia del proyecto (por ejemplo, MIT) y añade el archivo `LICENSE` correspondiente.
