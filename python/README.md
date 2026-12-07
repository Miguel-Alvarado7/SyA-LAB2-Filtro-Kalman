# Puente Python + Kalman + ZeroMQ

Lee la ESP32 por UART/USB, ejecuta dos filtros de Kalman y publica los
resultados por ZeroMQ para que se suscriban el graficador, el visualizador
3D, el registro CSV o MATLAB.

```text
ESP32 ──UART 921600──▶ bridge_kalman.py ──ZMQ PUB tcp://*:5556──▶ suscriptores
        (CSV ASCII)     6-DoF / 9-DoF KF
```

## 1. Requisitos

```bash
pip install -r python/requirements.txt
```

Dependencias: `numpy`, `pyserial`, `pyzmq` y, para el visor 3D, PyQtGraph,
PySide6 y PyOpenGL. El visor requiere una sesión gráfica con OpenGL.

### Visor 3D

Con el puente en marcha (con hardware o con `--demo`), abrir otra terminal:

```bash
python3 python/view_attitudes.py
```

Para calibrar el magnetómetro, inicia el puente con `--mag-offset=0,0,0`.
Pulsa **Calibrar magnetómetro**, gira la placa en todas las orientaciones
y pulsa **Finalizar calibración**. El visor muestra los extremos y la opción
`--mag-offset=...` que debes usar al reiniciar el puente para aplicar el resultado.

La ventana muestra cinco aviones: acelerómetro, giroscopio, magnetómetro,
Kalman 6 DoF y Kalman 9 DoF. El acelerómetro muestra roll y pitch con yaw
fijo en cero. El magnetómetro muestra únicamente el rumbo de `est/mag`
(el puente lo compensa por inclinación usando el acelerómetro); el avión
permanece nivelado. Si falta la muestra magnética, se oculta ese avión.
Para un puente en otro PC, indicar `--connect tcp://IP:5556`.

## 2. Trama serie de la ESP32

La ESP32 debe enviar una linea CSV por muestra, a **921600 baudios** y
**100 Hz**:

```text
#t_us,ax,ay,az,gx,gy,gz,mx,my,mz,mag_ok
12345678,-0.12,0.45,9.79,0.001,-0.002,0.000,22.3,-11.0,38.9,1
```

| Campo | Unidad | Descripcion |
| --- | --- | --- |
| `t_us` | µs | Tiempo de la ESP32 (`esp_timer_get_time`) |
| `ax, ay, az` | m/s² | Acelerometro BMI160 |
| `gx, gy, gz` | rad/s | Giroscopio BMI160 |
| `mx, my, mz` | µT | Magnetometro QMC5883L (GY-270/GY-271, 0x0D) |
| `mag_ok` | 0/1 | 0 si el magnetometro no respondio |

Las lineas que empiezan con `#` y las lineas vacias se ignoran. Si
`mag_ok = 0`, el filtro de 9-DoF omite la correccion magnetica y el topico
`imu/raw` publica `mag: null`.

## 3. Ejecucion

```bash
# Con hardware
python3 python/bridge_kalman.py --port /dev/ttyUSB0 --baud 921600

# Sin hardware: datos sinteticos (util para probar los suscriptores)
python3 python/bridge_kalman.py --demo --verbose

# Calibracion inicial de 2 s en reposo; ajustar --declination con la NOAA
python3 python/bridge_kalman.py --port /dev/ttyUSB0 --declination 0.0
```

Opciones utiles:

| Opcion | Descripcion |
| --- | --- |
| `--port` | Puerto serie (default `/dev/ttyUSB0`) |
| `--baud` | Velocidad (default `921600`) |
| `--bind` | Endpoint ZMQ del PUB (default `tcp://*:5556`) |
| `--calib-seconds` | Segundos en reposo para estimar el bias (default 2 s) |
| `--no-calib` | No calibrar; bias inicial = 0 |
| `--declination` | Declinacion magnetica en grados |
| `--mag-offset` | Offset de hierro duro `x,y,z` en µT |
| `--mag-axis` | Permutacion de ejes del magnetometro (`xyz`, `xzy`, ...) |
| `--mag-sign` | Signos de los ejes del magnetometro (`1,1,1`, ...) |
| `--q-angle`, `--q-bias` | Covarianzas de proceso |
| `--r-acc`, `--r-mag` | Covarianzas de medicion |
| `--demo` | Genera una trayectoria sintetica |
| `--verbose` | Estadisticas cada 5 s |

## 4. Topicos publicados

ZeroMQ PUB con mensajes multiparte: `[topico, JSON]`.

| Topico | Contenido |
| --- | --- |
| `imu/raw` | Lecturas crudas: `acc`, `gyr`, `mag`, `mag_ok` |
| `est/6dof` | Kalman giroscopio + acelerometro (yaw solo integrado) |
| `est/9dof` | Kalman giroscopio + acelerometro + magnetometro |
| `est/gyro` | Integracion pura del giroscopio |
| `est/acc` | Roll/pitch solo con acelerometro; `yaw = null` |
| `est/mag` | Yaw solo con magnetometro y compensacion de inclinacion |

El graficador en vivo debe suscribirse a `imu/raw`, `est/6dof` y `est/9dof`
para comparar las tres opciones (crudo, 6-DoF, 9-DoF). Los topicos
`est/gyro`, `est/acc` y `est/mag` quedan disponibles para la comparacion de
un solo sensor que pide el laboratorio.

### Ejemplo `imu/raw`

```json
{
  "t": 12.345678,
  "t_us": 12345678,
  "acc": [-0.12, 0.45, 9.79],
  "gyr": [0.001, -0.002, 0.0],
  "mag": [22.3, -11.0, 38.9],
  "mag_ok": true
}
```

### Ejemplo `est/9dof`

```json
{
  "t": 12.345678,
  "t_us": 12345678,
  "euler": [-1.2, 0.8, 15.3],
  "q": [0.9923, -0.0105, 0.007, 0.123],
  "bias": [0.001, -0.002, 0.0],
  "P_diag": [0.01, 0.01, 0.02, 0.0001, 0.0001, 0.0001],
  "K_diag": [0.5, 0.5, 0.4, 0.0, 0.0, 0.0],
  "calibrating": false,
  "mag_used": true
}
```

`euler = [roll, pitch, yaw]` en grados, `q = [w, x, y, z]`, `bias` en rad/s.
`P_diag` y `K_diag` permiten graficar la evolucion de la covarianza y la
ganancia del filtro.

## 5. Modelo del filtro

Estado e entrada:

```text
x = [roll, pitch, yaw, b_roll, b_pitch, b_yaw]^T
u = [p, q, r]^T   (giroscopio)
```

Prediccion:

```text
x_{k+1} = F x_k + B u_k
F = [[I3, -I3*dt],
     [0,    I3   ]]
B = [[I3*dt],
     [0    ]]
P = F P F^T + Q
```

Observaciones:

```text
6-DoF: y = [roll_acc, pitch_acc]^T
       H = [[1,0,0,0,0,0],
            [0,1,0,0,0,0]]

9-DoF: y = [roll_acc, pitch_acc, yaw_mag]^T
       H = [[1,0,0,0,0,0],
            [0,1,0,0,0,0],
            [0,0,1,0,0,0]]
```

Mediciones:

```text
roll_acc  = atan2(a_y, a_z)
pitch_acc = atan2(-a_x, sqrt(a_y^2 + a_z^2))

m_h  = m_x cos(pitch) + m_y sin(roll) sin(pitch) + m_z cos(roll) sin(pitch)
m_h2 = m_y cos(roll) - m_z sin(roll)
yaw_mag = atan2(-m_h2, m_h) - declinacion
```

Actualizacion estandar:

```text
S = H P H^T + R
K = P H^T S^-1
x = x + K (y - H x)
P = (I - K H) P (I - K H)^T + K R K^T
```

Se usa la forma de Joseph para mantener `P` simetrica y los angulos se
envuelven a `[-pi, pi]` despues de cada prediccion/actualizacion.

## 6. Calibracion

### Estimación experimental de R

Con el puente funcionando y la placa quieta, ejecuta en otra terminal:

```bash
python3 python/estimate_r.py
```

El script escucha `imu/raw` durante 60 s y muestra las varianzas muestrales
en rad² para `R6` y, si hay datos magnéticos válidos, `R9`. Usa
`--imu-z down` si el puente está configurado así y aplica la calibración
magnética en el puente antes de medir. El script no modifica los ajustes
del filtro.

Al arrancar, el puente promedia el giróscopo en reposo para estimar su bias.
La `R` configurada al inicio permanece fija, incluso al reconectar la placa.

### Estimar y validar Q

Desde `python/`, con el puente publicando, mantén la placa inmóvil a temperatura
estable. Guarda los datos crudos para poder repetir el análisis:

```bash
python estimate_q.py capture reposo.jsonl --seconds 60
python estimate_q.py estimate reposo.jsonl
```

El estimador usa `gyr` en rad/s y los intervalos de `t_us` de la ESP32.
Informa las varianzas angulares por paso y sus tasas por segundo, en el orden
roll, pitch, yaw. Es un punto de partida para el ruido angular a la frecuencia
de captura; no mide los errores cinemáticos en movimiento.

Para estudiar la caminata aleatoria del sesgo, toma una captura continua más
larga (por ejemplo `--seconds 10800`). Exporta la desviación de Allan:

```bash
python estimate_q.py estimate reposo_largo.jsonl --allan allan.csv
```

Grafica las columnas del CSV frente a `tau_s` en escala log-log. Si identificas
un tramo aproximadamente recto con pendiente +0,5, repite `estimate` con
`--fit TAU_MIN TAU_MAX` (tiempos en segundos). El ajuste se comprueba por eje:
si no cumple el criterio, se conserva la tasa nominal de sesgo. No elijas un
intervalo solo para obtener un número.

Para comparar en movimiento, graba otra captura empezando con al menos dos
segundos en reposo para el sesgo. Haz un giro a una marca de ángulo conocido
en el marco del filtro y anota cuándo empieza y termina la pausa, en segundos
desde la primera muestra. Ejemplo: una pausa a 90° de yaw desde 8 hasta 12 s:

```bash
python estimate_q.py capture giro.jsonl --seconds 20
python estimate_q.py compare giro.jsonl --axis yaw --mark 8 12 90 --rates A B C D E F
```

Sustituye `A B C D E F` por las seis tasas impresas por `estimate`. Usa la misma
`--imu-z` y `--declination` que en el puente. La comparación reproduce ambos
filtros con la Q por defecto y con la candidata, manteniendo la misma R por
defecto. Informa error angular final, RMSE y tiempo para entrar y permanecer en
la banda de `--tolerance` durante la pausa. No modifica los ajustes del puente.

Mantener el sensor quieto durante `--calib-seconds` (2 s por defecto).
Para el hierro duro usar `--mag-offset x,y,z`. La calibracion completa de
hierro suave (elipsoide) no esta incluida en esta version.

## 7. Convencion de ejes

Las estimaciones y el visor usan los ejes del BMI160: **+X frente, +Y izquierda,
+Z arriba**, con referencia norte–oeste–arriba. El acelerómetro y el giroscopio
conservan sus ejes. El magnetómetro tiene +X a la derecha, +Y al frente y +Z
arriba: el puente convierte el campo a `(my,-mx,mz)` antes de restar
`--mag-offset` y publicarlo en `imu/raw`. Si se conservan offsets de la antigua
configuración NED por defecto, convertir `(x,y,z)` en `(x,-y,-z)` o recalibrar.

Con la placa nivelada y quieta, `az` crudo debe ser aproximadamente +9.81
m/s² si +Z apunta arriba. Si apunta abajo, usar `--imu-z down`.
Comprueba las flechas impresas de cada módulo: el puente asume que el
magnetómetro tiene +X a la derecha, +Y al frente y +Z arriba respecto a la
placa. Si no coinciden, ajusta `--mag-axis` y `--mag-sign`. Los offsets se
capturan con **Calibrar magnetómetro** en el visor, o con la opción
`--mag-offset=...`.
Visto desde arriba, un giro horizontal a la izquierda aumenta el yaw
publicado (salvo el salto de ±180°); el acelerómetro solo no detecta ese giro.

## 8. Suscriptor de prueba

```python
import json
import zmq

ctx = zmq.Context()
sub = ctx.socket(zmq.SUB)
sub.connect("tcp://127.0.0.1:5556")
sub.setsockopt(zmq.SUBSCRIBE, b"")

while True:
    topic, payload = sub.recv_multipart()
    print(topic.decode(), json.loads(payload))
```

## 9. Solucion de problemas

- **No abre el puerto**: cerrar el monitor serie de PlatformIO/VS Code;
  solo un proceso puede abrir el puerto. Revisar `--port` (`/dev/ttyUSB0` o
  `/dev/ttyACM0`).
- **No llegan datos**: verificar que la ESP32 este enviando lineas CSV y que
  la trama tenga 11 campos. Con `--verbose` se imprime la tasa efectiva.
- **Yaw del 6-DoF deriva**: es esperado; el yaw no es observable sin
  magnetometro. Comparar con `est/9dof`.
- **Yaw del 9-DoF salta**: revisar perturbaciones magneticas, `--mag-offset`,
  `--declination` y la alineacion de ejes.
